//
//  MotionEngine.m —— 见 14_CoreMotion注入_tweak设计.md
//
//  全部输出都是 elapsed 时间的纯函数：同一次会话内任意两次调用只要时间不同，
//  值就不同；不依赖后台线程、不依赖真实传感器、不会因为掉帧而"卡住不动"。
//

#import "MotionEngine.h"
#import <mach/mach_time.h>
#import <math.h>

static double MS_NowSec(void) {
    static mach_timebase_info_data_t tb = {0, 0};
    if (tb.denom == 0) mach_timebase_info(&tb);
    uint64_t t = mach_absolute_time();
    return (double)t * (double)tb.numer / (double)tb.denom / 1e9;
}

static inline double MS_Clamp(double v, double lo, double hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static inline double MS_Smooth(double x) {           // smoothstep
    x = MS_Clamp(x, 0.0, 1.0);
    return x * x * (3.0 - 2.0 * x);
}

#define MS_TREMOR_N   12
#define MS_EVENT_N    64

@implementation MotionEngine {
    double      _t0;                 // 起点（进程启动时刻）

    // ---- 手抖：1/f 彩色噪声（多分量正弦叠加，非单频） ----
    double      _tf[MS_TREMOR_N];    // 频率 Hz
    double      _ta[MS_TREMOR_N];    // 幅度 g
    double      _tp[MS_TREMOR_N];    // 相位
    double      _tw[MS_TREMOR_N][3]; // 三轴权重

    // ---- 姿态：缓慢漂移 + 拿起/放下事件 ----
    double      _baseRoll, _basePitch;      // 手持基准姿态（不是平放！）
    double      _driftF[6], _driftA[6], _driftP[6];

    // ---- 事件表（拿起 / 放下 / 换手） ----
    double      _evT[MS_EVENT_N];
    double      _evDur[MS_EVENT_N];
    double      _evPitch[MS_EVENT_N];
    double      _evRoll[MS_EVENT_N];
    double      _evBump[MS_EVENT_N];
    int         _evN;

    // ---- 行走窗口 ----
    double      _walkPeriod, _walkLen;

    // ---- 磁力计基准 ----
    double      _magBase[3];
}

+ (instancetype)shared {
    static MotionEngine *inst = nil;
    static dispatch_once_t once;
    dispatch_once(&once, ^{ inst = [[MotionEngine alloc] init]; });
    return inst;
}

// ---------------------------------------------------------------------------
// 初始化：每台设备一个稳定种子（不能所有机器输出一样）
// ---------------------------------------------------------------------------
- (instancetype)init {
    if (!(self = [super init])) return nil;

    _t0 = MS_NowSec();
    uint64_t seed = [self loadSeed];

    struct { uint64_t s; } rng = { seed ? seed : 0x9E3779B97F4A7C15ULL };
    #define RND() ({ rng.s ^= rng.s << 13; rng.s ^= rng.s >> 7; rng.s ^= rng.s << 17; \
                     (double)(rng.s >> 11) / (double)(1ULL << 53); })
    #define RND_RANGE(a, b) ((a) + ((b) - (a)) * RND())

    // 手持基准姿态：不是 0（平放），而是"倾斜握持"
    _baseRoll  = RND_RANGE(-0.16, 0.16);          // ±9°
    _basePitch = RND_RANGE(-0.85, -0.42);         // -24° ~ -49°

    // 手抖：12 个分量，频率 0.4~9 Hz，幅度 ∝ f^-1.4（1/f 型）
    for (int i = 0; i < MS_TREMOR_N; i++) {
        double f = 0.4 * pow(11.0, RND());        // 0.4 ~ 4.4 Hz 主轴
        if (i >= MS_TREMOR_N - 3) f = RND_RANGE(5.0, 9.5);   // 少量高频分量
        _tf[i] = f;
        _ta[i] = 0.020 * pow(f / 0.4, -1.4) * RND_RANGE(0.5, 1.6);
        _tp[i] = RND_RANGE(0, 2 * M_PI);
        _tw[i][0] = RND_RANGE(-1, 1);
        _tw[i][1] = RND_RANGE(-1, 1);
        _tw[i][2] = RND_RANGE(-1, 1) * 0.4;       // z 轴抖动最小（重力方向）
    }

    // 姿态慢漂移：0.02~0.2 Hz
    for (int i = 0; i < 6; i++) {
        _driftF[i] = RND_RANGE(0.02, 0.20);
        _driftA[i] = RND_RANGE(0.010, 0.045);
        _driftP[i] = RND_RANGE(0, 2 * M_PI);
    }

    // 事件表：每 25~70 秒一次"拿起/放下/换手"，交替朝相反方向改变姿态
    double t = RND_RANGE(8, 25);
    int sign = 1;
    for (int i = 0; i < MS_EVENT_N; i++) {
        _evT[i] = t;
        _evDur[i] = RND_RANGE(0.9, 1.8);
        _evPitch[i] = sign * RND_RANGE(0.12, 0.32);
        _evRoll[i] = sign * RND_RANGE(-0.10, 0.10);
        _evBump[i] = RND_RANGE(0.06, 0.16);       // 拿起瞬间的加速度峰值(g)
        sign = -sign;
        t += RND_RANGE(25, 70);
    }
    _evN = MS_EVENT_N;

    // 行走窗口：每 ~5 分钟走 50~90 秒
    _walkPeriod = RND_RANGE(240, 420);
    _walkLen = RND_RANGE(50, 90);

    _magBase[0] = RND_RANGE(12, 22);
    _magBase[1] = RND_RANGE(-18, -6);
    _magBase[2] = RND_RANGE(38, 50);

    #undef RND
    #undef RND_RANGE
    return self;
}

- (uint64_t)loadSeed {
    static NSString *const kPath = @"/var/mobile/Library/Preferences/motionspoof.seed";
    NSString *s = [NSString stringWithContentsOfFile:kPath encoding:NSUTF8StringEncoding error:nil];
    if (s.length) return strtoull(s.UTF8String, NULL, 10);

    uint64_t v = 0;
    NSString *idfv = [[[UIDevice currentDevice] identifierForVendor] UUIDString];
    for (NSUInteger i = 0; i < idfv.length; i++) v = v * 131 + [idfv characterAtIndex:i];
    v ^= (uint64_t)(MS_NowSec() * 1e6);
    [[NSString stringWithFormat:@"%llu", v] writeToFile:kPath atomically:YES
                                                encoding:NSUTF8StringEncoding error:nil];
    return v;
}

// ---------------------------------------------------------------------------
// 姿态（rad）
// ---------------------------------------------------------------------------
- (double)elapsed { return MS_NowSec() - _t0; }

- (void)rpyAt:(double)t roll:(double *)r pitch:(double *)p yaw:(double *)y {
    double roll = _baseRoll, pitch = _basePitch, yaw = 0.0;

    // 缓慢漂移
    roll  += _driftA[0] * sin(2 * M_PI * _driftF[0] * t + _driftP[0])
           + _driftA[1] * sin(2 * M_PI * _driftF[1] * t + _driftP[1]);
    pitch += _driftA[2] * sin(2 * M_PI * _driftF[2] * t + _driftP[2])
           + _driftA[3] * sin(2 * M_PI * _driftF[3] * t + _driftP[3]);
    yaw   += 0.35 * sin(2 * M_PI * _driftF[4] * t + _driftP[4]);

    // 拿起/放下：叠加"阶梯式"姿态偏移（不是脉冲，会保持住）
    for (int i = 0; i < _evN; i++) {
        double dt = t - _evT[i];
        if (dt <= 0) break;
        double w = MS_Smooth(dt / _evDur[i]);
        pitch += _evPitch[i] * w;
        roll  += _evRoll[i] * w;
    }

    // 行走时轻微左右摆
    if ([self walkingAt:t]) {
        roll += 0.05 * sin(2 * M_PI * 1.8 * t);
        pitch += 0.03 * sin(2 * M_PI * 1.8 * t + 0.7);
    }

    if (r) *r = roll;
    if (p) *p = pitch;
    if (y) *y = yaw;
}

- (double)roll  { double r = 0; [self rpyAt:[self elapsed] roll:&r pitch:NULL yaw:NULL]; return r; }
- (double)pitch { double p = 0; [self rpyAt:[self elapsed] roll:NULL pitch:&p yaw:NULL]; return p; }
- (double)yaw   { double y = 0; [self rpyAt:[self elapsed] roll:NULL pitch:NULL yaw:&y]; return y; }

- (CMQuaternion)quaternion {
    double r, p, y;
    [self rpyAt:[self elapsed] roll:&r pitch:&p yaw:&y];
    double cr = cos(r / 2), sr = sin(r / 2);
    double cp = cos(p / 2), sp = sin(p / 2);
    double cy = cos(y / 2), sy = sin(y / 2);
    // ZYX 顺序
    CMQuaternion q;
    q.w = cr * cp * cy + sr * sp * sy;
    q.x = sr * cp * cy - cr * sp * sy;
    q.y = cr * sp * cy + sr * cp * sy;
    q.z = cr * cp * sy - sr * sp * cy;
    return q;
}

// ---------------------------------------------------------------------------
// 重力：把 (0,0,-1) 按姿态旋转（单位向量，|g| 必须 = 1）
// ---------------------------------------------------------------------------
- (CMAcceleration)gravity {
    double r, p, y;
    [self rpyAt:[self elapsed] roll:&r pitch:&p yaw:&y];

    double cr = cos(r), sr = sin(r), cp = cos(p), sp = sin(p), cy = cos(y), sy = sin(y);

    // R = Rz(y) * Ry(p) * Rx(r)，作用在 (0, 0, -1) 上
    double m00 = cy * cp;
    double m01 = cy * sp * sr - sy * cr;
    double m02 = cy * sp * cr + sy * sr;
    double m10 = sy * cp;
    double m11 = sy * sp * sr + cy * cr;
    double m12 = sy * sp * cr - cy * sr;
    double m20 = -sp;
    double m21 = cp * sr;
    double m22 = cp * cr;
    (void)m00; (void)m01; (void)m10; (void)m11; (void)m20; (void)m21;

    CMAcceleration g;
    g.x = -m02;
    g.y = -m12;
    g.z = -m22;
    return g;
}

// ---------------------------------------------------------------------------
// 用户加速度（g）：手抖 + 事件包络 + 慢摆
// ---------------------------------------------------------------------------
- (CMAcceleration)userAcceleration {
    double t = [self elapsed];
    double ax = 0, ay = 0, az = 0;

    // 手抖（1/f 型，不是单频）
    for (int i = 0; i < MS_TREMOR_N; i++) {
        double v = _ta[i] * sin(2 * M_PI * _tf[i] * t + _tp[i]);
        ax += v * _tw[i][0];
        ay += v * _tw[i][1];
        az += v * _tw[i][2];
    }

    // 慢摆（拿着手机时会有的 0.2~0.5 Hz 摆动）
    ax += 0.012 * sin(2 * M_PI * 0.31 * t + 1.1);
    ay += 0.010 * sin(2 * M_PI * 0.23 * t + 2.3);

    // 拿起/放下：一次 0.9~1.8 秒的正弦包络（加速度峰值 0.06~0.16 g）
    for (int i = 0; i < _evN; i++) {
        double dt = t - _evT[i];
        if (dt <= 0) break;
        if (dt < _evDur[i]) {
            double w = sin(M_PI * dt / _evDur[i]);
            ay += _evBump[i] * w;
            ax += _evBump[i] * 0.35 * w * sin(2 * M_PI * 2.3 * dt);
        }
    }

    // 行走窗口：1.8 Hz 节律
    if ([self walkingAt:t]) {
        ay += 0.10 * sin(2 * M_PI * 1.8 * t);
        az += 0.05 * sin(2 * M_PI * 3.6 * t);
    }

    return (CMAcceleration){ ax, ay, az };
}

// ---------------------------------------------------------------------------
// 旋转速率：由姿态导数得到（保持一致，别乱给常数）
// ---------------------------------------------------------------------------
- (CMRotationRate)rotationRate {
    const double h = 0.01;
    double t = [self elapsed];
    double r1, p1, y1, r2, p2, y2;
    [self rpyAt:t - h roll:&r1 pitch:&p1 yaw:&y1];
    [self rpyAt:t + h roll:&r2 pitch:&p2 yaw:&y2];
    return (CMRotationRate){
        (r2 - r1) / (2 * h),
        (p2 - p1) / (2 * h),
        (y2 - y1) / (2 * h)
    };
}

// ---------------------------------------------------------------------------
// 磁力计：随姿态旋转，强度 25~65 µT
// ---------------------------------------------------------------------------
- (CMCalibratedMagneticField)magneticField {
    double r, p, y;
    double t = [self elapsed];
    [self rpyAt:t roll:&r pitch:&p yaw:&y];

    double mx = _magBase[0] * cos(2 * M_PI * 0.017 * t);
    double my = _magBase[1];
    double mz = _magBase[2] + 1.5 * sin(2 * M_PI * 0.011 * t);

    double cr = cos(r), sr = sin(r), cp = cos(p), sp = sin(p), cy = cos(y), sy = sin(y);
    double m00 = cy * cp, m01 = cy * sp * sr - sy * cr, m02 = cy * sp * cr + sy * sr;
    double m10 = sy * cp, m11 = sy * sp * sr + cy * cr, m12 = sy * sp * cr - cy * sr;
    double m20 = -sp,      m21 = cp * sr,               m22 = cp * cr;

    CMCalibratedMagneticField f;
    f.field.x = m00 * mx + m01 * my + m02 * mz;
    f.field.y = m10 * mx + m11 * my + m12 * mz;
    f.field.z = m20 * mx + m21 * my + m22 * mz;
    f.accuracy = CMMagneticFieldCalibrationAccuracyHigh;
    return f;
}

// ---------------------------------------------------------------------------
// 运动与健身（若 X 申请了权限）
// ---------------------------------------------------------------------------
- (BOOL)walkingAt:(double)t {
    double phase = fmod(t, _walkPeriod);
    return phase < _walkLen;
}

- (BOOL)isWalking    { return [self walkingAt:[self elapsed]]; }
- (BOOL)isStationary { return ![self isWalking]; }

@end
