//
//  MotionTweak.xm —— 把 CoreMotion 的读数替换成 MotionEngine 的输出
//
//  只 hook "取值"，不 hook "启动/停止/回调投递速率"：
//    · 系统仍然按 App 设置的 accelerometerUpdateInterval 投递（节奏是真的）
//    · 我们只改值，所以 timestamp、投递次数、队列节奏都保持真实
//

#import <CoreMotion/CoreMotion.h>
#import "MotionEngine.h"

// ---------------------------------------------------------------------------
// CMAccelerometerData：加速度 = 重力 + 用户加速度（与 deviceMotion 自洽）
// ---------------------------------------------------------------------------
%hook CMAccelerometerData
- (CMAcceleration)acceleration {
    CMAcceleration g = [[MotionEngine shared] gravity];
    CMAcceleration u = [[MotionEngine shared] userAcceleration];
    return (CMAcceleration){ g.x + u.x, g.y + u.y, g.z + u.z };
}
%end

// ---------------------------------------------------------------------------
// CMGyroData：角速度
// ---------------------------------------------------------------------------
%hook CMGyroData
- (CMRotationRate)rotationRate {
    return [[MotionEngine shared] rotationRate];
}
%end

// ---------------------------------------------------------------------------
// CMDeviceMotion：重力 / 用户加速度 / 角速度 / 磁力计 / 姿态
// ---------------------------------------------------------------------------
%hook CMDeviceMotion
- (CMAcceleration)gravity          { return [[MotionEngine shared] gravity]; }
- (CMAcceleration)userAcceleration { return [[MotionEngine shared] userAcceleration]; }
- (CMRotationRate)rotationRate     { return [[MotionEngine shared] rotationRate]; }
- (CMCalibratedMagneticField)magneticField { return [[MotionEngine shared] magneticField]; }
%end

// ---------------------------------------------------------------------------
// CMAttitude：roll / pitch / yaw / 四元数
//   注意：attitude 对象本身还是系统给的，我们只改它读出来的数值，
//   这样 copy / multiplyByInverseOfAttitude: 之类的方法仍然能正常工作。
// ---------------------------------------------------------------------------
%hook CMAttitude
- (double)roll  { return [[MotionEngine shared] roll]; }
- (double)pitch { return [[MotionEngine shared] pitch]; }
- (double)yaw   { return [[MotionEngine shared] yaw]; }
- (CMQuaternion)quaternion { return [[MotionEngine shared] quaternion]; }
%end

// ---------------------------------------------------------------------------
// CMMotionActivity（可选）
//   只有 X 在 Info.plist 里声明了 NSMotionUsageDescription 且用户点了"允许"
//   才会用到；如果设置里能看到"运动与健身 → X"，就必须一起处理，
//   否则会出现"传感器说有抖动、活动识别说一直静止"的自相矛盾。
// ---------------------------------------------------------------------------
%hook CMMotionActivity
- (BOOL)stationary { return [[MotionEngine shared] isStationary]; }
- (BOOL)walking    { return [[MotionEngine shared] isWalking]; }
- (BOOL)running    { return NO; }
- (BOOL)automotive { return NO; }
- (BOOL)unknown    { return NO; }
- (CMMotionActivityConfidence)confidence { return CMMotionActivityConfidenceMedium; }
%end
