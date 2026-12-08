//
//  MotionEngine.h —— CoreMotion 注入引擎（纯时间函数，无定时器）
//
//  设计要点：所有输出都是"当前时间 t 的纯函数"，不在后台跑定时器。
//  这样样本投递节奏完全由系统（CMMotionManager）保证，我们只改"值"，
//  不会出现"值变了但时间戳/节奏对不上"这种一眼假的痕迹。
//

#import <Foundation/Foundation.h>
#import <CoreMotion/CoreMotion.h>

@interface MotionEngine : NSObject

+ (instancetype)shared;

// 由 CMAccelerometerData / CMDeviceMotion 的 getter 调用
- (CMAcceleration)gravity;            // 单位向量（平放时 ≈ (0,0,-1)）
- (CMAcceleration)userAcceleration;   // 手持抖动 + 事件包络，单位 g
- (CMRotationRate)rotationRate;       // rad/s，由姿态导数算出来
- (CMCalibratedMagneticField)magneticField;

// 由 CMAttitude 的 getter 调用
- (double)roll;
- (double)pitch;
- (double)yaw;
- (CMQuaternion)quaternion;

// 由 CMMotionActivity 的 getter 调用（可选；X 若申请了"运动与健身"权限）
- (BOOL)isStationary;
- (BOOL)isWalking;

@end
