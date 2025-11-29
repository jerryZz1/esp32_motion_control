#include "kinematics.h"

// 运动学正解：从左右轮转速计算机器人线速度和角速度
void Kinematics::forwardKinematics(float left_rps, float right_rps, 
                                  float& linear_vel, float& angular_vel) {
    // 将RPS转换为线速度（米/秒）
    float left_linear_vel = left_rps * 2 * PI * wheel_radius_ / gear_ratio_;
    float right_linear_vel = right_rps * 2 * PI * wheel_radius_ / gear_ratio_;
    
    // 计算机器人线速度和角速度
    linear_vel = (left_linear_vel + right_linear_vel) / 2.0f;
    angular_vel = (right_linear_vel - left_linear_vel) / wheel_distance_;
}

// 运动学逆解：从机器人线速度和角速度计算左右轮转速
void Kinematics::inverseKinematics(float linear_vel, float angular_vel,
                                  float& left_rps, float& right_rps) {
    // 计算左右轮的线速度
    float left_linear_vel = linear_vel - (angular_vel * wheel_distance_ / 2.0f);
    float right_linear_vel = linear_vel + (angular_vel * wheel_distance_ / 2.0f);
    
    // 将线速度转换为RPS（考虑减速比）
    left_rps = (left_linear_vel * gear_ratio_) / (2 * PI * wheel_radius_);
    right_rps = (right_linear_vel * gear_ratio_) / (2 * PI * wheel_radius_);
}

// 计算步进电机脉冲频率（Hz）
float Kinematics::calculateStepFrequency(float rps, int steps_per_rev) {
    // 频率 = 转速（转/秒）× 每转脉冲数 × 减速比
    return rps * steps_per_rev * gear_ratio_;
}

// 限制速度在合理范围内
float Kinematics::constrainRPS(float rps, float max_rps) {
    return constrain(rps, -max_rps, max_rps);
}