#ifndef __KINEMATICS_H__
#define __KINEMATICS_H__

#include "Arduino.h"

class Kinematics
{
private:
    float wheel_distance_ = 0.5f;    // 两个轮子之间的距离（米）
    float wheel_radius_ = 0.1f;      // 轮子半径（米）
    float gear_ratio_ = 1.0f;        // 减速比
    
public:
    Kinematics() = default;
    ~Kinematics() = default;

    // 设置运动学参数
    void setWheelDistance(float distance) { wheel_distance_ = distance; }
    void setWheelRadius(float radius) { wheel_radius_ = radius; }
    void setGearRatio(float ratio) { gear_ratio_ = ratio; }

    // 获取参数
    float getWheelDistance() const { return wheel_distance_; }
    float getWheelRadius() const { return wheel_radius_; }
    float getGearRatio() const { return gear_ratio_; }

    /**
     * 运动学正解：从左右轮转速计算机器人线速度和角速度
     * @param left_rps 左轮转速（转/秒）
     * @param right_rps 右轮转速（转/秒）
     * @param linear_vel 输出的线速度（米/秒）
     * @param angular_vel 输出的角速度（弧度/秒）
     */
    void forwardKinematics(float left_rps, float right_rps, 
                          float& linear_vel, float& angular_vel);

    /**
     * 运动学逆解：从机器人线速度和角速度计算左右轮转速
     * @param linear_vel 线速度（米/秒）
     * @param angular_vel 角速度（弧度/秒）
     * @param left_rps 输出的左轮转速（转/秒）
     * @param right_rps 输出的右轮转速（转/秒）
     */
    void inverseKinematics(float linear_vel, float angular_vel,
                          float& left_rps, float& right_rps);

    /**
     * 计算步进电机脉冲频率（Hz）
     * @param rps 轮子转速（转/秒）
     * @param steps_per_rev 步进电机每转脉冲数
     * @return 脉冲频率（Hz）
     */
    float calculateStepFrequency(float rps, int steps_per_rev);

    /**
     * 限制速度在合理范围内
     * @param rps 轮子转速（转/秒）
     * @param max_rps 最大转速（转/秒）
     * @return 限制后的转速
     */
    float constrainRPS(float rps, float max_rps = 10.0f);
};

#endif // __KINEMATICS_H__