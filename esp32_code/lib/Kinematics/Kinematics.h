#ifndef __KINEMATICS_H__
#define __KINEMATICS_H__

#include <Arduino.h>

/**
 * @brief 里程计输出结构
 * @note 单位：位置 m，姿态 rad，速度 m/s 与 rad/s（与 nav_msgs/Odometry 对齐）
 */
typedef struct
{
    float x;             // 位置 x (m)
    float y;             // 位置 y (m)
    float yaw;           // 航向角 (rad)，逆时针为正
    float linear_speed;  // 线速度 (m/s)
    float angular_speed; // 角速度 (rad/s)
} odom_t;

/**
 * @brief 差速底盘运动学正解 + 里程计积分
 *
 * 输入两轮累计编码器 tick，输出 x/y/yaw 与线/角速度。
 * 与 Move 的速度环共用同一套刻度（mm/tick）和轮距，保证 /odom 与 /cmd_vel 自洽。
 */
class Kinematics
{
public:
    Kinematics() = default;

    /** 设置运动学参数：每 tick 行进距离 (mm) 与两轮中心距 (mm) */
    void setParams(float mm_per_tick, float wheel_track_mm);

    /**
     * @brief 用累计 tick 做正解并积分里程计
     * @param now_us       当前时间戳 (us)，用于计算速度
     * @param left_ticks   左轮累计 tick（前进为正）
     * @param right_ticks  右轮累计 tick（前进为正）
     */
    void update(uint64_t now_us, int64_t left_ticks, int64_t right_ticks);

    /** 读取里程计结果 */
    const odom_t &odom() const { return odom_; }

    /** 清零里程计（位置/航向/速度）并复位累计基准 */
    void reset();

private:
    float mm_per_tick_ = 0.0f;
    float wheel_track_mm_ = 0.0f;

    odom_t odom_ = {};

    int64_t last_ticks_[2] = {0, 0};
    uint64_t last_us_ = 0;
    bool first_ = true;
};

#endif // __KINEMATICS_H__
