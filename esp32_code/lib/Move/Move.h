#ifndef __MOVE_H__
#define __MOVE_H__

#include <Arduino.h>
#include <Esp32McpwmMotor.h>
#include <Esp32PcntEncoder.h>

#include "PidController.h"

/**
 * @brief 差速底盘运动控制类
 *
 * 封装电机驱动、编码器测速、差速运动学解算以及 PID 闭环控制。
 * 对外只暴露三个接口：
 *   - begin()      初始化硬件与 PID
 *   - setTarget()  设置底盘目标速度（线速度 / 角速度）
 *   - spinOnce()   周期性驱动（测速 + 控制），放在 loop() 中调用
 */
class Move
{
public:
    // ---- 运动学标定参数（与 Kinematics 共用，保证 /odom 与 /cmd_vel 自洽）----
    static constexpr float MM_PER_TICK = 0.1208f;   // 编码器每 tick 行进距离 (mm)
    static constexpr float WHEEL_TRACK_MM = 172.0f; // 两轮中心距 (mm)

    Move() = default;

    /** 初始化电机、编码器与 PID 参数 */
    void begin();

    /**
     * @brief 设置底盘差速目标
     * @param linear_x  线速度 (m/s)
     * @param angular_z 角速度 (rad/s)
     */
    void setTarget(float linear_x, float angular_z);

    /** 周期性驱动：编码器测速 + PID 控制，应放在 loop() 中频繁调用 */
    void spinOnce();

    // ---- 状态读取（供上层调试/日志使用）----
    float leftSpeed() const { return current_speeds_[ENC_LEFT]; }    // 左轮当前速度 mm/s
    float rightSpeed() const { return current_speeds_[ENC_RIGHT]; }  // 右轮当前速度 mm/s
    float leftTarget() const { return pid_left_.target_; }           // 左轮目标速度 mm/s
    float rightTarget() const { return pid_right_.target_; }         // 右轮目标速度 mm/s
    float leftPwm() const { return out_motor_speed_[MOTOR_LEFT]; }   // 左轮输出 PWM
    float rightPwm() const { return out_motor_speed_[MOTOR_RIGHT]; } // 右轮输出 PWM

    // ---- 编码器累计 tick（供里程计积分，前进为正）----
    // 注意：Esp32PcntEncoder::getTicks() 不是 const 方法，所以这里不能加 const
    int64_t leftTicks() { return encoders_[ENC_LEFT].getTicks(); }
    int64_t rightTicks() { return encoders_[ENC_RIGHT].getTicks(); }

private:
    void updateSpeed(); // 编码器测速
    void controlLoop(); // PID + 限速 + 死区 + 停止处理

    // ---- 硬件通道编号（与原实现保持一致，勿随意改动）----
    // 编码器数组下标：0=左轮，1=右轮（Esp32PcntEncoder 单元号）
    static const int ENC_LEFT = 0;
    static const int ENC_RIGHT = 1;
    // 电机通道编号：左轮=1，右轮=0（Esp32McpwmMotor 通道号）
    static const int MOTOR_LEFT = 1;
    static const int MOTOR_RIGHT = 0;

    // ---- 硬件 ----
    Esp32McpwmMotor motor_;
    Esp32PcntEncoder encoders_[2];

    // ---- 控制 ----
    PidController pid_left_;
    PidController pid_right_;

    // 当前测速 (mm/s)，下标同编码器：[ENC_LEFT]=左, [ENC_RIGHT]=右
    float current_speeds_[2] = {0.0f, 0.0f};
    // 电机输出 PWM，下标同电机通道：[MOTOR_LEFT]=左, [MOTOR_RIGHT]=右
    float out_motor_speed_[2] = {0.0f, 0.0f};

    uint32_t last_ctrl_ = 0;
    float last_pwm_[2] = {0.0f, 0.0f}; // slew rate 上一次 PWM：[0]=左, [1]=右
};

#endif // __MOVE_H__
