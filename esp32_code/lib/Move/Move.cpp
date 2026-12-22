#include "Move.h"

// ---------- 电机 / 编码器 引脚 ----------
#define MOTOR_LEFT_A 21
#define MOTOR_LEFT_B 47
#define MOTOR_RIGHT_A 7
#define MOTOR_RIGHT_B 6

#define ENCODER_LEFT_A 14
#define ENCODER_LEFT_B 13
#define ENCODER_RIGHT_A 15
#define ENCODER_RIGHT_B 16

// ---------- 差速运动学参数 ----------
// MM_PER_TICK 与 WHEEL_TRACK_MM 已上移到 Move.h（static constexpr），供 Kinematics 复用
#define MAX_LINEAR_MS 0.5f

void Move::begin()
{
    motor_.attachMotor(MOTOR_LEFT, MOTOR_LEFT_A, MOTOR_LEFT_B);
    motor_.attachMotor(MOTOR_RIGHT, MOTOR_RIGHT_A, MOTOR_RIGHT_B);

    encoders_[ENC_LEFT].init(0, ENCODER_LEFT_A, ENCODER_LEFT_B);
    encoders_[ENC_RIGHT].init(1, ENCODER_RIGHT_A, ENCODER_RIGHT_B);

    // ★ PID 参数：Kp 用于快速跟踪，Ki 消除稳态误差
    pid_left_.update_pid(0.30f, 0.10f, 0.0f);
    pid_left_.out_limit(-255.0f, 255.0f);
    pid_right_.update_pid(0.30f, 0.10f, 0.0f);
    pid_right_.out_limit(-255.0f, 255.0f);
}

void Move::setTarget(float linear_x, float angular_z)
{
    float v_left = linear_x - angular_z * (WHEEL_TRACK_MM / 1000.0f) * 0.5f;
    float v_right = linear_x + angular_z * (WHEEL_TRACK_MM / 1000.0f) * 0.5f;

    float new_tgt_l = v_left * 1000.0f;
    float new_tgt_r = v_right * 1000.0f;

    // ★ 目标突变时清积分，防止饱和
    if (fabsf(new_tgt_l - pid_left_.target_) > 50.0f)
        pid_left_.error_sum_ = 0.0f;
    if (fabsf(new_tgt_r - pid_right_.target_) > 50.0f)
        pid_right_.error_sum_ = 0.0f;

    pid_left_.update_target(new_tgt_l);
    pid_right_.update_target(new_tgt_r);
}

void Move::updateSpeed()
{
    static uint64_t last_update_time = 0;
    static int64_t last_ticks[2] = {0, 0};
    static bool initialized = false;

    uint64_t now = millis();

    if (!initialized)
    {
        last_update_time = now;
        last_ticks[0] = encoders_[0].getTicks();
        last_ticks[1] = encoders_[1].getTicks();
        initialized = true;
        return;
    }

    uint64_t dt = now - last_update_time;
    if (dt == 0)
        return;

    int64_t pt[2];
    pt[0] = encoders_[0].getTicks() - last_ticks[0];
    pt[1] = encoders_[1].getTicks() - last_ticks[1];

    current_speeds_[0] = float(pt[0] * MM_PER_TICK) / dt * 1000.0f;
    current_speeds_[1] = float(pt[1] * MM_PER_TICK) / dt * 1000.0f;

    last_update_time = now;
    last_ticks[0] = encoders_[0].getTicks();
    last_ticks[1] = encoders_[1].getTicks();
}

void Move::controlLoop()
{
    // ★ 积分分离：误差很大时清积分（只用 P 抗超调），阈值必须高于纯 P 的稳态误差(约160)，否则积分永远无法介入
    if (fabsf(pid_left_.target_ - current_speeds_[0]) > 250.0f)
        pid_left_.error_sum_ = 0.0f;
    if (fabsf(pid_right_.target_ - current_speeds_[1]) > 250.0f)
        pid_right_.error_sum_ = 0.0f;

    float pwm_l = pid_left_.update(current_speeds_[0]);
    float pwm_r = pid_right_.update(current_speeds_[1]);

    // ★ Slew rate limit：每 20ms 变化 ≤ 25
    pwm_l = constrain(pwm_l, last_pwm_[0] - 25.0f, last_pwm_[0] + 25.0f);
    pwm_r = constrain(pwm_r, last_pwm_[1] - 25.0f, last_pwm_[1] + 25.0f);
    last_pwm_[0] = pwm_l;
    last_pwm_[1] = pwm_r;

    // 死区补偿
    if (fabsf(pid_left_.target_) > 20.0f && fabsf(pwm_l) < 35.0f)
        pwm_l = (pwm_l >= 0 ? 35.0f : -35.0f);
    if (fabsf(pid_right_.target_) > 20.0f && fabsf(pwm_r) < 35.0f)
        pwm_r = (pwm_r >= 0 ? 35.0f : -35.0f);

    // ★ 停止指令：目标≈0 时立即切断输出并清积分/复位限速。
    //   不要等速度降到阈值——否则高速停车时 PID+积分+限速会互相拉扯形成振荡。
    if (fabsf(pid_left_.target_) < 1.0f)
    {
        pwm_l = 0.0f;
        pid_left_.error_sum_ = 0.0f;
        last_pwm_[0] = 0.0f;
    }
    if (fabsf(pid_right_.target_) < 1.0f)
    {
        pwm_r = 0.0f;
        pid_right_.error_sum_ = 0.0f;
        last_pwm_[1] = 0.0f;
    }

    out_motor_speed_[MOTOR_LEFT] = pwm_l;
    out_motor_speed_[MOTOR_RIGHT] = pwm_r;
}

void Move::spinOnce()
{
    updateSpeed();

    uint32_t now = millis();
    if (now - last_ctrl_ >= 20)
    {
        last_ctrl_ = now;
        controlLoop();
    }

    motor_.updateMotorSpeed(MOTOR_LEFT, out_motor_speed_[MOTOR_LEFT]);
    motor_.updateMotorSpeed(MOTOR_RIGHT, out_motor_speed_[MOTOR_RIGHT]);
}
