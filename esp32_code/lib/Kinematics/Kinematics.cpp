#include "Kinematics.h"

void Kinematics::setParams(float mm_per_tick, float wheel_track_mm)
{
    mm_per_tick_ = mm_per_tick;
    wheel_track_mm_ = wheel_track_mm;
}

void Kinematics::update(uint64_t now_us, int64_t left_ticks, int64_t right_ticks)
{
    // 首次调用只记录基准，不做积分
    if (first_)
    {
        last_ticks_[0] = left_ticks;
        last_ticks_[1] = right_ticks;
        last_us_ = now_us;
        first_ = false;
        return;
    }

    float dt_s = (float)(now_us - last_us_) / 1e6f;
    if (dt_s <= 0.0f)
        return;

    // tick 增量 -> 行驶距离 (mm)
    float d_left_mm = (float)(left_ticks - last_ticks_[0]) * mm_per_tick_;
    float d_right_mm = (float)(right_ticks - last_ticks_[1]) * mm_per_tick_;

    // 差速正解（与 Move::setTarget 的约定一致：angular>0 => 右轮快 => 逆时针）
    float d_linear = (d_left_mm + d_right_mm) * 0.5f;         // mm
    float d_yaw = (d_right_mm - d_left_mm) / wheel_track_mm_; // rad

    // 用中点航向做位置积分，减小离散误差
    float yaw_mid = odom_.yaw + d_yaw * 0.5f;
    odom_.x += d_linear * cosf(yaw_mid) / 1000.0f; // m
    odom_.y += d_linear * sinf(yaw_mid) / 1000.0f; // m
    odom_.yaw += d_yaw;

    // 速度（m/s、rad/s）
    odom_.linear_speed = d_linear / dt_s / 1000.0f;
    odom_.angular_speed = d_yaw / dt_s;

    last_ticks_[0] = left_ticks;
    last_ticks_[1] = right_ticks;
    last_us_ = now_us;
}

void Kinematics::reset()
{
    odom_ = {};
    first_ = true;
}
