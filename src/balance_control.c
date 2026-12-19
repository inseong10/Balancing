#include "balance_control.h"

const BalanceConfig BALANCE_DEFAULT_CONFIG = {
    60.0f, 0.0f, 1.2f, 0.043f, 10.0f, 900.0f, 0.98f
};

static float clamp(float value, float limit)
{
    if (value > limit) return limit;
    if (value < -limit) return -limit;
    return value;
}

float Balance_SpeedAngle(const BalanceConfig *config, float target_speed, float speed)
{
    /* Preserve the original command scaling, including double evaluation. */
    float error = target_speed * 0.07 - speed;
    return clamp(config->speed_kp * error, config->angle_limit);
}

float Balance_PitchPWM(const BalanceConfig *config, float *integral,
                       float target_angle, float pitch, float pitch_rate, float dt)
{
    float error = -target_angle - pitch;
    *integral += error * dt;
    return clamp(config->kp * error + config->ki * *integral
                 - config->kd * pitch_rate, config->pwm_limit);
}

float Balance_Filter(const BalanceConfig *config, float previous,
                     float gyro_rate, float accelerometer_angle, float dt)
{
    /* 0.02f matches the firmware's original complement exactly. */
    float complement = config->filter_alpha == 0.98f ? 0.02f : 1.0f - config->filter_alpha;
    return config->filter_alpha * (previous + gyro_rate * dt)
           + complement * accelerometer_angle;
}

int Balance_AccelerationUsable(float ax, float ay, float az, float units_per_g)
{
    const float minimum = BALANCE_STARTUP_MIN_ACCEL_G * units_per_g;
    return ax * ax + ay * ay + az * az >= minimum * minimum;
}

float Balance_FilterStartup(const BalanceConfig *config, float previous,
                            float gyro_rate, float accelerometer_angle, float dt,
                            unsigned int *samples_left, int acceleration_usable)
{
    if (*samples_left != 0U) {
        --*samples_left;
        if (!acceleration_usable)
            return previous + gyro_rate * dt;
    }
    return Balance_Filter(config, previous, gyro_rate, accelerometer_angle, dt);
}

float Balance_MoveToward(float current, float target, float max_step)
{
    if (current < target) {
        current += max_step;
        if (current > target) current = target;
    } else if (current > target) {
        current -= max_step;
        if (current < target) current = target;
    }
    return current;
}
