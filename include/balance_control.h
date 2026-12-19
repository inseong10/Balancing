#ifndef BALANCE_CONTROL_H
#define BALANCE_CONTROL_H

/* Hardware-independent calculations shared by STM32 and Webots. */
typedef struct {
    float kp, ki, kd;
    float speed_kp;
    float angle_limit;
    float pwm_limit;
    float filter_alpha;
} BalanceConfig;

extern const BalanceConfig BALANCE_DEFAULT_CONFIG;

#define BALANCE_STARTUP_FILTER_SAMPLES 10U
#define BALANCE_STARTUP_MIN_ACCEL_G 0.5f

float Balance_SpeedAngle(const BalanceConfig *config, float target_speed, float speed);
float Balance_PitchPWM(const BalanceConfig *config, float *integral,
                       float target_angle, float pitch, float pitch_rate, float dt);
float Balance_Filter(const BalanceConfig *config, float previous,
                     float gyro_rate, float accelerometer_angle, float dt);
int Balance_AccelerationUsable(float ax, float ay, float az, float units_per_g);
float Balance_FilterStartup(const BalanceConfig *config, float previous,
                            float gyro_rate, float accelerometer_angle, float dt,
                            unsigned int *samples_left, int acceleration_usable);
float Balance_MoveToward(float current, float target, float max_step);

#endif
