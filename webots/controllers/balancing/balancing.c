#include "balance_control.h"
#include <webots/accelerometer.h>
#include <webots/gyro.h>
#include <webots/inertial_unit.h>
#include <webots/keyboard.h>
#include <webots/motor.h>
#include <webots/position_sensor.h>
#include <webots/robot.h>
#include <webots/supervisor.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PI 3.14159265358979323846
#define DEG (180.0 / PI)
#define IMU_HISTORY 101U

typedef struct {
    double ax, ay, az, gx, gz, norm;
    float rate;
} ImuSample;

static ImuSample read_imu(WbDeviceTag accelerometer, WbDeviceTag gyro,
                          WbNodeRef robot, int project_gravity)
{
    const double *acc = wb_accelerometer_get_values(accelerometer);
    const double *gyr = wb_gyro_get_values(gyro);
    ImuSample sample = {acc[0], acc[1], acc[2], 0.0, 0.0, 0.0, (float)(-gyr[1] * DEG)};
    if (project_gravity) {
        /* Local components of the world +Z gravity reaction, using R transpose. */
        const double *rotation = wb_supervisor_node_get_orientation(robot);
        sample.gx = 9.81 * rotation[6];
        sample.gz = 9.81 * rotation[8];
        sample.norm = sqrt(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
    }
    return sample;
}

static double option(const char *name, double fallback)
{
    const char *value = getenv(name);
    return value ? strtod(value, NULL) : fallback;
}

static const char *fault_name(int fault)
{
    static const char *names[] = {"normal", "zero", "left-reversed", "right-reversed", "both-reversed"};
    return names[fault];
}

static uint16_t counter(double angle, double counts_per_rev)
{
    /* STM32 TIM3/TIM4 wrap at 65536; encoder measures wheel relative to body. */
    int64_t ticks = (int64_t)llround(angle * counts_per_rev / (2.0 * PI));
    return (uint16_t)ticks;
}

static float speed(uint16_t now, uint16_t before, float dt)
{
    int32_t delta = (int32_t)now - (int32_t)before;
    if (delta > 32767) delta -= 65536;
    if (delta < -32768) delta += 65536;
    return (float)delta / dt;
}

static double torque(float pwm, double scale, double stall, double no_load, double velocity)
{
    /* Approximate a DC motor: duty-to-torque with back EMF. Not identified hardware. */
    double drive = (int16_t)pwm * scale;
    if (drive > 1000.0) drive = 1000.0;
    if (drive < -1000.0) drive = -1000.0;
    double result = stall * (drive / 1000.0 - velocity / no_load);
    if (result > stall) result = stall;
    if (result < -stall) result = -stall;
    return result;
}

int main(void)
{
    wb_robot_init();
    const int step = (int)wb_robot_get_basic_time_step();
    const float dt = (float)step / 1000.0f;
    const double duration = option("BALANCE_DURATION", 0.0);
    const double cpr = option("BALANCE_CPR", 780.0);
    const double stall = option("BALANCE_STALL_TORQUE", 0.12);
    const double no_load = option("BALANCE_NO_LOAD_SPEED", 35.0);
    const double right_scale = option("BALANCE_RIGHT_SCALE", 1.15);
    const double fault_at = option("BALANCE_FAULT_AT", 3.0);
    const int ideal_imu = (int)option("BALANCE_IDEAL_IMU", 1);
    const int sensor_experiment = (int)option("BALANCE_SENSOR_EXPERIMENT", 0);
    const int startup_accel_gate = (int)option("BALANCE_STARTUP_ACCEL_GATE", 0);
    unsigned int startup_filter_samples = BALANCE_STARTUP_FILTER_SAMPLES;
    const double accel_motion_scale = option("BALANCE_ACCEL_MOTION_SCALE", 1.0);
    const double imu_delay_ms = option("BALANCE_IMU_DELAY_MS", 0.0);
    const double gravity_only_until_ms = option("BALANCE_GRAVITY_ONLY_UNTIL_MS", 0.0);
    const unsigned int imu_delay_steps = (unsigned int)lround(imu_delay_ms / step);
    ImuSample imu_history[IMU_HISTORY];
    size_t imu_samples = 0;
    const int require_stable = (int)option("BALANCE_REQUIRE_STABLE", 0);
    const char *loop_env = getenv("BALANCE_LOOP");
    const int angle_only = loop_env && strcmp(loop_env, "angle") == 0;
    const char *loop_name = angle_only ? "angle" : "cascade";
    const double push_at = option("BALANCE_PUSH_AT", 1.0);
    const double push_duration = option("BALANCE_PUSH_DURATION", 0.2);
    const double push_force = option("BALANCE_PUSH_FORCE", 0.5);
    const char *scenario = getenv("BALANCE_SCENARIO");
    const char *fault_env = getenv("BALANCE_FAULT");
    const char *csv_path = getenv("BALANCE_CSV");
    const char *replay_path = getenv("BALANCE_REPLAY");
    FILE *replay = replay_path ? fopen(replay_path, "r") : NULL;
    long long due_us = 0;
    unsigned int replay_dt_us = 0;
    int replay_status = 1;
    if (replay_path && (!replay || fscanf(replay, "%lld,%u,%d", &due_us, &replay_dt_us, &replay_status) != 3)) {
        fprintf(stderr, "Cannot read controller timing replay: %s\n", replay_path);
        if (replay) fclose(replay);
        wb_supervisor_simulation_quit(2);
        wb_robot_cleanup();
        return 2;
    }
    int requested_fault = 0;
    for (int i = 0; i < 5; ++i)
        if (fault_env && strcmp(fault_env, fault_name(i)) == 0) requested_fault = i;

    BalanceConfig config = BALANCE_DEFAULT_CONFIG;
    float integral = 0.0f, pitch = 0.0f, target = 0.0f;
    double max_pitch = 0.0, max_distance = 0.0;
    double tail_speed_sum = 0.0, tail_max_pitch = 0.0;
    unsigned int tail_samples = 0;
    int stopped = 0, completed = 0, fault = 0, sample = 0;
    int cutoff_reason = 0; /* 1: manual, 2: invalid, 3: tilt, 4: distance */
    double last_key = -1.0;
    float command = 0.0f, turn = 0.0f;

    WbDeviceTag left_motor = wb_robot_get_device("left motor");
    WbDeviceTag right_motor = wb_robot_get_device("right motor");
    WbDeviceTag left_encoder = wb_robot_get_device("left encoder");
    WbDeviceTag right_encoder = wb_robot_get_device("right encoder");
    WbDeviceTag accelerometer = wb_robot_get_device("accelerometer");
    WbDeviceTag gyro = wb_robot_get_device("gyro");
    WbDeviceTag imu = wb_robot_get_device("attitude");
    WbNodeRef robot = wb_supervisor_node_get_self();
    wb_position_sensor_enable(left_encoder, step);
    wb_position_sensor_enable(right_encoder, step);
    wb_accelerometer_enable(accelerometer, step);
    wb_gyro_enable(gyro, step);
    wb_inertial_unit_enable(imu, step);
    wb_keyboard_enable(step);
    wb_motor_set_torque(left_motor, 0.0);
    wb_motor_set_torque(right_motor, 0.0);

    FILE *csv = csv_path ? fopen(csv_path, "w") : NULL;
    if (csv_path && !csv) {
        perror(csv_path);
        if (replay) fclose(replay);
        wb_supervisor_simulation_quit(2);
        wb_robot_cleanup();
        return 2;
    }
    if (csv) {
        fprintf(csv, "time,fault,pitch_deg,true_pitch_deg,gyro_dps,raw_left_count,raw_right_count,left_cps,right_cps,speed,target_speed,target_angle,pwm,left_torque,right_torque,x,y,linear_speed_mps,stopped,loop,vx_mps,push_force_n,cutoff_reason,sim_timestamp_us,sim_loop_period_us,sim_motor_command_us,acc_pitch_deg");
        if (replay) fprintf(csv, ",control_event,replay_status,replay_period_us");
        if (sensor_experiment) fprintf(csv, ",gravity_pitch_deg,filter_acc_pitch_deg,filter_gyro_dps,acc_norm_mps2");
        if (startup_accel_gate) fprintf(csv, ",startup_accel_skipped");
        fputc('\n', csv);
    }
    printf("Shared firmware P/PD: Kp=%.1f Ki=%.1f Kd=%.1f Kv=%.3f; dt=%.3f; CPR=%.0f\n",
           config.kp, config.ki, config.kd, config.speed_kp, dt, cpr);
    printf("W/S move, A/D turn, SPACE stop commands, X disable motors (latched), 0..4 encoder faults. Reset simulation to restart.\n");
    printf("Initial tilt 2 degrees. Approximate plant; positive PWM/encoder = +X travel; firmware pitch = negative Webots pitch.\n");
    printf("IMU mode: %s\n", ideal_imu ? "ideal attitude (isolate feedback control)" : "original accelerometer/gyro fusion");
    printf("Control loop: %s%s\n", loop_name, angle_only ? " (fixed 0 deg target; W/S disabled)" : "");
    fflush(stdout);

    if (wb_robot_step(step) == -1) {
        if (csv) fclose(csv);
        if (replay) fclose(replay);
        wb_robot_cleanup();
        return 1;
    }
    double last_left = wb_position_sensor_get_value(left_encoder);
    double last_right = wb_position_sensor_get_value(right_encoder);
    uint16_t left_previous = counter(last_left, cpr);
    uint16_t right_previous = counter(last_right, cpr);
    float ls = 0.0f, rs = 0.0f, measured_speed = 0.0f, angle = 0.0f, pwm = 0.0f;
    float left_pwm = 0.0f, right_pwm = 0.0f;
    int applied_status = replay ? 2 : 1;
    unsigned int applied_period = 0;
    int64_t last_command_us = 0;
    pitch = (float)(-wb_inertial_unit_get_roll_pitch_yaw(imu)[1] * DEG);
    imu_history[0] = read_imu(accelerometer, gyro, robot, sensor_experiment);
    const double start = wb_robot_get_time();
    int64_t previous_timestamp_us = 0;
    const double initial_x = wb_supervisor_node_get_position(robot)[0];
    const double initial_y = wb_supervisor_node_get_position(robot)[1];

    while (wb_robot_step(step) != -1) {
        const double t = wb_robot_get_time() - start;
        const int64_t timestamp_us = llround(t * 1000000.0);
        const int64_t period_us = timestamp_us - previous_timestamp_us;
        previous_timestamp_us = timestamp_us;
        if (t >= fault_at && requested_fault >= 0) {
            fault = requested_fault;
            requested_fault = -1;
        }
        if (scenario && strcmp(scenario, "drive") == 0) {
            command = t >= 3.0 && t < 5.0 ? 120.0f : 0.0f;
        } else if (t - last_key >= 0.20) {
            command = 0.0f;
            turn = 0.0f;
        }
        for (int key = wb_keyboard_get_key(); key != -1; key = wb_keyboard_get_key()) {
            switch (key) {
            case 'W': if (!angle_only) command = 120.0f; last_key = t; break;
            case 'S': if (!angle_only) command = -120.0f; last_key = t; break;
            case 'A': turn = -50.0f; last_key = t; break;
            case 'D': turn = 50.0f; last_key = t; break;
            case ' ': command = target = turn = 0.0f; break;
            case 'X': stopped = 1; cutoff_reason = 1; break;
            default:
                if (key >= '0' && key <= '4') {
                    fault = key - '0';
                    requested_fault = -1;
                }
                break;
            }
        }

        double left_angle = wb_position_sensor_get_value(left_encoder);
        double right_angle = wb_position_sensor_get_value(right_encoder);
        uint16_t lc = counter(left_angle, cpr), rc = counter(right_angle, cpr);
        double lv = (left_angle - last_left) / dt, rv = (right_angle - last_right) / dt;
        last_left = left_angle; last_right = right_angle;

        const ImuSample sample_now = read_imu(accelerometer, gyro, robot, sensor_experiment);
        ++imu_samples;
        imu_history[imu_samples % IMU_HISTORY] = sample_now;
        const size_t delayed_index = imu_samples >= imu_delay_steps ? imu_samples - imu_delay_steps : 0U;
        const ImuSample delayed = imu_history[delayed_index % IMU_HISTORY];
        double true_pitch = -wb_inertial_unit_get_roll_pitch_yaw(imu)[1] * DEG;
        /* Rotate Webots sensor axes by 180 degrees about Z to match firmware signs. */
        const float acc_pitch = (float)(atan2(sample_now.ax, sample_now.az) * DEG);
        const double motion_scale = (double)(delayed_index * step) < gravity_only_until_ms ? 0.0 : accel_motion_scale;
        const double filter_ax = motion_scale == 1.0 ? delayed.ax :
            delayed.gx + motion_scale * (delayed.ax - delayed.gx);
        const double filter_az = motion_scale == 1.0 ? delayed.az :
            delayed.gz + motion_scale * (delayed.az - delayed.gz);
        const float filter_acc_pitch = (float)(atan2(filter_ax, filter_az) * DEG);
        const float rate = delayed.rate;
        int control_event = !replay || timestamp_us >= due_us;
        int startup_accel_skipped = 0;
        if (control_event) {
            const float control_dt = replay ? (float)replay_dt_us * 1e-6f : dt;
            const int status = replay ? replay_status : 1;
            if (status == 1) {
                if (applied_status == 2 && last_command_us != 0) {
                    /* Re-arm after the guard has accepted its conditions. */
                    pitch = filter_acc_pitch;
                    integral = 0.0f;
                    target = 0.0f;
                    startup_filter_samples = BALANCE_STARTUP_FILTER_SAMPLES;
                }
                ls = speed(lc, left_previous, control_dt);
                rs = speed(rc, right_previous, control_dt);
                if (fault == 1) ls = rs = 0.0f;
                if (fault == 2 || fault == 4) ls = -ls;
                if (fault == 3 || fault == 4) rs = -rs;
                if (ideal_imu) {
                    pitch = (float)true_pitch;
                } else if (startup_accel_gate) {
                    const int usable = Balance_AccelerationUsable((float)delayed.ax, (float)delayed.ay,
                                                                  (float)delayed.az, 9.81f);
                    startup_accel_skipped = startup_filter_samples != 0U && !usable;
                    pitch = Balance_FilterStartup(&config, pitch, rate, filter_acc_pitch,
                                                  control_dt, &startup_filter_samples, usable);
                } else {
                    pitch = Balance_Filter(&config, pitch, rate, filter_acc_pitch, control_dt);
                }
                target = Balance_MoveToward(target, command, 300.0f * control_dt);
                measured_speed = (ls + rs) / 2.0f / 10.0f;
                angle = angle_only ? 0.0f : Balance_SpeedAngle(&config, target, measured_speed);
                pwm = Balance_PitchPWM(&config, &integral, angle, pitch, rate, control_dt);
                left_pwm = pwm + turn;
                right_pwm = pwm - turn;
            } else {
                pwm = left_pwm = right_pwm = 0.0f;
            }
            /* The guarded firmware keeps encoder baselines current during inhibit. */
            if (status != 0) {
                left_previous = lc;
                right_previous = rc;
            }
            applied_status = status;
            applied_period = replay ? replay_dt_us : (unsigned int)period_us;
            last_command_us = timestamp_us;
            if (replay && fscanf(replay, "%lld,%u,%d", &due_us, &replay_dt_us, &replay_status) != 3)
                due_us = INT64_MAX;
        }
        const double *position = wb_supervisor_node_get_position(robot);
        double distance = hypot(position[0] - initial_x, position[1] - initial_y);
        const double *velocity = wb_supervisor_node_get_velocity(robot);
        if (duration > 0.0 && t >= duration - 3.0) {
            tail_speed_sum += hypot(velocity[0], velocity[1]);
            if (fabs(true_pitch) > tail_max_pitch) tail_max_pitch = fabs(true_pitch);
            ++tail_samples;
        }
        if (fabs(true_pitch) > max_pitch) max_pitch = fabs(true_pitch);
        if (distance > max_distance) max_distance = distance;
        /* Simulator-only latched cutoff. The physical firmware is not changed. */
        if (!stopped) {
            if (!isfinite(pitch) || !isfinite(pwm)) cutoff_reason = 2;
            else if (fabs(true_pitch) > 45.0) cutoff_reason = 3;
            else if (distance > 4.0) cutoff_reason = 4;
            if (cutoff_reason) stopped = 1;
        }
        double lt = stopped || applied_status == 2 ? 0.0 : torque(left_pwm, 1.0, stall, no_load, lv);
        double rt = stopped || applied_status == 2 ? 0.0 : torque(right_pwm, right_scale, stall, no_load, rv);
        wb_motor_set_torque(left_motor, lt);
        wb_motor_set_torque(right_motor, rt);
        double applied_push = scenario && strcmp(scenario, "push") == 0 &&
                              t >= push_at && t < push_at + push_duration ? push_force : 0.0;
        if (applied_push != 0.0) {
            const double force[3] = {applied_push, 0.0, 0.0};
            wb_supervisor_node_add_force(robot, force, false);
        }
        if (csv) {
            fprintf(csv, "%.3f,%s,%.5f,%.5f,%.5f,%u,%u,"
                         "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,"
                         "%.6f,%.6f,%.5f,%.5f,%.6f,%d,%s,%.6f,%.3f,%d,"
                         "%lld,%lld,%lld,%.5f",
                         t, fault_name(fault), pitch, true_pitch, sample_now.rate, lc, rc, ls, rs,
                         measured_speed, target, angle, pwm, lt, rt, position[0], position[1],
                         hypot(velocity[0], velocity[1]), stopped, loop_name, velocity[0], applied_push, cutoff_reason,
                         (long long)timestamp_us, (long long)period_us, (long long)last_command_us, acc_pitch);
            if (replay) fprintf(csv, ",%d,%d,%u", control_event, applied_status, applied_period);
            if (sensor_experiment) fprintf(csv, ",%.5f,%.5f,%.5f,%.6f",
                atan2(sample_now.gx, sample_now.gz) * DEG, filter_acc_pitch, rate, sample_now.norm);
            if (startup_accel_gate) fprintf(csv, ",%d", startup_accel_skipped);
            fputc('\n', csv);
        }
        if (++sample % 20 == 0) {
            char label[320];
            snprintf(label, sizeof(label), "%s / %s | pitch %.1f deg | speed %.1f | PWM %.0f%s\n%s  A/D turn  SPACE stop commands  X motors off\n0 normal  1 zero  2 left reversed  3 right reversed  4 both reversed",
                     loop_name, fault_name(fault), pitch, measured_speed, pwm, stopped ? " | MOTOR CUTOFF" : "",
                     angle_only ? "Angle target: 0 deg" : "W/S move");
            wb_supervisor_set_label(0, label, 0.02, 0.02, 0.05, 0xffffff, 0.0, "Arial");
        }
        if (duration > 0.0 && t >= duration) {
            completed = 1;
            break;
        }
    }
    if (csv) fclose(csv);
    if (replay) fclose(replay);
    printf("RESULT completed=%d stopped=%d max_pitch_deg=%.3f final_pitch_deg=%.3f max_distance_m=%.3f fault=%s\n",
           completed, stopped, max_pitch, pitch, max_distance, fault_name(fault));
    fflush(stdout);
    double tail_speed = tail_samples ? tail_speed_sum / tail_samples : INFINITY;
    int failed = require_stable && (!completed || stopped || tail_max_pitch > 5.0 || tail_speed > 0.05);
    if (completed) wb_supervisor_simulation_quit(failed ? 1 : 0);
    wb_robot_cleanup();
    return failed ? 1 : 0;
}
