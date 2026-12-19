#include "stm32f103xb.h"
#include "motor.h"
#include "sensor.h"
#include "serial.h"
#include <stdint.h>
#if defined(BALANCE_DRIVE_GUARD)
#include "balance_control.h"
#include "drive_guard.h"
#endif

#if defined(BALANCE_PROFILE)
#include "loop_profile.h"
#endif
#if defined(BALANCE_STARTUP_PROFILE) && (!defined(BALANCE_PROFILE) || !defined(BALANCE_DRIVE_GUARD) || defined(BALANCE_GUARD_TEST))
#error "Startup profiling requires a guarded, motor-disabled bench build without fault injection"
#endif

#define isPrintSensorLog 0
#define isPrintMotorLog 1

float target_speed = 0.0f;
float cmd_target_speed = 0.0f;
float turn_cmd = 0.0f;

#if defined(BALANCE_DRIVE_GUARD)
#define DRIVE_ARM_MAX_PITCH_DEG 10.0f
/* MPU6050 reset setting AFS_SEL=0. This firmware does not change ACCEL_CONFIG. */
#define MPU6050_ACCEL_COUNTS_PER_G 16384.0f
static DriveGuard drive_guard;
static int imu_initialized, arm_request, upright;
static unsigned int startup_filter_samples;
#if defined(BALANCE_STARTUP_PROFILE)
static int startup_bench_armed;
static uint32_t startup_profile_word;

uint32_t LoopProfile_StartupWord(void)
{
    return startup_profile_word;
}

static void Profile_AccelSample(int status, const MPU6050_RawData *raw)
{
    startup_profile_word = 0U;
    if (status == 0) {
        const int32_t x = raw->ax, y = raw->ay, z = raw->az;
        /* Store the squared norm divided by 8, leaving room for two flags. */
        startup_profile_word = ((uint32_t)(x * x) + (uint32_t)(y * y) + (uint32_t)(z * z)) >> 3;
    }
}
#endif
#if defined(BALANCE_GUARD_TEST)
static int test_index = -(int)PROFILE_WARMUP;
#endif

static int Drive_ReadIMU(MPU6050_RawData *raw)
{
#if defined(BALANCE_GUARD_TEST)
    Sensor_GuardTestInject(test_index >= 60 && test_index <= 62,
                          test_index >= 120 && test_index < 160);
#endif
    if (!imu_initialized) {
        const int status = Sensor_MPU6050_Init();
        if (status != 0)
            return status;
        imu_initialized = 1;
        return SENSOR_I2C_RECOVERING;
    }
    return Sensor_MPU6050_ReadRaw(raw);
}

static int Drive_ApplyGuard(int status, const MPU6050_RawData *raw, float *pitch, int accel_usable)
{
    const unsigned int previous = drive_guard.state;
    unsigned int sample = DRIVE_SAMPLE_FAILED;
    arm_request = 0;
    upright = 0;
    if (status == 0) {
        float pitch_acc = Sensor_GetPitchAccDeg(raw->ax, raw->az);
        sample = DRIVE_SAMPLE_VALID;
        upright = accel_usable && pitch_acc >= -DRIVE_ARM_MAX_PITCH_DEG &&
                  pitch_acc <= DRIVE_ARM_MAX_PITCH_DEG;
    } else if (status == SENSOR_I2C_RECOVERING) {
        sample = DRIVE_SAMPLE_DEFERRED;
    } else if (status == SENSOR_I2C_BUS_HELD) {
        sample = DRIVE_BUS_HELD;
    }
    if (previous != DRIVE_RUNNING && (USART3->SR & USART_SR_RXNE))
        arm_request = (uint8_t)USART3->DR == 'r';
#if defined(BALANCE_GUARD_TEST)
    /* Bench fixture inputs for the policy only. Control still uses the actual IMU. */
    upright = sample == DRIVE_SAMPLE_VALID && !(test_index >= 166 && test_index < 174);
    arm_request = test_index == 10 || test_index == 64 || test_index == 75 ||
                  test_index == 135 || test_index == 161 || test_index == 170 ||
                  test_index == 176 || test_index == 180;
    ++test_index;
#endif
#if defined(BALANCE_STARTUP_PROFILE)
    /* Qualify actual magnitude, but do not require a motorless fixture to stand upright. */
    upright = sample == DRIVE_SAMPLE_VALID && accel_usable;
    arm_request = !startup_bench_armed && upright;
#endif
    DriveGuard_Update(&drive_guard, sample, upright, arm_request);

    if (drive_guard.state != DRIVE_RUNNING) {
        Motor_SetStandby(0);
        Motor_SetSigned(0);
        target_speed = 0.0f;
        cmd_target_speed = 0.0f;
        turn_cmd = 0.0f;
        return 0;
    }
    if (previous != DRIVE_RUNNING) {
#if defined(BALANCE_STARTUP_PROFILE)
        startup_bench_armed = 1;
#endif
        *pitch = Sensor_GetPitchAccDeg(raw->ax, raw->az);
        startup_filter_samples = BALANCE_STARTUP_FILTER_SAMPLES;
        Sensor_PID_Reset();
#if !defined(BALANCE_PROFILE)
        Motor_SetStandby(1);
#endif
    }
    return 1;
}

#if defined(BALANCE_PROFILE)
uint32_t LoopProfile_GuardWord(void)
{
    return (TIM2->CCR1 & 1023U) | ((TIM2->CCR2 & 1023U) << 10) |
           ((uint32_t)drive_guard.state << 20) | ((uint32_t)arm_request << 22) |
           ((uint32_t)upright << 23) | ((uint32_t)((GPIOB->IDR & (1U << 11)) == 0U) << 24) |
           ((uint32_t)((GPIOA->ODR & STBY_PIN) != 0U) << 25) |
           ((uint32_t)drive_guard.upright_samples << 26) |
           ((uint32_t)drive_guard.failures << 29);
}
#endif
#endif

#if defined(BALANCE_PERIODIC)
#define CONTROL_PERIOD_US 10000U
#define TIM1_CC1_FLAG (1UL << 1)
#define TIM1_CC_IRQ 27U
#define NVIC_ISER ((volatile uint32_t *)0xE000E100UL)
#define NVIC_ICPR ((volatile uint32_t *)0xE000E280UL)
#define NVIC_IPR ((volatile uint8_t *)0xE000E400UL)

static volatile uint32_t control_releases;
static uint32_t control_release;
static uint32_t skipped_releases, missed_deadlines;

void TIM1_CC_IRQHandler(void)
{
    if (TIM1->SR & TIM1_CC1_FLAG) {
        TIM1->SR = (uint16_t)~TIM1_CC1_FLAG;
        /* Anchor the next release to the previous compare, independent of ISR latency. */
        TIM1->CCR1 = (uint16_t)(TIM1->CCR1 + CONTROL_PERIOD_US);
        ++control_releases;
        __asm volatile("sev");
    }
}

static void ControlTimer_Start(void)
{
    TIM1->CCR1 = (uint16_t)(TIM1->CNT + CONTROL_PERIOD_US);
    TIM1->SR = (uint16_t)~TIM1_CC1_FLAG;
    NVIC_ICPR[0] = 1UL << TIM1_CC_IRQ;
    NVIC_IPR[TIM1_CC_IRQ] = 0x40U;
    NVIC_ISER[0] = 1UL << TIM1_CC_IRQ;
    TIM1->DIER |= TIM1_CC1_FLAG;
}

static void ControlTimer_Wait(void)
{
    uint32_t releases;
    while ((releases = control_releases) == control_release) {
#if defined(BALANCE_I2C_BOUNDED)
        /* One bounded step per pass, with the timer release checked first. */
        if (Sensor_I2C2_ServiceRecovery())
            continue;
#endif
        __asm volatile("wfe");
    }
    skipped_releases += releases - control_release - 1U;
    control_release = releases;
}

static void ControlTimer_Complete(void)
{
    if (control_releases != control_release)
        ++missed_deadlines;
}

#if defined(BALANCE_PROFILE)
void LoopProfile_StopTiming(void)
{
    TIM1->DIER &= ~TIM1_CC1_FLAG;
    Serial_AsyncDrain();
}

void LoopProfile_PrintMetadata(void)
{
    Serial_WriteString("PROFILE_META,");
    Serial_WriteInt((int32_t)skipped_releases);
    Serial_WriteChar(',');
    Serial_WriteInt((int32_t)missed_deadlines);
    Serial_WriteChar(',');
    Serial_WriteInt((int32_t)Serial_AsyncDropped());
    Serial_WriteString("\r\n");
}
#endif
#endif


static void delay_loop(volatile uint32_t count)
{
    while (count--) {
        __asm volatile("nop");
    }
}

static void delay_ms(uint32_t ms)
{
    while (ms--) {
        delay_loop(8000);
    }
}

float Get_DT(){
    static uint16_t last_cnt = 0;

    uint16_t now = TIM1->CNT;
    uint16_t dt = now - last_cnt;
    last_cnt = now;

    return dt * 1e-6f;
}

void TIM1_INIT(void){
    RCC->APB2ENR |= (1 << 11); // TIM1EN

    TIM1->PSC = 72 - 1;
    TIM1->ARR = 0xFFFF;
    TIM1->CNT = 0;
#if defined(BALANCE_PERIODIC)
    TIM1->EGR = 1U; /* Load the buffered prescaler before counting. */
#endif
    TIM1->CR1 |= (1U << 0); // TIM1 Enable

    Get_DT();
}

int main(void)
{
    MPU6050_RawData raw;
    float pitch_acc;
    float pitch_gyro_rate;
    float pitch = 0.0f;
    float control;
    float left_pwm;
    float right_pwm;



    SystemInit();
    TIM1_INIT();

    Serial_USART2_Init();
    Serial_USART3_Init();
    Sensor_I2C2_Init();

    Motor_GPIO_Init();
    Motor_PWM_Init();
#if defined(BALANCE_PROFILE) || defined(BALANCE_DRIVE_GUARD)
    Motor_SetStandby(0);
#else
    Motor_SetStandby(1);
#endif
    Encoder_Init();

    Serial_WriteString("MPU6050 I2C2 + USART2 pitch test start\r\n");

    delay_ms(100);

#if !defined(BALANCE_DRIVE_GUARD)
    if (Sensor_MPU6050_Init() < 0) {
        Serial_WriteString("MPU6050 init fail\r\n");
        Sensor_PrintLastI2CError();
        while (1) {
            Motor_SetSigned(0);
        }
    }

    Serial_WriteString("MPU6050 init done\r\n");

    if (Sensor_MPU6050_ReadRaw(&raw) < 0) {
        Serial_WriteString("MPU6050 first read fail\r\n");
        Sensor_PrintLastI2CError();
        while (1) {
            Motor_SetSigned(0);
        }
    }

    pitch = Sensor_GetPitchAccDeg(raw.ax, raw.az);
    Sensor_FilterReset(pitch);
    Sensor_PID_Reset();
#endif

#if defined(BALANCE_PROFILE)
    LoopProfile_Init();
#endif
#if defined(BALANCE_PERIODIC)
    Serial_AsyncStart();
    ControlTimer_Start();
    Get_DT();
#endif
    while (1) {
#if defined(BALANCE_PERIODIC)
        ControlTimer_Wait();
#endif
#if defined(BALANCE_PROFILE)
        const uint32_t loop_start = LoopProfile_Cycles();
#endif
        float dt = Get_DT();
#if defined(BALANCE_PROFILE)
#if defined(BALANCE_I2C_FAULT_TEST)
        LoopProfile_FaultPrepare();
#endif
        const uint32_t i2c_start = LoopProfile_Cycles();
#if defined(BALANCE_DRIVE_GUARD)
        const int i2c_result = Drive_ReadIMU(&raw);
#else
        const int i2c_result = Sensor_MPU6050_ReadRaw(&raw);
#endif
        const uint32_t i2c_end = LoopProfile_Cycles();
#if defined(BALANCE_I2C_FAULT_TEST)
        LoopProfile_FaultRecord(i2c_start, i2c_end, i2c_result);
#endif
#elif defined(BALANCE_DRIVE_GUARD)
        const int i2c_result = Drive_ReadIMU(&raw);
#endif
#if defined(BALANCE_DRIVE_GUARD)
        const int accel_usable = i2c_result == 0 &&
            Balance_AccelerationUsable(raw.ax, raw.ay, raw.az, MPU6050_ACCEL_COUNTS_PER_G);
#if defined(BALANCE_STARTUP_PROFILE)
        Profile_AccelSample(i2c_result, &raw);
#endif
        if (!Drive_ApplyGuard(i2c_result, &raw, &pitch, accel_usable)) {
            /* Keep encoder baselines current while commands are inhibited. */
            (void)Left_GetSpeed(dt);
            (void)Right_GetSpeed(dt);
            ControlTimer_Complete();
#if defined(BALANCE_PROFILE)
            const uint32_t end = LoopProfile_Cycles();
            const uint32_t status = i2c_result == 0 ? 1U :
                i2c_result == SENSOR_I2C_RECOVERING ? 2U :
                i2c_result == SENSOR_I2C_BUS_HELD ? 3U : 0U;
            LoopProfile_Record(loop_start, i2c_end - i2c_start, end, end, status);
#endif
            continue;
        }
#else
#if defined(BALANCE_PROFILE)
        if (i2c_result < 0) {
#else
        if (Sensor_MPU6050_ReadRaw(&raw) < 0) {
#endif
            Motor_SetSigned(0);
#if defined(BALANCE_PERIODIC)
            ControlTimer_Complete();
#endif
#if defined(BALANCE_PROFILE)
            const uint32_t pwm_end = LoopProfile_Cycles();
            uint32_t read_status = 0U;
#if defined(BALANCE_I2C_BOUNDED)
            if (i2c_result == SENSOR_I2C_RECOVERING)
                read_status = 2U;
#endif
            LoopProfile_Record(loop_start, i2c_end - i2c_start,
                               pwm_end, pwm_end, read_status);
#endif
#if !defined(BALANCE_I2C_BOUNDED)
            delay_ms(20);
#endif
            continue;
        }
#endif

        UART_CMD_Process(dt);
        Motor_UpdateTargetSpeed(dt);

        float left_speed = Left_GetSpeed(dt);
        float right_speed = Right_GetSpeed(dt);
        float speed = (left_speed + right_speed) / 2;
        speed = speed / 10;

        float target_angle = Motor_PID_Control(target_speed, speed);

        pitch_acc = Sensor_GetPitchAccDeg(raw.ax, raw.az);
        pitch_gyro_rate = Sensor_GetGyroYDegPerSec(raw.gy);

#if defined(BALANCE_DRIVE_GUARD)
#if defined(BALANCE_STARTUP_PROFILE)
        if (startup_filter_samples != 0U) {
            startup_profile_word |= 1UL << 29;
            if (!accel_usable)
                startup_profile_word |= 1UL << 30;
        }
#endif
        pitch = Balance_FilterStartup(&BALANCE_DEFAULT_CONFIG, pitch, pitch_gyro_rate,
                                      pitch_acc, dt, &startup_filter_samples, accel_usable);
#else
        pitch = Sensor_ComplementaryFilter(pitch, pitch_gyro_rate, pitch_acc, dt);
#endif
        control = Sensor_PID_Control(target_angle, pitch, pitch_gyro_rate, dt);

        left_pwm = control + turn_cmd;
        right_pwm = control - turn_cmd;

        Motor_SetDifferentialSigned((int16_t)left_pwm, (int16_t)right_pwm);

#if defined(BALANCE_PROFILE)
        const uint32_t pwm_end = LoopProfile_Cycles();
#endif
        if(isPrintSensorLog)    Print_SensorLog(pitch_acc, pitch, control);
        if(isPrintMotorLog)     PrintMotorLog(right_speed, left_speed, speed, dt, target_angle);

#if defined(BALANCE_PERIODIC)
        ControlTimer_Complete();
#endif
#if defined(BALANCE_PROFILE)
        const uint32_t work_end = LoopProfile_Cycles();
        LoopProfile_Record(loop_start, i2c_end - i2c_start, pwm_end, work_end, 1);
#endif

#if !defined(BALANCE_PERIODIC)
        delay_ms(10);
#endif
    }
}
