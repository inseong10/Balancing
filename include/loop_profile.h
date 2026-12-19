#ifndef LOOP_PROFILE_H
#define LOOP_PROFILE_H

#include "motor.h"
#include "serial.h"

#define PROFILE_COUNT 600U
#if defined(BALANCE_STARTUP_PROFILE)
/* Prime the DWT interval on the first release; retain the following startup samples. */
#define PROFILE_WARMUP 1U
#else
#define PROFILE_WARMUP 40U
#endif
#define PROFILE_DEMCR (*(volatile uint32_t *)0xE000EDFCUL)
#define PROFILE_DWT_CTRL (*(volatile uint32_t *)0xE0001000UL)
#define PROFILE_DWT_CYCCNT (*(volatile uint32_t *)0xE0001004UL)

typedef struct {
    uint32_t period;
    uint32_t i2c;
    uint32_t through_pwm;
    uint32_t work;
    uint32_t i2c_ok;
#if defined(BALANCE_DRIVE_GUARD)
    uint32_t guard_word;
#endif
#if defined(BALANCE_STARTUP_PROFILE)
    uint32_t startup_word;
#endif
} LoopProfileSample;

static LoopProfileSample profile_samples[PROFILE_COUNT];

#if defined(BALANCE_DRIVE_GUARD)
uint32_t LoopProfile_GuardWord(void);
#endif
#if defined(BALANCE_STARTUP_PROFILE)
uint32_t LoopProfile_StartupWord(void);
#endif

#if defined(BALANCE_PERIODIC)
void LoopProfile_StopTiming(void);
void LoopProfile_PrintMetadata(void);
#endif

static inline uint32_t LoopProfile_Cycles(void)
{
    return PROFILE_DWT_CYCCNT;
}

#if defined(BALANCE_I2C_FAULT_TEST)
#include "i2c_fault_test.h"

#define PROFILE_FAULT_COUNT 20U
#define PROFILE_FIRST_FAULT 60U
#define PROFILE_FAULT_SPACING 25U

typedef struct {
    uint32_t index, mode, started, detected, recovered, first_ok;
    uint32_t sr1, sr2;
    const char *stage;
} ProfileFaultEvent;

static ProfileFaultEvent profile_faults[PROFILE_FAULT_COUNT];
static uint32_t profile_fault_iteration, profile_fault_count;
static unsigned int profile_injection;

static void LoopProfile_FaultPrepare(void)
{
    const uint32_t iteration = profile_fault_iteration++;
    profile_injection = FAULT_NONE;
    if (profile_fault_count < PROFILE_FAULT_COUNT &&
        iteration == PROFILE_WARMUP + PROFILE_FIRST_FAULT + PROFILE_FAULT_SPACING * profile_fault_count) {
        profile_injection = profile_fault_count % 2U == 0U ? FAULT_NACK : FAULT_START_TIMEOUT;
        I2CFault_Arm(profile_injection);
    }
}

static void LoopProfile_FaultRecord(uint32_t start, uint32_t end, int result)
{
    if (profile_injection != FAULT_NONE) {
        profile_faults[profile_fault_count++] = (ProfileFaultEvent){
            profile_fault_iteration - 1U - PROFILE_WARMUP, profile_injection,
            start, i2c_fault_trace.detected, i2c_fault_trace.recovered, 0U,
            i2c_fault_trace.sr1, i2c_fault_trace.sr2, i2c_fault_trace.stage
        };
    } else if (result == 0 && profile_fault_count != 0U) {
        ProfileFaultEvent *event = &profile_faults[profile_fault_count - 1U];
        if (event->stage && event->first_ok == 0U) {
#if defined(BALANCE_I2C_BOUNDED)
            event->recovered = i2c_fault_trace.recovered;
#endif
            event->first_ok = end;
        }
    }
}
#endif

static void LoopProfile_Init(void)
{
    PROFILE_DEMCR |= 1UL << 24;
    PROFILE_DWT_CYCCNT = 0;
    PROFILE_DWT_CTRL |= 1UL;
    const uint32_t before = LoopProfile_Cycles();
    __asm volatile("nop");
    if (LoopProfile_Cycles() == before) {
        Serial_WriteString("PROFILE_ERROR,DWT counter not running\r\n");
        while (1) {}
    }
}

static void LoopProfile_PrintValue(uint32_t value)
{
    /* Cycle durations are well below INT32_MAX for this capture. */
    Serial_WriteChar(',');
    Serial_WriteInt((int32_t)value);
}

#if defined(BALANCE_I2C_FAULT_TEST)
static void LoopProfile_PrintFaults(void)
{
    for (uint32_t i = 0; i < profile_fault_count; ++i) {
        const ProfileFaultEvent *event = &profile_faults[i];
        Serial_WriteString("PROFILE_I2C");
        LoopProfile_PrintValue(event->index);
        LoopProfile_PrintValue(event->mode);
        Serial_WriteChar(',');
        Serial_WriteString(event->stage ? event->stage : "not_detected");
        LoopProfile_PrintValue(event->sr1);
        LoopProfile_PrintValue(event->sr2);
        LoopProfile_PrintValue(event->stage ? event->detected - event->started : 0U);
        LoopProfile_PrintValue(event->recovered ? event->recovered - event->detected : 0U);
        LoopProfile_PrintValue(event->first_ok ? event->first_ok - event->detected : 0U);
        Serial_WriteString("\r\n");
    }
}
#endif

static void LoopProfile_Export(void)
{
    Motor_SetSigned(0);
#if defined(BALANCE_PERIODIC)
    LoopProfile_StopTiming();
#endif
    Serial_WriteString("PROFILE_READY\r\n");
    while (1) {
        if (!(USART2->SR & USART_SR_RXNE) || (uint8_t)USART2->DR != 'p')
            continue;
        Serial_WriteString("PROFILE_BEGIN,");
        Serial_WriteInt((int32_t)SystemCoreClock);
        LoopProfile_PrintValue(PROFILE_COUNT);
        Serial_WriteString("\r\n");
#if defined(BALANCE_PERIODIC)
        LoopProfile_PrintMetadata();
#endif
#if defined(BALANCE_I2C_FAULT_TEST)
        LoopProfile_PrintFaults();
#endif
#if defined(BALANCE_DRIVE_GUARD)
        Serial_WriteString("PROFILE_GUARD");
        LoopProfile_PrintValue(Sensor_GuardRecoveryCount());
        LoopProfile_PrintValue(Sensor_GuardNackCount());
        Serial_WriteString("\r\n");
#endif
        Serial_WriteString("index,period_cycles,i2c_cycles,through_pwm_cycles,work_cycles,i2c_ok");
#if defined(BALANCE_DRIVE_GUARD)
        Serial_WriteString(",guard_word");
#endif
#if defined(BALANCE_STARTUP_PROFILE)
        Serial_WriteString(",startup_word");
#endif
        Serial_WriteString("\r\n");
        for (uint32_t i = 0; i < PROFILE_COUNT; ++i) {
            const LoopProfileSample *sample = &profile_samples[i];
            Serial_WriteInt((int32_t)i);
            LoopProfile_PrintValue(sample->period);
            LoopProfile_PrintValue(sample->i2c);
            LoopProfile_PrintValue(sample->through_pwm);
            LoopProfile_PrintValue(sample->work);
            LoopProfile_PrintValue(sample->i2c_ok);
#if defined(BALANCE_DRIVE_GUARD)
            LoopProfile_PrintValue(sample->guard_word);
#endif
#if defined(BALANCE_STARTUP_PROFILE)
            LoopProfile_PrintValue(sample->startup_word);
#endif
            Serial_WriteString("\r\n");
        }
        Serial_WriteString("PROFILE_END\r\n");
    }
}

static void LoopProfile_Record(uint32_t start, uint32_t i2c, uint32_t pwm_end,
                               uint32_t work_end, uint32_t ok)
{
    static uint32_t previous, seen;
    const uint32_t period = start - previous;
    previous = start;
    if (seen++ < PROFILE_WARMUP)
        return;
    const uint32_t index = seen - PROFILE_WARMUP - 1U;
    profile_samples[index] = (LoopProfileSample){
        period, i2c, pwm_end - start, work_end - start, ok
#if defined(BALANCE_DRIVE_GUARD)
        , LoopProfile_GuardWord()
#endif
#if defined(BALANCE_STARTUP_PROFILE)
        , LoopProfile_StartupWord()
#endif
    };
    if (index + 1U == PROFILE_COUNT)
        LoopProfile_Export();
}

#endif
