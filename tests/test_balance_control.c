#include "balance_control.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static void close_to(float actual, float expected)
{
    assert(fabsf(actual - expected) < 0.0001f);
}

int main(void)
{
    const BalanceConfig *c = &BALANCE_DEFAULT_CONFIG;
    /* Golden cases from the pre-extraction firmware, including sign and units. */
    close_to(Balance_SpeedAngle(c, 0.0f, 100.0f), -4.3f);
    close_to(Balance_SpeedAngle(c, 120.0f, 0.0f), 0.3612f);
    close_to(Balance_SpeedAngle(c, 0.0f, -1000.0f), 10.0f);
    close_to(Balance_SpeedAngle(c, 0.0f, 1000.0f), -10.0f);
    float integral = 0.0f;
    close_to(Balance_PitchPWM(c, &integral, -4.3f, 2.0f, 5.0f, 0.01f), 132.0f);
    close_to(integral, 0.023f);
    close_to(Balance_PitchPWM(c, &integral, 0.0f, 20.0f, 0.0f, 0.01f), -900.0f);
    close_to(Balance_PitchPWM(c, &integral, 0.0f, -20.0f, 0.0f, 0.01f), 900.0f);
    close_to(Balance_Filter(c, 2.0f, 10.0f, 1.0f, 0.01f), 2.078f);
    assert(!Balance_AccelerationUsable(0.0f, 0.0f, 0.49f, 1.0f));
    assert(Balance_AccelerationUsable(0.3f, 0.4f, 0.0f, 1.0f));
    assert(!Balance_AccelerationUsable(0.0f, 0.0f, 8191.0f, 16384.0f));
    assert(Balance_AccelerationUsable(0.0f, 8192.0f, 0.0f, 16384.0f));
    unsigned int startup = BALANCE_STARTUP_FILTER_SAMPLES;
    close_to(Balance_FilterStartup(c, -2.0f, 0.0f, 170.0f, 0.01f, &startup, 0), -2.0f);
    close_to(Balance_FilterStartup(c, 2.0f, 10.0f, 1.0f, 0.01f, &startup, 1), 2.078f);
    while (startup)
        close_to(Balance_FilterStartup(c, 2.0f, 10.0f, 170.0f, 0.01f, &startup, 0), 2.1f);
    close_to(Balance_FilterStartup(c, 2.0f, 10.0f, 1.0f, 0.01f, &startup, 0), 2.078f);
    close_to(Balance_MoveToward(0.0f, 120.0f, 3.0f), 3.0f);
    close_to(Balance_MoveToward(119.0f, 120.0f, 3.0f), 120.0f);
    close_to(Balance_MoveToward(1.0f, 0.0f, 3.0f), 0.0f);
    /* Integral state belongs to each controller instance, not a shared global. */
    BalanceConfig with_i = *c;
    with_i.kp = with_i.kd = 0.0f;
    with_i.ki = 1.0f;
    float first = 0.0f, second = 0.0f;
    close_to(Balance_PitchPWM(&with_i, &first, 0, -2, 0, 0.5f), 1.0f);
    close_to(Balance_PitchPWM(&with_i, &second, 0, -1, 0, 0.5f), 0.5f);
    close_to(first, 1.0f);
    puts("PASS: original control signs, scaling, saturation, filter, ramp and independent state");
    return 0;
}
