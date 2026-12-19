#include "drive_guard.h"

#define DRIVE_FAILURE_LIMIT 3U
#define DRIVE_ARM_SAMPLES 5U

void DriveGuard_Update(DriveGuard *guard, unsigned int sample, int upright, int arm_request)
{
    if (sample != DRIVE_SAMPLE_VALID) {
        guard->upright_samples = 0U;
        if (sample == DRIVE_SAMPLE_FAILED && guard->failures < DRIVE_FAILURE_LIMIT)
            ++guard->failures;
        if (sample == DRIVE_BUS_HELD || guard->failures >= DRIVE_FAILURE_LIMIT)
            guard->state = DRIVE_LOCKED;
        else if (guard->state == DRIVE_RUNNING)
            guard->state = DRIVE_STOPPED;
        return;
    }

    if (!upright)
        guard->upright_samples = 0U;
    else if (guard->upright_samples < DRIVE_ARM_SAMPLES)
        ++guard->upright_samples;

    if (guard->upright_samples == DRIVE_ARM_SAMPLES) {
        guard->failures = 0U;
        if (arm_request)
            guard->state = DRIVE_RUNNING;
    }
}
