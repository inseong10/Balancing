#ifndef DRIVE_GUARD_H
#define DRIVE_GUARD_H

#include <stdint.h>

enum { DRIVE_STOPPED, DRIVE_RUNNING, DRIVE_LOCKED };
enum { DRIVE_SAMPLE_FAILED, DRIVE_SAMPLE_VALID, DRIVE_SAMPLE_DEFERRED, DRIVE_BUS_HELD };

typedef struct {
    uint8_t state;
    uint8_t failures;
    uint8_t upright_samples;
} DriveGuard;

/* Zero initialization leaves drive stopped. Requests are consumed on this tick only. */
void DriveGuard_Update(DriveGuard *guard, unsigned int sample, int upright, int arm_request);

#endif
