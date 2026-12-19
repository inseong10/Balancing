#include "drive_guard.h"
#include <assert.h>
#include <stdio.h>

static void good_samples(DriveGuard *guard, unsigned int count)
{
    for (unsigned int i = 0; i < count; ++i)
        DriveGuard_Update(guard, DRIVE_SAMPLE_VALID, 1, 0);
}

int main(void)
{
    DriveGuard guard = {0};
    DriveGuard_Update(&guard, DRIVE_SAMPLE_VALID, 1, 1);
    assert(guard.state == DRIVE_STOPPED);
    good_samples(&guard, 5);
    assert(guard.state == DRIVE_STOPPED); /* Early request was discarded. */
    DriveGuard_Update(&guard, DRIVE_SAMPLE_VALID, 1, 1);
    assert(guard.state == DRIVE_RUNNING);

    for (unsigned int failure = 1; failure <= 3; ++failure) {
        DriveGuard_Update(&guard, DRIVE_SAMPLE_FAILED, 0, 1);
        assert(guard.state == (failure == 3 ? DRIVE_LOCKED : DRIVE_STOPPED));
        assert(guard.failures == failure);
        good_samples(&guard, 2);
    }
    DriveGuard_Update(&guard, DRIVE_SAMPLE_DEFERRED, 0, 0);
    assert(guard.state == DRIVE_LOCKED && guard.failures == 3 && guard.upright_samples == 0);
    good_samples(&guard, 5);
    DriveGuard_Update(&guard, DRIVE_SAMPLE_VALID, 0, 1);
    assert(guard.state == DRIVE_LOCKED && guard.upright_samples == 0);
    good_samples(&guard, 4);
    DriveGuard_Update(&guard, DRIVE_SAMPLE_VALID, 1, 1);
    assert(guard.state == DRIVE_RUNNING);

    DriveGuard_Update(&guard, DRIVE_BUS_HELD, 0, 1);
    assert(guard.state == DRIVE_LOCKED);
    good_samples(&guard, 5);
    assert(guard.state == DRIVE_LOCKED);
    puts("PASS: drive guard qualification, repeated faults, bus hold and manual re-arm");
}
