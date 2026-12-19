#ifndef I2C_FAULT_TEST_H
#define I2C_FAULT_TEST_H

#include <stdint.h>

enum { FAULT_NONE, FAULT_NACK, FAULT_START_TIMEOUT };

typedef struct {
    const char *stage;
    uint32_t detected;
    uint32_t recovered;
    uint32_t sr1;
    uint32_t sr2;
} I2CFaultTrace;

extern I2CFaultTrace i2c_fault_trace;
void I2CFault_Arm(unsigned int mode);

#endif
