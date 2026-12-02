#ifndef ARM_BENCH_H_
#define ARM_BENCH_H_

#include "dxl.h"

#define ARM_MOTOR_COUNT 6u
#define ARM_BASE_JOG_TICKS 11

typedef struct
{
    uint8_t id;
    uint16_t model;
    uint8_t drive_mode;
    uint8_t operating_mode;
    uint8_t torque;
    uint8_t hardware_error;
    uint8_t watchdog;
    uint8_t moving;
    uint32_t profile_velocity;
    uint32_t profile_acceleration;
    int32_t goal;
    int32_t position;
    int32_t trajectory;
    int32_t velocity_raw;
    int16_t pwm_raw;
    int16_t current_raw;
    uint8_t temperature_c;
} arm_motor_t;

typedef struct
{
    uint8_t id;
    const char *reason;
} arm_fault_t;

extern const uint8_t arm_motor_ids[ARM_MOTOR_COUNT];
dxl_result_t arm_read_motor(uint8_t id, arm_motor_t *motor);
dxl_result_t arm_read_feedback(arm_motor_t *motor);
bool arm_jog_base(int32_t delta, arm_motor_t *final, arm_fault_t *fault);

#endif
