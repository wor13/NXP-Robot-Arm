#include "arm_bench.h"
#include "dxl_port.h"

const uint8_t arm_motor_ids[ARM_MOTOR_COUNT] = {11u, 12u, 13u, 1u, 2u, 3u};
static const uint16_t expected_models[ARM_MOTOR_COUNT] = {1060u, 1060u, 1060u, 1200u, 1200u, 1200u};

/* Split the reads to fit the driver's 64-byte Protocol 2.0 payload buffer. */
dxl_result_t arm_read_feedback(arm_motor_t *motor)
{
    uint8_t health[35];
    uint8_t motion[39];
    dxl_result_t result = dxl_read(motor->id, DXL_ADDR_TORQUE_ENABLE, sizeof(health), health);
    if (result != DXL_OK)
        return result;
    result = dxl_read(motor->id, 108u, sizeof(motion), motion);
    if (result != DXL_OK)
        return result;

    motor->torque = health[0];            /* 64 */
    motor->hardware_error = health[6];   /* 70 */
    motor->watchdog = health[34];         /* 98, 255 represents -1 */
    motor->profile_acceleration = dxl_get_u32(motion);
    motor->profile_velocity = dxl_get_u32(motion + 4);
    motor->goal = (int32_t)dxl_get_u32(motion + 8);
    motor->moving = motion[14];          /* 122 */
    motor->current_raw = (int16_t)dxl_get_u16(motion + 18); /* 126 */
    motor->pwm_raw = (int16_t)dxl_get_u16(motion + 16); /* 124 */
    motor->velocity_raw = (int32_t)dxl_get_u32(motion + 20); /* 128 */
    motor->position = (int32_t)dxl_get_u32(motion + 24);
    motor->trajectory = (int32_t)dxl_get_u32(motion + 32); /* 140 */
    motor->temperature_c = motion[38];   /* 146 */
    return DXL_OK;
}

dxl_result_t arm_read_motor(uint8_t id, arm_motor_t *motor)
{
    uint8_t modes[2];
    *motor = (arm_motor_t){.id = id};
    dxl_result_t result = dxl_ping(id, &motor->model, 0);
    if (result != DXL_OK)
        return result;
    result = dxl_read(id, 10u, sizeof(modes), modes);
    if (result != DXL_OK)
        return result;
    motor->drive_mode = modes[0];
    motor->operating_mode = modes[1];
    return arm_read_feedback(motor);
}

static bool fail(arm_fault_t *fault, uint8_t id, const char *reason)
{
    *fault = (arm_fault_t){id, reason};
    return false;
}

static bool healthy(const arm_motor_t *motor)
{
    return motor->torque == 1u && motor->hardware_error == 0u && motor->watchdog == 0u &&
           motor->position >= 0 && motor->position <= 4095 && motor->goal >= 0 && motor->goal <= 4095;
}

bool arm_jog_base(int32_t delta, arm_motor_t *final, arm_fault_t *fault)
{
    const uint8_t base_id = arm_motor_ids[0];
    if (delta != ARM_BASE_JOG_TICKS && delta != -ARM_BASE_JOG_TICKS)
        return fail(fault, base_id, "Invalid jog size");
    if (dxl_get_stats()->bus_fault)
        return fail(fault, base_id, "Bus fault latched");

    arm_motor_t motors[ARM_MOTOR_COUNT];
    int32_t starting_positions[ARM_MOTOR_COUNT];
    for (unsigned i = 0; i < ARM_MOTOR_COUNT; ++i)
    {
        const uint8_t id = arm_motor_ids[i];
        dxl_result_t result = arm_read_motor(id, &motors[i]);
        if (result != DXL_OK)
            return fail(fault, id, dxl_result_str(result));
        if (motors[i].model != expected_models[i] || motors[i].operating_mode != 3u ||
            motors[i].drive_mode != 0u)
            return fail(fault, id, "Unexpected model, operating mode or drive mode");
        if (!healthy(&motors[i]) || motors[i].moving)
            return fail(fault, id, "Arm must be healthy, holding and stationary with watchdog off");
        starting_positions[i] = motors[i].position;
    }

    arm_motor_t *base = &motors[0];
    uint8_t limits[8]; /* 48: maximum, 52: minimum */
    dxl_result_t result = dxl_read(base_id, 48u, sizeof(limits), limits);
    if (result != DXL_OK)
        return fail(fault, base_id, dxl_result_str(result));
    result = arm_read_feedback(base);
    if (result != DXL_OK)
        return fail(fault, base_id, dxl_result_str(result));
    if (!healthy(base) || base->moving || base->profile_velocity == 0u ||
        base->profile_velocity > 18u || base->profile_acceleration == 0u ||
        base->profile_acceleration > 5u)
        return fail(fault, base_id, "Base needs a holding pose and bounded profile (velocity 1-18, acceleration 1-5)");
    const int32_t offset = base->goal - base->position;
    if (offset < -4 || offset > 4)
        return fail(fault, base_id, "Base holding error exceeds four counts");
    const int32_t target = base->goal + delta;
    if (target < 0 || target > 4095 || (uint32_t)target < dxl_get_u32(limits + 4) ||
        (uint32_t)target > dxl_get_u32(limits))
        return fail(fault, base_id, "Jog exceeds base position limits");

    const int32_t start = base->position;
    const uint32_t start_time = dxl_port_now();
    result = dxl_write_u32(base_id, DXL_ADDR_GOAL_POSITION, (uint32_t)target);
    if (result != DXL_OK)
        return fail(fault, base_id, dxl_result_str(result));
    unsigned settled = 0u;
    while (dxl_port_elapsed_us(start_time) < 1500000u)
    {
        for (unsigned i = 0; i < ARM_MOTOR_COUNT; ++i)
        {
            result = arm_read_feedback(&motors[i]);
            if (result != DXL_OK)
                return fail(fault, motors[i].id, dxl_result_str(result));
            if (!healthy(&motors[i]))
                return fail(fault, motors[i].id, "Unexpected motor state during jog");
            const int32_t drift = motors[i].position - starting_positions[i];
            if (i != 0u && (drift < -12 || drift > 12))
                return fail(fault, motors[i].id, "Uncommanded joint drift during jog");
        }
        if (base->goal != target)
            return fail(fault, base_id, "Goal readback mismatch");
        const int32_t error = target - base->position;
        const int32_t movement = base->position - start;
        if (movement < -20 || movement > 20)
            return fail(fault, base_id, "Base moved outside the jog envelope");
        if (!base->moving && error >= -4 && error <= 4 && (delta > 0 ? movement > 0 : movement < 0))
        {
            if (++settled == 3u)
            {
                *final = *base;
                return true;
            }
        }
        else
        {
            settled = 0u;
        }
    }
    return fail(fault, base_id, "Arrival timeout");
}
