#include "arm_bench.h"
#include "board.h"
#include "dxl_port.h"
#include "fsl_debug_console.h"
#include "fsl_lpuart.h"

#include <stdlib.h>

#define ARM_AXES 5u
#define GRIPPER 5u
#define POSE_COUNT 4u
#define OPEN_COUNTS 1212
#define GRIP_COUNTS 910
#define GRIP_CAPTURE_MA 800
#define ADAPTIVE_GRIP_CONTACT_MA 120
#define ADAPTIVE_GRIP_HARD_STOP_MA 450
#define ADAPTIVE_GRIP_LAG_COUNTS 12
#define GRIP_STEP_COUNTS 4
#define GRIP_STEP_US 80000u
#define GRIP_POLL_US 12000u
#define GRIP_SETTLE_TIMEOUT_US 800000u
#define ARRIVAL_COUNTS 12
#define FRAME_US 20000u
#define MAX_FRAME_STEP_COUNTS 2u
#define TABLETOP_SHOULDER_COUNTS 2404
#define TABLETOP_WRIST_COUNTS 1416
#define TABLETOP_LIFT_SHOULDER_COUNTS 1984
#define TABLETOP_LIFT_WRIST_COUNTS 1736
#define ARRIVAL_REPORT_US 2000000u
#define MAX_ROUTE_DELTA_COUNTS 1600
#define STARTUP_REST_MAX_DELTA_COUNTS 4095
#define FOLLOWING_ERROR_COUNTS 24
#define STALL_TIME_US 750000u
#define ARRIVAL_TIMEOUT_US 8000000u
#define DEMO_TOP_SHOULDER_COUNTS 2210
#define DEMO_TOP_WRIST_COUNTS 1506
#define DEMO_EXTRA_COUNTS 90
#define TRANSFER_BASE_COUNTS 114 /* 10 degrees at 4096 counts/revolution */
#define DEMO_PROFILE_VELOCITY 3u
#define DEMO_DESCENT_VELOCITY 2u
#define DEMO_PROFILE_ACCELERATION 1u
#define DEMO_PROFILE_TIMEOUT_US 12000000u
#define DEMO_DESCENT_TIMEOUT_US 18000000u
#define DEMO_TRACE_INTERVAL_US 500000u
#define DEMO_TRACE_SAMPLES 40u
#define DEMO_MAX_ARM_TEMP_C 55u
#define DEMO_MAX_JAW_TEMP_C 40u

typedef struct
{
    int32_t goal[ARM_AXES];
    int32_t measured[ARM_AXES];
    bool saved;
} taught_pose_t;

typedef struct
{
    uint32_t ms;
    int32_t shoulder_position, shoulder_trajectory, shoulder_velocity;
    int16_t shoulder_pwm, shoulder_effort;
    int32_t wrist_position, wrist_trajectory, wrist_velocity;
    int16_t wrist_pwm, wrist_effort;
} descent_sample_t;

static arm_motor_t motors[ARM_MOTOR_COUNT];
static int32_t lower[ARM_MOTOR_COUNT], upper[ARM_MOTOR_COUNT];
static taught_pose_t poses[POSE_COUNT];
static bool motion_active;
static bool stop_latched;
static bool stopping;
static bool demo_has_hold;
static bool adaptive_grip_detected;
static bool demo_active;
static bool demo_alignment_confirmed;
static bool demo_return_verified;
static bool demo_extension_tested;
static bool demo_extension_confirmed;
static int32_t demo_grip_position;
static descent_sample_t descent_trace[DEMO_TRACE_SAMPLES];
static unsigned descent_trace_count;
static unsigned motion_step_counts = MAX_FRAME_STEP_COUNTS;
typedef enum { TRANSFER_IDLE, TRANSFER_RIGHT_TOP, TRANSFER_RIGHT_BOTTOM,
               TRANSFER_LOADED_RIGHT_BOTTOM, TRANSFER_LOADED_LEFT_BOTTOM } transfer_stage_t;
static transfer_stage_t transfer_stage;
static int transfer_sign;
static bool transfer_empty_verified;
static bool transfer_loaded_verified;
static int32_t transfer_grip_width;
static int32_t transfer_origin[ARM_AXES];
static bool transfer_origin_set;

static void freeze_healthy_arm_motors(void);
static bool near_saved_pose(unsigned slot, int32_t tolerance);

/* s0: OpenRB-taught tabletop pregrip, 2026-11-25. s1/s2: historical lift
 * references from the previous tabletop pose; lift commands are disabled
 * until a new trajectory is taught. s3: user-taught rest, 2026-11-17.
 * Arm axes: 11,12,13,1,2. These are encoder counts, not Cartesian data.
 * See config/tabletop_pregrip_openrb_20261125.json and resting_pose.json. */
static const taught_pose_t verified_poses[POSE_COUNT] = {
    {{2059, 2390, 2318, 1326, 2049}, {2059, 2390, 2318, 1326, 2049}, true},
    {{2075, 2297, 2295, 1483, 2026}, {2074, 2301, 2298, 1485, 2026}, false},
    {{2075, 2117, 2295, 1663, 2026}, {2074, 2120, 2300, 1665, 2026}, false},
    {{2085, 750, 3096, 2458, 2101}, {2083, 748, 3110, 2467, 2102}, true},
};

/* Physically observed rest-to-left-post-pregrip joint interpolation, 2026-11-18.
 * The continuous route follows the same joint-space line as the 19 settled
 * segments in config/rest_to_left_post_pregrip_20261118.json. */
static const int32_t left_post_pregrip_goal[ARM_AXES] = {2203, 2206, 2385, 1462, 2049};
static const int32_t left_post_pregrip_measured[ARM_AXES] = {2198, 2208, 2396, 1473, 2052};

static bool fault(uint8_t id, const char *message)
{
    PRINTF("Stopped on ID %u: %s. Inspect the arm before another command.\r\n", id, message);
    if ((motion_active || demo_active) && !stopping)
    {
        motion_active = false;
        transfer_stage = TRANSFER_IDLE;
        transfer_empty_verified = false;
        transfer_loaded_verified = false;
        transfer_origin_set = false;
        demo_return_verified = false;
        stop_latched = true;
        freeze_healthy_arm_motors();
    }
    return false;
}

/* A servo that has shut down has no holding torque. This only stops and
 * reholds motors whose feedback is healthy; mechanical support is still
 * required for a failed load-bearing joint. */
static void freeze_healthy_arm_motors(void)
{
    if (stopping)
        return;
    stopping = true;
    if (dxl_get_stats()->bus_fault)
    {
        PRINTF("SAFE STOP: bus unavailable; support the arm.\r\n");
        stopping = false;
        return;
    }
    for (unsigned i = 0; i < ARM_AXES; ++i)
    {
        arm_motor_t *motor = &motors[i];
        if (arm_read_feedback(motor) != DXL_OK || motor->torque != 1u ||
            motor->hardware_error || motor->watchdog)
        {
            PRINTF("SAFE STOP: ID %u cannot be held by firmware; support the arm.\r\n", motor->id);
            continue;
        }
        if (dxl_write_u32(motor->id, DXL_ADDR_GOAL_POSITION,
                          (uint32_t)motor->position) != DXL_OK)
            PRINTF("SAFE STOP: ID %u hold write failed; support the arm.\r\n", motor->id);
    }
    PRINTF("SAFE STOP latched. Healthy arm joints commanded to current encoders; jaw goal retained. Inspect, then send K only after clear.\r\n");
    stopping = false;
}

static bool check(dxl_result_t result, uint8_t id)
{
    return result == DXL_OK || fault(id, dxl_result_str(result));
}

static bool in_limits(unsigned axis, int32_t value)
{
    return value >= lower[axis] && value <= upper[axis];
}

static bool feedback(bool require_hold)
{
    for (unsigned i = 0; i < ARM_MOTOR_COUNT; ++i)
    {
        arm_motor_t *motor = &motors[i];
        if (!check(arm_read_feedback(motor), motor->id))
            return false;
        if (motor->hardware_error || motor->watchdog || (require_hold && motor->torque != 1u))
            return fault(motor->id, "Hardware error, watchdog, or lost holding torque");
        if (demo_active && motor->temperature_c >=
            (i == GRIPPER ? DEMO_MAX_JAW_TEMP_C : DEMO_MAX_ARM_TEMP_C))
            return fault(motor->id, "Demo temperature guard reached; allow cooling");
        if (!in_limits(i, motor->position))
            return fault(motor->id, "Encoder outside position limits");
        if (motor->torque && !in_limits(i, motor->goal))
            return fault(motor->id, "Active holding target outside position limits");
    }
    return true;
}

static bool prepare(bool require_hold)
{
    if (dxl_get_stats()->bus_fault)
        return fault(0, "Bus fault latched");
    for (unsigned i = 0; i < ARM_MOTOR_COUNT; ++i)
    {
        const uint8_t id = arm_motor_ids[i];
        const unsigned expected = i < 3u ? 1060u : 1200u;
        uint8_t limits[8];
        if (!check(arm_read_motor(id, &motors[i]), id) ||
            !check(dxl_read(id, 48u, sizeof(limits), limits), id))
            return false;
        if (motors[i].model != expected || motors[i].drive_mode != 0u ||
            motors[i].operating_mode != 3u)
            return fault(id, "Expected the original model, drive mode 0, and position mode 3");
        lower[i] = (int32_t)dxl_get_u32(limits + 4);
        upper[i] = (int32_t)dxl_get_u32(limits);
        if (lower[i] < 0 || upper[i] > 4095 || lower[i] > upper[i])
            return fault(id, "Invalid motor position limits");
    }
    return feedback(require_hold);
}

static bool establish_hold(void)
{
    if (!prepare(false))
        return false;
    /* Check all encoders before any torque-on. Mode 3 must keep the same single turn. */
    for (unsigned i = 0; i < ARM_MOTOR_COUNT; ++i)
    {
        const arm_motor_t *motor = &motors[i];
        uint32_t offset;
        if (motor->moving)
            return fault(motor->id, "Wait for a stationary supported pose");
        if (!check(dxl_read_u32(motor->id, 20u, &offset), motor->id))
            return false;
        const int64_t single_turn = (int64_t)motor->position - (int32_t)offset;
        if (!motor->torque && (single_turn < 0 || single_turn > 4095))
            return fault(motor->id, "Position could reset at torque-on");
    }
    for (unsigned i = 0; i < ARM_MOTOR_COUNT; ++i)
    {
        arm_motor_t *motor = &motors[i];
        const uint8_t id = motor->id;
        const int32_t initial = motor->position;
        if (!check(dxl_write_u32(id, 108u, 5u), id) ||
            !check(dxl_write_u32(id, 112u, 12u), id) ||
            !check(arm_read_feedback(motor), id))
            return false;
        if (motor->torque)
            continue;
        if (abs(motor->position - initial) > 3)
            return fault(id, "Pose shifted on support");
        const int32_t staged = motor->position;
        if (!check(dxl_write_u32(id, DXL_ADDR_GOAL_POSITION, (uint32_t)staged), id) ||
            !check(arm_read_feedback(motor), id))
            return false;
        if (motor->goal != staged || abs(motor->position - staged) > 2)
            return fault(id, "Hold goal or position changed before enabling torque");
        const uint8_t on = 1u;
        if (!check(dxl_write(id, DXL_ADDR_TORQUE_ENABLE, &on, 1u), id) ||
            !check(arm_read_feedback(motor), id))
            return false;
        if (motor->torque != 1u || motor->hardware_error || motor->watchdog ||
            abs(motor->position - staged) > ARRIVAL_COUNTS)
            return fault(id, "Hold verification failed. Keep physical support in place");
    }
    demo_has_hold = feedback(true);
    return demo_has_hold;
}

/* For hand teaching only, with the arm physically supported. Distal joints
 * are released first so the load-bearing base/shoulder remain held longest. */
static void release_hold_for_teaching(void)
{
    if (!prepare(false))
        return;
    const uint8_t off = 0u;
    for (unsigned remaining = ARM_MOTOR_COUNT; remaining > 0u; --remaining)
    {
        arm_motor_t *motor = &motors[remaining - 1u];
        if (!motor->torque)
            continue;
        if (!check(dxl_write(motor->id, DXL_ADDR_TORQUE_ENABLE, &off, 1u), motor->id) ||
            !check(arm_read_feedback(motor), motor->id))
            return;
        if (motor->torque)
        {
            (void)fault(motor->id, "Torque-off readback differs; keep supporting the arm");
            return;
        }
        PRINTF("ID %u torque off\r\n", motor->id);
    }
    PRINTF("All motors torque off. Keep the arm supported while teaching.\r\n");
    demo_has_hold = false;
}

/* Remove a small accumulated holding error without changing torque mode.
 * This is useful after the supported arm settles onto a fixture. */
static void rehold_axis_at_feedback(uint8_t id)
{
    if (!prepare(true))
        return;
    for (unsigned i = 0; i < ARM_MOTOR_COUNT; ++i)
    {
        arm_motor_t *motor = &motors[i];
        if (motor->id != id)
            continue;
        if (motor->moving || abs(motor->goal - motor->position) > 40)
        {
            (void)fault(id, "Rehold requires a stationary joint within 40 counts of its goal");
            return;
        }
        const int32_t target = motor->position;
        if (!check(dxl_write_u32(id, DXL_ADDR_GOAL_POSITION, (uint32_t)target), id) ||
            !check(arm_read_feedback(motor), id))
            return;
        if (motor->goal != target)
        {
            (void)fault(id, "Rehold goal readback differs");
            return;
        }
        PRINTF("ID %u reheld at feedback %d; current=%d\r\n", id,
               (int)target, (int)motor->position);
        return;
    }
    (void)fault(id, "Unknown rehold motor ID");
}

static bool cancel_arm_wait(void)
{
    LPUART_Type *const console = (LPUART_Type *)BOARD_DEBUG_UART_BASEADDR;
    while ((LPUART_GetStatusFlags(console) & kLPUART_RxDataRegFullFlag) != 0u)
    {
        const uint8_t key = LPUART_ReadByte(console);
        if (key == 'x' || key == 3u)
        {
            (void)fault(0u, "Operator stopped motion");
            return true;
        }
    }
    return false;
}

static bool arm_move(const int32_t targets[ARM_AXES], const int32_t expected[ARM_AXES],
                     int32_t max_delta)
{
    if (stop_latched)
        return fault(0u, "Safe stop latched; inspect and send K before another motion");
    uint8_t ids[ARM_AXES];
    unsigned axes[ARM_AXES];
    int32_t start[ARM_AXES];
    uint32_t values[ARM_AXES];
    int32_t progress_position[ARM_AXES];
    uint32_t progress_time[ARM_AXES];
    unsigned count = 0, steps = 1;
    for (unsigned i = 0; i < ARM_AXES; ++i)
    {
        const arm_motor_t *motor = &motors[i];
        if (!in_limits(i, targets[i]) || !in_limits(i, expected[i]))
            return fault(motor->id, "Target outside motor limits");
        if (!motor->profile_velocity || motor->profile_velocity > 12u ||
            !motor->profile_acceleration || motor->profile_acceleration > 5u)
            return fault(motor->id, "Use supported hold (h) to set the bench profiles");
        const int32_t delta = targets[i] - motor->goal;
        if (abs(delta) > max_delta || abs(motor->position - motor->goal) > 40)
            return fault(motor->id, "Waypoint too far or joint already lagging. Use a smaller jog");
        if (delta == 0)
            continue;
        const unsigned frames = ((unsigned)abs(delta) + motion_step_counts - 1u) /
                                motion_step_counts;
        if (frames > steps)
            steps = frames;
        ids[count] = motor->id;
        axes[count] = i;
        start[count++] = motor->goal;
    }
    const uint32_t motion_start = dxl_port_now();
    for (unsigned i = 0; i < ARM_AXES; ++i)
    {
        progress_position[i] = motors[i].position;
        progress_time[i] = motion_start;
    }
    motion_active = true;
    for (unsigned step = 1; count && step <= steps; ++step)
    {
        if (cancel_arm_wait())
            return false;
        const uint32_t frame = dxl_port_now();
        for (unsigned i = 0; i < count; ++i)
        {
            /* Smoothstep starts and ends each waypoint gently while the
             * shorter frame interval reduces visible pauses between updates. */
            const int64_t t = ((int64_t)step * 1000) / (int64_t)steps;
            const int64_t eased = (t * t * (3000 - 2 * t)) / 1000000;
            const int32_t goal = start[i] +
                                 (int32_t)(((int64_t)(targets[axes[i]] - start[i]) * eased) / 1000);
            if (abs(goal - motors[axes[i]].position) > 48)
                return fault(ids[i], "Joint stopped following the commanded movement");
            values[i] = (uint32_t)goal;
        }
        if (!check(dxl_sync_write_u32(DXL_ADDR_GOAL_POSITION, ids, values, (uint8_t)count), ids[0]) ||
            !feedback(true))
            return false;
        for (unsigned i = 0; i < count; ++i)
            if (motors[axes[i]].goal != (int32_t)values[i])
                return fault(ids[i], "Synchronized goal readback differs");
        for (unsigned i = 0; i < count; ++i)
        {
            const unsigned axis = axes[i];
            if (abs(motors[axis].position - progress_position[axis]) >= 2)
            {
                progress_position[axis] = motors[axis].position;
                progress_time[axis] = dxl_port_now();
            }
            if (abs(motors[axis].goal - motors[axis].position) > FOLLOWING_ERROR_COUNTS &&
                dxl_port_elapsed_us(progress_time[axis]) >= STALL_TIME_US)
                return fault(ids[i], "Encoder stalled behind its moving goal");
        }
        while (dxl_port_elapsed_us(frame) < FRAME_US) {}
    }

    uint32_t last_report = dxl_port_now();
    const uint32_t settle_start = last_report;
    unsigned consecutive = 0;
    for (;;)
    {
        const uint32_t frame = dxl_port_now();
        if (cancel_arm_wait())
            return false;
        if (!feedback(true))
            return false;
        bool arrived = true;
        for (unsigned i = 0; i < ARM_AXES; ++i)
        {
            if (motors[i].goal != targets[i])
                return fault(motors[i].id, "Arm goal readback differs while waiting");
            if (motors[i].moving || abs(motors[i].position - expected[i]) > ARRIVAL_COUNTS)
                arrived = false;
        }
        consecutive = arrived ? consecutive + 1u : 0u;
        if (consecutive == 3u)
        {
            motion_active = false;
            return true;
        }
        if (dxl_port_elapsed_us(settle_start) >= ARRIVAL_TIMEOUT_US)
            return fault(0u, "Arm arrival timed out");
        for (unsigned i = 0; i < ARM_AXES; ++i)
        {
            if (abs(motors[i].position - progress_position[i]) >= 2)
            {
                progress_position[i] = motors[i].position;
                progress_time[i] = dxl_port_now();
            }
            if (abs(motors[i].goal - motors[i].position) > FOLLOWING_ERROR_COUNTS &&
                dxl_port_elapsed_us(progress_time[i]) >= STALL_TIME_US)
                return fault(motors[i].id, "Encoder stalled behind its holding goal");
        }
        if (dxl_port_elapsed_us(last_report) >= ARRIVAL_REPORT_US)
        {
            PRINTF("Waiting for arm arrival. Send x to cancel the wait.\r\n");
            for (unsigned i = 0; i < ARM_AXES; ++i)
                if (motors[i].moving || abs(motors[i].position - expected[i]) > ARRIVAL_COUNTS)
                    PRINTF("ID %u expected=%d actual=%d\r\n", motors[i].id,
                           (int)expected[i], (int)motors[i].position);
            last_report = dxl_port_now();
        }
        while (dxl_port_elapsed_us(frame) < FRAME_US)
        {
            if (cancel_arm_wait())
                return false;
        }
    }
}

/* One synchronized goal update lets the servos generate their own continuous
 * position profiles. Unlike the streamed move above, feedback never rewrites
 * intermediate goals. Monitor trajectory, motion, temperature and faults. */
static bool arm_move_profiled(const int32_t targets[ARM_AXES],
                              const int32_t expected[ARM_AXES], int32_t max_delta,
                              uint32_t profile_velocity, uint32_t timeout_us)
{
    if (stop_latched)
        return fault(0u, "Safe stop latched; inspect and send K before motion");
    uint8_t ids[ARM_AXES];
    uint32_t values[ARM_AXES];
    int32_t progress_position[ARM_AXES];
    uint32_t progress_time[ARM_AXES];
    unsigned count = 0u;
    const bool tracing_descent = targets[1] > motors[1].goal &&
                                 targets[3] < motors[3].goal;
    if (tracing_descent)
        descent_trace_count = 0u;
    for (unsigned i = 0; i < ARM_AXES; ++i)
    {
        arm_motor_t *motor = &motors[i];
        if (!in_limits(i, targets[i]) || !in_limits(i, expected[i]) ||
            motor->moving || abs(motor->goal - motor->position) > 40 ||
            abs(targets[i] - motor->goal) > max_delta)
            return fault(motor->id, "Profiled route needs a settled, in-range start");
        if (targets[i] == motor->goal)
            continue;
        ids[count] = motor->id;
        values[count] = (uint32_t)targets[i];
        ++count;
        if (motor->profile_velocity != profile_velocity ||
            motor->profile_acceleration != DEMO_PROFILE_ACCELERATION)
        {
            if (!check(dxl_write_u32(motor->id, 108u, DEMO_PROFILE_ACCELERATION), motor->id) ||
                !check(dxl_write_u32(motor->id, 112u, profile_velocity), motor->id) ||
                !check(arm_read_feedback(motor), motor->id))
                return false;
            if (motor->profile_velocity != profile_velocity ||
                motor->profile_acceleration != DEMO_PROFILE_ACCELERATION)
                return fault(motor->id, "Profile readback differs");
        }
    }
    const uint32_t start = dxl_port_now();
    uint32_t last_trace = start;
    for (unsigned i = 0; i < ARM_AXES; ++i)
    {
        progress_position[i] = motors[i].position;
        progress_time[i] = start;
    }
    motion_active = true;
    if (count && !check(dxl_sync_write_u32(DXL_ADDR_GOAL_POSITION, ids, values,
                                            (uint8_t)count), ids[0]))
        return false;
    unsigned arrived_frames = 0u;
    for (;;)
    {
        const uint32_t frame = dxl_port_now();
        if (cancel_arm_wait() || !feedback(true))
            return false;
        if (tracing_descent && descent_trace_count < DEMO_TRACE_SAMPLES &&
            (descent_trace_count == 0u ||
             dxl_port_elapsed_us(last_trace) >= DEMO_TRACE_INTERVAL_US))
        {
            descent_sample_t *sample = &descent_trace[descent_trace_count++];
            const arm_motor_t *shoulder = &motors[1], *wrist = &motors[3];
            sample->ms = dxl_port_elapsed_us(start) / 1000u;
            sample->shoulder_position = shoulder->position;
            sample->shoulder_trajectory = shoulder->trajectory;
            sample->shoulder_velocity = shoulder->velocity_raw;
            sample->shoulder_pwm = shoulder->pwm_raw;
            sample->shoulder_effort = shoulder->current_raw;
            sample->wrist_position = wrist->position;
            sample->wrist_trajectory = wrist->trajectory;
            sample->wrist_velocity = wrist->velocity_raw;
            sample->wrist_pwm = wrist->pwm_raw;
            sample->wrist_effort = wrist->current_raw;
            last_trace = dxl_port_now();
        }
        bool arrived = true;
        for (unsigned i = 0; i < ARM_AXES; ++i)
        {
            const arm_motor_t *motor = &motors[i];
            if (motor->goal != targets[i])
                return fault(motor->id, "Profiled goal readback differs");
            if (motor->moving || abs(motor->position - expected[i]) > ARRIVAL_COUNTS)
                arrived = false;
            if (abs(motor->position - progress_position[i]) >= 2)
            {
                progress_position[i] = motor->position;
                progress_time[i] = dxl_port_now();
            }
            if (abs(motor->trajectory - motor->position) > 48 ||
                (abs(motor->goal - motor->position) > FOLLOWING_ERROR_COUNTS &&
                 dxl_port_elapsed_us(progress_time[i]) >= STALL_TIME_US))
                return fault(motor->id, "Profiled trajectory is not tracking");
        }
        arrived_frames = arrived ? arrived_frames + 1u : 0u;
        if (arrived_frames >= 3u)
        {
            motion_active = false;
            return true;
        }
        if (dxl_port_elapsed_us(start) >= timeout_us)
            return fault(0u, "Profiled arm arrival timed out");
        while (dxl_port_elapsed_us(frame) < FRAME_US)
            if (cancel_arm_wait())
                return false;
    }
}

static void report_descent_trace(void)
{
    PRINTF("Last profiled descent, %u samples at about 500 ms intervals. Positions and trajectories are raw counts.\r\n",
           descent_trace_count);
    PRINTF("ms | ID12 pos traj vel pwm effort | ID1 pos traj vel pwm effort\r\n");
    for (unsigned i = 0; i < descent_trace_count; ++i)
    {
        const descent_sample_t *s = &descent_trace[i];
        PRINTF("%u | %d %d %d %d %d | %d %d %d %d %d\r\n",
               (unsigned)s->ms,
               (int)s->shoulder_position, (int)s->shoulder_trajectory,
               (int)s->shoulder_velocity, (int)s->shoulder_pwm,
               (int)s->shoulder_effort,
               (int)s->wrist_position, (int)s->wrist_trajectory,
               (int)s->wrist_velocity, (int)s->wrist_pwm,
               (int)s->wrist_effort);
    }
}

static bool jaw_move(bool close)
{
    arm_motor_t *jaw = &motors[GRIPPER];
    adaptive_grip_detected = false;
    const int32_t target = close ? GRIP_COUNTS : OPEN_COUNTS;
    if (!in_limits(GRIPPER, target) || !jaw->profile_velocity || jaw->profile_velocity > 12u ||
        !jaw->profile_acceleration || jaw->profile_acceleration > 5u)
        return fault(jaw->id, "Check jaw position limits and use supported hold (h)");
    if (!check(dxl_write_u32(jaw->id, DXL_ADDR_GOAL_POSITION, (uint32_t)target), jaw->id))
        return false;
    const uint32_t start = dxl_port_now();
    unsigned settled = 0;
    while (dxl_port_elapsed_us(start) < 4500000u)
    {
        if (cancel_arm_wait())
            return false;
        if (!feedback(true))
            return false;
        if (jaw->goal != target)
            return fault(jaw->id, "Jaw goal readback differs");
        const bool near = close ? (jaw->position >= target - ARRIVAL_COUNTS && jaw->position <= target + 70)
                                : abs(jaw->position - target) <= ARRIVAL_COUNTS;
        settled = (!jaw->moving && near) ? settled + 1u : 0u;
        if (settled == 3u)
        {
            PRINTF("Jaw settled: goal=%d actual=%d current=%s%u mA temp=%u C\r\n",
                   (int)jaw->goal, (int)jaw->position, jaw->current_raw < 0 ? "-" : "",
                   (unsigned)abs(jaw->current_raw), jaw->temperature_c);
            if (close)
                PRINTF("Check both pads on the ring, then use the rehearsed test-lift pose.\r\n");
            return true;
        }
    }
    return fault(jaw->id, "Jaw arrival timeout");
}

static void report_grip(const char *status, const arm_motor_t *jaw)
{
    PRINTF("%s: goal=%d actual=%d current=%s%u mA temp=%u C\r\n",
           status, (int)jaw->goal, (int)jaw->position, jaw->current_raw < 0 ? "-" : "",
           (unsigned)abs(jaw->current_raw), jaw->temperature_c);
}

/* Detect contact from sustained jaw current and encoder lag. This avoids
 * driving a large ring toward the smaller ring's fixed 910-count goal. */
static bool near_transfer_bottom(int side)
{
    for (unsigned i = 0; i < ARM_AXES; ++i)
    {
        const int32_t target = (transfer_origin_set ? transfer_origin[i] :
                                verified_poses[0].goal[i]) +
                               (i == 0u ? side * TRANSFER_BASE_COUNTS : 0);
        if (abs(motors[i].position - target) > 20)
            return false;
    }
    return true;
}

static void adaptive_grip(int side)
{
    arm_motor_t *jaw = &motors[GRIPPER];
    adaptive_grip_detected = false;
    if (!prepare(true))
        return;
    if (!near_transfer_bottom(side) || abs(jaw->position - OPEN_COUNTS) > ARRIVAL_COUNTS ||
        jaw->moving || jaw->temperature_c >= 40u ||
        !in_limits(GRIPPER, GRIP_COUNTS) || abs(jaw->current_raw) > 40)
    {
        (void)fault(jaw->id, "Adaptive grip requires a cool, open jaw at the selected tabletop spot");
        return;
    }
    for (int32_t target = jaw->goal - GRIP_STEP_COUNTS;
         target >= GRIP_COUNTS; target -= GRIP_STEP_COUNTS)
    {
        if (!check(dxl_write_u32(jaw->id, DXL_ADDR_GOAL_POSITION,
                                 (uint32_t)target), jaw->id))
            return;
        unsigned stable_contact = 0u;
        int32_t previous_position = jaw->position;
        const uint32_t start = dxl_port_now();
        do
        {
            if (cancel_arm_wait())
                return;
            const uint32_t sample = dxl_port_now();
            dxl_result_t result = arm_read_feedback(jaw);
            if (result == DXL_ERR_BAD_REPLY && !dxl_get_stats()->bus_fault)
                result = arm_read_feedback(jaw);
            if (!check(result, jaw->id))
                return;
            if (!jaw->torque || jaw->hardware_error || jaw->watchdog ||
                jaw->goal != target || !in_limits(GRIPPER, jaw->position))
            {
                (void)fault(jaw->id, "Adaptive jaw feedback invalid");
                return;
            }
            const unsigned current_ma = (unsigned)abs(jaw->current_raw);
            const int32_t lag = jaw->position - target;
            if (current_ma >= ADAPTIVE_GRIP_HARD_STOP_MA)
            {
                if (!check(dxl_write_u32(jaw->id, DXL_ADDR_GOAL_POSITION,
                                         (uint32_t)jaw->position), jaw->id))
                    return;
                (void)arm_read_feedback(jaw);
                report_grip("Adaptive grip stopped at current ceiling", jaw);
                return;
            }
            if (current_ma >= ADAPTIVE_GRIP_CONTACT_MA &&
                lag >= ADAPTIVE_GRIP_LAG_COUNTS &&
                abs(jaw->position - previous_position) <= 1)
                ++stable_contact;
            else
                stable_contact = 0u;
            previous_position = jaw->position;
            if (stable_contact >= 3u)
            {
                adaptive_grip_detected = true;
                report_grip("Adaptive grip contact detected", jaw);
                return;
            }
            while (dxl_port_elapsed_us(sample) < GRIP_POLL_US) {}
        } while (dxl_port_elapsed_us(start) < GRIP_STEP_US);
    }
    if (!check(dxl_write_u32(jaw->id, DXL_ADDR_GOAL_POSITION,
                             (uint32_t)jaw->position), jaw->id))
        return;
    (void)arm_read_feedback(jaw);
    report_grip("Adaptive grip found no contact", jaw);
}

static void measure_grip(bool stop_at_threshold)
{
    arm_motor_t *jaw = &motors[GRIPPER];
    if (!in_limits(GRIPPER, GRIP_COUNTS) ||
        jaw->goal < GRIP_COUNTS || jaw->goal > OPEN_COUNTS + ARRIVAL_COUNTS ||
        jaw->moving ||
        !jaw->profile_velocity || jaw->profile_velocity > 12u ||
        !jaw->profile_acceleration || jaw->profile_acceleration > 5u)
    {
        (void)fault(jaw->id, "Wait for settled jaws within the tested range and use supported hold (h)");
        return;
    }

    if (stop_at_threshold && abs(jaw->current_raw) >= GRIP_CAPTURE_MA)
    {
        report_grip("Grip captured", jaw);
        return;
    }

    unsigned peak_ma = (unsigned)abs(jaw->current_raw);
    int32_t target = jaw->goal;
    for (;;)
    {
        if (target > GRIP_COUNTS)
        {
            target -= GRIP_STEP_COUNTS;
            if (target < GRIP_COUNTS)
                target = GRIP_COUNTS;
            if (!check(dxl_write_u32(jaw->id, DXL_ADDR_GOAL_POSITION, (uint32_t)target), jaw->id))
                return;
        }

        const uint32_t sample_window = target == GRIP_COUNTS && !stop_at_threshold
                                       ? GRIP_SETTLE_TIMEOUT_US : GRIP_STEP_US;
        const uint32_t start = dxl_port_now();
        do
        {
            const uint32_t sample = dxl_port_now();
            dxl_result_t result = arm_read_feedback(jaw);
            if (result == DXL_ERR_BAD_REPLY && !dxl_get_stats()->bus_fault)
                result = arm_read_feedback(jaw);
            if (!check(result, jaw->id))
                return;
            if (!jaw->torque || jaw->hardware_error || jaw->watchdog || !in_limits(GRIPPER, jaw->position))
            {
                (void)fault(jaw->id, "Jaw feedback outside operating conditions");
                return;
            }
            if (jaw->goal != target)
            {
                (void)fault(jaw->id, "Jaw goal readback differs");
                return;
            }
            const unsigned current_ma = (unsigned)abs(jaw->current_raw);
            if (current_ma > peak_ma)
                peak_ma = current_ma;
            if (stop_at_threshold && current_ma >= GRIP_CAPTURE_MA)
            {
                report_grip("Grip captured", jaw);
                return;
            }
            while (dxl_port_elapsed_us(sample) < GRIP_POLL_US) {}
        } while (dxl_port_elapsed_us(start) < sample_window);

        if (target == GRIP_COUNTS)
            break;
    }

    if (stop_at_threshold)
        report_grip("Grip threshold not reached", jaw);
    else
    {
        const bool arrived = !jaw->moving && abs(jaw->position - target) <= ARRIVAL_COUNTS;
        report_grip(arrived ? "Grip test settled at close limit" : "Grip test arrival timeout", jaw);
        PRINTF("Grip test peak current=%u mA\r\n", peak_ma);
    }
}

static void report(void)
{
    for (unsigned i = 0; i < ARM_MOTOR_COUNT; ++i)
    {
        arm_motor_t motor;
        const uint8_t id = arm_motor_ids[i];
        if (!check(arm_read_motor(id, &motor), id))
            continue;
        PRINTF("ID %u model=%u mode=%u pos=%d goal=%d torque=%u err=%u wd=%u temp=%u C\r\n",
               id, motor.model, motor.operating_mode, (int)motor.position, (int)motor.goal,
               motor.torque, motor.hardware_error, motor.watchdog, motor.temperature_c);
        if (i == GRIPPER && motor.model == 1200u)
            PRINTF("Jaw current=%s%u mA\r\n", motor.current_raw < 0 ? "-" : "",
                   (unsigned)abs(motor.current_raw));
    }
}

static void report_lift_load(void)
{
    const uint8_t lift_ids[] = {12u, 13u, 1u};
    for (unsigned i = 0; i < sizeof(lift_ids); ++i)
    {
        const uint8_t id = lift_ids[i];
        uint8_t gains[6], output[4], limit[2], goal_pwm[2];
        if (!check(dxl_read(id, 80u, sizeof(gains), gains), id) ||
            !check(dxl_read(id, 124u, sizeof(output), output), id) ||
            !check(dxl_read(id, 36u, sizeof(limit), limit), id) ||
            !check(dxl_read(id, 100u, sizeof(goal_pwm), goal_pwm), id))
            continue;
        const int pwm = (int16_t)dxl_get_u16(output);
        const int effort = (int16_t)dxl_get_u16(output + 2);
        PRINTF("ID %u P=%u I=%u D=%u PWM=%s%u PWM_limit=%u goal_PWM=%u effort_raw=%s%u\r\n",
               id, dxl_get_u16(gains + 4), dxl_get_u16(gains + 2), dxl_get_u16(gains),
               pwm < 0 ? "-" : "", (unsigned)abs(pwm), dxl_get_u16(limit), dxl_get_u16(goal_pwm),
               effort < 0 ? "-" : "", (unsigned)abs(effort));
    }
}

static void report_shoulder_fault(void)
{
    const uint8_t id = 12u;
    uint8_t health[8], environmental[3], temperature_limit, status;
    if (!check(dxl_read_diagnostic(id, 63u, sizeof(health), health, &status), id))
        return;
    PRINTF("ID 12 hardware_error=%u status=%u shutdown_mask=%u torque=%u\r\n",
           health[7], status, health[0], health[1]);
    if (check(dxl_read_diagnostic(id, 144u, sizeof(environmental), environmental, &status), id))
        PRINTF("ID 12 voltage_tenths=%u temperature_C=%u\r\n",
               dxl_get_u16(environmental), environmental[2]);
    if (check(dxl_read_diagnostic(id, 31u, 1u, &temperature_limit, &status), id))
        PRINTF("ID 12 temperature_limit_C=%u\r\n", temperature_limit);
}

static void set_test_lift_gains(void)
{
    const uint8_t ids[] = {12u, 1u};
    const uint16_t baseline[] = {640u, 400u};
    const uint16_t selected[] = {800u, 600u};
    uint8_t bytes[2];
    if (!prepare(true))
        return;
    for (unsigned i = 0; i < ARM_AXES; ++i)
    {
        if (motors[i].moving || abs(motors[i].position - motors[i].goal) > 40)
        {
            (void)fault(motors[i].id, "Set lift gains only while the empty arm is holding still");
            return;
        }
    }
    for (unsigned i = 0; i < sizeof(ids); ++i)
    {
        if (!check(dxl_read(ids[i], 84u, sizeof(bytes), bytes), ids[i]))
            return;
        const uint16_t value = dxl_get_u16(bytes);
        if (value != baseline[i] && value != selected[i])
        {
            (void)fault(ids[i], "Unexpected position P gain");
            return;
        }
    }
    for (unsigned i = 0; i < sizeof(ids); ++i)
    {
        bytes[0] = (uint8_t)selected[i];
        bytes[1] = (uint8_t)(selected[i] >> 8);
        if (!check(dxl_write(ids[i], 84u, bytes, sizeof(bytes)), ids[i]) ||
            !check(dxl_read(ids[i], 84u, sizeof(bytes), bytes), ids[i]))
            return;
        if (dxl_get_u16(bytes) != selected[i])
        {
            (void)fault(ids[i], "Position P gain readback differs");
            return;
        }
        PRINTF("ID %u verified position P=%u\r\n", ids[i], selected[i]);
    }
}

static bool write_u16_checked(uint8_t id, uint16_t address, uint16_t value)
{
    uint8_t bytes[] = {(uint8_t)value, (uint8_t)(value >> 8)};
    if (!check(dxl_write(id, address, bytes, sizeof(bytes)), id) ||
        !check(dxl_read(id, address, sizeof(bytes), bytes), id))
        return false;
    return dxl_get_u16(bytes) == value || fault(id, "Setting readback differs");
}

/* Reversible empty-arm shoulder tuning at the supported tabletop pose. */
static void set_tabletop_shoulder_p(uint16_t requested_p)
{
    if (!prepare(true) || stop_latched)
        return;
    arm_motor_t *const shoulder = &motors[1];
    if (!near_saved_pose(0u, 20) ||
        abs(motors[GRIPPER].position - OPEN_COUNTS) > ARRIVAL_COUNTS ||
        shoulder->moving || shoulder->temperature_c >= 45u ||
        abs(shoulder->goal - shoulder->position) > ARRIVAL_COUNTS)
    {
        (void)fault(12u, "Gain test requires supported tabletop with empty open jaws and steady shoulder");
        return;
    }
    uint8_t bytes[2];
    if (!check(dxl_read(12u, 84u, sizeof(bytes), bytes), 12u))
        return;
    const uint16_t previous_p = dxl_get_u16(bytes);
    if ((previous_p != 2240u && previous_p != 1800u) ||
        (requested_p != 2240u && requested_p != 1800u))
    {
        (void)fault(12u, "Unexpected shoulder gain; no tuning change sent");
        return;
    }
    const int32_t start = shoulder->position;
    if (!write_u16_checked(12u, 84u, requested_p))
        return;
    const uint32_t begin = dxl_port_now();
    while (dxl_port_elapsed_us(begin) < 600000u)
    {
        const uint32_t sample = dxl_port_now();
        if (cancel_arm_wait() || !feedback(true))
            return;
        if (shoulder->moving || abs(shoulder->position - start) > 8 ||
            abs(shoulder->goal - shoulder->position) > 20)
        {
            (void)write_u16_checked(12u, 84u, previous_p);
            stop_latched = true;
            freeze_healthy_arm_motors();
            (void)fault(12u, "Shoulder shifted during gain test; prior gain requested");
            return;
        }
        while (dxl_port_elapsed_us(sample) < FRAME_US) {}
    }
    PRINTF("ID 12 P=%u verified; position=%d goal=%d. Test only with empty jaws.\r\n",
           requested_p, (int)shoulder->position, (int)shoulder->goal);
}

static void restore_high_position_gains(void)
{
    const uint16_t gains[ARM_MOTOR_COUNT] = {3200u, 8000u, 3200u, 3000u, 2000u, 2000u};
    if (!prepare(false))
        return;
    for (unsigned i = 0; i < ARM_MOTOR_COUNT; ++i)
    {
        if (motors[i].torque || motors[i].moving)
        {
            (void)fault(motors[i].id, "Restore gains only with all motors stationary and torque off");
            return;
        }
    }
    for (unsigned i = 0; i < ARM_MOTOR_COUNT; ++i)
    {
        const uint8_t id = motors[i].id;
        if (!write_u16_checked(id, 84u, gains[i]))
            return;
        PRINTF("ID %u verified restored position P=%u\r\n", id, gains[i]);
    }
}

/* ID 12 uses the empty- and loaded-descent-tested P=1800; wrist ID 1 uses P=2200.
 * Other XL430s use P=1600 and the remaining XL330s use P=1000.
 * Goal PWM 885 is a ceiling, not a commanded duty cycle. */
static bool set_moderate_hold_settings(void)
{
    const uint16_t gains[ARM_MOTOR_COUNT] = {1600u, 1800u, 1600u, 2200u, 1000u, 1000u};
    if (!prepare(false))
        return false;
    for (unsigned i = 0; i < ARM_MOTOR_COUNT; ++i)
    {
        if (motors[i].torque || motors[i].moving)
        {
            (void)fault(motors[i].id, "Set gains and PWM only with all motors stationary and torque off");
            return false;
        }
    }
    for (unsigned i = 0; i < ARM_MOTOR_COUNT; ++i)
    {
        const uint8_t id = motors[i].id;
        uint8_t limit_bytes[2];
        if (!check(dxl_read(id, 36u, sizeof(limit_bytes), limit_bytes), id))
            return false;
        if (dxl_get_u16(limit_bytes) < 885u)
        {
            (void)fault(id, "Installed PWM limit is below requested Goal PWM 885");
            return false;
        }
    }
    for (unsigned i = 0; i < ARM_MOTOR_COUNT; ++i)
    {
        const uint8_t id = motors[i].id;
        if (!write_u16_checked(id, 100u, 885u) ||
            !write_u16_checked(id, 84u, gains[i]))
            return false;
        PRINTF("ID %u verified position P=%u Goal PWM=885\r\n", id, gains[i]);
    }
    return true;
}

/* Stage wrist ID 1 while holding an empty, supported arm. A temporary PWM
 * ceiling limits any unexpected kick while P changes; restore the prior
 * ceiling only after the encoder has remained near its starting position. */
static void stage_wrist_holding_gain(void)
{
    if (!prepare(true))
        return;
    arm_motor_t *wrist = &motors[3];
    if (wrist->id != 1u || wrist->moving ||
        abs(wrist->position - wrist->goal) > ARRIVAL_COUNTS ||
        motors[GRIPPER].position < 1080)
    {
        (void)fault(1u, "Wrist gain stage requires supported empty arm and open jaw");
        return;
    }
    uint8_t bytes[2];
    if (!check(dxl_read(1u, 84u, sizeof(bytes), bytes), 1u))
        return;
    const uint16_t original_p = dxl_get_u16(bytes);
    if (original_p != 1000u && original_p != 2200u)
    {
        (void)fault(1u, "Unexpected wrist P gain; no stage applied");
        return;
    }
    if (!check(dxl_read(1u, 100u, sizeof(bytes), bytes), 1u))
        return;
    const uint16_t original_cap = dxl_get_u16(bytes);
    const int32_t anchor = wrist->position;
    if (!write_u16_checked(1u, 100u, 250u))
        return;
    const uint16_t steps[] = {1600u, 2200u, 3000u};
    for (unsigned i = 0; i < sizeof(steps) / sizeof(steps[0]); ++i)
    {
        const uint16_t gain = steps[i];
        if (gain <= original_p || (original_p == 1000u && gain > 2200u))
            continue;
        if (!write_u16_checked(1u, 84u, gain))
            goto restore;
        const uint32_t begin = dxl_port_now();
        do
        {
            const uint32_t sample = dxl_port_now();
            if (!feedback(true) ||
                abs(wrist->goal - anchor) > ARRIVAL_COUNTS ||
                abs(wrist->position - anchor) > ARRIVAL_COUNTS)
            {
                (void)fault(1u, "Wrist moved unexpectedly during gain stage");
                (void)write_u16_checked(1u, 84u, original_p);
                goto restore;
            }
            while (dxl_port_elapsed_us(sample) < FRAME_US) {}
        } while (dxl_port_elapsed_us(begin) < 350000u);
        PRINTF("ID 1 stable at P=%u position=%d goal=%d temporary PWM cap=250\r\n",
               gain, (int)wrist->position, (int)wrist->goal);
    }
restore:
    if (write_u16_checked(1u, 100u, original_cap))
        PRINTF("ID 1 Goal PWM restored to %u after gain stage\r\n", original_cap);
}

static void set_recovery_shoulder_settings(bool cap_only)
{
    const uint8_t id = 12u;
    if (!prepare(false))
        return;
    const arm_motor_t *shoulder = &motors[1];
    if (shoulder->id != id || shoulder->torque || shoulder->moving)
    {
        (void)fault(id, "Configure recovery with the shoulder supported and torque off");
        return;
    }
    if (cap_only)
    {
        if (write_u16_checked(id, 100u, 700u))
            PRINTF("ID 12 verified Goal PWM=700 with torque off\r\n");
    }
    else if (write_u16_checked(id, 100u, 350u) && write_u16_checked(id, 84u, 1500u))
        PRINTF("ID 12 recovery settings verified: P=1500 Goal PWM=350\r\n");
}

static void set_grip_test_shoulder_settings(void)
{
    const uint8_t id = 12u;
    const uint16_t gains[] = {2000u, 3000u, 4000u};
    uint8_t bytes[2];
    if (!prepare(true))
        return;
    arm_motor_t *shoulder = &motors[1];
    const int32_t anchor = shoulder->position;
    const int32_t offset = shoulder->goal - anchor;
    if (shoulder->id != id || shoulder->moving || abs(offset) > 40 ||
        abs(motors[GRIPPER].position - OPEN_COUNTS) > ARRIVAL_COUNTS)
    {
        (void)fault(id, "Use the grip setup with a supported arm and open jaws");
        return;
    }
    if (!check(dxl_read(id, 84u, sizeof(bytes), bytes), id))
        return;
    if (dxl_get_u16(bytes) != 1500u)
    {
        (void)fault(id, "Expected the recovery P gain of 1500");
        return;
    }
    if (!write_u16_checked(id, 100u, 400u))
        return;

    for (unsigned i = 0; i < sizeof(gains) / sizeof(gains[0]); ++i)
    {
        /* Reduce the position error as gain rises to preserve the initial holding effort. */
        const int32_t target = anchor + offset * 1500 / gains[i];
        if (!in_limits(1u, target) || cancel_arm_wait())
            return;
        if (!check(dxl_write_u32(id, DXL_ADDR_GOAL_POSITION, (uint32_t)target), id) ||
            !write_u16_checked(id, 84u, gains[i]))
            return;
        const uint32_t begin = dxl_port_now();
        do
        {
            const uint32_t sample = dxl_port_now();
            if (cancel_arm_wait() || !feedback(true))
                return;
            if (shoulder->goal != target || abs(shoulder->position - anchor) > 8)
            {
                (void)fault(id, "Shoulder shifted during setup; verify the pickup alignment");
                return;
            }
            while (dxl_port_elapsed_us(sample) < FRAME_US) {}
        } while (dxl_port_elapsed_us(begin) < 300000u);
        PRINTF("ID 12 grip setup P=%u position=%d goal=%d\r\n",
               gains[i], (int)shoulder->position, (int)target);
    }
    PRINTF("ID 12 grip setup verified: P=4000 Goal PWM=400\r\n");
}

static void test_shoulder_gain(void)
{
    const unsigned shoulder_axis = 1u;
    const uint16_t gain_steps[] = {1000u, 1500u, 2000u, 3000u, 4000u};
    const uint16_t pwm_cap = 350u;
    arm_motor_t *shoulder = &motors[shoulder_axis];
    uint8_t bytes[2];
    if (!prepare(true))
        return;
    const uint8_t id = shoulder->id;
    const int32_t start = shoulder->position;
    const int32_t goal = shoulder->goal;
    if (id != 12u || goal >= start || start - goal > 40 || shoulder->moving ||
        abs(motors[GRIPPER].position - OPEN_COUNTS) > ARRIVAL_COUNTS)
    {
        (void)fault(id, "Support the arm with empty open jaws and a steady upward goal");
        return;
    }
    if (!check(dxl_read(id, 84u, sizeof(bytes), bytes), id))
        return;
    if (dxl_get_u16(bytes) != 800u)
    {
        (void)fault(id, "Expected shoulder P=800 at test start");
        return;
    }
    if (!write_u16_checked(id, 100u, pwm_cap))
        return;
    PRINTF("ID 12 test PWM cap=%u start=%d goal=%d\r\n", pwm_cap, (int)start, (int)goal);

    int32_t lowest = start;
    for (unsigned i = 0; i < sizeof(gain_steps) / sizeof(gain_steps[0]); ++i)
    {
        if (cancel_arm_wait() || !write_u16_checked(id, 84u, gain_steps[i]))
            return;
        const uint32_t stage = dxl_port_now();
        do
        {
            const uint32_t sample = dxl_port_now();
            if (cancel_arm_wait() || !feedback(true))
                return;
            if (shoulder->goal != goal)
            {
                (void)fault(id, "Shoulder goal changed during gain test");
                return;
            }
            if (shoulder->position < lowest)
                lowest = shoulder->position;
            if (shoulder->position < goal - 6 || shoulder->position > lowest + 6)
            {
                (void)write_u16_checked(id, 84u, 800u);
                (void)fault(id, "Unexpected shoulder travel; requested P=800 recovery");
                return;
            }
            while (dxl_port_elapsed_us(sample) < FRAME_US) {}
        } while (dxl_port_elapsed_us(stage) < 400000u);

        if (!check(dxl_read(id, 124u, sizeof(bytes), bytes), id))
            return;
        const int pwm = (int16_t)dxl_get_u16(bytes);
        PRINTF("ID 12 gain test P=%u position=%d goal=%d PWM_magnitude=%u\r\n",
               gain_steps[i], (int)shoulder->position, (int)goal, (unsigned)abs(pwm));
    }
}

static void stage_other_motor_gain(uint8_t id)
{
    const uint16_t starting_p[ARM_MOTOR_COUNT] = {640u, 0u, 640u, 600u, 400u, 400u};
    const uint8_t factors[] = {2u, 3u, 5u};
    unsigned axis = 0;
    while (axis < ARM_MOTOR_COUNT && arm_motor_ids[axis] != id)
        ++axis;
    if (axis == ARM_MOTOR_COUNT || !starting_p[axis])
    {
        (void)fault(id, "Use k with ID 11, 13, 1, 2 or 3");
        return;
    }
    if (!prepare(true))
        return;

    arm_motor_t *motor = &motors[axis];
    const int32_t start = motor->position;
    const int32_t goal = motor->goal;
    if (motor->moving || abs(start - goal) > 40 ||
        abs(motors[GRIPPER].position - OPEN_COUNTS) > ARRIVAL_COUNTS)
    {
        (void)fault(id, "Keep the empty arm supported and still");
        return;
    }

    uint8_t bytes[2];
    if (!check(dxl_read(id, 84u, sizeof(bytes), bytes), id))
        return;
    const uint16_t original_p = starting_p[axis];
    const uint16_t current_p = dxl_get_u16(bytes);
    if (current_p != original_p && current_p != original_p * 2u &&
        current_p != original_p * 3u && current_p != original_p * 5u)
    {
        (void)fault(id, "Unexpected starting P gain; no change made");
        return;
    }
    if (!check(dxl_read(id, 100u, sizeof(bytes), bytes), id))
        return;
    const uint16_t original_cap = dxl_get_u16(bytes);
    if (current_p == original_p * 5u)
    {
        PRINTF("ID %u gain stage P=%u position=%d goal=%d cap=%u\r\n",
               id, current_p, (int)start, (int)goal, original_cap);
        return;
    }
    if (!check(dxl_read(id, 124u, sizeof(bytes), bytes), id))
        return;
    unsigned cap = 2u * (unsigned)abs((int16_t)dxl_get_u16(bytes)) + 30u;
    if (cap < 80u)
        cap = 80u;
    if (cap > original_cap)
        cap = original_cap;
    if (current_p != original_p)
        cap = original_cap;
    if (!write_u16_checked(id, 100u, (uint16_t)cap))
        return;

    const int32_t lower = (start < goal ? start : goal) - 6;
    const int32_t upper = (start > goal ? start : goal) + 6;
    for (unsigned i = 0; i < sizeof(factors); ++i)
    {
        const uint16_t gain = (uint16_t)(original_p * factors[i]);
        if (gain <= current_p)
            continue;
        if (cancel_arm_wait() || !write_u16_checked(id, 84u, gain))
            return;
        const uint32_t begin = dxl_port_now();
        do
        {
            const uint32_t sample = dxl_port_now();
            if (cancel_arm_wait() || !feedback(true))
                return;
            if (motor->goal != goal || motor->position < lower || motor->position > upper)
            {
                (void)write_u16_checked(id, 84u, original_p);
                (void)fault(id, "Unexpected travel; requested original gain recovery");
                return;
            }
            while (dxl_port_elapsed_us(sample) < FRAME_US) {}
        } while (dxl_port_elapsed_us(begin) < 400000u);
        PRINTF("ID %u gain stage P=%u position=%d goal=%d cap=%u\r\n",
               id, gain, (int)motor->position, (int)goal, cap);
    }
}

static void test_shoulder_output(void)
{
    const struct { uint16_t address, value; const char *label; } stages[] = {
        {100u, 400u, "cap"}, {100u, 450u, "cap"}, {84u, 6000u, "P"}, {84u, 8000u, "P"}
    };
    const uint8_t id = 12u;
    uint8_t bytes[2];
    if (!prepare(true))
        return;
    arm_motor_t *shoulder = &motors[1];
    const int32_t goal = shoulder->goal;
    int32_t lowest = shoulder->position;
    if (shoulder->id != id || shoulder->moving || lowest < goal || lowest - goal > 40 ||
        abs(motors[GRIPPER].position - OPEN_COUNTS) > ARRIVAL_COUNTS)
    {
        (void)fault(id, "Use the PWM test with a supported arm and empty open jaws");
        return;
    }
    if (!check(dxl_read(id, 84u, sizeof(bytes), bytes), id))
        return;
    uint16_t gain = dxl_get_u16(bytes);
    if (gain != 4000u && gain != 6000u && gain != 8000u)
    {
        (void)fault(id, "Expected shoulder P=4000");
        return;
    }
    if (!check(dxl_read(id, 100u, sizeof(bytes), bytes), id))
        return;
    uint16_t cap = dxl_get_u16(bytes);
    if (cap != 350u && cap != 400u && cap != 450u)
    {
        (void)fault(id, "Expected shoulder Goal PWM of 350 or 400");
        return;
    }

    for (unsigned i = 0; i < sizeof(stages) / sizeof(stages[0]); ++i)
    {
        uint16_t *active = stages[i].address == 100u ? &cap : &gain;
        const uint16_t prior = *active;
        if (stages[i].value <= prior)
            continue;
        if (cancel_arm_wait() || !write_u16_checked(id, stages[i].address, stages[i].value))
            return;
        *active = stages[i].value;
        const uint32_t begin = dxl_port_now();
        do
        {
            const uint32_t sample = dxl_port_now();
            if (cancel_arm_wait() || !feedback(true))
                return;
            if (shoulder->position < lowest)
                lowest = shoulder->position;
            if (shoulder->goal != goal || shoulder->position < goal - 6 || shoulder->position > lowest + 6)
            {
                (void)write_u16_checked(id, stages[i].address, prior);
                (void)fault(id, "Unexpected travel; requested previous setting");
                return;
            }
            while (dxl_port_elapsed_us(sample) < FRAME_US) {}
        } while (dxl_port_elapsed_us(begin) < 500000u);
        if (!check(dxl_read(id, 124u, sizeof(bytes), bytes), id))
            return;
        PRINTF("ID 12 output test %s=%u position=%d goal=%d PWM_magnitude=%u\r\n",
               stages[i].label, *active, (int)shoulder->position, (int)goal,
               (unsigned)abs((int16_t)dxl_get_u16(bytes)));
    }
}

static bool load_verified_tabletop_poses(void)
{
    if (!prepare(false))
        return false;
    for (unsigned slot = 0; slot < POSE_COUNT; ++slot)
        for (unsigned axis = 0; axis < ARM_AXES; ++axis)
            if (!in_limits(axis, verified_poses[slot].goal[axis]) ||
                !in_limits(axis, verified_poses[slot].measured[axis]))
                return fault(motors[axis].id, "Saved pose outside installed motor limits");
    for (unsigned slot = 0; slot < POSE_COUNT; ++slot)
        poses[slot] = verified_poses[slot];
    PRINTF("Loaded new tabletop s0 and resting s3 from firmware; no movement.\r\n");
    PRINTF("s1/s2 are inactive legacy lift references; teach new poses from s0.\r\n");
    PRINTF("s3=user-taught resting pose (arm joints only).\r\n");
    PRINTF("Check physical ring and arm placement before any go command.\r\n");
    return true;
}

static bool rehold_at_reset_encoders(void)
{
    uint8_t ids[ARM_AXES];
    uint32_t values[ARM_AXES];
    for (unsigned i = 0; i < ARM_AXES; ++i)
    {
        ids[i] = motors[i].id;
        values[i] = (uint32_t)motors[i].position;
    }
    if (!check(dxl_sync_write_u32(DXL_ADDR_GOAL_POSITION, ids, values, ARM_AXES), ids[0]))
        return false;
    const uint32_t start = dxl_port_now();
    do
    {
        if (!feedback(true))
            return false;
        for (unsigned i = 0; i < ARM_AXES; ++i)
            if (motors[i].goal != (int32_t)values[i] ||
                abs(motors[i].position - (int32_t)values[i]) > ARRIVAL_COUNTS)
                return fault(motors[i].id, "Reset rehold did not settle at measured position");
    } while (dxl_port_elapsed_us(start) < 300000u);
    return true;
}

static void guarded_startup_at_rest(void)
{
    const taught_pose_t *const rest = &verified_poses[3];
    if (!prepare(false))
    {
        PRINTF("AUTO START REFUSED: motor preflight failed. Keep the arm supported.\r\n");
        return;
    }
    unsigned torque_on = 0u;
    for (unsigned i = 0; i < ARM_MOTOR_COUNT; ++i)
        torque_on += motors[i].torque == 1u ? 1u : 0u;
    if (torque_on == ARM_MOTOR_COUNT)
    {
        if (!feedback(true) || !rehold_at_reset_encoders())
            return;
        demo_has_hold = true;
    }
    else if (torque_on)
    {
        PRINTF("AUTO START REFUSED: mixed torque state; support the arm and inspect.\r\n");
        return;
    }
    else
    {
        for (unsigned i = 0; i < ARM_MOTOR_COUNT; ++i)
            if (motors[i].moving)
            {
                PRINTF("AUTO START REFUSED: ID %u still moving; no startup goals sent.\r\n",
                       motors[i].id);
                return;
            }
        if (!set_moderate_hold_settings() || !establish_hold())
        {
            PRINTF("AUTO START INCOMPLETE: support the arm and inspect the readback.\r\n");
            return;
        }
    }
    if (!load_verified_tabletop_poses())
    {
        PRINTF("AUTO START INCOMPLETE: saved poses failed validation.\r\n");
        return;
    }
    if (abs(motors[GRIPPER].current_raw) > 40)
    {
        PRINTF("AUTO START HOLDING: jaw load detected; remove the object before resetting to rest.\r\n");
        return;
    }
    PRINTF("AUTO START: moving from the measured pose to taught rest. Send x to stop.\r\n");
    if (arm_move(rest->goal, rest->measured, STARTUP_REST_MAX_DELTA_COUNTS))
        PRINTF("AUTO START READY: holding at taught rest.\r\n");
}

static void acknowledge_safe_stop(void)
{
    if (!stop_latched)
    {
        PRINTF("No safe stop is latched.\r\n");
        return;
    }
    if (!prepare(true))
    {
        PRINTF("SAFE STOP remains latched. Support the arm; a shutdown motor needs reboot and a new hold.\r\n");
        return;
    }
    for (unsigned i = 0; i < ARM_AXES; ++i)
        if (motors[i].moving || abs(motors[i].goal - motors[i].position) > ARRIVAL_COUNTS)
        {
            PRINTF("SAFE STOP remains latched: ID %u is not stationary at its holding goal.\r\n",
                   motors[i].id);
            return;
        }
    stop_latched = false;
    PRINTF("SAFE STOP cleared after health check. Reissue the desired motion; no automatic replay.\r\n");
}

static void monitor_idle_hold(void)
{
    if (!demo_has_hold || motion_active || stop_latched)
        return;
    if (dxl_get_stats()->bus_fault)
    {
        stop_latched = true;
        PRINTF("SAFE STOP: motor bus fault while holding. Support the arm.\r\n");
        return;
    }
    for (unsigned i = 0; i < ARM_MOTOR_COUNT; ++i)
    {
        arm_motor_t *motor = &motors[i];
        if (arm_read_feedback(motor) != DXL_OK || motor->hardware_error ||
            motor->watchdog || motor->torque != 1u ||
            (i < ARM_AXES && abs(motor->goal - motor->position) > 40))
        {
            stop_latched = true;
            PRINTF("SAFE STOP: ID %u lost healthy hold or exceeded holding error.\r\n", motor->id);
            freeze_healthy_arm_motors();
            return;
        }
    }
}

static bool pose_command(char action, unsigned slot)
{
    taught_pose_t *pose = &poses[slot];
    if (action == 'g')
    {
        if (!pose->saved)
            return fault(0, "Teach the pose first");
        return arm_move(pose->goal, pose->measured, 500);
    }
    for (unsigned i = 0; i < ARM_AXES; ++i)
        if (motors[i].moving || abs(motors[i].position - motors[i].goal) > 40)
            return fault(motors[i].id, "Wait for a stable pose before teaching");
    for (unsigned i = 0; i < ARM_AXES; ++i)
    {
        pose->goal[i] = motors[i].goal;
        pose->measured[i] = motors[i].position;
    }
    pose->saved = true;
    PRINTF("Saved pose %u in RAM\r\n", slot);
    for (unsigned i = 0; i < ARM_AXES; ++i)
        PRINTF("ID %u goal=%d measured=%d\r\n", motors[i].id, (int)pose->goal[i], (int)pose->measured[i]);
    return true;
}

static bool near_saved_pose(unsigned slot, int32_t tolerance)
{
    for (unsigned i = 0; i < ARM_AXES; ++i)
        if (abs(motors[i].goal - verified_poses[slot].goal[i]) > ARRIVAL_COUNTS ||
            abs(motors[i].position - verified_poses[slot].goal[i]) > tolerance)
            return false;
    return true;
}

/* The corrected tabletop route has a physically observed 180-count loaded
 * lift, but its loaded return must be checked before unattended repetition. */
static bool demo_preflight(void)
{
    if (!prepare(true) || stop_latched)
        return false;
    if (!near_saved_pose(0u, 20) || !demo_alignment_confirmed ||
        abs(motors[GRIPPER].position - OPEN_COUNTS) > ARRIVAL_COUNTS ||
        motors[GRIPPER].moving)
        return fault(0u, "Start at corrected tabletop with open jaws; send Y after checking ring alignment");
    for (unsigned i = 0; i < ARM_MOTOR_COUNT; ++i)
        if (motors[i].temperature_c >=
            (i == GRIPPER ? DEMO_MAX_JAW_TEMP_C : DEMO_MAX_ARM_TEMP_C))
            return fault(motors[i].id, "Demo temperature guard reached; allow cooling");
    return true;
}

static bool demo_health(void)
{
    if (!feedback(true))
        return false;
    for (unsigned i = 0; i < ARM_MOTOR_COUNT; ++i)
        if (motors[i].temperature_c >=
            (i == GRIPPER ? DEMO_MAX_JAW_TEMP_C : DEMO_MAX_ARM_TEMP_C))
            return fault(motors[i].id, "Demo temperature guard reached; allow cooling");
    return true;
}

static bool demo_grip_and_round_trip(void)
{
    if (cancel_arm_wait() || !demo_health())
        return false;
    adaptive_grip(0);
    if (stop_latched || !adaptive_grip_detected || !demo_health() ||
        abs(motors[GRIPPER].current_raw) < 40)
        return fault(3u, "Ring contact not sustained; leave jaws holding and inspect");
    if (demo_return_verified &&
        abs(motors[GRIPPER].position - demo_grip_position) > 30)
        return fault(3u, "Grasp width differs from verified ring; inspect before lifting");
    demo_grip_position = motors[GRIPPER].position;
    int32_t lifted[ARM_AXES];
    int32_t expected[ARM_AXES] = {2062, 2226, 2326, 1509, 2050};
    for (unsigned i = 0; i < ARM_AXES; ++i)
        lifted[i] = verified_poses[0].goal[i];
    const int32_t extra = demo_extension_confirmed ? DEMO_EXTRA_COUNTS : 0;
    lifted[1] = DEMO_TOP_SHOULDER_COUNTS - extra;
    lifted[3] = DEMO_TOP_WRIST_COUNTS + extra;
    expected[1] -= extra;
    expected[3] += extra;
    if (!arm_move_profiled(lifted, expected, 300, DEMO_PROFILE_VELOCITY,
                           DEMO_PROFILE_TIMEOUT_US) || !demo_health())
        return false;
    PRINTF("DEMO: reached %s lift checkpoint. Returning.\r\n",
           extra ? "extended" : "recorded");
    if (cancel_arm_wait())
        return false;
    if (!arm_move_profiled(verified_poses[0].goal,
                           verified_poses[0].measured, 300,
                           DEMO_DESCENT_VELOCITY, DEMO_DESCENT_TIMEOUT_US) ||
        !demo_health())
        return false;
    PRINTF("DEMO: bottom encoders reached; ring support is not sensed.\r\n");
    return true;
}

static void demo_empty_extension_probe(void)
{
    if (!prepare(true) || stop_latched || !near_saved_pose(0u, 20) ||
        abs(motors[GRIPPER].position - OPEN_COUNTS) > ARRIVAL_COUNTS)
    {
        (void)fault(0u, "E requires corrected tabletop with open, empty jaws");
        return;
    }
    int32_t lifted[ARM_AXES];
    int32_t expected[ARM_AXES] = {2062, DEMO_TOP_SHOULDER_COUNTS - DEMO_EXTRA_COUNTS + 19,
                                  2326, DEMO_TOP_WRIST_COUNTS + DEMO_EXTRA_COUNTS, 2050};
    for (unsigned i = 0; i < ARM_AXES; ++i)
        lifted[i] = verified_poses[0].goal[i];
    lifted[1] = DEMO_TOP_SHOULDER_COUNTS - DEMO_EXTRA_COUNTS;
    lifted[3] = DEMO_TOP_WRIST_COUNTS + DEMO_EXTRA_COUNTS;
    demo_extension_tested = false;
    demo_extension_confirmed = false;
    demo_return_verified = false;
    demo_active = true;
    const bool reached = arm_move_profiled(lifted, expected, 300,
                                           DEMO_PROFILE_VELOCITY,
                                           DEMO_PROFILE_TIMEOUT_US);
    const bool returned = reached &&
        arm_move_profiled(verified_poses[0].goal, verified_poses[0].measured,
                          300, DEMO_DESCENT_VELOCITY, DEMO_DESCENT_TIMEOUT_US);
    demo_active = false;
    if (returned)
    {
        demo_extension_tested = true;
        PRINTF("EMPTY EXTENSION returned. Check level, clearance and height; send F only if acceptable. +90 shoulder/wrist counts are not calibrated millimeters.\r\n");
    }
}

static void demo_confirm_extension(void)
{
    if (!demo_extension_tested || !prepare(true) || stop_latched ||
        !near_saved_pose(0u, 20) ||
        abs(motors[GRIPPER].position - OPEN_COUNTS) > ARRIVAL_COUNTS)
    {
        (void)fault(0u, "F requires a completed empty E probe at tabletop");
        return;
    }
    demo_extension_confirmed = true;
    demo_return_verified = false;
    PRINTF("Extended endpoint selected. Send Y, then N for one loaded trial and B only after confirming board support.\r\n");
}

static void demo_trial(void)
{
    if (!demo_preflight())
        return;
    demo_active = true;
    demo_return_verified = false;
    const bool returned = demo_grip_and_round_trip();
    demo_active = false;
    if (returned)
        PRINTF("TRIAL RETURNED: jaw remains closed. Confirm ring fully rests on board, then send B. Send x if anything is wrong.\r\n");
}

static void demo_confirm_return(void)
{
    if (!prepare(true) || stop_latched || !near_saved_pose(0u, 20) ||
        !adaptive_grip_detected || motors[GRIPPER].position >= OPEN_COUNTS - 30)
    {
        (void)fault(0u, "B requires the trial at tabletop with the ring still gripped");
        return;
    }
    demo_active = true;
    const bool opened = jaw_move(false);
    demo_active = false;
    if (!opened)
        return;
    demo_return_verified = true;
    PRINTF("RETURN VERIFIED for this session. With ring centered, send A for repeat; x or transmitted Ctrl+C stops.\r\n");
}

/* The right placement is the same tabletop joint shape with only the base
 * turned ten degrees. This is a taught-demo approximation, not Cartesian IK.
 * Verify the empty route and one loaded round trip before auto repetition. */
static bool transfer_vertical(int side, bool lift)
{
    int32_t goal[ARM_AXES], expected[ARM_AXES];
    const int32_t extra = demo_extension_confirmed ? DEMO_EXTRA_COUNTS : 0;
    for (unsigned i = 0; i < ARM_AXES; ++i)
    {
        goal[i] = transfer_origin[i];
        expected[i] = transfer_origin[i];
    }
    goal[0] += side * TRANSFER_BASE_COUNTS;
    expected[0] += side * TRANSFER_BASE_COUNTS;
    if (lift)
    {
        goal[1] = DEMO_TOP_SHOULDER_COUNTS - extra;
        goal[3] = DEMO_TOP_WRIST_COUNTS + extra;
        expected[1] = 2226 - extra;
        expected[3] = 1509 + extra;
    }
    return arm_move_profiled(goal, expected, 300,
                             lift ? DEMO_PROFILE_VELOCITY : DEMO_DESCENT_VELOCITY,
                             lift ? DEMO_PROFILE_TIMEOUT_US : DEMO_DESCENT_TIMEOUT_US) &&
           demo_health();
}

static bool transfer_rotate(int side)
{
    int32_t goal[ARM_AXES], expected[ARM_AXES];
    for (unsigned i = 0; i < ARM_AXES; ++i)
    {
        goal[i] = motors[i].goal;
        expected[i] = motors[i].position;
    }
    goal[0] = transfer_origin[0] + side * TRANSFER_BASE_COUNTS;
    expected[0] = goal[0];
    return arm_move_profiled(goal, expected, 120, DEMO_PROFILE_VELOCITY,
                             DEMO_PROFILE_TIMEOUT_US) && demo_health();
}

static bool transfer_grip(int side)
{
    if (cancel_arm_wait() || !demo_health())
        return false;
    adaptive_grip(side);
    if (stop_latched || !adaptive_grip_detected || !demo_health() ||
        abs(motors[GRIPPER].current_raw) < 40)
        return fault(3u, "Transfer grip contact not sustained");
    if (transfer_grip_width &&
        abs(motors[GRIPPER].position - transfer_grip_width) > 30)
        return fault(3u, "Transfer grasp width changed; inspect ring placement");
    transfer_grip_width = motors[GRIPPER].position;
    return true;
}

static void transfer_empty_probe(int sign)
{
    if (transfer_stage != TRANSFER_IDLE || !prepare(true) || stop_latched ||
        !near_saved_pose(0u, 20) ||
        abs(motors[GRIPPER].position - OPEN_COUNTS) > ARRIVAL_COUNTS)
    {
        (void)fault(0u, "Z+ or Z- needs open, empty jaws at tabletop");
        return;
    }
    transfer_empty_verified = false;
    transfer_loaded_verified = false;
    transfer_sign = sign;
    for (unsigned i = 0; i < ARM_AXES; ++i)
        transfer_origin[i] = motors[i].position;
    transfer_origin_set = true;
    demo_active = true;
    const bool reached = transfer_vertical(0, true) && transfer_rotate(sign);
    demo_active = false;
    if (reached)
    {
        transfer_stage = TRANSFER_RIGHT_TOP;
        PRINTF("EMPTY TRANSFER at raised rotated pose. Confirm it moved RIGHT; send ZB to lower there, or Z0 to return without lowering.\r\n");
    }
}

static void transfer_empty_lower(void)
{
    if (transfer_stage != TRANSFER_RIGHT_TOP || !prepare(true) || stop_latched)
    {
        PRINTF("ZB requires the raised empty rotated pose from Z+ or Z-.\r\n");
        return;
    }
    demo_active = true;
    const bool reached = transfer_vertical(transfer_sign, false);
    demo_active = false;
    if (reached)
    {
        transfer_stage = TRANSFER_RIGHT_BOTTOM;
        PRINTF("EMPTY TRANSFER at right tabletop. Confirm pads clear the board and placement spot; send ZV to return and validate.\r\n");
    }
}

static void transfer_empty_return(bool from_right_bottom)
{
    if (transfer_stage != (from_right_bottom ? TRANSFER_RIGHT_BOTTOM : TRANSFER_RIGHT_TOP) ||
        !prepare(true) || stop_latched)
    {
        PRINTF("Z0 requires raised rotation; ZV requires the inspected right tabletop pose.\r\n");
        return;
    }
    demo_active = true;
    const bool returned = (!from_right_bottom || transfer_vertical(transfer_sign, true)) &&
                          transfer_rotate(0) && transfer_vertical(0, false);
    demo_active = false;
    if (returned)
    {
        transfer_stage = TRANSFER_IDLE;
        transfer_empty_verified = from_right_bottom;
        PRINTF(from_right_bottom ?
               "EMPTY RIGHT ROUTE VERIFIED for this session. Send Y, then S for a loaded round trip.\r\n" :
               "EMPTY PROBE returned. Try the opposite sign if the base moved left.\r\n");
    }
}

static void transfer_loaded_start(void)
{
    if (!transfer_empty_verified || transfer_stage != TRANSFER_IDLE || !demo_preflight())
    {
        PRINTF("S requires the verified empty right route and Y ring alignment at original tabletop.\r\n");
        return;
    }
    demo_active = true;
    const bool reached = transfer_grip(0) && transfer_vertical(0, true) &&
                         transfer_rotate(transfer_sign) &&
                         transfer_vertical(transfer_sign, false);
    demo_active = false;
    if (reached)
    {
        transfer_stage = TRANSFER_LOADED_RIGHT_BOTTOM;
        PRINTF("LOADED TRANSFER at right tabletop with jaws closed. Confirm the ring fully rests there, then send S1.\r\n");
    }
}

static void transfer_loaded_return(void)
{
    if (transfer_stage != TRANSFER_LOADED_RIGHT_BOTTOM || !prepare(true) || stop_latched)
    {
        PRINTF("S1 requires a loaded S transfer and visual confirmation that the ring rests at the right spot.\r\n");
        return;
    }
    demo_active = true;
    const bool returned = jaw_move(false) && transfer_grip(transfer_sign) &&
                          transfer_vertical(transfer_sign, true) &&
                          transfer_rotate(0) && transfer_vertical(0, false);
    demo_active = false;
    if (returned)
    {
        transfer_stage = TRANSFER_LOADED_LEFT_BOTTOM;
        PRINTF("LOADED TRANSFER back at original tabletop with jaws closed. Confirm full board support, then send S2.\r\n");
    }
}

static void transfer_loaded_finish(void)
{
    if (transfer_stage != TRANSFER_LOADED_LEFT_BOTTOM || !prepare(true) || stop_latched)
    {
        PRINTF("S2 requires a loaded S1 return and visual confirmation that the ring rests at the original spot.\r\n");
        return;
    }
    demo_active = true;
    const bool opened = jaw_move(false);
    demo_active = false;
    if (opened)
    {
        transfer_stage = TRANSFER_IDLE;
        transfer_loaded_verified = true;
        demo_return_verified = true;
        PRINTF("ONE LOADED RIGHT ROUND TRIP VERIFIED for this session. With ring centered, send A to repeat; x stops.\r\n");
    }
}

static bool transfer_full_cycle(void)
{
    return transfer_grip(0) && transfer_vertical(0, true) &&
           transfer_rotate(transfer_sign) &&
           transfer_vertical(transfer_sign, false) && jaw_move(false) &&
           transfer_grip(transfer_sign) && transfer_vertical(transfer_sign, true) &&
           transfer_rotate(0) && transfer_vertical(0, false) && jaw_move(false);
}

static void demo_repeat(void)
{
    if (!demo_return_verified || !demo_preflight())
    {
        PRINTF("Run one N trial and confirm board support with B before A.\r\n");
        return;
    }
    demo_active = true;
    unsigned long cycle = 0u;
    PRINTF("AUTO REPEAT running. Send x or ASCII Ctrl+C (ETX) to stop.\r\n");
    for (;;)
    {
        if (cancel_arm_wait() ||
            (transfer_loaded_verified ? !transfer_full_cycle() :
             (!demo_grip_and_round_trip() || !jaw_move(false))) ||
            !demo_health())
            break;
        PRINTF("AUTO REPEAT cycle %lu complete; ring released at original tabletop.\r\n", ++cycle);
        if (cancel_arm_wait())
            break;
    }
    demo_active = false;
    PRINTF("AUTO REPEAT stopped after %lu completed cycles. Read r and inspect the arm.\r\n", cycle);
}

/* New rest-to-tabletop interpolation requires an empty physical rehearsal. */
static void move_rest_to_tabletop(void)
{
    if (!prepare(true))
        return;
    if (!near_saved_pose(3u, 25) || motors[GRIPPER].position < 1080 ||
        motors[1].temperature_c >= 45u)
    {
        (void)fault(0u, "Start from taught rest with empty open jaws and a cool shoulder");
        return;
    }
    PRINTF("Rest-to-tabletop joint sweep is not yet physically verified. Keep the full path clear.\r\n");
    demo_alignment_confirmed = false;
    demo_return_verified = false;
    if (arm_move(verified_poses[0].goal, verified_poses[0].measured, 2000))
        PRINTF("TABLETOP REACHED: verify open pads are over the marked ring spot.\r\n");
}

static void lift_tabletop_ring(void)
{
    (void)fault(0u, "Lift from new tabletop pose has not been taught; do not use old s2");
    return;
    if (!prepare(true))
        return;
    if (!near_saved_pose(0u, 20) || motors[1].temperature_c >= 50u ||
        (motors[GRIPPER].goal != GRIP_COUNTS && !adaptive_grip_detected) ||
        motors[GRIPPER].position < 940 || motors[GRIPPER].position >
        (adaptive_grip_detected ? 1100 : 1000) ||
        abs(motors[GRIPPER].current_raw) < 40)
    {
        (void)fault(0u, "At tabletop, close on the ring with c or C and visually confirm both pads before U");
        return;
    }
    motion_step_counts = 1u;
    const bool reached = arm_move(verified_poses[2].goal,
                                  verified_poses[2].measured, 500);
    motion_step_counts = MAX_FRAME_STEP_COUNTS;
    if (reached)
        PRINTF("TABLETOP LIFTED: holding near the tested 100 mm pose. Verify ring retention.\r\n");
}

static void lower_tabletop_ring(void)
{
    (void)fault(0u, "Return to new tabletop pose has not been taught; do not use old s2");
    return;
    if (!prepare(true))
        return;
    if (!near_saved_pose(2u, 25))
    {
        (void)fault(0u, "Start tabletop descent from the tested lifted pose");
        return;
    }
    motion_step_counts = 1u;
    const bool reached = arm_move(verified_poses[0].goal,
                                  verified_poses[0].measured, 500);
    motion_step_counts = MAX_FRAME_STEP_COUNTS;
    if (reached)
        PRINTF("TABLETOP RETURNED: confirm ring rests on the board before opening the jaws with o.\r\n");
}

static void tabletop_lift_cycle(void)
{
    (void)fault(0u, "Legacy tabletop lift cycle disabled after new s0 teaching");
    return;
    if (!prepare(true))
        return;
    if (abs(motors[1].goal - TABLETOP_SHOULDER_COUNTS) > ARRIVAL_COUNTS ||
        abs(motors[3].goal - TABLETOP_WRIST_COUNTS) > ARRIVAL_COUNTS ||
        abs(motors[5].position - OPEN_COUNTS) > ARRIVAL_COUNTS || motors[1].temperature_c >= 50u)
    {
        (void)fault(0u, "Place the open-jaw arm at the tested tabletop pickup pose first");
        return;
    }
    if (!jaw_move(true))
        return;

    int32_t lifted[ARM_AXES], expected[ARM_AXES];
    for (unsigned i = 0; i < ARM_AXES; ++i)
    {
        lifted[i] = motors[i].goal;
        expected[i] = motors[i].position;
    }
    lifted[1] = TABLETOP_LIFT_SHOULDER_COUNTS;
    expected[1] = TABLETOP_LIFT_SHOULDER_COUNTS;
    lifted[3] = TABLETOP_LIFT_WRIST_COUNTS;
    expected[3] = TABLETOP_LIFT_WRIST_COUNTS;
    if (!arm_move(lifted, expected, 500))
        return;
    PRINTF("Lift target reached. Lowering along the same smooth path.\r\n");

    int32_t pickup[ARM_AXES], pickup_expected[ARM_AXES];
    for (unsigned i = 0; i < ARM_AXES; ++i)
    {
        pickup[i] = lifted[i];
        pickup_expected[i] = motors[i].position;
    }
    pickup[1] = TABLETOP_SHOULDER_COUNTS;
    pickup_expected[1] = TABLETOP_SHOULDER_COUNTS;
    pickup[3] = TABLETOP_WRIST_COUNTS;
    pickup_expected[3] = TABLETOP_WRIST_COUNTS;
    if (!arm_move(pickup, pickup_expected, 500))
        return;
    if (jaw_move(false))
        PRINTF("Single-command tabletop lift cycle complete.\r\n");
}

static void move_saved_resting_pose(void)
{
    (void)fault(0u, "R return route disabled after limit contact; teach and rehearse new waypoints before motion");
}

static void move_rest_to_left_post_pregrip(void)
{
    if (!prepare(true))
        return;
    const int32_t *rest = verified_poses[3].goal;
    for (unsigned i = 0; i < ARM_AXES; ++i)
        if (abs(motors[i].goal - rest[i]) > ARRIVAL_COUNTS ||
            abs(motors[i].position - rest[i]) > 25)
        {
            (void)fault(motors[i].id, "Start continuous pregrip route from the taught rest pose");
            return;
        }
    if (motors[GRIPPER].position < 1080 || motors[1].temperature_c >= 45u)
    {
        (void)fault(0u, "Open the empty jaws and check shoulder temperature before pregrip route");
        return;
    }
    if (arm_move(left_post_pregrip_goal, left_post_pregrip_measured,
                 MAX_ROUTE_DELTA_COUNTS))
        PRINTF("Continuous rest-to-left-post-pregrip route settled. Verify physical alignment.\r\n");
}

static void coordinated_jog(const char *arguments)
{
    int32_t delta[ARM_AXES];
    char *end;
    for (unsigned i = 0; i < ARM_AXES; ++i)
    {
        if (*arguments != ' ')
            goto invalid;
        const long value = strtol(arguments, &end, 10);
        if (end == arguments || value < -90 || value > 90)
            goto invalid;
        delta[i] = (int32_t)value;
        arguments = end;
    }
    if (*arguments)
        goto invalid;
    if (prepare(true))
    {
        int32_t goals[ARM_AXES], expected[ARM_AXES];
        for (unsigned i = 0; i < ARM_AXES; ++i)
        {
            goals[i] = motors[i].goal + delta[i];
            expected[i] = motors[i].position + delta[i];
        }
        if (arm_move(goals, expected, 500))
            PRINTF("Coordinated jog settled\r\n");
    }
    return;

invalid:
    PRINTF("Use m d11 d12 d13 d1 d2, with signed encoder counts\r\n");
}

static void process(const char *line)
{
    if (line[0] == 'x' && !line[1])
    {
        transfer_loaded_verified = false;
        transfer_empty_verified = false;
        transfer_stage = TRANSFER_IDLE;
        transfer_origin_set = false;
        demo_return_verified = false;
        stop_latched = true;
        freeze_healthy_arm_motors();
        return;
    }
    if (line[0] == 'K' && !line[1])
    {
        acknowledge_safe_stop();
        return;
    }
    if (stop_latched && !(line[0] == 'r' || line[0] == 'd' ||
                          line[0] == 'V' ||
                          line[0] == 'f' || line[0] == 'z'))
    {
        PRINTF("SAFE STOP latched: inspect/support the arm, then send K after the fault clears.\r\n");
        return;
    }
    if (line[0] == 'T' && !line[1])
    {
        move_rest_to_tabletop();
        return;
    }
    if (line[0] == 'Z' && (line[1] == '+' || line[1] == '-') && !line[2])
    {
        transfer_empty_probe(line[1] == '+' ? 1 : -1);
        return;
    }
    if (line[0] == 'Z' && line[1] == '0' && !line[2])
    {
        transfer_empty_return(false);
        return;
    }
    if (line[0] == 'Z' && line[1] == 'B' && !line[2])
    {
        transfer_empty_lower();
        return;
    }
    if (line[0] == 'Z' && line[1] == 'V' && !line[2])
    {
        transfer_empty_return(true);
        return;
    }
    if (line[0] == 'S' && !line[1])
    {
        transfer_loaded_start();
        return;
    }
    if (line[0] == 'S' && line[1] == '1' && !line[2])
    {
        transfer_loaded_return();
        return;
    }
    if (line[0] == 'S' && line[1] == '2' && !line[2])
    {
        transfer_loaded_finish();
        return;
    }
    if (line[0] == 'J' && !line[1])
    {
        set_tabletop_shoulder_p(1800u);
        return;
    }
    if (line[0] == 'I' && !line[1])
    {
        set_tabletop_shoulder_p(2240u);
        return;
    }
    if (line[0] == 'Y' && !line[1])
    {
        if (prepare(true) && near_saved_pose(0u, 20) &&
            abs(motors[GRIPPER].position - OPEN_COUNTS) <= ARRIVAL_COUNTS)
        {
            demo_alignment_confirmed = true;
            PRINTF("Ring alignment confirmed. Send N for one trial lift and return.\r\n");
        }
        else
            PRINTF("Y requires the corrected tabletop pose with open jaws.\r\n");
        return;
    }
    if (line[0] == 'N' && !line[1])
    {
        demo_trial();
        return;
    }
    if (line[0] == 'E' && !line[1])
    {
        demo_empty_extension_probe();
        return;
    }
    if (line[0] == 'F' && !line[1])
    {
        demo_confirm_extension();
        return;
    }
    if (line[0] == 'B' && !line[1])
    {
        demo_confirm_return();
        return;
    }
    if (line[0] == 'A' && !line[1])
    {
        demo_repeat();
        return;
    }
    if (line[0] == 'U' && !line[1])
    {
        lift_tabletop_ring();
        return;
    }
    if (line[0] == 'D' && !line[1])
    {
        lower_tabletop_ring();
        return;
    }
    if (line[0] == 'P' && !line[1])
    {
        move_rest_to_left_post_pregrip();
        return;
    }
    if (line[0] == 'W' && !line[1])
    {
        stage_wrist_holding_gain();
        return;
    }
    if (line[0] == 'H' && line[1] == ' ' && line[2] == '1' && !line[3])
    {
        rehold_axis_at_feedback(1u);
        return;
    }
    if (line[0] == 'z' && !line[1])
    {
        release_hold_for_teaching();
        return;
    }
    if (line[0] == 'L' && !line[1])
    {
        (void)load_verified_tabletop_poses();
        return;
    }
    if (line[0] == 'r' && !line[1])
    {
        report();
        return;
    }
    if (line[0] == 'd' && !line[1])
    {
        report_lift_load();
        return;
    }
    if (line[0] == 'V' && !line[1])
    {
        report_descent_trace();
        return;
    }
    if (line[0] == 'f' && !line[1])
    {
        report_shoulder_fault();
        return;
    }
    if (line[0] == 'p' && !line[1])
    {
        set_test_lift_gains();
        return;
    }
    if (line[0] == 'v' && !line[1])
    {
        tabletop_lift_cycle();
        return;
    }
    if (line[0] == 'R' && !line[1])
    {
        move_saved_resting_pose();
        return;
    }
    if (line[0] == 'a' && !line[1])
    {
        restore_high_position_gains();
        return;
    }
    if (line[0] == 'b' && !line[1])
    {
        set_moderate_hold_settings();
        return;
    }
    if (line[0] == 't' && !line[1])
    {
        test_shoulder_gain();
        return;
    }
    if (line[0] == 'u' && !line[1])
    {
        test_shoulder_output();
        return;
    }
    if (line[0] == 'w' && !line[1])
    {
        set_recovery_shoulder_settings(false);
        return;
    }
    if (line[0] == 'w' && line[1] == ' ' && line[2] == '7' && line[3] == '0' && line[4] == '0' && !line[5])
    {
        set_recovery_shoulder_settings(true);
        return;
    }
    if (line[0] == 'q' && !line[1])
    {
        set_grip_test_shoulder_settings();
        return;
    }
    if (line[0] == 'k' && line[1] == ' ')
    {
        char *end;
        const long id = strtol(line + 2, &end, 10);
        if (end != line + 2 && !*end && id > 0 && id <= 253)
            stage_other_motor_gain((uint8_t)id);
        return;
    }
    if (line[0] == 'h' && !line[1])
    {
        PRINTF("Support the arm and clear the jaws. Type y to enable holding torque: ");
        int confirmation;
        do
        {
            confirmation = GETCHAR();
        } while (confirmation == '\r' || confirmation == '\n');
        if (confirmation == 'y' && establish_hold())
            PRINTF("\r\nAll motors holding.\r\n");
        return;
    }
    if ((line[0] == 's' || line[0] == 'g') && line[1] >= '0' && line[1] <= '3' && !line[2])
    {
        if (prepare(true) && pose_command(line[0], (unsigned)(line[1] - '0')))
            PRINTF("OK\r\n");
        return;
    }
    if ((line[0] == 'o' || line[0] == 'c') && !line[1])
    {
        if (prepare(true))
            (void)jaw_move(line[0] == 'c');
        return;
    }
    if (line[0] == 'C' && !line[1])
    {
        adaptive_grip(0);
        return;
    }
    if (line[0] == 'c' && line[1] == '8' && line[2] == '0' && line[3] == '0' && !line[4])
    {
        if (prepare(true))
            measure_grip(true);
        return;
    }
    if (line[0] == 'c' && line[1] == 't' && !line[2])
    {
        if (prepare(true))
            measure_grip(false);
        return;
    }
    if (line[0] == 'm' && line[1] == ' ')
    {
        coordinated_jog(line + 1);
        return;
    }
    if (line[0] == 'j' && line[1] == ' ')
    {
        char *end;
        const long id = strtol(line + 2, &end, 10);
        char *delta_start = end;
        const long delta = strtol(delta_start, &end, 10);
        for (unsigned i = 0; i < ARM_AXES; ++i)
        {
            if (id != arm_motor_ids[i] || end == delta_start || *end || delta < -90 || delta > 90 || delta == 0)
                continue;
            if (!prepare(true))
                return;
            int32_t goal[ARM_AXES], expected[ARM_AXES];
            for (unsigned axis = 0; axis < ARM_AXES; ++axis)
            {
                goal[axis] = motors[axis].goal;
                expected[axis] = motors[axis].position;
            }
            goal[i] += (int32_t)delta;
            expected[i] += (int32_t)delta;
            const int32_t start = motors[i].position;
            if (arm_move(goal, expected, 500))
            {
                const int32_t movement = motors[i].position - start;
                if ((delta > 0 && movement <= 0) || (delta < 0 && movement >= 0))
                    (void)fault(motors[i].id, "Encoder did not move in the requested direction");
                else
                    PRINTF("Jog ID %ld actual=%d\r\n", id, (int)motors[i].position);
            }
            return;
        }
    }
    PRINTF("r read | d diagnostics | V last descent trace | L load new s0/rest s3 (no motion) | U/D/v disabled pending new lift route | h hold | j ID signed-counts | m d11 d12 d13 d1 d2 | s0..s3 save | g0..g3 go | o open | c fixed close | C adaptive close | c800 capture grip | ct measure close\r\n");
    PRINTF("T: rest to corrected tabletop. E: empty +90-count extension probe. F: confirm clear extension. Y: confirm centered ring. N: one grip/lift/return trial (jaw stays closed). B: confirm ring rests on board and open. A: repeat continuously.\r\n");
    PRINTF("Z+ / Z-: empty lift then rotate base 10 degrees. Z0: return from raised probe. ZB: lower at right spot. ZV: confirm clear spot and return empty. S: loaded transfer to right. S1: confirm right support, regrip and return. S2: confirm original support and release. A then repeats full transfer.\r\n");
    PRINTF("J: stage ID 12 P=1800 at supported tabletop with empty jaws; I: restore P=2240. Test an empty E after either change.\r\n");
    PRINTF("During motion: send x or ASCII Ctrl+C (ETX) to latch safe stop. K clears a healthy stop; no automatic replay.\r\n");
    PRINTF("t runs the supported empty-jaw shoulder gain test.\r\n");
    PRINTF("k ID stages the supported empty-jaw gain test on another motor.\r\n");
    PRINTF("u stages the supported empty-jaw shoulder PWM cap and P gain test.\r\n");
    PRINTF("w applies shoulder recovery settings with ID 12 torque off.\r\n");
    PRINTF("w 700 sets the shoulder Goal PWM cap with ID 12 torque off.\r\n");
    PRINTF("a restores the recorded high position P gains with all torque off.\r\n");
    PRINTF("b sets P=[1600,1800,1600,2200,1000,1000] and Goal PWM=885 on all six, with torque off.\r\n");
    PRINTF("W stages wrist ID 1 P from 1000 to 2200, then to 3000 on a second run; supported empty arm only.\r\n");
    PRINTF("P runs one continuous, guarded joint route from taught rest to left-post pregrip with empty open jaws.\r\n");
    PRINTF("z disables torque on all six for supported hand teaching.\r\n");
    PRINTF("H 1 reholds wrist ID 1 at its current encoder when stationary (support arm).\r\n");
    PRINTF("q stages shoulder settings for a supported tabletop grip test.\r\n");
    PRINTF("f reads shoulder hardware fault details.\r\n");
}

void arm_d1_console(void)
{
    PRINTF("\r\nFRDM SDD tabletop demo\r\n");
    process("?");
    dxl_clear_bus_fault();
    guarded_startup_at_rest();
    PRINTF("STARTUP: read r. At rest, send T for tabletop; then Y, N, B, A.\r\n");
    char line[32] = {0};
    unsigned length = 0;
    bool overflow = false;
    uint32_t last_monitor = dxl_port_now();
    uint32_t last_startup = dxl_port_now();
    LPUART_Type *const console = (LPUART_Type *)BOARD_DEBUG_UART_BASEADDR;
    for (;;)
    {
        if (!demo_has_hold && !stop_latched &&
            dxl_port_elapsed_us(last_startup) >= 3000000u)
        {
            last_startup = dxl_port_now();
            dxl_clear_bus_fault();
            guarded_startup_at_rest();
        }
        if (dxl_port_elapsed_us(last_monitor) >= 250000u)
        {
            monitor_idle_hold();
            last_monitor = dxl_port_now();
        }
        if ((LPUART_GetStatusFlags(console) & kLPUART_RxDataRegFullFlag) == 0u)
            continue;
        const int key = LPUART_ReadByte(console);
        if (key == 3)
        {
            process("x");
            overflow = false;
            length = 0;
            continue;
        }
        if (key == '\r' || key == '\n')
        {
            if (overflow)
                PRINTF("Command too long.\r\n");
            else if (length)
            {
                line[length] = '\0';
                PRINTF("\r\n");
                process(line);
            }
            overflow = false;
            length = 0;
        }
        else if ((key == 8 || key == 127) && length && !overflow)
        {
            --length;
            PRINTF("\b \b");
        }
        else if (key >= 32 && key < 127 && !overflow)
        {
            if (length + 1 >= sizeof(line))
                overflow = true;
            else
            {
                line[length++] = (char)key;
                PRINTF("%c", key);
            }
        }
    }
}
