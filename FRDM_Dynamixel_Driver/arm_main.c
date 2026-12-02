#include "app.h"
#include "board.h"
#include "fsl_debug_console.h"
#include "fsl_lpflexcomm.h"
#include "arm_bench.h"
#include "dxl_port.h"

#ifdef PLEXUS_ARM_D1
void arm_d1_console(void);
#else
static bool report_arm(void)
{
    bool complete = true;
    for (unsigned i = 0; i < ARM_MOTOR_COUNT; ++i)
    {
        arm_motor_t motor;
        dxl_result_t result = arm_read_motor(arm_motor_ids[i], &motor);
        if (result != DXL_OK)
        {
            PRINTF("ID %u: %s\r\n", arm_motor_ids[i], dxl_result_str(result));
            complete = false;
            continue;
        }
        PRINTF("ID %u model=%u mode=%u drive=%u pos=%d goal=%d torque=%u error=%u watchdog=%u v=%u a=%u\r\n",
               motor.id, motor.model, motor.operating_mode, motor.drive_mode,
               (int)motor.position, (int)motor.goal, motor.torque, motor.hardware_error,
               motor.watchdog, (unsigned)motor.profile_velocity, (unsigned)motor.profile_acceleration);
    }
    return complete;
}
#endif

int main(void)
{
    BOARD_InitHardware();
    LP_FLEXCOMM_Init(2u, LP_FLEXCOMM_PERIPH_LPI2CAndLPUART);
    if (!dxl_port_init(1000000u))
    {
        PRINTF("DYNAMIXEL UART initialization failed\r\n");
        for (;;) {}
    }
    dxl_init();
#ifdef PLEXUS_ARM_D1
    arm_d1_console();
#else
    PRINTF("\r\nPlexus FRDM-MCXN947 arm diagnostics\r\n");
#ifdef PLEXUS_ARM_JOG
    bool jog_ready = false;
    bool jog_fault = false;
    PRINTF("r: read motors; + or -: request one base jog after a successful read\r\n");
#else
    PRINTF("Read-only build. r: read motors\r\n");
#endif
    (void)report_arm();
    for (;;)
    {
        int key = GETCHAR();
        if (key == 'r')
        {
#ifdef PLEXUS_ARM_JOG
            jog_ready = report_arm();
#else
            (void)report_arm();
#endif
        }
#ifdef PLEXUS_ARM_JOG
        else if ((key == '+' || key == '-') && jog_ready && !jog_fault)
        {
            jog_ready = false;
            PRINTF("Confirm empty gripper and clear base swing. Type y for one jog.\r\n");
            if (GETCHAR() != 'y')
                continue;
            arm_motor_t final;
            arm_fault_t fault;
            int32_t delta = key == '+' ? ARM_BASE_JOG_TICKS : -ARM_BASE_JOG_TICKS;
            if (arm_jog_base(delta, &final, &fault))
            {
                PRINTF("Base arrived: goal=%d pos=%d\r\n", (int)final.goal, (int)final.position);
            }
            else
            {
                jog_fault = true;
                PRINTF("Jog stopped on ID %u: %s. Support the arm and inspect.\r\n", fault.id, fault.reason);
            }
        }
#endif
    }
#endif
}
