/*
 * can_d1.c - tiny CAN-FD link for D1 (12/02). See can_d1.h for the frames.
 *
 * Built from Reece's tested Node B code (CAN from Reece/flexcan_interrupt_transfer.c,
 * 11/11) with two changes:
 *   1. The CAN clock. Reece's project ran the CPU from PLL1 at 100 MHz and gave
 *      FlexCAN PLL1/2 = 50 MHz. Our project runs from PLL0 at 150 MHz
 *      (clock_config.c, BOARD_BootClockPLL150M), so we give FlexCAN
 *      PLL0/3 = 50 MHz. Same 50 MHz as Reece = same bit timing he proved.
 *   2. Pin mux + clock are done here, so hardware_init.c and pin_mux.c of the
 *      Safe Stop project stay untouched.
 */
#include <string.h>
#include "fsl_common.h"
#include "fsl_clock.h"
#include "fsl_port.h"
#include "fsl_flexcan.h"
#include "fsl_debug_console.h"
#include "can_d1.h"

#define CAN_BASE CAN0
#define RX_MB    0u
#define TX_MB    1u

static bool s_txBusy;

static void can_pins(void)
{
    /* Same settings as Reece's pin_mux.c for P1_10 / P1_11 */
    const port_pin_config_t cfg = {kPORT_PullDisable,      kPORT_LowPullResistor,   kPORT_FastSlewRate,
                                   kPORT_PassiveFilterDisable, kPORT_OpenDrainDisable, kPORT_LowDriveStrength,
                                   kPORT_MuxAlt11,         kPORT_InputBufferEnable, kPORT_InputNormal,
                                   kPORT_UnlockRegister};
    CLOCK_EnableClock(kCLOCK_Port1);
    PORT_SetPinConfig(PORT1, 10u, &cfg); /* CAN0_TXD */
    PORT_SetPinConfig(PORT1, 11u, &cfg); /* CAN0_RXD */
}

void can_d1_init(uint32_t rx_id)
{
    flexcan_config_t cfg;
    flexcan_timing_config_t timing;
    flexcan_rx_mb_config_t rxCfg;

    can_pins();

    /* CAN protocol clock: PLL0 (150 MHz) / 3 = 50 MHz */
    CLOCK_SetClkDiv(kCLOCK_DivFlexcan0Clk, 3u);
    CLOCK_AttachClk(kPLL0_to_FLEXCAN0);
    uint32_t clk = CLOCK_GetFlexcanClkFreq(0u);
    PRINTF("[CAN] CAN0 clock = %u Hz (expect 50000000), %u bit/s, FD frames, no bit-rate switch\r\n", clk,
           CAN_D1_BITRATE);

    FLEXCAN_GetDefaultConfig(&cfg);
    cfg.bitRate   = CAN_D1_BITRATE;
    cfg.bitRateFD = CAN_D1_BITRATE; /* BRS off -> must equal bitRate (Reece's 11/11 assert fix) */

    (void)memset(&timing, 0, sizeof(timing));
    if (FLEXCAN_FDCalculateImprovedTimingValues(CAN_BASE, cfg.bitRate, cfg.bitRateFD, clk, &timing))
    {
        (void)memcpy(&cfg.timingConfig, &timing, sizeof(timing));
    }
    else
    {
        PRINTF("[CAN] WARNING: no improved timing found, using defaults\r\n");
    }

    FLEXCAN_FDInit(CAN_BASE, &cfg, clk, kFLEXCAN_64BperMB, false);

    /* Receive mailbox: accept exactly one ID (mask = all 11 bits must match) */
    FLEXCAN_SetRxMbGlobalMask(CAN_BASE, FLEXCAN_RX_MB_STD_MASK(0x7FFu, 0, 0));
    rxCfg.id     = FLEXCAN_ID_STD(rx_id);
    rxCfg.format = kFLEXCAN_FrameFormatStandard;
    rxCfg.type   = kFLEXCAN_FrameTypeData;
    FLEXCAN_SetFDRxMbConfig(CAN_BASE, RX_MB, &rxCfg, true);

    FLEXCAN_SetFDTxMbConfig(CAN_BASE, TX_MB, true);
    s_txBusy = false;
    PRINTF("[CAN] started, listening for ID 0x%03x\r\n", rx_id);
}

bool can_d1_send8(uint32_t id, const uint8_t data[8])
{
    flexcan_fd_frame_t f;

    if (s_txBusy)
    {
        if (FLEXCAN_GetMbStatusFlags(CAN_BASE, 1u << TX_MB) == 0u)
        {
            return false; /* last frame still waiting for an ACK from the other board */
        }
        FLEXCAN_ClearMbStatusFlags(CAN_BASE, 1u << TX_MB);
        s_txBusy = false;
    }

    (void)memset(&f, 0, sizeof(f));
    f.id     = FLEXCAN_ID_STD(id);
    f.format = (uint8_t)kFLEXCAN_FrameFormatStandard;
    f.type   = (uint8_t)kFLEXCAN_FrameTypeData;
    f.length = 8u; /* DLC 8 = 8 bytes */
    f.edl    = 1u; /* CAN-FD frame */
    f.brs    = 0u; /* no bit-rate switch */
    f.dataByte0 = data[0];
    f.dataByte1 = data[1];
    f.dataByte2 = data[2];
    f.dataByte3 = data[3];
    f.dataByte4 = data[4];
    f.dataByte5 = data[5];
    f.dataByte6 = data[6];
    f.dataByte7 = data[7];

    if (FLEXCAN_WriteFDTxMb(CAN_BASE, TX_MB, &f) != kStatus_Success)
    {
        return false;
    }
    s_txBusy = true;
    return true;
}

bool can_d1_receive8(uint8_t data[8])
{
    flexcan_fd_frame_t f;

    if (FLEXCAN_GetMbStatusFlags(CAN_BASE, 1u << RX_MB) == 0u)
    {
        return false;
    }
    status_t s = FLEXCAN_ReadFDRxMb(CAN_BASE, RX_MB, &f);
    FLEXCAN_ClearMbStatusFlags(CAN_BASE, 1u << RX_MB);
    if ((s != kStatus_Success) && (s != kStatus_FLEXCAN_RxOverflow))
    {
        return false;
    }
    data[0] = f.dataByte0;
    data[1] = f.dataByte1;
    data[2] = f.dataByte2;
    data[3] = f.dataByte3;
    data[4] = f.dataByte4;
    data[5] = f.dataByte5;
    data[6] = f.dataByte6;
    data[7] = f.dataByte7;
    return true;
}

void can_d1_errors(uint8_t *tec, uint8_t *rec, uint8_t *state)
{
    FLEXCAN_GetBusErrCount(CAN_BASE, tec, rec);
    *state = (uint8_t)((CAN_BASE->ESR1 & CAN_ESR1_FLTCONF_MASK) >> CAN_ESR1_FLTCONF_SHIFT);
}
