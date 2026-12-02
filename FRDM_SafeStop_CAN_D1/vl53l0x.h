/*
 * vl53l0x.h  -  small VL53L0X driver in plain C
 *
 * WHERE THIS COMES FROM
 *   Ported line-by-line from Pololu's vl53l0x-arduino library (MIT licence,
 *   github.com/pololu/vl53l0x-arduino, VL53L0X.cpp). Pololu's code is itself a
 *   condensed version of ST's official VL53L0X API (STSW-IMG005, user manual
 *   UM2039). The ST API is ~15k lines; this is ~400 and does the same init.
 *   The ST API / UM2039 are NOT in our 02_Datasheets folder; the register-level
 *   init sequence is undocumented by ST outside that API, which is why we copy it
 *   rather than derive it from DS11555.
 *
 *   What changed from Pololu: C instead of C++, and the Arduino "Wire" calls are
 *   replaced by three platform functions YOU provide (see bottom of this file).
 *   That way the same driver runs on the brain board, a test board, anywhere.
 *
 * Copyright (c) 2017-2022 Pololu Corporation (original); MIT licence - see the
 * LICENSE text at the bottom of vl53l0x.c.
 */
#ifndef VL53L0X_H
#define VL53L0X_H

#include <stdint.h>
#include <stdbool.h>

/* Default 7-bit I2C address. DS11555 sec 3.3/Fig.14 says "0x52" - that is the
 * 8-bit form (0x29 << 1). The NXP LPI2C driver wants the 7-bit form: 0x29. */
#define VL53L0X_ADDR_DEFAULT 0x29U

typedef enum
{
    VL53L0X_VCSEL_PRE_RANGE   = 0,
    VL53L0X_VCSEL_FINAL_RANGE = 1
} vl53l0x_vcsel_t;

typedef struct
{
    uint8_t addr;               /* 7-bit I2C address */
    uint16_t io_timeout_ms;     /* 0 = wait forever */
    bool did_timeout;
    int i2c_errors;             /* counts failed I2C transfers (should stay 0) */
    uint8_t stop_variable;      /* read during init, needed to start ranging */
    uint32_t timing_budget_us;
} vl53l0x_t;

/* One full ranging result, decoded the same way ST's API does in
 * VL53L0X_GetRangingMeasurementData() (12 bytes from register 0x14). */
typedef struct
{
    uint16_t range_mm;          /* 8190/8191 usually means "nothing seen" */
    uint8_t  device_status;     /* internal status, 11 = range valid */
    uint16_t signal_kcps;       /* return signal rate, kilo-counts/s: how much light came back */
    uint16_t ambient_kcps;      /* ambient IR, kilo-counts/s */
    uint16_t spad_x256;         /* effective SPADs used, x256 (8.8 fixed point) */
} vl53l0x_result_t;

/* --- driver API --- */
void     vl53l0x_setup(vl53l0x_t *dev, uint8_t addr7, uint16_t timeout_ms);
bool     vl53l0x_init(vl53l0x_t *dev, bool io_2v8);
uint8_t  vl53l0x_read_model_id(vl53l0x_t *dev);          /* expect 0xEE (DS11555 Table 5) */
void     vl53l0x_set_address(vl53l0x_t *dev, uint8_t new_addr7);
bool     vl53l0x_set_signal_rate_limit(vl53l0x_t *dev, uint16_t limit_mcps_x100);
bool     vl53l0x_set_timing_budget(vl53l0x_t *dev, uint32_t budget_us);
uint32_t vl53l0x_get_timing_budget(vl53l0x_t *dev);
bool     vl53l0x_set_vcsel_period(vl53l0x_t *dev, vl53l0x_vcsel_t type, uint8_t period_pclks);
uint8_t  vl53l0x_get_vcsel_period(vl53l0x_t *dev, vl53l0x_vcsel_t type);
void     vl53l0x_start_continuous(vl53l0x_t *dev, uint32_t period_ms);
void     vl53l0x_stop_continuous(vl53l0x_t *dev);
/* Waits for the next result (continuous mode) and fills *out. false = timeout. */
bool     vl53l0x_read_result(vl53l0x_t *dev, vl53l0x_result_t *out);
/* Non-blocking: true if a new result is ready (lets a real control loop poll). */
bool     vl53l0x_data_ready(vl53l0x_t *dev);

/* --- platform functions: implement these for your board ---
 * Return 0 on success, non-zero on I2C error. */
int      vl53l0x_plat_write(uint8_t addr7, uint8_t reg, const uint8_t *data, uint8_t len);
int      vl53l0x_plat_read(uint8_t addr7, uint8_t reg, uint8_t *data, uint8_t len);
uint32_t vl53l0x_plat_millis(void);

#endif
