/**
  ******************************************************************************
  * @file    tps55288.h
  * @brief   Minimal I2C driver for the TI TPS55288(-Q1) buck-boost converter.
  *
  *          Intended use: set USB-C VBUS voltage / current limit from an
  *          STM32 PD source (UCPD + X-CUBE-TCPP) for variable-PDO operation
  *          up to 20 V / 100 W.
  *
  *          Datasheet reference: SLVSFQ7A (TPS55288-Q1), section 7.6.
  ******************************************************************************
  */

#ifndef TPS55288_H
#define TPS55288_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32g0xx_hal.h"   /* adjust if your HAL header path differs        */
#include <stdint.h>

/* Blocking delay used inside the driver (the OutputEnable OCP settle).
 * Resolved by the PREPROCESSOR at build time, so the final binary contains
 * only one delay call -- no runtime switch, no overhead.
 *
 *   #ifndef TPS55288_DELAY_MS     -> only define a default if nobody already
 *                                    provided their own delay macro (escape hatch,
 *                                    also avoids a redefinition warning).
 *   #ifdef  TPS55288_USE_OSDELAY  -> if that symbol is defined (e.g. via
 *                                    CMakeLists), use the cooperative RTOS osDelay;
 *                                    otherwise fall back to the blocking HAL_Delay. */
#ifndef TPS55288_DELAY_MS
  #ifdef TPS55288_USE_OSDELAY
    #include "cmsis_os.h"
    #define TPS55288_DELAY_MS(ms)   osDelay(ms)    /* RTOS: yields the CPU       */
  #else
    #define TPS55288_DELAY_MS(ms)   HAL_Delay(ms)  /* busy-wait, works pre-RTOS  */
  #endif
#endif

/* 
 * BOARD-SPECIFIC CONFIG  ->  ADJUST THESE TO YOUR HARDWARE
 *  */

/* 7-bit I2C slave address: 0x74 or 0x75, selected by the MODE-pin resistor.  */
#define TPS55288_ADDR_DEFAULT      0x74u

/* VBUS current-sense resistor on ISP/ISN, in milliohm.
 *   Current limit [A] = (VISP-VISN target [mV]) / Rsense.
 *   10 mOhm with a 50 mV target  ->  5 A.                                     */
#define TPS55288_RSENSE_MOHM       10u


/* Internal feedback ratio (VOUT_FS / INTFB).  Vout = Vref / ratio.
 *   INTFB = 11b -> 0.0564 -> up to ~20 V, ~20 mV steps  (THIS DRIVER ASSUMES 11b)
 *   INTFB = 10b -> 0.0752 -> up to ~15 V
 *   INTFB = 01b -> 0.1128 -> up to ~10 V
 *   INTFB = 00b -> 0.2256 -> up to ~5  V
 * 0.0564 expressed as the fraction 564/10000.                                 */
#define TPS55288_FB_RATIO_NUM      564u
#define TPS55288_FB_RATIO_DEN      10000u
#define TPS55288_VOUT_FS_VALUE     0x03u   /* FB=internal, INTFB=11b           */

#define TPS55288_VOUT_MIN_MV       800u    /* ~0.8 V at REF=0 with INTFB=11b   */
#define TPS55288_VOUT_MAX_MV       21000u
#define TPS55288_VOUT_INIT_MV      5000u   /* preloaded before output enable   */

#define TPS55288_I2C_TIMEOUT       50u     /* ms                               */


/* 
 * REGISTER MAP
 */
#define TPS55288_REG_REF_LSB       0x00u
#define TPS55288_REG_REF_MSB       0x01u
#define TPS55288_REG_IOUT_LIMIT    0x02u
#define TPS55288_REG_VOUT_SR       0x03u
#define TPS55288_REG_VOUT_FS       0x04u
#define TPS55288_REG_CDC           0x05u
#define TPS55288_REG_MODE          0x06u
#define TPS55288_REG_STATUS        0x07u

/* STATUS (0x07) bits */
#define TPS55288_STATUS_SCP        0x80u   /* short circuit                    */
#define TPS55288_STATUS_OCP        0x40u   /* over current                     */
#define TPS55288_STATUS_OVP        0x20u   /* over voltage                     */
#define TPS55288_STATUS_MODE_MASK  0x03u   /* 00 boost,01 buck,10 buck-boost   */

/* 
 * HANDLE + API
 */
typedef struct {
    I2C_HandleTypeDef *hi2c;
    uint8_t            addr7;   /* 7-bit address                              */
} TPS55288_Handle_t;

/*
typedef enum {
    HAL_OK      = 0x00U,
    HAL_ERROR   = 0x01U,
    HAL_BUSY    = 0x02U,
    HAL_TIMEOUT = 0x03U
} HAL_StatusTypeDef;
*/

HAL_StatusTypeDef TPS55288_Init(TPS55288_Handle_t *dev,
                                I2C_HandleTypeDef *hi2c, uint8_t addr7);
HAL_StatusTypeDef TPS55288_SetVoltage_mV(TPS55288_Handle_t *dev, uint16_t vout_mV);
HAL_StatusTypeDef TPS55288_SetCurrentLimit_mA(TPS55288_Handle_t *dev, uint16_t ilim_mA);
HAL_StatusTypeDef TPS55288_OutputEnable(TPS55288_Handle_t *dev, uint8_t enable);
HAL_StatusTypeDef TPS55288_ReadStatus(TPS55288_Handle_t *dev, uint8_t *status);

/* Convert a target output voltage (mV) to the 10-bit REF DAC code. */
uint16_t TPS55288_VoltageToRef(uint16_t vout_mV);

#ifdef __cplusplus
}
#endif
#endif /* TPS55288_H */