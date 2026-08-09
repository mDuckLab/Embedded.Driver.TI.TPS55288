# TPS55288 STM32 HAL Driver

Minimal I2C driver for the Texas Instruments **TPS55288(-Q1)** buck-boost
converter. Written to drive VBUS voltage and current limit on a USB-C Power
Delivery source (e.g. together with an STM32 UCPD + X-CUBE-TCPP stack) for
variable-PDO operation up to 20 V / 100 W, but the driver itself has no PD
dependency, it is a plain register-level I2C driver.

Datasheet reference: **SLVSFQ7A** (TPS55288-Q1), section 7.6 (register maps)
and 7.3.14 / 7.6.5 (current-limit / OCP startup sequence).

## Requirements

- **STM32 HAL** with the I2C module enabled (`HAL_I2C_MODULE_ENABLED`).
  Written and tested against `stm32g0xx_hal.h` (STM32G0 series). Porting to
  another STM32 family only means swapping that one include, since the
  driver only calls the generic `HAL_I2C_Mem_Write` / `HAL_I2C_Mem_Read` API
  that has the same signature across all STM32 HAL families.
- A **pre-initialized `I2C_HandleTypeDef`** (e.g. CubeMX-generated `hi2c1`).
  The driver does not configure or initialize the I2C peripheral itself,
  only talks to a bus you already brought up.
- **Optional:** CMSIS-RTOS v1 (`cmsis_os.h`), only pulled in if you define
  `TPS55288_USE_OSDELAY` before including `tps55288.h`. Without it, the
  driver falls back to blocking `HAL_Delay()` (works fine pre-RTOS or on a
  bare-metal build).
- `<stdint.h>` (standard C, no other dependencies).

## Hardware assumptions you must check against your own board

These live in the "BOARD-SPECIFIC CONFIG" block at the top of
`tps55288.h`, adjust them before use:

| Define | Meaning | Default |
|---|---|---|
| `TPS55288_ADDR_DEFAULT` | 7-bit I2C address, set by the MODE-pin strap | `0x74` |
| `TPS55288_RSENSE_MOHM` | Current-sense resistor on ISP/ISN, in milliohm | `10` |
| `TPS55288_VOUT_FS_VALUE` / `TPS55288_FB_RATIO_NUM/DEN` | Feedback divider ratio, driven by the INTFB pin config | `INTFB = 11b` (0.0564 ratio, ~20 V range) |

The voltage math (`TPS55288_VoltageToRef`) assumes **INTFB = 11b**. If your
board straps the feedback divider to a different INTFB setting (e.g. for a
lower max voltage range), update `TPS55288_VOUT_FS_VALUE` and the
`TPS55288_FB_RATIO_NUM`/`_DEN` pair to match the datasheet table for your
setting, otherwise the voltage conversion will be wrong.

## API

```c
HAL_StatusTypeDef TPS55288_Init(TPS55288_Handle_t *dev,
                                 I2C_HandleTypeDef *hi2c, uint8_t addr7);
HAL_StatusTypeDef TPS55288_SetVoltage_mV(TPS55288_Handle_t *dev, uint16_t vout_mV);
HAL_StatusTypeDef TPS55288_SetCurrentLimit_mA(TPS55288_Handle_t *dev, uint16_t ilim_mA);
HAL_StatusTypeDef TPS55288_OutputEnable(TPS55288_Handle_t *dev, uint8_t enable);
HAL_StatusTypeDef TPS55288_ReadStatus(TPS55288_Handle_t *dev, uint8_t *status);
uint16_t          TPS55288_VoltageToRef(uint16_t vout_mV); /* mV -> 10-bit DAC code */
```

`TPS55288_Init()` probes the device, sets the feedback range, preloads a
safe 5 V start voltage and a ~5.5 A hardware current-limit backstop, and
leaves the output **disabled** on purpose, call `TPS55288_OutputEnable(dev, 1)`
once you actually want VBUS to come up.

Note: pulling the chip's EN pin low resets all registers, so `TPS55288_Init()`
has to be called again after every EN low->high transition, not just once at
boot.

## Usage example

```c
#include "tps55288.h"

static TPS55288_Handle_t hTps;

void power_on(void)
{
    TPS55288_Init(&hTps, &hi2c1, TPS55288_ADDR_DEFAULT);
    TPS55288_SetVoltage_mV(&hTps, 9000);   /* 9 V */
    TPS55288_SetCurrentLimit_mA(&hTps, 3000);
    TPS55288_OutputEnable(&hTps, 1);
}
```

## License

MIT, see [LICENSE](LICENSE).