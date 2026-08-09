/**
  ******************************************************************************
  * @file    tps55288.c
  * @brief   Minimal I2C driver for the TI TPS55288(-Q1) buck-boost converter.
  ******************************************************************************
  */

#include "tps55288.h"

/* Internal reference DAC:  Vref = 45 mV + N * 1.129 mV,  N = 0..1023          */
#define TPS55288_VREF_OFFSET_UV    45000u
#define TPS55288_VREF_LSB_UV       1129u
#define TPS55288_REF_MAX           1023u

/* Current limit (register 0x02): stored as the sense voltage across Rsense.
 *   IOUT_LIMIT[6:0], 1 LSB = 0.5 mV;  bit 7 enables the limit.               */
#define TPS55288_ILIM_LSB_UV       500u    /* 0.5 mV per LSB                  */
#define TPS55288_ILIM_MAX          0x7Fu   /* 7-bit field (bits 6:0)         */
#define TPS55288_ILIM_ENABLE       0x80u   /* bit 7: current-limit enable    */

/* CDC register (0x05) values for the OCP start-up sequence (datasheet 7.6.5).
 *   0xE0 = reset default: SC/OCP/OVP fault indication all enabled.
 *   0xA0 = same, but OCP_MASK (bit 6) = 0 -> OCP indication off.             */
#define TPS55288_CDC_OCP_OFF       0xA0u   /* OCP indication off (during EN 0->1) */
#define TPS55288_CDC_OCP_ON        0xE0u   /* OCP indication on  (= CDC reset)    */

/* 
 * Low-level register access
 */
 
/*
 * I2C address format  ->  why we always pass (addr7 << 1)
 *
 * The TPS55288 has a 7-bit slave address (0x74, fixed by the MODE pin).
 * After the START condition the first byte is clocked out on SDA (the data
 * line; SCL is the clock line), MSB first:
 *
 *    bit:   7    6    5    4    3    2    1     0       then 9th clock:
 *         [ A6   A5   A4   A3   A2   A1   A0 ][ R/W ]  [ ACK by slave ]
 *           \_______ address, MSB first ____/    \_ 0 = write, 1 = read
 *
 * Order on the wire: the 7 address bits first (A6 down to A0), then the R/W
 * bit, then the slave pulls SDA low to acknowledge (ACK).  Shifting the 7-bit
 * address left by one frees bit 0 for R/W:
 *     0x74 << 1 = 0xE8 (write)  /  0xE9 (read)
 * HAL sets the R/W bit itself for Mem_Write / Mem_Read, so we hand it the
 * shifted 8-bit form (addr7 << 1) and never touch bit 0 ourselves.
 */

/* Write one byte to a register.  On the bus: START | addr+W | reg | data | STOP. */
static HAL_StatusTypeDef tps_w8(TPS55288_Handle_t *dev, uint8_t reg, uint8_t val)
{
    return HAL_I2C_Mem_Write(dev->hi2c,                   /* which I2C bus (hi2c1)          */
                             (uint16_t)(dev->addr7 << 1), /* 7-bit address -> 8-bit (<<1)   */
                             reg,                          /* internal register address      */
                             I2C_MEMADD_SIZE_8BIT,         /* register address is 1 byte wide */
                             &val, 1,                      /* one data byte                  */
                             TPS55288_I2C_TIMEOUT);        /* timeout in ms                  */
}

/* Read one byte from a register; the result is stored in *val. */
static HAL_StatusTypeDef tps_r8(TPS55288_Handle_t *dev, uint8_t reg, uint8_t *val)
{
    return HAL_I2C_Mem_Read(dev->hi2c,                    /* which I2C bus (hi2c1)          */
                            (uint16_t)(dev->addr7 << 1),  /* 7-bit address -> 8-bit (<<1)   */
                            reg,                           /* internal register address      */
                            I2C_MEMADD_SIZE_8BIT,          /* register address is 1 byte wide */
                            val, 1,                        /* read one byte into *val        */
                            TPS55288_I2C_TIMEOUT);         /* timeout in ms                  */
}

/* 
 * Voltage  ->  DAC REF code
 *   Vref = Vout * ratio
 *   N    = round( (Vref - 45 mV) / 1.129 mV )
 *
 *   Cross-check (INTFB=11b, ratio 0.0564):
 *     5 V  -> N = 0x0D2   (== reset default)
 *     9 V  -> N = 0x19A
 *    15 V  -> N = 0x2C6
 *    20 V  -> N = 0x3BF
 */

uint16_t TPS55288_VoltageToRef(uint16_t vout_mV)
{
    /* clamp into the usable range */
    if (vout_mV < TPS55288_VOUT_MIN_MV) { vout_mV = TPS55288_VOUT_MIN_MV; }
    if (vout_mV > TPS55288_VOUT_MAX_MV) { vout_mV = TPS55288_VOUT_MAX_MV; }

    /* 1) target voltage in microvolt (64-bit so the next multiply cannot overflow) */
    uint64_t vout_uV = (uint64_t)vout_mV * 1000u;                  /* 20000 mV -> 20,000,000 uV */

    /* 2) reference voltage  Vref = Vout * ratio   (ratio = 564/10000 = 0.0564) */
    uint32_t vref_uV = (uint32_t)(vout_uV * TPS55288_FB_RATIO_NUM
                                          / TPS55288_FB_RATIO_DEN); /* -> 1,128,000 uV */

    /* below the DAC's 45 mV starting point -> code 0 (also avoids unsigned underflow) */
    if (vref_uV <= TPS55288_VREF_OFFSET_UV) { return 0u; }

    /* 3) DAC code = how many 1.129 mV steps the target sits above the 45 mV baseline.
     *      steps = (Vref - 45 mV) / 1.129 mV.   Adding half a step rounds to nearest. */
    uint32_t above_offset = vref_uV - TPS55288_VREF_OFFSET_UV;          /* uV above the 45 mV start */
    uint32_t steps        = (above_offset + TPS55288_VREF_LSB_UV / 2u)  /* + half a step -> round   */
                            / TPS55288_VREF_LSB_UV;                     /* / 1.129 mV step  -> 0x3BF */

    /* clamp to the 10-bit DAC range (highest code is 1023) */
    if (steps > TPS55288_REF_MAX) { steps = TPS55288_REF_MAX; }
    return (uint16_t)steps;
}

HAL_StatusTypeDef TPS55288_SetVoltage_mV(TPS55288_Handle_t *dev, uint16_t vout_mV)
{
    uint16_t ref = TPS55288_VoltageToRef(vout_mV);

    /* Split the 10-bit code into the two register bytes with a bitwise AND.
     *     ref        0000 0011 1011 1111
     *   & mask       0000 0000 1111 1111    = 0x00FF = 0xFF
     *                -------------------
     *   = ref_low    0000 0000 1011 1111  so you get the 8 lower bit with this mask
     *
     *
     *     ref        0000 0011 1011 1111     
     *     >> 8       0000 0000 0000 0011    shift 8 times right
     *
     *  ref >> 8      0000 0000 0000 0011
     *   & mask       0000 0000 0000 0011  =  0x03
     *                -------------------
     *   = ref_high   0000 0000 0000 0011  
     */
     
    uint8_t ref_low  = (uint8_t)(ref & 0xFFu);
    uint8_t ref_high = (uint8_t)((ref >> 8) & 0x03u);

    /* HAL writes from one buffer, low byte first: reg 0x00 <- ref_low, then
     * (auto-increment) reg 0x01 <- ref_high.  Per datasheet 7.6.1, writing
     * register 0x01 (REF_MSB) latches both bytes into the 10-bit DAC, while
     * writing 0x00 alone does nothing -- so the MSB must go LAST.
     * Writing REF_MSB blind is safe: that register holds only VREF[9:8] in
     * bits 1:0; bits 7:2 are reserved and reset to 0, which is what we write. */
    uint8_t buf[2] = { ref_low, ref_high };

    return HAL_I2C_Mem_Write(   dev->hi2c, 
                                (uint16_t)(dev->addr7 << 1),
                                TPS55288_REG_REF_LSB, 
                                I2C_MEMADD_SIZE_8BIT,
                                buf, 
                                2, 
                                TPS55288_I2C_TIMEOUT);
}

HAL_StatusTypeDef TPS55288_SetCurrentLimit_mA(TPS55288_Handle_t *dev, uint16_t ilim_mA)
{
    /* The TPS measures current as the voltage across Rsense (V = I * R), and
     * register 0x02 stores that sense voltage in 0.5 mV steps.               */

    /* 1) sense voltage at the target current, in microvolt.
     *      mA * mOhm already gives uV  (10^-3 * 10^-3 = 10^-6).
     *      5500 mA * 10 mOhm -> 55,000 uV  (= 55 mV)                         */
    uint32_t sense_uV = (uint32_t)ilim_mA * TPS55288_RSENSE_MOHM;

    /* 2) convert that voltage into register steps (1 LSB = 0.5 mV = 500 uV).
     *      55,000 uV / 500 -> 110  (= 0x6E)                                  */
    uint32_t code = sense_uV / TPS55288_ILIM_LSB_UV;

    /* 3) clamp into the 7-bit field so it cannot spill into the enable bit.  */
    if (code > TPS55288_ILIM_MAX) { code = TPS55288_ILIM_MAX; }

    /* 4) OR the enable bit (bit 7) on top of the 7-bit threshold, then write 0x02.
     *    OR sets bits:  x | 0 keeps the bit,  x | 1 forces it to 1.
     *
     *      0x80          1 0 0 0 0 0 0 0    enable bit (bit 7)
     *    | code (0x6E)   0 1 1 0 1 1 1 0    threshold (bits 6:0)
     *                    ---------------
     *    = reg_value     1 1 1 0 1 1 1 0  = 0xEE   (enable on + threshold)
     *
     *  Bit 7: 1|0 = 1 -> enable on.   Bits 6:0: 0|x = x -> threshold passes
     *  through unchanged.  They never collide because the clamp keeps code's
     *  bit 7 at 0 and 0x80 touches only bit 7.                                */
    uint8_t reg_value = (uint8_t)(TPS55288_ILIM_ENABLE | code);

    /* Enabling the limit flips Current_Limit_EN from 0 to 1.  The datasheet
     * requires OCP_MASK = 0 during that 0->1 change and OCP_MASK = 1 afterwards,
     * so we bracket the write with CDC 0xA0 (mask off) and 0xE0 (mask on, which
     * is also the CDC reset value).
     * [datasheet 7.3.14 "Output Current Limit" and 7.6.5 "CDC Register"]       */
    HAL_StatusTypeDef st = tps_w8(dev, TPS55288_REG_CDC, TPS55288_CDC_OCP_OFF);
    if (st != HAL_OK) { return st; }
    st = tps_w8(dev, TPS55288_REG_IOUT_LIMIT, reg_value);
    if (st != HAL_OK) { return st; }
    return tps_w8(dev, TPS55288_REG_CDC, TPS55288_CDC_OCP_ON);
}

/*
 * Enable or disable the converter output (OE = bit 7 of the MODE register 0x06).
 *   enable != 0  -> output ON   (runs the datasheet OCP start-up sequence)
 *   enable == 0  -> output OFF  (single write)
 * Returns the HAL status of the last I2C access (HAL_OK = success).
 */
HAL_StatusTypeDef TPS55288_OutputEnable(TPS55288_Handle_t *dev, uint8_t enable)
{
    HAL_StatusTypeDef st;     /* did the I2C access work? (HAL_OK/ERROR/TIMEOUT) */
    uint8_t           mode;   /* current contents of the MODE register (0x06)    */

    /* Read-modify-write: read MODE first so we change ONLY the OE bit (bit 7)
     * and leave every other setting in that register untouched.  (Note: this is
     * the MODE register 0x06, not the STATUS register 0x07.)                    */
    st = tps_r8(dev, TPS55288_REG_MODE, &mode);
    if (st != HAL_OK) { return st; }   /* chip didn't answer -> bail out early   */

    if (enable) {
        /* OCP start-up "dance": the datasheet requires OCP_MASK = 0 while the OE
         * bit goes 0->1 and OCP_MASK = 1 afterwards, else the turn-on transient
         * could falsely trigger the over-current fault indication.  So:
         * mask OCP off -> enable output -> let it settle -> arm OCP again.
         * [datasheet 7.3.14 "Output Current Limit" and 7.6.5 "CDC Register"]     */

        /* 1) CDC = 0xA0  ->  OCP_MASK = 0   (prepare for a clean turn-on)        */
        st = tps_w8(dev, TPS55288_REG_CDC, TPS55288_CDC_OCP_OFF);
        if (st != HAL_OK) { return st; }

        /* 2) set OE (bit 7) and write MODE back  ->  output turns on.
         *    OR forces a bit to 1:  x|1 = 1,  x|0 = x.   (x = a bit that stays)
         *
         *        mode      x x x x x x x x
         *      | 0x80      1 0 0 0 0 0 0 0
         *                  ---------------
         *      = mode      1 x x x x x x x    bit 7 -> 1, rest unchanged        */
        mode |= 0x80u;
        st = tps_w8(dev, TPS55288_REG_MODE, mode);
        if (st != HAL_OK) { return st; }

        /* 3) wait ~2 ms so the output ramps past the inrush before OCP is armed.
         *    TPS55288_DELAY_MS = HAL_Delay, or osDelay if TPS55288_USE_OSDELAY.  */
        TPS55288_DELAY_MS(2);

        /* 4) CDC = 0xE0  ->  OCP_MASK = 1   (over-current protection armed)      */
        st = tps_w8(dev, TPS55288_REG_CDC, TPS55288_CDC_OCP_ON);
    } else {
        /* Turn-off needs no dance (there is no inrush): just clear OE.
         * AND forces a bit to 0:  x&0 = 0,  x&1 = x.   ~ flips 0x80 into the
         * clear-mask 0x7F (every bit inverted):
         *
         *        0x80      1 0 0 0 0 0 0 0
         *        ~0x80     0 1 1 1 1 1 1 1    (= 0x7F)
         *
         *        mode      x x x x x x x x
         *      & ~0x80     0 1 1 1 1 1 1 1
         *                  ---------------
         *      = mode      0 x x x x x x x    bit 7 -> 0, rest unchanged
         *
         *  Bonus: writing ~0x80 (instead of 0x7F) lets the SAME 0x80 constant
         *  set the bit (|= 0x80) and clear it (&= ~0x80) -- only one number to
         *  remember, and both lines obviously refer to the same bit.            */
        mode &= (uint8_t)~0x80u;
        st = tps_w8(dev, TPS55288_REG_MODE, mode);
    }
    return st;   /* status of the last write */
}

HAL_StatusTypeDef TPS55288_ReadStatus(TPS55288_Handle_t *dev, uint8_t *status)
{
    /* Reading STATUS clears the latched SCP/OCP/OVP bits. */
    return tps_r8(dev, TPS55288_REG_STATUS, status);
}

/*
 * One-time configuration after the TPS has been powered up (EN/UVLO high).
 *
 * Important: pulling EN low resets ALL registers, so this whole sequence has
 * to run again on every wake-up -- it is called from BSP_USBPD_PWR_VBUSOn,
 * NOT once at boot.  The output is left DISABLED here; TPS55288_OutputEnable()
 * switches it on once the PD power contract is settled.
 *
 *   dev   -> handle to fill in (stores hi2c + address for all later calls)
 *   hi2c  -> the I2C bus the TPS hangs on (hi2c1)
 *   addr7 -> 7-bit slave address (0x74)
 * Returns HAL_OK, or the status of the first failing I2C access.
 */
HAL_StatusTypeDef TPS55288_Init(TPS55288_Handle_t *dev,
                                I2C_HandleTypeDef *hi2c, uint8_t addr7)
{
    HAL_StatusTypeDef st;      /* status of each I2C step (bail out on error)  */
    uint8_t           dummy;   /* throwaway target for the STATUS probe read   */

    /* Store bus + address in the handle so every later tps_r8/tps_w8 knows
     * which chip on which bus to talk to.                                      */
    dev->hi2c  = hi2c;
    dev->addr7 = addr7;

    /* 1. Probe the device and clear stale fault flags.
     *    Reading STATUS does two jobs at once: it proves the chip ACKs at this
     *    address (so we know it is alive), and it clears any latched fault.
     *    We don't need the value -> read it into 'dummy'.
     *    [datasheet SLVSFQ7A, sec. 7.6 "Register Maps": STATUS = reg 0x07]     */
    st = tps_r8(dev, TPS55288_REG_STATUS, &dummy);
    if (st != HAL_OK) { return st; }

    /* 2. Feedback path: internal divider, INTFB = 11b -> 20 V range.  This sets
     *    how Vref maps to Vout (the 0.0564 ratio the driver assumes).
     *    [DS 7.6: VOUT_FS = reg 0x04; the INTFB->ratio table (11b = 0.0564)
     *     is in that register's description]                                    */
    st = tps_w8(dev, TPS55288_REG_VOUT_FS, TPS55288_VOUT_FS_VALUE);
    if (st != HAL_OK) { return st; }

    /* 3. Slew rate: how fast Vout may ramp.  0x01 is also the chip's reset
     *    default, so this just keeps that setting on purpose.
     *    VOUT_SR (reg 0x03) SR field [1:0]; to change it, write a different
     *    value below.  The rate applies to the OUTPUT voltage change
     *    (datasheet 7.6.3, Table 7-6):
     *
     *        value   slew rate
     *        0x00     1.25 mV/us
     *        0x01     2.5  mV/us   <-- used here (reset default)
     *        0x02     5    mV/us
     *        0x03     10   mV/us
     *
     *    Why slow is fine: USB-PD allows ~450-550 ms (tPSTransition) to change
     *    the voltage and send PS_RDY, while 5 V -> 20 V at 2.5 mV/us takes only
     *    ~6 ms -- about 100x of margin.  A gentle ramp also means less overshoot
     *    and less inrush, so there is no reason to go faster for fixed PDOs.    */
    st = tps_w8(dev, TPS55288_REG_VOUT_SR, 0x01u);
    if (st != HAL_OK) { return st; }

    /* 4. Pre-load the start voltage (5 V) while the output is still OFF, so it
     *    comes up at a safe level the instant OutputEnable() switches it on.
     *    [DS 7.6: REF = reg 0x00/0x01; Vref = 45 mV + N*1.129 mV -- equation
     *     worked out in TPS55288_VoltageToRef]                                  */
    st = TPS55288_SetVoltage_mV(dev, TPS55288_VOUT_INIT_MV);
    if (st != HAL_OK) { return st; }

    /* 5. Current-limit (~5.5 A).  */
    st = TPS55288_SetCurrentLimit_mA(dev, 5500u);       /* ~5.5 A HW backstop  */
    if (st != HAL_OK) { return st; }

    /* 6. Leave the output OFF on purpose.  The PD stack calls OutputEnable(1)
     *    via BSP_USBPD_PWR_VBUSOn once a power contract has been negotiated.   */
    return HAL_OK;
}