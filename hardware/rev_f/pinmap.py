"""Rev F MCU pin map: STM32G474RBT6 (LQFP-64). One row per pin that is used. (JLCPCB had no 80-pin part on 2026-12-24.)

(LQFP-64 pin, port, net, peripheral function, AF number or None for analog / GPIO / system pins)
The AF number and the function name are checked against Table 13 of the ST datasheet by check_pinmap.py;
ADC channel names are checked against Table 12 (pin definitions).
"""
PINMAP = [
    (5, "PF0", "HSE_IN", "OSC_IN", None), (6, "PF1", "HSE_OUT", "OSC_OUT", None), (7, "PG10", "NRST", "NRST", None),
    (61, "PB8", "BOOT0", "BOOT0", None),
    (49, "PA13", "SWDIO", "SWDIO-JTMS", 0), (50, "PA14", "SWCLK", "SWCLK-JTCK", 0), (56, "PB3", "SWO", "JTDO-TRACESWO", 0),
    (45, "PA11", "USB_DM", "USB_DM", None), (46, "PA12", "USB_DP", "USB_DP", None),
    # Dynamixel bus A (front legs) = USART2, bus B (back legs) = USART3; DE = hardware driver enable
    (14, "PA2", "DXLA_TX", "USART2_TX", 7), (17, "PA3", "DXLA_RX", "USART2_RX", 7), (13, "PA1", "DXLA_DE", "USART2_RTS_DE", 7),
    (30, "PB10", "DXLB_TX", "USART3_TX", 7), (33, "PB11", "DXLB_RX", "USART3_RX", 7), (36, "PB14", "DXLB_DE", "USART3_RTS_DE", 7),
    # Raspberry Pi link: UART4 in normal use; the same two pins are USART3 for the ROM boot loader (AN2606), so the Pi can flash the MCU
    (52, "PC10", "PI1_TX", "UART4_TX", 5), (53, "PC11", "PI1_RX", "UART4_RX", 5), (55, "PD2", "PI1_SD", "GPIO", None),
    # hobby servos (TIM8, 50 Hz), lights (TIM3)
    (38, "PC6", "PWM1", "TIM8_CH1", 4), (39, "PC7", "PWM2", "TIM8_CH2", 4), (40, "PC8", "PWM3", "TIM8_CH3", 4),
    (57, "PB4", "LED_PWM1", "TIM3_CH1", 2), (58, "PB5", "LED_PWM2", "TIM3_CH2", 2),
    # IMU on SPI1 (same pins as rev D/E firmware)
    (18, "PA4", "IMU_CS", "GPIO", None), (19, "PA5", "IMU_SCK", "SPI1_SCK", 5), (20, "PA6", "IMU_MISO", "SPI1_MISO", 5),
    (21, "PA7", "IMU_MOSI", "SPI1_MOSI", 5), (22, "PC4", "IMU_INT1", "GPIO", None),
    # I2C1: ToF 1 + INA226 + HUSB238; I2C2: ToF 2
    (51, "PA15", "TOF1_SCL", "I2C1_SCL", 4), (62, "PB9", "TOF1_SDA", "I2C1_SDA", 4),
    (43, "PA9", "TOF2_SCL", "I2C2_SCL", 4), (42, "PA8", "TOF2_SDA", "I2C2_SDA", 4),
    # analog
    (12, "PA0", "IMON_L1", "ADC12_IN1", None), (8, "PC0", "IMON_L2", "ADC12_IN6", None),
    (9, "PC1", "IMON_L3", "ADC12_IN7", None), (10, "PC2", "IMON_L4", "ADC12_IN8", None),
    (24, "PB0", "IS_T1", "ADC1_IN15", None), (25, "PB1", "IS_T2", "ADC1_IN12", None), (34, "PB12", "IS_T3", "ADC1_IN11", None),
    (23, "PC5", "TOOL_ID", "ADC2_IN11", None), (26, "PB2", "IMON_USB", "ADC2_IN12", None),
    # power control and status
    (11, "PC3", "SRV_OFF", "GPIO", None), (3, "PC14", "SRV_PG", "GPIO", None), (2, "PC13", "LEG_FLT", "GPIO", None),
    (41, "PC9", "TOOL_EN", "GPIO", None), (54, "PC12", "LED1", "GPIO", None), (4, "PC15", "LED2", "GPIO", None),
    # per-leg eFuse enables, high = leg on, 100k pull-downs (PB6 also has a 5.1k pull-down after reset until UCPD1_DBDIS is set: off, as wanted)
    (59, "PB6", "LEG_EN1", "GPIO", None), (60, "PB7", "LEG_EN2", "GPIO", None),
    (35, "PB13", "LEG_EN3", "GPIO", None), (37, "PB15", "LEG_EN4", "GPIO", None),
]
POWER = {1: "+3V3", 16: "+3V3", 32: "+3V3", 48: "+3V3", 64: "+3V3",       # VBAT, VDD x4
         15: "GND", 31: "GND", 47: "GND", 63: "GND", 27: "GND",          # VSS x4, VSSA
         28: "VDDA", 29: "VDDA"}                                        # VREF+, VDDA
UNUSED = {44: "PA10"}
