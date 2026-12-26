"""Rev F MCU pin map: STM32G474MBT6 (LQFP-80). One row per pin that is used.

(LQFP-80 pin, port, net, peripheral function, AF number or None for analog / GPIO / system pins)
The AF number and the function name are checked against Table 13 of the ST datasheet by check_pinmap.py;
ADC channel names are checked against Table 12 (pin definitions).
"""
PINMAP = [
    (5, "PF0", "HSE_IN", "OSC_IN", None), (6, "PF1", "HSE_OUT", "OSC_OUT", None), (7, "PG10", "NRST", "NRST", None),
    (77, "PB8", "BOOT0", "BOOT0", None),
    (63, "PA13", "SWDIO", "SWDIO-JTMS", 0), (64, "PA14", "SWCLK", "SWCLK-JTCK", 0), (72, "PB3", "SWO", "JTDO-TRACESWO", 0),
    (59, "PA11", "USB_DM", "USB_DM", None), (60, "PA12", "USB_DP", "USB_DP", None),
    # Dynamixel bus A (front legs) = USART2, bus B (back legs + spare port) = USART3; DE = hardware driver enable
    (14, "PA2", "DXLA_TX", "USART2_TX", 7), (17, "PA3", "DXLA_RX", "USART2_RX", 7), (13, "PA1", "DXLA_DE", "USART2_RTS_DE", 7),
    (39, "PB10", "DXLB_TX", "USART3_TX", 7), (42, "PB11", "DXLB_RX", "USART3_RX", 7), (45, "PB14", "DXLB_DE", "USART3_RTS_DE", 7),
    # Raspberry Pi links
    (66, "PC10", "PI1_TX", "UART4_TX", 5), (67, "PC11", "PI1_RX", "UART4_RX", 5), (33, "PE10", "PI1_SD", "GPIO", None),
    (68, "PC12", "PI2_TX", "UART5_TX", 5), (71, "PD2", "PI2_RX", "UART5_RX", 5), (35, "PE12", "PI2_SD", "GPIO", None),
    # hobby servos (TIM1, 50 Hz), lights (TIM3), buzzer (TIM2)
    (32, "PE9", "PWM1", "TIM1_CH1", 2), (34, "PE11", "PWM2", "TIM1_CH2", 2), (36, "PE13", "PWM3", "TIM1_CH3", 2),
    (73, "PB4", "LED_PWM1", "TIM3_CH1", 2), (74, "PB5", "LED_PWM2", "TIM3_CH2", 2), (58, "PA10", "BUZ", "TIM2_CH4", 10),
    # IMU on SPI1 (same pins as rev D/E firmware)
    (18, "PA4", "IMU_CS", "GPIO", None), (19, "PA5", "IMU_SCK", "SPI1_SCK", 5), (20, "PA6", "IMU_MISO", "SPI1_MISO", 5),
    (21, "PA7", "IMU_MOSI", "SPI1_MOSI", 5), (22, "PC4", "IMU_INT1", "GPIO", None),
    # one I2C bus per ToF connector, I2C4 for the on-board monitors
    (65, "PA15", "TOF1_SCL", "I2C1_SCL", 4), (78, "PB9", "TOF1_SDA", "I2C1_SDA", 4),
    (57, "PA9", "TOF2_SCL", "I2C2_SCL", 4), (56, "PA8", "TOF2_SDA", "I2C2_SDA", 4),
    (54, "PC8", "TOF3_SCL", "I2C3_SCL", 8), (55, "PC9", "TOF3_SDA", "I2C3_SDA", 8),
    (52, "PC6", "I2C4_SCL", "I2C4_SCL", 8), (53, "PC7", "I2C4_SDA", "I2C4_SDA", 8),
    # analog
    (12, "PA0", "IMON_L1", "ADC12_IN1", None), (8, "PC0", "IMON_L2", "ADC12_IN6", None),
    (9, "PC1", "IMON_L3", "ADC12_IN7", None), (10, "PC2", "IMON_L4", "ADC12_IN8", None),
    (11, "PC3", "IMON_L5", "ADC12_IN9", None),
    (24, "PB0", "IS_T1", "ADC1_IN15", None), (25, "PB1", "IS_T2", "ADC1_IN12", None), (43, "PB12", "IS_T3", "ADC1_IN11", None),
    (23, "PC5", "TOOL_ID", "ADC2_IN11", None), (26, "PB2", "IMON_USB", "ADC2_IN12", None),
    (46, "PB15", "V5_SA_SNS", "ADC2_IN15", None), (44, "PB13", "V5_SB_SNS", "ADC3_IN5", None),
    (30, "PE7", "V5_P_SNS", "ADC3_IN4", None),
    # power control and status
    (49, "PD10", "SRV_OFF", "GPIO", None), (3, "PC14", "SRV_PG", "GPIO", None), (2, "PC13", "LEG_FLT", "GPIO", None),
    (31, "PE8", "TOOL_EN", "GPIO", None), (47, "PD8", "LED1", "GPIO", None), (48, "PD9", "LED2", "GPIO", None),
    # per-leg eFuse enables, high = leg on, 100k pull-downs (PC15 can only drive 3 mA: enough for an EN pin)
    (69, "PD0", "LEG_EN1", "GPIO", None), (70, "PD1", "LEG_EN2", "GPIO", None),
    (37, "PE14", "LEG_EN3", "GPIO", None), (38, "PE15", "LEG_EN4", "GPIO", None), (4, "PC15", "LEG_EN5", "GPIO", None),
    # spare header (PB6 has a 5.1k pull-down after reset while PA9 is high, until UCPD1_DBDIS is set: datasheet Table 13 note)
    (75, "PB6", "X_PB6", "USART1_TX", 7), (76, "PB7", "X_PB7", "USART1_RX", 7),
]
POWER = {1: "+3V3", 16: "+3V3", 41: "+3V3", 51: "+3V3", 62: "+3V3", 80: "+3V3",       # VBAT, VDD x5
         15: "GND", 40: "GND", 50: "GND", 61: "GND", 79: "GND", 27: "GND",          # VSS x5, VSSA
         28: "VDDA", 29: "VDDA"}                                                     # VREF+, VDDA
UNUSED = {}
