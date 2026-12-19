# nanobot rev D firmware. Two robots share this board and everything here except the walking code:
#   ROBOT=mg90s  the original robot: MG90S servos, horn-to-horn legs      (src/app_mg90s.c)
#   ROBOT=mg92b  the new robot: MG92B servos, printed femur plates        (src/app.c)
#   ROBOT=reve   rev E board with MG90S servos and printed hip brackets   (src/app_reve.c)
#   ROBOT=reve_seek  the same rev E robot on the newer walking code from app.c (T, B)  (src/app_reve_seek.c)
#   ROBOT=reve_mg92b  rev E board with MG92B servos (second rev E robot, 2026-12-19; numbers unchecked)  (src/app_reve_mg92b.c)
#   ROBOT=center assembly aid for any board: every servo header at 1500 us (src/app_center.c)
# make ROBOT=mg90s         build
# make ROBOT=mg90s update  build and upload over USB, no buttons (running firmware reboots itself)
# make ROBOT=mg90s flash   build and upload over USB after BOOT + RST
# ROBOT has no default on purpose: the wrong firmware drives the legs to the other robot's angles.
ROBOT ?=
APP_mg90s := src/app_mg90s.c
APP_mg92b := src/app.c
APP_center := src/app_center.c
APP_reve := src/app_reve.c
APP_reve_seek := src/app_reve_seek.c
APP_reve_mg92b := src/app_reve_mg92b.c
ifeq ($(APP_$(ROBOT)),)
$(error say which robot: make ROBOT=mg90s (original, MG90S), ROBOT=mg92b (new, MG92B), ROBOT=reve (rev E, MG90S) or ROBOT=center (assembly aid))
endif
B := build/$(ROBOT)
TOOLS := $(firstword $(wildcard /opt/st/stm32cubeide_*/plugins/*gnu-tools-for-stm32*/tools/bin))
CC := $(TOOLS)/arm-none-eabi-gcc
OBJCOPY := $(TOOLS)/arm-none-eabi-objcopy
SIZE := $(TOOLS)/arm-none-eabi-size
HAL := vendor/stm32g4xx_hal_driver
USBD := vendor/stm32_mw_usb_device
HALSRC := $(addprefix $(HAL)/Src/stm32g4xx_, hal.c hal_cortex.c hal_rcc.c hal_rcc_ex.c hal_gpio.c hal_pwr.c hal_pwr_ex.c \
          hal_flash.c hal_flash_ex.c hal_pcd.c hal_pcd_ex.c ll_usb.c hal_tim.c hal_tim_ex.c hal_i2c.c hal_i2c_ex.c \
          hal_uart.c hal_uart_ex.c hal_dma.c hal_exti.c)
SRC := $(filter-out $(APP_mg90s) $(APP_mg92b) $(APP_center) $(APP_reve) $(APP_reve_seek) $(APP_reve_mg92b),$(wildcard src/*.c)) $(APP_$(ROBOT)) src/startup_stm32g474xx.s $(HALSRC) \
       $(USBD)/Core/Src/usbd_core.c $(USBD)/Core/Src/usbd_ctlreq.c $(USBD)/Core/Src/usbd_ioreq.c $(USBD)/Class/CDC/Src/usbd_cdc.c
INC := -Iinc -I$(HAL)/Inc -Ivendor/cmsis_device_g4/Include -I../nbfirmware/Drivers/CMSIS/Include \
       -I$(USBD)/Core/Inc -I$(USBD)/Class/CDC/Inc
CFLAGS := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -Os -g -std=gnu11 -Wall \
          -ffunction-sections -fdata-sections -DSTM32G474xx -DUSE_HAL_DRIVER $(INC)
# Rev E + sensor deck: replies to the Pi go out on the lidar data pin (see src/link.c). Only with NO lidar fitted.
DEFS_reve := -DLINK_REPLY_ON_LIDAR_PIN
DEFS_reve_seek := -DLINK_REPLY_ON_LIDAR_PIN
CFLAGS += $(DEFS_$(ROBOT))
LDFLAGS := -T link.ld --specs=nano.specs --specs=nosys.specs -Wl,--gc-sections -Wl,-Map=$(B)/revd.map -lm
$(B)/revd.bin: $(SRC) $(wildcard inc/*.h) link.ld Makefile
	@mkdir -p $(B)
	$(CC) $(CFLAGS) $(SRC) $(LDFLAGS) -o $(B)/revd.elf
	$(OBJCOPY) -O binary $(B)/revd.elf $(B)/revd.bin
	$(SIZE) $(B)/revd.elf
flash: $(B)/revd.bin
	-dfu-util -a 0 -s 0x08000000:leave -D $(B)/revd.bin
# reflash with no button presses: ask the running firmware to reboot into the bootloader, then flash
update: $(B)/revd.bin
	-./con.py '' '~id' '~dfu'
	sleep 3
	-dfu-util -a 0 -s 0x08000000:leave -D $(B)/revd.bin
clean:
	rm -rf build
