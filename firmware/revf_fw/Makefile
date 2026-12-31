# nanobot rev F firmware. One board, two robots; everything is shared except one file of numbers:
#   ROBOT=claw    the claw robot (printed legs, claws on the front feet)       src/robot_claw.c
#   ROBOT=walker  the simple walker on ROBOTIS brackets                        src/robot_walker.c
# make ROBOT=walker         build            make ROBOT=walker flash   upload over USB after BOOT + RST
# make ROBOT=walker update  build and upload with no buttons (asks the running firmware to reboot itself)
# make test                 desk test of the walking code for both robots, no hardware (sim/)
# ROBOT has no default on purpose: the wrong one drives the legs to the other robot's angles.
ROBOT ?=
ifeq ($(filter test clean,$(MAKECMDGOALS)),)
ifeq ($(filter claw walker,$(ROBOT)),)
$(error say which robot: make ROBOT=claw or make ROBOT=walker (make test needs none))
endif
endif
B := build/$(ROBOT)
V := ../revd_fw/vendor
TOOLS := $(firstword $(wildcard /opt/st/stm32cubeide_*/plugins/*gnu-tools-for-stm32*/tools/bin))
CC := $(TOOLS)/arm-none-eabi-gcc
OBJCOPY := $(TOOLS)/arm-none-eabi-objcopy
SIZE := $(TOOLS)/arm-none-eabi-size
HAL := $(V)/stm32g4xx_hal_driver
USBD := $(V)/stm32_mw_usb_device
HALSRC := $(addprefix $(HAL)/Src/stm32g4xx_, hal.c hal_cortex.c hal_rcc.c hal_rcc_ex.c hal_gpio.c hal_pwr.c hal_pwr_ex.c \
          hal_flash.c hal_flash_ex.c hal_pcd.c hal_pcd_ex.c ll_usb.c)
SRC := $(filter-out src/robot_%.c,$(wildcard src/*.c)) src/robot_$(ROBOT).c src/startup_stm32g474xx.s $(HALSRC) \
       $(USBD)/Core/Src/usbd_core.c $(USBD)/Core/Src/usbd_ctlreq.c $(USBD)/Core/Src/usbd_ioreq.c $(USBD)/Class/CDC/Src/usbd_cdc.c
INC := -Iinc -Isrc -I$(HAL)/Inc -I$(V)/cmsis_device_g4/Include -I../nbfirmware/Drivers/CMSIS/Include \
       -I$(USBD)/Core/Inc -I$(USBD)/Class/CDC/Inc
CFLAGS := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard -Os -g -std=gnu11 -Wall -Wno-misleading-indentation \
          -ffunction-sections -fdata-sections -DSTM32G474xx -DUSE_HAL_DRIVER -DROBOT_NAME='"$(ROBOT)"' $(INC)
LDFLAGS := -T link.ld --specs=nano.specs --specs=nosys.specs -u _printf_float -u _scanf_float -Wl,--gc-sections -Wl,-Map=$(B)/revf.map -lm
$(B)/revf.bin: $(SRC) $(wildcard inc/*.h src/*.h) link.ld Makefile
	@mkdir -p $(B)
	$(CC) $(CFLAGS) $(SRC) $(LDFLAGS) -o $(B)/revf.elf
	$(OBJCOPY) -O binary $(B)/revf.elf $(B)/revf.bin
	$(SIZE) $(B)/revf.elf
flash: $(B)/revf.bin
	-dfu-util -a 0 -s 0x08000000:leave -D $(B)/revf.bin
update: $(B)/revf.bin
	-../revd_fw/con.py '' '~id' '~dfu'
	sleep 3
	-dfu-util -a 0 -s 0x08000000:leave -D $(B)/revf.bin
test:
	$(MAKE) -C sim
clean:
	rm -rf build sim/sim_walker sim/sim_claw
