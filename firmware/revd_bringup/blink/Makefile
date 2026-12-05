TOOLS := $(firstword $(wildcard /opt/st/stm32cubeide_*/plugins/*gnu-tools-for-stm32*/tools/bin))
CC := $(TOOLS)/arm-none-eabi-gcc
OBJCOPY := $(TOOLS)/arm-none-eabi-objcopy
blink.bin: blink.c link.ld
	$(CC) -mcpu=cortex-m4 -mthumb -Os -ffreestanding -nostdlib -Wall -T link.ld -o blink.elf blink.c
	$(OBJCOPY) -O binary blink.elf blink.bin
flash: blink.bin
	dfu-util -a 0 -s 0x08000000:leave -D blink.bin
