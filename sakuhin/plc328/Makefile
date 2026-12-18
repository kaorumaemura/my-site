# 自作PLC 328 版（ATmega328P・内蔵 8MHz）
#   make            plc.hex を作る（出力は 1 = High。LED 用）
#   make OUT_INV=1  出力を反対にする（1 = Low。負論理のリレーモジュール用）
#   make flash      HIDaspx で書き込む
#   make simtest    simavr で動かし、シリアルのコマンドを試す（PC だけで試す）
#   make send       ladder.txt を変換して、シリアル（PORT=/dev/ttyUSB0）で PLC に送る
#                   （LADDER=ファイル で別のラダー。PLC は STOP にしておく）
#   ヒューズ（書く前に必ず聞く）: L=0xE2 H=0xD1 E=0xFC

MCU     = atmega328p
F_CPU   = 8000000UL
BAUD    = 9600
OUT_INV ?= 0
PORT    ?= /dev/ttyUSB0
LADDER  ?= ladder.txt

CC      = avr-gcc
OBJCOPY = avr-objcopy
SIZE    = avr-size
HIDSPX  = hidspx -ph -d4

SRCS    = main.c plc.c
HDRS    = plc.h plc_eep.h
CFLAGS  = -mmcu=$(MCU) -DF_CPU=$(F_CPU) -DBAUD=$(BAUD)UL -DOUT_INV=$(OUT_INV) \
          -Os -g -Wall -Wextra -std=gnu11 -ffunction-sections -fdata-sections
LDFLAGS = -mmcu=$(MCU) -Wl,--gc-sections

.PHONY: all flash send simtest size clean FORCE

all: plc.hex size plcsend

# OUT_INV などが変わったら作り直す
build.opt: FORCE
	@echo '$(CFLAGS)' | cmp -s - $@ || echo '$(CFLAGS)' > $@

plc.elf: $(SRCS) $(HDRS) build.opt
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ $(SRCS)

plc.hex: plc.elf
	$(OBJCOPY) -O ihex -R .eeprom -R .fuse -R .lock -R .signature -R .mmcu $< $@

size: plc.elf
	@$(SIZE) $<

flash: plc.hex
	$(HIDSPX) plc.hex

# PC で動かす、ラダーを送るツール（8 点版の plcsend を写して直したもの）
plcsend: plcsend.c plc_asm.c plc_asm.h $(HDRS)
	gcc -std=gnu99 -Wall -Wextra -O2 -o $@ plcsend.c plc_asm.c

send: plcsend
	./plcsend -p $(PORT) $(LADDER)

# PC のシミュレーター（simavr）。UART に文字を送り、返事と RUN LED・出力を表示する
sim: sim.c
	gcc -std=gnu99 -Wall -Wextra -O2 -I/usr/include/simavr -o $@ sim.c -lsimavr -lelf

simtest: plc.elf sim plcsend
	python3 simtest.py

clean:
	rm -f plc.elf plc.hex build.opt sim plcsend
