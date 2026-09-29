# 从 test 目录运行 mingw32-make（Windows）或 make。
CC = gcc
ARM_CC = arm-none-eabi-gcc
SDK_DIR ?= D:/ELECT/26Initial-RC-dog/User_File/motor/MWSDK
CFLAGS = -std=c99 -Wall -Wextra -Werror
CPPFLAGS = -I".." -I"$(SDK_DIR)"

.PHONY: all test arm
all: test arm

test: test_mw_can.exe
	./test_mw_can.exe

test_mw_can.exe: test_mw_can.o mw_can.o MWMotor.o
	$(CC) $(CFLAGS) $^ -o "$@"

test_mw_can.o: test_mw_can.c ../mw_can.h $(SDK_DIR)/MWMotor.h
	$(CC) $(CPPFLAGS) $(CFLAGS) -c "$<" -o "$@"

mw_can.o: ../mw_can.c ../mw_can.h
	$(CC) $(CPPFLAGS) $(CFLAGS) -c "$<" -o "$@"

# 原 SDK 的 { -1 } 会触发此告警；只对只读参考源文件屏蔽。
MWMotor.o: $(SDK_DIR)/MWMotor.c $(SDK_DIR)/MWMotor.h
	$(CC) $(CPPFLAGS) $(CFLAGS) -Wno-missing-field-initializers -c "$<" -o "$@"

arm: mw_can_arm.o

mw_can_arm.o: ../mw_can.c ../mw_can.h
	$(ARM_CC) $(CFLAGS) -mcpu=cortex-m7 -mthumb -c "$<" -o "$@"
