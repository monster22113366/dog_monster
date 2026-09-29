CC = gcc
CFLAGS = -std=c99 -Wall -Wextra -Werror
CPPFLAGS = -I.. -I../../Bsp -I../../Componnet/motor_Communication_Protocol
SOURCES = test_app_motor.c ../app_motor.c ../../Componnet/motor_Communication_Protocol/mw_can.c

.PHONY: all test
all: test_app_motor.exe

test: test_app_motor.exe
	./test_app_motor.exe

test_app_motor.exe: $(SOURCES)
	$(CC) $(CFLAGS) $(CPPFLAGS) $(SOURCES) -lm -o "$@"
