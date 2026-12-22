# STM32 側のコードを PC でテストする(HAL の代わりに hal_stub を使う)
#   make -C firmware/stm32_can/test
CC ?= gcc
CFLAGS = -std=c11 -Wall -Wextra -Werror -Wshadow -O1 -g -I hal_stub -I ..
SRCS = test_main.c hal_stub.c ../can_node.c ../uart_node.c ../speed_pid.c ../motor.c ../swerve_module.c \
	../params.c ../control_params.c ../param_store.c ../encoder_guard.c

.PHONY: test clean
test: test_firmware
	./test_firmware

test_firmware: $(SRCS) hal_stub/main.h ../can_node.h ../uart_node.h ../speed_pid.h ../motor.h ../swerve_module.h \
	../params.h ../control_params.h ../param_store.h ../encoder_guard.h
	$(CC) $(CFLAGS) -o $@ $(SRCS) -lm

clean:
	rm -f test_firmware
