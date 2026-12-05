#!/bin/sh
set -eu
cd "$(dirname "$0")/../.."
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
build() {
    cc -std=c11 -Wall -Wextra -Werror -Itests/uart -IUSER_FILE/App -IUSER_FILE/Bsp \
       tests/uart/firmware.c tests/uart/mock_dma.c -Wl,--wrap=HAL_DMA_Start_IT USER_FILE/Bsp/bsp_uart.c USER_FILE/Bsp/bsp_uart_callbacks.c \
       USER_FILE/Bsp/bsp_sbus.c USER_FILE/App/app_uart_bench.c "$@" -o "$work/test"
}
build -DBSP_UART_TX_CAPACITY=16 -DBSP_UART_TX_THRESHOLD=8
for mode in queue early sbus start error async no_callback timeout stuck abort_error limit; do
    "$work/test" "$mode"
done
for rate in 60000 100000 0; do
    build -DAPP_UART_BENCH_ENABLE=1 -DAPP_UART_BENCH_RATE="$rate"
    "$work/test" stall
    "$work/test" > "$work/$rate.bin"
done
python3 tests/uart/test_receive.py "$work"
