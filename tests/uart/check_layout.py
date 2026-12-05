"""Check the linked ARM ELF and GNU ld map for this DMA placement."""
import argparse
from pathlib import Path
import re
import subprocess

p = argparse.ArgumentParser(description=__doc__)
p.add_argument('build', type=Path)
p.add_argument('--bench', action='store_true')
p.add_argument('--capacity', type=int, default=4096)
args = p.parse_args()
elf = args.build / 'dog_test.elf'
sections = subprocess.check_output(['arm-none-eabi-readelf', '-SW', elf], text=True)
line, = (row.split('.dma_buffer', 1)[1] for row in sections.splitlines() if ' .dma_buffer ' in row)
kind, address, _, size, *flags = line.split()
begin, length = int(address, 16), int(size, 16)
end = begin + length
assert kind == 'NOBITS' and int(flags[-1]) >= 32
assert 0x30000000 <= begin < end <= 0x30008000 and not (begin % 32 or end % 32)
mapfile = (args.build / 'dog_test.map').read_text()
match = re.search(r'^\.dma_buffer\s+(0x[\da-f]+)\s+(0x[\da-f]+)', mapfile, re.M)
assert match and [int(x, 16) for x in match.groups()] == [begin, length]

rows = subprocess.check_output(['arm-none-eabi-nm', '-PS', '--defined-only', elf], text=True)
symbols = {parts[0]: parts[2:] for row in rows.splitlines() if len(parts := row.split()) >= 3}
assert int(symbols['__dma_buffer_start__'][0], 16) == begin
assert int(symbols['__dma_buffer_end__'][0], 16) == end
buffers = {'sbus_dma_rx': 32}
if args.bench:
    buffers['uart7_dma_tx'] = args.capacity
for name in ('MX_UART7_Init', 'uart7_dma_tx', 'bench_frame', 'g_uart_bench', 'app_uart_bench_service',
             'app_uart_bench_init', 'bsp_uart_send', 'bsp_uart_service'):
    assert (name in symbols) == args.bench, name
intervals = []
for name, capacity in buffers.items():
    addr, allocated = (int(x, 16) for x in symbols[name])
    assert allocated == capacity and addr % 32 == 0 and begin <= addr < addr + allocated <= end
    intervals.append((addr, addr + allocated, name))
intervals.sort()
assert all(left[1] <= right[0] for left, right in zip(intervals, intervals[1:]))
assert length == sum((n + 31) // 32 * 32 for n in buffers.values())
print(f'{elf}: {length} B NOBITS, ' +
      ', '.join(f'{name} [{a:#x}, {b:#x})' for a, b, name in intervals))
