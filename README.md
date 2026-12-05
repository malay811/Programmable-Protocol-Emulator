# Programmable Protocol Emulator on FPGA

A small programmable I/O processor in Verilog. Protocols are short programs, not fixed hardware: one bitstream runs UART, SPI and I²C, switched at run time without re-synthesis.

## Architecture

- **Two state-machine engines** (`pe_sm.v`) share a **32 × 16-bit instruction memory** (`pe_core.v`).
- Each engine has a **4 × 32-bit TX FIFO** and **RX FIFO** (`pe_fifo.v`) to the host logic, and drives or reads 8 GPIO pins.
- **Deterministic timing:** every instruction takes one tick, plus an optional 0–31 tick delay. A 16-bit clock divider sets the tick rate.
- **Registers:** OSR shifts bits out to pins, ISR shifts bits in, X and Y are counters.
- Per-pin direction control gives open-drain I²C. Pin inputs pass through a 2-flip-flop synchroniser.

**Instruction format:** 16 bits = `[15:13]` opcode, `[12:8]` delay, `[7:0]` operands.
Instructions: `jmp`, `wait`, `in`, `out`, `push`/`pull`, `mov`, `set`, `nop`.

## Protocols

| Program | Engine | Result on hardware |
|---|---|---|
| `uart_tx.pio` | 0 | 8N1, 115,741 baud (+0.47%) |
| `spi_master.pio` | 1 | mode 0, MSB first, ~1.02 MHz |
| `i2c_master.pio` | 1 | ~69 kHz, clock stretching, reads the on-board temperature sensor |
| `uart_rx.pio` | 1 | 8N1 receive, echoed to the terminal |

Engine 0 always runs `uart_tx` and prints results. SW15/SW14 select engine 1's protocol; the chosen program is written into instruction memory after a reset. `uart_rx` was added as a program only, with no hardware change.

## Board usage (Nexys 4 DDR, PuTTY 115200 8N1)

| SW15 SW14 | Engine 1 | Terminal output |
|---|---|---|
| 0 0 | SPI master | `SPI  sent 0x05  read 0x05  match` |
| 0 1 | I²C master | `ADT7420:  +26.43 C  (raw 0x0D38)` |
| 1 x | UART receiver | echoes what you type |

SW0/SW1 turn the engines on or off, SW2 loops MOSI back to MISO, BTNC resets. LD7–LD0 show the last result.

## Results (XC7A100T, Vivado 2023.2)

| Metric | Value |
|---|---|
| Utilisation | 2,660 LUTs (4.2%), 937 FFs, no BRAM or DSP |
| Timing | 100 MHz, WNS +0.631 ns, 0 failing endpoints |
| Power | 0.113 W total on-chip |

## Limitations

- Two engines: at most two protocols at once (UART TX plus SPI, I²C or UART RX).
- Programs are built into the design; loading them from a laptop over USB is future work.
- SPI has no chip-select.
