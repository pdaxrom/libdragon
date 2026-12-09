# N64cart GDB Server Stub (`gdbtest`)

This example demonstrates live source-level hardware debugging on a real Nintendo 64 using the built-in **GDB Remote Serial Protocol (RSP)** server stub (`n64cart_gdb`) over the N64cart hardware UART (115200 8N1).

## Requirements

- **Hardware:** N64cart with UART (`v2`, `v3`, or `pico`) connected to a host PC via USB-UART adapter.
  - On `v2` / `v3` running firmware with `CAP_UART_IRQ` and `CAP_UART_QUIET`, the stub automatically enables **UART quiet mode** (silencing RP2040 firmware `stdio` prints) and **hardware `CART_INT` (`N64_INT`) RX wake-up** (0% idle CPU polling overhead).
  - On older firmware or `pico` boards without `N64_INT`, the stub falls back automatically to a lightweight 500 Hz (2 ms) CP0 timer poller.
- **Host debugger:** `mips64-elf-gdb` installed in `$N64_INST/bin` (built via `tools/build-gdb.sh`).
- Make sure no serial terminal (`screen`, `minicom`, `picocom`, etc.) is holding the UART port open before starting GDB.

## Building `gdbtest`

```bash
cd examples/gdbtest
make
```

This produces:
- `gdbtest.z64` — ROM image to copy onto the N64cart (e.g. via `usb-romfs`).
- `build/gdbtest.elf` — unstripped ELF with full DWARF debug symbols (`-O0 -g3`) for GDB.

## Connecting with `mips64-elf-gdb`

1. Boot `gdbtest.z64` on the N64. The TV screen displays the detected stub mode (`irq=CART_INT, quiet=ON` or `irq=timer`).
2. From `examples/gdbtest`, launch GDB and attach to the serial port:

   **macOS:**
   ```bash
   "$N64_INST/bin/mips64-elf-gdb" build/gdbtest.elf \
     -ex "set serial baud 115200" \
     -ex "target remote /dev/cu.usbserial-XXXX"
   ```

   **Linux:**
   ```bash
   "$N64_INST/bin/mips64-elf-gdb" build/gdbtest.elf \
     -ex "set serial baud 115200" \
     -ex "target remote /dev/ttyUSB0"
   ```

   **Windows (MSYS2 / MinGW):**
   ```bash
   "$N64_INST/bin/mips64-elf-gdb" build/gdbtest.elf \
     -ex "set serial baud 115200" \
     -ex "target remote COM3"
   ```

> **Tip:** Always pass `build/gdbtest.elf` (or run `file build/gdbtest.elf` inside GDB) so `list`, `bt`, `b <func>`, `watch <var>`, and local variable inspection have symbols and source line info.

## Interactive Walkthrough

`gdbtest.z64` maps three controller buttons on Port 1:

| Button | Action |
|---|---|
| **A** | Prints via `debugf()` and triggers a manual `n64cart_gdb_breakpoint()` (`break 1`) |
| **B** | Increments `g_watch_target` and logs the new value (tests VR4300 hardware watchpoint) |
| **Z** | Sends a `debugf()` message to the GDB console (`$O` packet) |

Example GDB session:

```gdb
(gdb) monitor info
N64cart board=v3 caps=0x0003FF02 fw=v1.13(767ddac) ram=8MB sw_bp=0/32 watch=off irq=cart_int quiet=on

(gdb) monitor led 00ff00
LED <- 0x00FF00 (ok)
(gdb) monitor led 000000
LED <- 0x000000 (ok)

(gdb) b step_demo_compute
Breakpoint 1 at 0x80010310: file gdbtest.c, line 11.
(gdb) c
Continuing.

Breakpoint 1, step_demo_compute (x=211) at gdbtest.c:11
11          uint32_t a = x * 3u + 1u;
(gdb) n
12          if ((a & 1u) == 0) {
(gdb) p x
$1 = 211
(gdb) delete 1

(gdb) watch g_watch_target
Hardware watchpoint 2: g_watch_target
(gdb) c
Continuing.
# Press [B] on controller 1:
Hardware watchpoint 2: g_watch_target

Old value = 305419896
New value = 305419897
main () at gdbtest.c:57

(gdb) delete 2
(gdb) c
Continuing.
# Press [Z] on controller 1 -> message appears in GDB console.
# Press [A] on controller 1 -> stops in n64cart_gdb_breakpoint(), type `c` to resume.
# Press Ctrl+C in GDB terminal -> interrupts immediately with SIGINT.
(gdb) detach
```

## Integrating Into Your Own ROM

### 1. Code

Include `<libdragon.h>` and initialize the stub in `main()` (typically guarded by `#ifndef NDEBUG`):

```c
#include <libdragon.h>

int main(void)
{
#ifndef NDEBUG
    /* false: run normally and allow late attach / Ctrl+C at any time
     * true:  halt immediately at startup until GDB connects */
    n64cart_gdb_init(false);
#endif
    ...
}
```

On non-N64cart cartridges (EverDrive, SummerCart64, 64drive, retail carts), `pico-lite`, or emulators, `n64cart_gdb_init()` performs a safe read-only probe, sees no N64cart UART, and returns `false` without installing any handlers or timers. ROMs that do not call `n64cart_gdb_init()` do not link `n64cart_gdb.o` at all.

### 2. Makefile flags

`n64.mk` appends `N64_CFLAGS` (which includes `-O2 -g`) to `CFLAGS`. To build your sources unoptimized with macro/source debug info, append to `N64_CFLAGS` **after** `include $(N64_INST)/include/n64.mk`:

```makefile
LIBDRAGON_PREVIEW = 2
include $(N64_INST)/include/n64.mk

N64_CFLAGS += -O0 -g3
```

### 3. Public API (`<n64cart.h>`)

| Function | Description |
|---|---|
| `bool n64cart_gdb_init(bool wait_for_attach)` | Initialize the GDB stub, redirect `debugf()`/`stderr` to GDB `$O` console packets, and arm `CART_INT` (or 2 ms timer fallback). If `wait_for_attach` is `true`, breaks immediately. |
| `void n64cart_gdb_breakpoint(void)` | Trigger a manual software breakpoint (`break 1`). Resuming with `c` automatically advances past it. |
| `bool n64cart_gdb_is_active(void)` | Return `true` if the GDB stub is initialized. |
| `bool n64cart_gdb_is_attached(void)` | Return `true` if a GDB host client is currently connected. |
| `void n64cart_gdb_close(void)` | Clear all breakpoints/watchpoints, restore exception/CART handlers and UART control register (`0x0000`), and shut down the stub. |

## Supported GDB Features

- **Protocol:** `QStartNoAckMode+`, `vCont;c;s;C;S`, `swbreak+`, packet size 2047 bytes, clean `detach` (`D`) and crash-reconnect recovery.
- **Registers (`g`/`G`/`p`/`P`):** All 90 raw 64-bit big-endian registers (`r0`–`r31`, `SR`, `LO`, `HI`, `BadVAddr`, `Cause`, sign-extended `PC`, `f0`–`f31`, `FCSR`, `FIR`). Editing callee-saved registers (`s0`–`s7`, `gp`, `fp`, `f20`–`f31`) is restored on `eret`.
- **Memory (`m`/`M`/`X`):** Safe RDRAM (KSEG0/KSEG1) reads/writes with automatic D-cache writeback + I-cache invalidate and exception-guarded fault reporting (`E14`). KSEG1 MMIO/ROM reads are supported via 32-bit aligned loads while protecting the stub's own UART FIFO registers (`0xBFD01000`–`0xBFD01007`).
- **Software breakpoints (`Z0`/`z0`):** Up to 32 breakpoints in KSEG0 RDRAM, transparently hidden from memory reads (`m`/`disassemble`).
- **Hardware watchpoint (`Z2`/`Z3`/`Z4`):** 1 VR4300 `C0_WATCHLO`/`C0_WATCHHI` write, read, or access watchpoint.
  - Because `WatchLo` matches on 8-byte doubleword boundaries, the stub decodes the faulting load/store effective address and skips non-overlapping writes to adjacent 4-byte variables (e.g. `__interrupt_depth`) locally in ~2 µs without stalling GDB.
  - Because VR4300 `Watch` exceptions are precise (firing before a store commits), the stub single-steps the store first so GDB reports accurate `Old value` → `New value`.
- **Single-stepping (`s`/`n`/`si`/`ni`):** Full MIPS/VR4300 branch & delay-slot target decoding (`JR`/`JALR`, `J`/`JAL`, `REGIMM`, `BEQ`/`BNE`/`BLEZ`/`BGTZ` + likely variants, `BC1F`/`BC1T` + likely variants) with atomic `SR.IE` masking and CP0 `COUNT`/timer resynchronization.
- **Console output (`$O`) & monitor commands (`qRcmd`):**
  - `debugf()` / `stderr` is encapsulated into `$O` packets while attached.
  - `monitor info` — print board, `HW_CAPS`, firmware version/hash, RDRAM size, active breakpoints/watchpoint, IRQ mode, and quiet mode.
  - `monitor led RRGGBB` — set cartridge LED / WS2812 RGB LED.
  - `monitor help` — list available monitor commands.

## Notes & Troubleshooting

- **`VI WARNING: __vblank_interrupt outside of vblank period`:** In debug builds (without `-DNDEBUG`), libdragon logs this via `debugf()` whenever a vblank ISR completes past scanline 10. While the CPU is paused in GDB, VI hardware keeps scanning at 60 Hz, so occasional warnings after `c` or during heavy watchpoint traffic are expected and harmless.
- **Timers across GDB pauses:** CP0 `COUNT` is frozen across interactive pauses and active libdragon timers are resynchronized (`__timer_resync`) on resume, so holding a breakpoint will not trip `timer_poll()` assertions or stall `wait_ms()`.
- **Watchpoint limit:** The VR4300 CPU has only one hardware `WatchLo`/`WatchHi` pair; attempting to add a second hardware watchpoint returns `E28` (`ENOSPC`).
- **Execution scope:** Breakpoints and single-stepping apply to KSEG0 RDRAM code; ROM/flash writes and RSP microcode debugging are not supported.
