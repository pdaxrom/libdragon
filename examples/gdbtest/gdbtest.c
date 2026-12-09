#include <inttypes.h>
#include <stdio.h>
#include <libdragon.h>

static volatile uint32_t g_counter = 0;
static volatile uint32_t g_watch_target = 0x12345678u;

__attribute__((noinline))
static uint32_t step_demo_compute(uint32_t x)
{
    uint32_t a = x * 3u + 1u;
    if ((a & 1u) == 0) {
        a >>= 1;
    } else {
        a += 7u;
    }
    return a;
}

int main(void)
{
    console_init();
    console_set_debug(false);
    console_set_render_mode(RENDER_MANUAL);
    joypad_init();

    bool gdb_ok = n64cart_gdb_init(false);

    console_clear();
    printf("N64cart GDB Server Stub Demo\n");
    printf("============================\n\n");
    printf("N64cart detected : %s\n", n64cart_is_present() ? "YES" : "NO");
    printf("GDB UART stub    : %s (115200 8N1, irq=%s, quiet=%s)\n\n",
           gdb_ok ? "READY" : "UNAVAILABLE",
           n64cart_uart_irq_available() ? "CART_INT" : "timer",
           n64cart_uart_quiet_available() ? "ON" : "OFF");
    printf("Connect from PC:\n");
    printf("  mips64-elf-gdb -ex \"set serial baud 115200\" \\\n");
    printf("    -ex \"target remote <port>\" build/gdbtest.elf\n\n");
    printf("[A] Trigger manual breakpoint (n64cart_gdb_breakpoint)\n");
    printf("[B] Modify g_watch_target (test hw watchpoint)\n");
    printf("[Z] Print debugf() message (GDB $O console)\n");
    printf("Or press Ctrl+C / attach from GDB at any time!\n");
    console_render();

    uint32_t last_shown = 0xFFFFFFFFu;
    for (;;) {
        g_counter++;
        uint32_t val = step_demo_compute(g_counter);

        joypad_poll();
        joypad_buttons_t p = joypad_get_buttons_pressed(JOYPAD_PORT_1);

        if (p.a) {
            debugf("gdbtest: manual breakpoint at counter=%" PRIu32 " val=%" PRIu32 "\n",
                   g_counter, val);
            n64cart_gdb_breakpoint();
        } else if (p.b) {
            g_watch_target++;
            debugf("gdbtest: g_watch_target = 0x%08" PRIX32 "\n", g_watch_target);
        } else if (p.z) {
            debugf("gdbtest: hello from N64 (counter=%" PRIu32 ", attached=%d)\n",
                   g_counter, n64cart_gdb_is_attached() ? 1 : 0);
        }

        if ((g_counter / 30u) != last_shown) {
            last_shown = g_counter / 30u;
            printf("\rCounter: %8" PRIu32 "  Watch: 0x%08" PRIX32 "  GDB: %s   ",
                   g_counter, g_watch_target,
                   n64cart_gdb_is_attached() ? "ATTACHED" : "waiting ");
            console_render();
        }

        wait_ms(16);
    }
}
