#include <errno.h>
#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>
#include <libdragon.h>

static const char *rtc_source_name(rtc_source_t src)
{
    switch (src) {
    case RTC_SOURCE_JOYBUS:  return "JOYBUS";
    case RTC_SOURCE_DD:      return "64DD";
    case RTC_SOURCE_BB:      return "BBPLAYER";
    case RTC_SOURCE_N64CART: return "N64CART (PI)";
    default:                 return "NONE (SOFT)";
    }
}

static void run_romfs_rw_test(void)
{
    const char *p1 = "romfs:/_n64cart_test.tmp";
    const char *p2 = "romfs:/_n64cart_test2.tmp";
    const char *payload = "Hello from libdragon N64cart ROMFS!";
    char rbuf[64];

    printf("\n--- ROMFS R/W Test ---\n");
    debugf("n64carttest: starting ROMFS R/W test\n");

    FILE *f = fopen(p1, "wb");
    if (!f) {
        printf("FAIL: fopen(wb) errno=%d\n", errno);
        debugf("n64carttest: fopen(wb) failed errno=%d\n", errno);
        return;
    }
    size_t plen = strlen(payload);
    size_t nw = fwrite(payload, 1, plen, f);
    int rc = fclose(f);
    if (nw != plen || rc != 0) {
        printf("FAIL: fwrite=%zu fclose=%d errno=%d\n", nw, rc, errno);
        remove(p1);
        return;
    }
    printf("1) Write %zu B OK\n", nw);

    memset(rbuf, 0, sizeof(rbuf));
    f = fopen(p1, "rb");
    if (!f) {
        printf("FAIL: fopen(rb) errno=%d\n", errno);
        remove(p1);
        return;
    }
    size_t nr = fread(rbuf, 1, sizeof(rbuf) - 1, f);
    fclose(f);
    if (nr != plen || memcmp(rbuf, payload, plen) != 0) {
        printf("FAIL: verify mismatch (nr=%zu)\n", nr);
        remove(p1);
        return;
    }
    printf("2) Read & verify OK\n");

    if (n64cart_romfs_rename(p1, p2) != 0) {
        printf("FAIL: rename errno=%d\n", errno);
        remove(p1);
        return;
    }
    struct stat st;
    if (stat(p2, &st) != 0 || (size_t)st.st_size != plen) {
        printf("FAIL: stat after rename errno=%d\n", errno);
        remove(p2);
        return;
    }
    printf("3) Rename & stat (%ld B) OK\n", (long)st.st_size);

    if (unlink(p2) != 0) {
        printf("FAIL: unlink errno=%d\n", errno);
        return;
    }
    (void)n64cart_romfs_sync();
    printf("4) Unlink & sync OK!\n");
    printf("ALL ROMFS TESTS PASSED!\n");
    debugf("n64carttest: ALL ROMFS TESTS PASSED!\n");
}

int main(void)
{
    console_init();
    console_set_debug(false);
    console_set_render_mode(RENDER_MANUAL);
    timer_init();
    joypad_init();

    bool usblog_ok = debug_init_usblog();
    bool rtc_ok = rtc_init();
    bool present = n64cart_is_present();

    uint32_t caps = n64cart_get_hw_caps();
    n64cart_board_t board = n64cart_get_board();
    uint32_t fw_ver = n64cart_get_fw_version();
    uint32_t fw_hash = n64cart_get_fw_hash();
    uint32_t fw_size = n64cart_get_fw_size();

    n64cart_flash_info_t finfo;
    bool flash_ok = present && n64cart_flash_get_info(&finfo);
    bool romfs_ok = flash_ok && (n64cart_romfs_init("romfs:/") == 0);

    debugf("n64carttest: present=%d board=%s caps=0x%08" PRIX32 " fw=v%lu.%02lu (%07" PRIx32 ")\n",
           present ? 1 : 0, n64cart_get_board_name(board), caps,
           (unsigned long)((fw_ver >> 8) & 0xFF), (unsigned long)(fw_ver & 0xFF), fw_hash);

    static const uint32_t led_colors[] = { 0x000000, 0xFF0000, 0x00FF00, 0x0000FF, 0xFFFFFF };
    static const char *const led_names[] = { "OFF", "RED/ON", "GREEN", "BLUE", "WHITE" };
    int led_idx = 0;
    int ping_count = 0;

    bool redraw = true;
    for (;;) {
        if (redraw) {
            redraw = false;
            console_clear();
            printf("libdragon N64cart Support Test\n");
            printf("==============================\n\n");

            printf("N64cart detected : %s\n", present ? "YES" : "NO");
            if (present) {
                printf("Board / HW_CAPS  : %s (0x%08" PRIX32 ")\n",
                       n64cart_get_board_name(board), caps);
                printf("Firmware         : v%lu.%02lu (%07" PRIx32 "), %" PRIu32 " B\n",
                       (unsigned long)((fw_ver >> 8) & 0xFF), (unsigned long)(fw_ver & 0xFF),
                       fw_hash, fw_size);
            }
            printf("debug_init_usblog: %s%s\n",
                   usblog_ok ? "OK" : "OFF",
                   (usblog_ok && n64cart_uart_available()) ? " (N64cart UART)" : "");

            rtc_source_t rsrc = rtc_get_source();
            time_t now = time(NULL);
            struct tm *tm = gmtime(&now);
            printf("RTC (%s): ", rtc_source_name(rsrc));
            if (rtc_ok && tm) {
                printf("%04d-%02d-%02d %02d:%02d:%02d\n",
                       tm->tm_year + 1900, tm->tm_mon + 1, tm->tm_mday,
                       tm->tm_hour, tm->tm_min, tm->tm_sec);
            } else {
                printf("not available\n");
            }

            if (present) {
                time_t pi_now = 0;
                if (n64cart_rtc_get_time(&pi_now) == RTC_ESUCCESS) {
                    struct tm *ptm = gmtime(&pi_now);
                    if (ptm) {
                        printf("PI-RTC (1FD01024): %04d-%02d-%02d %02d:%02d:%02d\n",
                               ptm->tm_year + 1900, ptm->tm_mon + 1, ptm->tm_mday,
                               ptm->tm_hour, ptm->tm_min, ptm->tm_sec);
                    }
                }
            }

            if (flash_ok) {
                printf("SPI Flash        : %s (%02X %04X, %" PRIu32 " MB)\n",
                       finfo.name, finfo.manufacturer_id, finfo.device_id,
                       finfo.size_bytes / (1024 * 1024));
            } else {
                printf("SPI Flash        : not detected\n");
            }

            printf("ROMFS (romfs:/)  : %s", romfs_ok ? "MOUNTED" : "OFF");
            if (romfs_ok) {
                printf(" (free: %" PRIu32 " KB)\n", n64cart_romfs_free_bytes() / 1024);
                dir_t ent;
                int shown = 0;
                int res = dir_findfirst("romfs:/", &ent);
                while (res == 0 && shown < 6) {
                    if (ent.d_type == DT_DIR) {
                        printf("  [DIR] %s\n", ent.d_name);
                    } else {
                        printf("        %s (%lld B)\n",
                               ent.d_name, (long long)ent.d_size);
                    }
                    shown++;
                    res = dir_findnext("romfs:/", &ent);
                }
            } else {
                printf("\n");
            }

            printf("\nLED state: %s\n", led_names[led_idx]);
            printf("[A] Run ROMFS R/W test  [B] Cycle LED  [Z] UART ping\n");
            console_render();
        }

        joypad_poll();
        joypad_buttons_t p = joypad_get_buttons_pressed(JOYPAD_PORT_1);

        if (p.a && romfs_ok) {
            run_romfs_rw_test();
            printf("\nPress [A] or [B] to continue...\n");
            console_render();
            for (;;) {
                joypad_poll();
                joypad_buttons_t k = joypad_get_buttons_pressed(JOYPAD_PORT_1);
                if (k.a || k.b || k.start)
                    break;
                wait_ms(16);
            }
            redraw = true;
        } else if (p.b && present) {
            led_idx = (led_idx + 1) % (int)(sizeof(led_colors) / sizeof(led_colors[0]));
            n64cart_led_set(led_colors[led_idx]);
            debugf("n64carttest: LED -> %s (0x%06" PRIX32 ")\n", led_names[led_idx], led_colors[led_idx]);
            redraw = true;
        } else if (p.z) {
            ping_count++;
            debugf("n64carttest: UART ping #%d\n", ping_count);
            redraw = true;
        }

        wait_ms(16);
    }
}
