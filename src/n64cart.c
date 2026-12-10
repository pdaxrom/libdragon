/**
 * @file n64cart.c
 * @brief N64cart (RP2040-based flash cartridge) low-level hardware driver
 * @ingroup n64cart
 */

#include "n64cart.h"
#include "dma.h"
#include "n64sys.h"
#include "rtc.h"
#include "timer.h"

/// @cond
#define N64C_REG_UART_CTRL      0x1FD01000
#define N64C_REG_UART_RXTX      0x1FD01004
#define N64C_REG_LED_CTRL       0x1FD01008
#define N64C_REG_FW_SIZE        0x1FD01018
#define N64C_REG_RTC            0x1FD01024
#define N64C_REG_FW_VER         0x1FD01028
#define N64C_REG_FW_HASH        0x1FD0102C
#define N64C_REG_ID             0x1FD01030
#define N64C_REG_HW_CAPS        0x1FD01034

#define N64C_ID_MAGIC           0x4E363443 /* "N64C" */

#define N64C_UART_RX_AVAIL      0x01
#define N64C_UART_TX_FREE       0x02

/* Timeout waiting for UART TX FIFO space (10 ms is ~115 bytes at 115200 bps) */
#define N64C_UART_TX_TIMEOUT_MS 10
/// @endcond

static bool n64c_probed = false;
static bool n64c_present = false;
static uint32_t n64c_hw_caps = 0;

static void n64c_probe_once(void)
{
    if (n64c_probed)
        return;

    n64c_probed = true;

    /* Touching PI addresses outside ROM on iQue/BBPlayer triggers a bus error. */
    if (sys_bbplayer())
        return;

    if (io_read(N64C_REG_ID) != N64C_ID_MAGIC)
        return;

    uint32_t caps = io_read(N64C_REG_HW_CAPS);
    if (caps == 0xDEADBEEF)
        return;

    n64c_hw_caps = caps;
    n64c_present = true;
}

bool n64cart_is_present(void)
{
    n64c_probe_once();
    return n64c_present;
}

uint32_t n64cart_get_hw_caps(void)
{
    n64c_probe_once();
    return n64c_present ? n64c_hw_caps : 0;
}

n64cart_board_t n64cart_get_board(void)
{
    uint32_t board = n64cart_get_hw_caps() & N64CART_HW_BOARD_MASK;
    if (board > N64CART_HW_BOARD_PICO_LITE)
        return N64CART_HW_BOARD_UNKNOWN;
    return (n64cart_board_t)board;
}

const char *n64cart_get_board_name(n64cart_board_t board)
{
    switch (board) {
    case N64CART_HW_BOARD_V2:        return "v2";
    case N64CART_HW_BOARD_V3:        return "v3";
    case N64CART_HW_BOARD_PICO:      return "pico";
    case N64CART_HW_BOARD_PICO_LITE: return "pico-lite";
    default:                         return "unknown";
    }
}

uint32_t n64cart_get_fw_version(void)
{
    if (!n64cart_is_present())
        return 0;

    uint32_t v = io_read(N64C_REG_FW_VER);
    if (v == 0xDEADBEEF || v > 0xFFFF)
        return 0;
    return v;
}

uint32_t n64cart_get_fw_hash(void)
{
    if (!n64cart_is_present())
        return 0;

    uint32_t h = io_read(N64C_REG_FW_HASH);
    if (h == 0xDEADBEEF)
        return 0;
    return h;
}

uint32_t n64cart_get_fw_size(void)
{
    if (!n64cart_is_present())
        return 0;

    uint32_t sz = io_read(N64C_REG_FW_SIZE);
    if (sz == 0xDEADBEEF)
        return 0;
    return sz;
}

bool n64cart_led_set(uint32_t value)
{
    if (!(n64cart_get_hw_caps() & (N64CART_HW_CAP_LED | N64CART_HW_CAP_RGB_LED)))
        return false;

    io_write(N64C_REG_LED_CTRL, value);
    return true;
}

bool n64cart_uart_available(void)
{
    return (n64cart_get_hw_caps() & N64CART_HW_CAP_UART) != 0;
}

bool n64cart_uart_quiet_available(void)
{
    return (n64cart_get_hw_caps() & N64CART_HW_CAP_UART_QUIET) != 0;
}

bool n64cart_uart_irq_available(void)
{
    return (n64cart_get_hw_caps() & N64CART_HW_CAP_UART_IRQ) != 0;
}

uint32_t n64cart_uart_get_ctrl(void)
{
    if (!n64cart_uart_available())
        return 0;

    return io_read(N64C_REG_UART_CTRL);
}

void n64cart_uart_set_ctrl(uint32_t ctrl)
{
    if (!n64cart_uart_available())
        return;

    io_write(N64C_REG_UART_CTRL, ctrl & (N64CART_UART_CTRL_QUIET | N64CART_UART_CTRL_IRQ_EN));
}

bool n64cart_uart_rx_ready(void)
{
    if (!n64cart_uart_available())
        return false;

    return (io_read(N64C_REG_UART_CTRL) & N64C_UART_RX_AVAIL) != 0;
}

int n64cart_uart_read_byte(void)
{
    if (!n64cart_uart_rx_ready())
        return -1;

    return (int)(io_read(N64C_REG_UART_RXTX) & 0xFF);
}

bool n64cart_uart_write_byte(uint8_t byte)
{
    if (!n64cart_uart_available())
        return false;

    uint32_t start = TICKS_READ();
    uint32_t timeout = TICKS_FROM_MS(N64C_UART_TX_TIMEOUT_MS);
    while (!(io_read(N64C_REG_UART_CTRL) & N64C_UART_TX_FREE)) {
        if ((uint32_t)(TICKS_READ() - start) >= timeout)
            return false;
    }

    io_write(N64C_REG_UART_RXTX, byte);
    return true;
}

int n64cart_uart_write(const void *data, size_t len)
{
    if (!n64cart_uart_available())
        return -1;

    const uint8_t *p = (const uint8_t *)data;
    size_t sent = 0;
    for (; sent < len; sent++) {
        if (!n64cart_uart_write_byte(p[sent]))
            break;
    }
    return (int)sent;
}

int n64cart_rtc_get_time(time_t *out)
{
    if (!out || !n64cart_is_present())
        return RTC_ENOCLOCK;

    uint32_t epoch = io_read(N64C_REG_RTC);
    *out = (time_t)epoch;
    return RTC_ESUCCESS;
}

int n64cart_rtc_set_time(time_t new_time)
{
    if (!n64cart_is_present())
        return RTC_ENOCLOCK;

    if (new_time < N64CART_RTC_TIMESTAMP_MIN || new_time > N64CART_RTC_TIMESTAMP_MAX)
        return RTC_EBADTIME;

    io_write(N64C_REG_RTC, (uint32_t)new_time);
    return RTC_ESUCCESS;
}
