/**
 * @file n64cart.h
 * @brief N64cart (RP2040-based flash cartridge) hardware and ROMFS interface
 * @ingroup peripherals
 */
#ifndef LIBDRAGON_N64CART_H
#define LIBDRAGON_N64CART_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <time.h>
#include "preview.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @defgroup n64cart N64cart Flash Cartridge
 * @ingroup peripherals
 * @brief Hardware detection, UART, LED, PI-RTC, and ROMFS support for N64cart.
 * @{
 */

/** @brief Hardware board identifiers reported in HW_CAPS bits [3:0]. */
typedef enum {
    N64CART_HW_BOARD_UNKNOWN   = 0, ///< Unknown or legacy board
    N64CART_HW_BOARD_V2        = 1, ///< N64cart v2 (RP2040, single LED)
    N64CART_HW_BOARD_V3        = 2, ///< N64cart v3 (RP2040, WS2812 RGB LED)
    N64CART_HW_BOARD_PICO      = 3, ///< N64cart Pico (no SI EEPROM/RTC)
    N64CART_HW_BOARD_PICO_LITE = 4, ///< N64cart Pico-Lite (no UART)
} n64cart_board_t;

/** @brief Hardware capability flags reported by #n64cart_get_hw_caps. */
#define N64CART_HW_BOARD_MASK        0x0000000F
#define N64CART_HW_REGION_MASK       0x000000F0
#define N64CART_HW_REGION_NTSC       0x00000000
#define N64CART_HW_REGION_PAL        0x00000010
#define N64CART_HW_CAP_LED           0x00000100
#define N64CART_HW_CAP_RGB_LED       0x00000200
#define N64CART_HW_CAP_UART          0x00000400
#define N64CART_HW_CAP_USB           0x00000800
#define N64CART_HW_CAP_FLASH_ADDR32  0x00001000
#define N64CART_HW_CAP_SI_EEPROM_RTC 0x00002000
#define N64CART_HW_CAP_SRAM_256K     0x00004000
#define N64CART_HW_CAP_CIC_AUTO      0x00008000
#define N64CART_HW_CAP_UART_QUIET    0x00010000
#define N64CART_HW_CAP_UART_IRQ      0x00020000

/** @brief Bit flags for the N64cart UART_CTRL register (0x1FD01000). */
#define N64CART_UART_CTRL_RX_AVAIL   0x0001 ///< RX FIFO not empty (RO)
#define N64CART_UART_CTRL_TX_FREE    0x0002 ///< TX FIFO not full (RO)
#define N64CART_UART_CTRL_QUIET      0x0100 ///< Suppress RP2040 firmware stdio on UART (RW)
#define N64CART_UART_CTRL_IRQ_EN     0x0200 ///< Route UART RX arrival to CART_INT (RW)
#define N64CART_UART_CTRL_IRQ_PEND   0x8000 ///< UART RX interrupt pending on CART_INT (RO)

/** @brief PI-RTC minimum supported timestamp (1970-01-01 00:00:00 UTC). */
#define N64CART_RTC_TIMESTAMP_MIN    0
/** @brief PI-RTC maximum supported timestamp (2106-02-07 06:28:15 UTC). */
#define N64CART_RTC_TIMESTAMP_MAX    4294967295LL

/** @brief SPI NOR flash chip information returned by #n64cart_flash_get_info. */
typedef struct {
    uint8_t manufacturer_id;  ///< JEDEC manufacturer ID
    uint16_t device_id;       ///< JEDEC memory type + capacity ID
    uint32_t size_bytes;      ///< Total flash capacity in bytes
    uint32_t romfs_start;     ///< Start offset of ROMFS region in bytes
    const char *name;         ///< Human-readable chip name (never NULL)
} n64cart_flash_info_t;

/**
 * @brief Detect whether the ROM is running on an N64cart cartridge.
 * @preview
 *
 * Performs a safe, read-only probe of the N64cart identification register
 * (0x1FD01030 == "N64C") and caches the result. Always returns false on
 * iQue Player / BBPlayer.
 *
 * @return true if running on N64cart, false otherwise.
 */
LIBDRAGON_PREVIEW_API
bool n64cart_is_present(void);

/**
 * @brief Return the cached N64cart hardware capability bitmask (0x1FD01034).
 * @preview
 *
 * @return Hardware capability flags, or 0 if N64cart is not present.
 */
LIBDRAGON_PREVIEW_API
uint32_t n64cart_get_hw_caps(void);

/**
 * @brief Return the N64cart board revision.
 * @preview
 */
LIBDRAGON_PREVIEW_API
n64cart_board_t n64cart_get_board(void);

/**
 * @brief Return a human-readable board name ("v2", "v3", "pico", "pico-lite", "unknown").
 * @preview
 */
LIBDRAGON_PREVIEW_API
const char *n64cart_get_board_name(n64cart_board_t board);

/**
 * @brief Return the N64cart firmware version (e.g. 0x010D for v1.13), or 0 if unavailable.
 * @preview
 */
LIBDRAGON_PREVIEW_API
uint32_t n64cart_get_fw_version(void);

/**
 * @brief Return the N64cart firmware short git hash, or 0 if unavailable.
 * @preview
 */
LIBDRAGON_PREVIEW_API
uint32_t n64cart_get_fw_hash(void);

/**
 * @brief Return the N64cart firmware binary size in bytes, or 0 if unavailable.
 * @preview
 */
LIBDRAGON_PREVIEW_API
uint32_t n64cart_get_fw_size(void);

/**
 * @brief Set the cartridge LED or WS2812 RGB LED.
 * @preview
 *
 * On boards with a single LED, bit 0 controls LED on/off.
 * On boards with a WS2812 RGB LED (v3), value is 24-bit 0xRRGGBB.
 *
 * @param value LED state or 0xRRGGBB color.
 * @return true if the board has an LED and the register was written.
 */
LIBDRAGON_PREVIEW_API
bool n64cart_led_set(uint32_t value);

/**
 * @brief Check whether N64cart UART is available on the current board.
 * @preview
 */
LIBDRAGON_PREVIEW_API
bool n64cart_uart_available(void);

/**
 * @brief Check whether firmware supports UART quiet mode (#N64CART_UART_CTRL_QUIET).
 * @preview
 */
LIBDRAGON_PREVIEW_API
bool n64cart_uart_quiet_available(void);

/**
 * @brief Check whether firmware supports hardware UART RX -> CART_INT (#N64CART_UART_CTRL_IRQ_EN).
 * @preview
 */
LIBDRAGON_PREVIEW_API
bool n64cart_uart_irq_available(void);

/**
 * @brief Read the N64cart UART_CTRL register (0x1FD01000).
 * @preview
 */
LIBDRAGON_PREVIEW_API
uint32_t n64cart_uart_get_ctrl(void);

/**
 * @brief Write control bits (#N64CART_UART_CTRL_QUIET, #N64CART_UART_CTRL_IRQ_EN) to UART_CTRL.
 * @preview
 */
LIBDRAGON_PREVIEW_API
void n64cart_uart_set_ctrl(uint32_t ctrl);

/**
 * @brief Check whether at least one byte is waiting in the UART receive FIFO.
 * @preview
 */
LIBDRAGON_PREVIEW_API
bool n64cart_uart_rx_ready(void);

/**
 * @brief Non-blocking read of one byte from N64cart UART.
 * @preview
 *
 * @return Byte value [0..255], or -1 if no data is available or UART is absent.
 */
LIBDRAGON_PREVIEW_API
int n64cart_uart_read_byte(void);

/**
 * @brief Write one byte to N64cart UART (with timeout protection).
 * @preview
 *
 * @return true if written, false on timeout or if UART is absent.
 */
LIBDRAGON_PREVIEW_API
bool n64cart_uart_write_byte(uint8_t byte);

/**
 * @brief Write a buffer to N64cart UART.
 * @preview
 *
 * @param data Pointer to bytes to transmit.
 * @param len  Number of bytes to transmit.
 * @return Number of bytes written, or -1 if UART is unavailable.
 */
LIBDRAGON_PREVIEW_API
int n64cart_uart_write(const void *data, size_t len);

/**
 * @brief Read current Unix epoch time from the N64cart PI-RTC register (0x1FD01024).
 * @preview
 *
 * @param[out] out Destination timestamp.
 * @retval RTC_ESUCCESS on success.
 * @retval RTC_ENOCLOCK if N64cart is not present.
 */
LIBDRAGON_PREVIEW_API
int n64cart_rtc_get_time(time_t *out);

/**
 * @brief Write Unix epoch time to the N64cart PI-RTC register (0x1FD01024).
 * @preview
 *
 * @param new_time Unix timestamp in [0..UINT32_MAX].
 * @retval RTC_ESUCCESS on success.
 * @retval RTC_ENOCLOCK if N64cart is not present.
 * @retval RTC_EBADTIME if new_time is out of range.
 */
LIBDRAGON_PREVIEW_API
int n64cart_rtc_set_time(time_t new_time);

/**
 * @brief Probe the SPI NOR flash chip on N64cart via JEDEC ID.
 * @preview
 *
 * Temporarily switches the cartridge out of QSPI continuous read mode while
 * interrupts are disabled and PI DMA is idle.
 *
 * @param[out] info Destination flash chip descriptor.
 * @return true if a known or JEDEC-compliant flash chip was detected.
 */
LIBDRAGON_PREVIEW_API
bool n64cart_flash_get_info(n64cart_flash_info_t *info);

/**
 * @brief Mount the N64cart ROMFS filesystem into newlib.
 * @preview
 *
 * After mounting, standard C/POSIX file I/O (fopen, fread, fwrite, fseek,
 * stat, unlink, mkdir, dir_findfirst, dir_findnext) can access files on the
 * cartridge flash using the given prefix (default "romfs:/" when prefix is NULL).
 *
 * @param prefix Mount prefix ending with ":/" (e.g. "romfs:/"), or NULL for "romfs:/".
 * @return 0 on success, or a negative error code (with errno set).
 */
LIBDRAGON_PREVIEW_API
int n64cart_romfs_init(const char *prefix);

/**
 * @brief Unmount N64cart ROMFS, flush pending metadata, and free buffers.
 * @preview
 *
 * @return 0 on success, or -1 if not mounted or detach failed.
 */
LIBDRAGON_PREVIEW_API
int n64cart_romfs_close(void);

/**
 * @brief Flush all pending ROMFS writes and metadata to flash.
 * @preview
 *
 * @return 0 on success, or -1 on error (with errno set).
 */
LIBDRAGON_PREVIEW_API
int n64cart_romfs_sync(void);

/**
 * @brief Return the number of free bytes available on the mounted ROMFS volume.
 * @preview
 *
 * @return Free space in bytes, or 0 if not mounted.
 */
LIBDRAGON_PREVIEW_API
uint32_t n64cart_romfs_free_bytes(void);

/**
 * @brief Rename or move a file/directory on the mounted N64cart ROMFS volume.
 * @preview
 *
 * Paths may include the mount prefix (e.g. "romfs:/old.bin") or be absolute ("/old.bin").
 *
 * @return 0 on success, or -1 on error (with errno set).
 */
LIBDRAGON_PREVIEW_API
int n64cart_romfs_rename(const char *oldpath, const char *newpath);

/**
 * @brief Remove an empty directory on the mounted N64cart ROMFS volume.
 * @preview
 *
 * Path may include the mount prefix (e.g. "romfs:/dir") or be absolute ("/dir").
 *
 * @return 0 on success, or -1 on error (with errno set).
 */
LIBDRAGON_PREVIEW_API
int n64cart_romfs_rmdir(const char *path);

/**
 * @brief Initialize the N64cart GDB Remote Serial Protocol (RSP) stub over UART.
 * @preview
 *
 * Registers an exception handler and enables UART quiet mode + hardware RX
 * CART_INT wakeup when supported by firmware (falling back automatically to a
 * 500 Hz CP0 timer poller on older firmware or boards without N64_INT). When a
 * GDB client is attached, libdragon debugf()/stderr output is encapsulated as
 * GDB console ($O) packets.
 *
 * Connect from host with:
 *   mips64-elf-gdb -ex "set serial baud 115200" -ex "target remote /dev/cu.usbserial-..." your.elf
 *
 * @param wait_for_attach If true, immediately break into the stub and wait for GDB.
 * @return true if N64cart UART is available and the GDB stub was initialized.
 */
LIBDRAGON_PREVIEW_API
bool n64cart_gdb_init(bool wait_for_attach);

/**
 * @brief Trigger a manual software breakpoint into the N64cart GDB stub.
 * @preview
 *
 * No-op if #n64cart_gdb_init has not been called.
 */
LIBDRAGON_PREVIEW_API
void n64cart_gdb_breakpoint(void);

/**
 * @brief Return true if the N64cart GDB stub is initialized.
 * @preview
 */
LIBDRAGON_PREVIEW_API
bool n64cart_gdb_is_active(void);

/**
 * @brief Return true if a GDB client is currently attached.
 * @preview
 */
LIBDRAGON_PREVIEW_API
bool n64cart_gdb_is_attached(void);

/**
 * @brief Shut down the N64cart GDB stub, clear breakpoints, and restore handlers.
 * @preview
 */
LIBDRAGON_PREVIEW_API
void n64cart_gdb_close(void);

/** @} */ /* n64cart */

#ifdef __cplusplus
}
#endif

#endif /* LIBDRAGON_N64CART_H */
