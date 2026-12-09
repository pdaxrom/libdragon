/**
 * @file n64cart_romfs.c
 * @brief N64cart SPI NOR flash driver and ROMFS newlib filesystem bridge
 * @ingroup n64cart
 */

#define SYSTEM_NO_DEPRECATED
#define ROMFS_NO_INTERNAL_BUFFERS

#include <dir.h>
#include <errno.h>
#include <fcntl.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include "cop0.h"
#include "dma.h"
#include "interrupt.h"
#include "mi.h"
#include "n64cart.h"
#include "n64sys.h"
#include "system.h"

/*
 * Namespace all internal ROMFS symbols so applications that bundle their own
 * copy of fw/romfs/romfs.c (such as n64cart-manager) never collide at link time.
 */
#define romfs_flash_sector_erase   __n64c_romfs_flash_sector_erase
#define romfs_flash_sector_write   __n64c_romfs_flash_sector_write
#define romfs_flash_sector_read    __n64c_romfs_flash_sector_read
#define romfs_get_buffers_sizes    __n64c_romfs_get_buffers_sizes
#define romfs_start                __n64c_romfs_start
#define romfs_format               __n64c_romfs_format
#define romfs_sync                 __n64c_romfs_sync
#define romfs_sync_full            __n64c_romfs_sync_full
#define romfs_free                 __n64c_romfs_free
#define romfs_list                 __n64c_romfs_list
#define romfs_delete               __n64c_romfs_delete
#define romfs_create_file          __n64c_romfs_create_file
#define romfs_write_file           __n64c_romfs_write_file
#define romfs_flush_file           __n64c_romfs_flush_file
#define romfs_close_file           __n64c_romfs_close_file
#define romfs_open_file            __n64c_romfs_open_file
#define romfs_open_read_view       __n64c_romfs_open_read_view
#define romfs_read_map_table       __n64c_romfs_read_map_table
#define romfs_read_file            __n64c_romfs_read_file
#define romfs_tell_file            __n64c_romfs_tell_file
#define romfs_seek_file            __n64c_romfs_seek_file
#define romfs_truncate_file        __n64c_romfs_truncate_file
#define romfs_open_write_path      __n64c_romfs_open_write_path
#define romfs_open_append          __n64c_romfs_open_append
#define romfs_open_append_in_dir   __n64c_romfs_open_append_in_dir
#define romfs_open_append_path     __n64c_romfs_open_append_path
#define romfs_rename               __n64c_romfs_rename
#define romfs_rename_in_dir        __n64c_romfs_rename_in_dir
#define romfs_rename_path          __n64c_romfs_rename_path
#define romfs_get_entry            __n64c_romfs_get_entry
#define romfs_get_entry_in_dir     __n64c_romfs_get_entry_in_dir
#define romfs_get_entry_path       __n64c_romfs_get_entry_path
#define romfs_dir_root             __n64c_romfs_dir_root
#define romfs_dir_open             __n64c_romfs_dir_open
#define romfs_dir_create           __n64c_romfs_dir_create
#define romfs_dir_remove           __n64c_romfs_dir_remove
#define romfs_list_dir             __n64c_romfs_list_dir
#define romfs_create_file_in_dir   __n64c_romfs_create_file_in_dir
#define romfs_open_file_in_dir     __n64c_romfs_open_file_in_dir
#define romfs_delete_in_dir        __n64c_romfs_delete_in_dir
#define romfs_open_path            __n64c_romfs_open_path
#define romfs_create_path          __n64c_romfs_create_path
#define romfs_mkdir_path           __n64c_romfs_mkdir_path
#define romfs_rmdir_path           __n64c_romfs_rmdir_path
#define romfs_dir_open_path        __n64c_romfs_dir_open_path
#define romfs_delete_path          __n64c_romfs_delete_path
#define romfs_strerror             __n64c_romfs_strerror

#include "n64cart_romfs/romfs.c"
#undef romfs_start

/* --------------------------------------------------------------------------
 * Low-level SPI NOR flash access over N64cart PI registers
 * -------------------------------------------------------------------------- */

#define N64C_REG_SYS_CTRL       0x1FD0100Cu
#define N64C_REG_SSI_SR         0x1FD01010u
#define N64C_REG_SSI_DR0        0x1FD01014u

#define N64C_FLASH_CS_HIGH      0x01u
#define N64C_FLASH_MODE_QUAD    0x10u

#define N64C_SSI_SR_TFNF_BITS   0x01u
#define N64C_SSI_SR_RFNE_BITS   0x02u

#define N64C_FLASH_CMD_WREN     0x06u
#define N64C_FLASH_CMD_RDSR     0x05u
#define N64C_FLASH_CMD_JEDEC    0x9Fu

#define N64C_FLASH_CMD_ERASE_24 0x20u
#define N64C_FLASH_CMD_WRITE_24 0x02u
#define N64C_FLASH_CMD_READ_24  0x0Bu

#define N64C_FLASH_CMD_ERASE_32 0x21u
#define N64C_FLASH_CMD_WRITE_32 0x12u
#define N64C_FLASH_CMD_READ_32  0x0Cu

#define N64C_ROMFS_MAX_PATH_LEN    256
#define N64C_ROMFS_DIR_SLOTS       8
#define N64C_ROMFS_PREFIX_MAX      16
#define N64C_ROMFS_DEFAULT_PREFIX  "romfs:/"

typedef struct {
    uint8_t mf;
    uint16_t id;
    uint32_t size_mb;
    const char *name;
} n64c_flash_chip_t;

static const n64c_flash_chip_t n64c_flash_chips[] = {
    { 0xC2, 0x201B, 128, "MX66L1G45G" },
    { 0xEF, 0x4020, 64,  "W25Q512"    },
    { 0xEF, 0x4019, 32,  "W25Q256"    },
    { 0xEF, 0x4018, 16,  "W25Q128"    },
    { 0xEF, 0x4017, 8,   "W25Q64"     },
    { 0xEF, 0x4016, 4,   "W25Q32"     },
    { 0xEF, 0x4015, 2,   "W25Q16"     },
};

static n64cart_flash_info_t n64c_flash_info;
static bool n64c_flash_probed = false;

static bool n64c_romfs_mounted = false;
static char n64c_mount_prefix[N64C_ROMFS_PREFIX_MAX];
static uint16_t *n64c_flash_map = NULL;
static uint8_t *n64c_flash_list = NULL;

static inline uint32_t n64c_pi_read(uint32_t pi_addr)
{
    volatile uint32_t *uncached = (volatile uint32_t *)(pi_addr | 0xA0000000u);
    dma_wait();
    MEMORY_BARRIER();
    return *uncached;
}

static inline void n64c_pi_write(uint32_t pi_addr, uint32_t val)
{
    volatile uint32_t *uncached = (volatile uint32_t *)(pi_addr | 0xA0000000u);
    dma_wait();
    MEMORY_BARRIER();
    *uncached = val;
    MEMORY_BARRIER();
}

static bool n64c_saved_pi_irq = false;
static bool n64c_saved_cart_irq = false;

static void n64c_flash_enter(void)
{
    dma_wait();
    disable_interrupts();
    n64c_saved_pi_irq = ((*MI_MASK) & MI_MASK_PI) != 0;
    n64c_saved_cart_irq = (C0_STATUS() & C0_INTERRUPT_CART) != 0;
    set_PI_interrupt(0);
    set_CART_interrupt(0);
    enable_interrupts();

    uint32_t ctrl = n64c_pi_read(N64C_REG_SYS_CTRL);
    ctrl &= ~N64C_FLASH_MODE_QUAD;
    n64c_pi_write(N64C_REG_SYS_CTRL, ctrl);
}

static void n64c_flash_leave(void)
{
    uint32_t ctrl = n64c_pi_read(N64C_REG_SYS_CTRL);
    ctrl |= N64C_FLASH_MODE_QUAD;
    n64c_pi_write(N64C_REG_SYS_CTRL, ctrl);

    disable_interrupts();
    if (n64c_saved_pi_irq)
        set_PI_interrupt(1);
    if (n64c_saved_cart_irq)
        set_CART_interrupt(1);
    enable_interrupts();
}

static void n64c_flash_cs_force(bool high)
{
    uint32_t ctrl = n64c_pi_read(N64C_REG_SYS_CTRL);
    if (high)
        ctrl |= N64C_FLASH_CS_HIGH;
    else
        ctrl &= ~N64C_FLASH_CS_HIGH;
    n64c_pi_write(N64C_REG_SYS_CTRL, ctrl);
}

static void n64c_flash_put_get(const uint8_t *txbuf, uint8_t *rxbuf, size_t count, size_t rxskip)
{
    size_t tx_remaining = count;
    size_t rx_remaining = count;
    const size_t max_in_flight = 14;

    while (tx_remaining || rx_remaining || rxskip) {
        uint32_t flags = n64c_pi_read(N64C_REG_SSI_SR);
        bool can_put = (flags & N64C_SSI_SR_TFNF_BITS) != 0;
        bool can_get = (flags & N64C_SSI_SR_RFNE_BITS) != 0;

        if (can_put && tx_remaining && (rx_remaining - tx_remaining) < max_in_flight) {
            n64c_pi_write(N64C_REG_SSI_DR0, txbuf ? *txbuf++ : 0);
            --tx_remaining;
        }
        if (can_get && (rx_remaining || rxskip)) {
            uint8_t rxbyte = (uint8_t)(n64c_pi_read(N64C_REG_SSI_DR0) & 0xFFu);
            if (rxskip) {
                --rxskip;
            } else {
                if (rxbuf)
                    *rxbuf++ = rxbyte;
                --rx_remaining;
            }
        }
    }

    n64c_flash_cs_force(true);
}

static void n64c_flash_do_cmd(uint8_t cmd, const uint8_t *txbuf, uint8_t *rxbuf, size_t count)
{
    n64c_flash_cs_force(false);
    n64c_pi_write(N64C_REG_SSI_DR0, cmd);
    n64c_flash_put_get(txbuf, rxbuf, count, 1);
}

static void n64c_flash_wait_ready(void)
{
    uint8_t stat;
    do {
        n64c_flash_do_cmd(N64C_FLASH_CMD_RDSR, NULL, &stat, 1);
    } while (stat & 0x01u);
}

static void n64c_flash_put_cmd_addr(uint8_t cmd, uint32_t addr, bool addr32)
{
    n64c_flash_cs_force(false);
    n64c_pi_write(N64C_REG_SSI_DR0, cmd);
    int addr_bytes = 4;
    if (!addr32) {
        addr <<= 8;
        addr_bytes = 3;
    }
    for (int i = 0; i < addr_bytes; i++) {
        n64c_pi_write(N64C_REG_SSI_DR0, addr >> 24);
        addr <<= 8;
    }
}

static bool n64c_flash_use_addr32(void)
{
    return (n64cart_get_hw_caps() & N64CART_HW_CAP_FLASH_ADDR32) != 0;
}

bool n64cart_flash_get_info(n64cart_flash_info_t *info)
{
    if (!n64cart_is_present())
        return false;

    if (!n64c_flash_probed) {
        uint8_t rxbuf[4] = { 0 };
        n64c_flash_enter();
        n64c_flash_do_cmd(N64C_FLASH_CMD_JEDEC, NULL, rxbuf, sizeof(rxbuf));
        n64c_flash_leave();

        uint8_t mf = rxbuf[0];
        uint16_t id = (uint16_t)(((uint16_t)rxbuf[1] << 8) | rxbuf[2]);
        uint32_t size_bytes = 0;
        const char *name = NULL;

        for (size_t i = 0; i < sizeof(n64c_flash_chips) / sizeof(n64c_flash_chips[0]); i++) {
            if (n64c_flash_chips[i].mf == mf && n64c_flash_chips[i].id == id) {
                size_bytes = n64c_flash_chips[i].size_mb * ROMFS_MB;
                name = n64c_flash_chips[i].name;
                break;
            }
        }

        if (size_bytes == 0 && mf != 0x00u && mf != 0xFFu && rxbuf[2] >= 0x14u && rxbuf[2] <= 0x1Bu) {
            size_bytes = 1u << rxbuf[2];
            name = "JEDEC SPI Flash";
        }

        if (size_bytes == 0)
            return false;

        uint32_t fw_size = n64cart_get_fw_size();
        uint32_t start = romfs_align_flash_start(fw_size);
        if (fw_size == 0 || start == UINT32_MAX || start >= size_bytes)
            return false;

        n64c_flash_info.manufacturer_id = mf;
        n64c_flash_info.device_id = id;
        n64c_flash_info.size_bytes = size_bytes;
        n64c_flash_info.romfs_start = start;
        n64c_flash_info.name = name;
        n64c_flash_probed = true;
    }

    if (info)
        *info = n64c_flash_info;
    return true;
}

/* --------------------------------------------------------------------------
 * ROMFS flash callbacks (guarded against overwriting cartridge firmware)
 * -------------------------------------------------------------------------- */

bool romfs_flash_sector_erase(uint32_t offset)
{
    if (!n64c_flash_probed ||
            !romfs_flash_sector_in_range(offset, n64c_flash_info.romfs_start, n64c_flash_info.size_bytes)) {
        return false;
    }

    bool addr32 = n64c_flash_use_addr32();
    uint8_t cmd = addr32 ? N64C_FLASH_CMD_ERASE_32 : N64C_FLASH_CMD_ERASE_24;
    size_t cmd_len = addr32 ? 5 : 4;

    n64c_flash_enter();
    n64c_flash_do_cmd(N64C_FLASH_CMD_WREN, NULL, NULL, 0);
    n64c_flash_put_cmd_addr(cmd, offset, addr32);
    n64c_flash_put_get(NULL, NULL, 0, cmd_len);
    n64c_flash_wait_ready();
    n64c_flash_leave();
    return true;
}

bool romfs_flash_sector_write(uint32_t offset, uint8_t *buffer)
{
    if (!buffer || !n64c_flash_probed ||
            !romfs_flash_sector_in_range(offset, n64c_flash_info.romfs_start, n64c_flash_info.size_bytes)) {
        return false;
    }

    bool addr32 = n64c_flash_use_addr32();
    uint8_t cmd = addr32 ? N64C_FLASH_CMD_WRITE_32 : N64C_FLASH_CMD_WRITE_24;
    size_t cmd_len = addr32 ? 5 : 4;

    n64c_flash_enter();
    for (uint32_t i = 0; i < ROMFS_FLASH_SECTOR; i += 256) {
        n64c_flash_do_cmd(N64C_FLASH_CMD_WREN, NULL, NULL, 0);
        n64c_flash_put_cmd_addr(cmd, offset + i, addr32);
        n64c_flash_put_get(&buffer[i], NULL, 256, cmd_len);
        n64c_flash_wait_ready();
    }
    n64c_flash_leave();
    return true;
}

bool romfs_flash_sector_read(uint32_t offset, uint8_t *buffer, uint32_t need)
{
    if (!buffer || !n64c_flash_probed || offset > n64c_flash_info.size_bytes ||
            need > n64c_flash_info.size_bytes - offset) {
        return false;
    }
    if (need == 0)
        return true;

    bool addr32 = n64c_flash_use_addr32();
    uint8_t cmd = addr32 ? N64C_FLASH_CMD_READ_32 : N64C_FLASH_CMD_READ_24;
    size_t cmd_len = addr32 ? 5 : 4;

    n64c_flash_enter();
    n64c_flash_put_cmd_addr(cmd, offset, addr32);
    n64c_pi_write(N64C_REG_SSI_DR0, 0); /* Fast-read dummy byte */
    n64c_flash_put_get(NULL, buffer, need, cmd_len + 1);
    n64c_flash_leave();
    return true;
}

/* --------------------------------------------------------------------------
 * Newlib filesystem_t bridge
 * -------------------------------------------------------------------------- */

typedef struct {
    romfs_file file;
    romfs_file read_file;
    uint8_t *io_buffer;
    char path[N64C_ROMFS_MAX_PATH_LEN];
    bool readable;
    bool writable;
    bool append;
} n64c_romfs_handle_t;

typedef struct {
    bool in_use;
    romfs_dir dir;
    romfs_file iter;
} n64c_romfs_dir_cookie_t;

static n64c_romfs_dir_cookie_t n64c_dir_cookies[N64C_ROMFS_DIR_SLOTS];

static int n64c_errno_from_romfs(uint32_t err)
{
    switch (err) {
    case ROMFS_NOERR:                 return 0;
    case ROMFS_ERR_NO_IO_BUFFER:      return ENOMEM;
    case ROMFS_ERR_NO_ENTRY:
    case ROMFS_ERR_DIR_INVALID:       return ENOENT;
    case ROMFS_ERR_NO_FREE_ENTRIES:
    case ROMFS_ERR_NO_SPACE:
    case ROMFS_ERR_DIR_LIMIT:         return ENOSPC;
    case ROMFS_ERR_FILE_EXISTS:       return EEXIST;
    case ROMFS_ERR_FILE_DATA_TOO_BIG:
    case ROMFS_ERR_BUFFER_TOO_SMALL:  return ENAMETOOLONG;
    case ROMFS_ERR_DIR_NOT_EMPTY:     return ENOTEMPTY;
    case ROMFS_ERR_OPERATION:         return EINVAL;
    case ROMFS_ERR_BUSY:              return EBUSY;
    case ROMFS_ERR_IO:
    default:                          return EIO;
    }
}

static const char *n64c_strip_prefix(const char *path)
{
    size_t prefix_len = strlen(n64c_mount_prefix);
    if (prefix_len > 0 && strncmp(path, n64c_mount_prefix, prefix_len) == 0)
        return path + prefix_len;
    return path;
}

static int n64c_build_path(const char *path, char *out, size_t out_size)
{
    if (!path || !out || out_size < 2)
        return -1;

    const char *trimmed = n64c_strip_prefix(path);
    if (trimmed[0] == '\0')
        trimmed = "/";

    if (trimmed[0] != '/') {
        int written = snprintf(out, out_size, "/%s", trimmed);
        if (written < 0 || (size_t)written >= out_size)
            return -1;
    } else {
        if (strlen(trimmed) >= out_size)
            return -1;
        strcpy(out, trimmed);
    }
    return 0;
}

static int n64c_prepare_read_view(n64c_romfs_handle_t *handle, uint32_t *position)
{
    uint32_t pos = 0;
    if (romfs_tell_file(&handle->file, &pos) != ROMFS_NOERR) {
        errno = EINVAL;
        return -1;
    }

    romfs_close_file(&handle->read_file);
    memset(&handle->read_file, 0, sizeof(handle->read_file));
    uint32_t err = romfs_open_read_view(&handle->file, &handle->read_file, NULL);
    if (err != ROMFS_NOERR) {
        errno = n64c_errno_from_romfs(err);
        return -1;
    }

    if (position)
        *position = pos;

    if (pos >= handle->read_file.entry.size)
        return 0;

    if (pos > INT32_MAX || romfs_seek_file(&handle->read_file, (int32_t)pos, SEEK_SET) != ROMFS_NOERR) {
        romfs_close_file(&handle->read_file);
        errno = EINVAL;
        return -1;
    }
    return 0;
}

static void n64c_to_stat(const romfs_entry *entry, struct stat *st)
{
    memset(st, 0, sizeof(*st));
    st->st_size = (off_t)entry->size;
    st->st_mode = S_IRUSR | S_IWUSR | S_IRGRP | S_IROTH;
    if (entry->attr.names.type == ROMFS_TYPE_DIR)
        st->st_mode |= S_IFDIR;
    else
        st->st_mode |= S_IFREG;
}

static void n64c_fill_dir(dir_t *dir, const romfs_file *entry)
{
    const romfs_entry *e = &entry->entry;
    strncpy(dir->d_name, e->name, sizeof(dir->d_name) - 1);
    dir->d_name[sizeof(dir->d_name) - 1] = '\0';
    dir->d_type = (e->attr.names.type == ROMFS_TYPE_DIR) ? DT_DIR : DT_REG;
    dir->d_size = (dir->d_type == DT_DIR) ? -1 : (int64_t)e->size;
}

static n64c_romfs_dir_cookie_t *n64c_alloc_cookie(void)
{
    for (int i = 0; i < N64C_ROMFS_DIR_SLOTS; i++) {
        if (!n64c_dir_cookies[i].in_use) {
            n64c_dir_cookies[i].in_use = true;
            memset(&n64c_dir_cookies[i].iter, 0, sizeof(n64c_dir_cookies[i].iter));
            return &n64c_dir_cookies[i];
        }
    }
    return NULL;
}

static void n64c_release_cookie(uint32_t cookie)
{
    if (cookie == 0)
        return;
    uint32_t idx = cookie - 1;
    if (idx < N64C_ROMFS_DIR_SLOTS) {
        n64c_dir_cookies[idx].in_use = false;
        memset(&n64c_dir_cookies[idx].iter, 0, sizeof(n64c_dir_cookies[idx].iter));
    }
}

static n64c_romfs_dir_cookie_t *n64c_get_cookie(uint32_t cookie)
{
    if (cookie == 0)
        return NULL;
    uint32_t idx = cookie - 1;
    if (idx >= N64C_ROMFS_DIR_SLOTS)
        return NULL;
    return n64c_dir_cookies[idx].in_use ? &n64c_dir_cookies[idx] : NULL;
}

static void *n64c_fs_open(char *name, int flags)
{
    char abs_path[N64C_ROMFS_MAX_PATH_LEN];
    if (n64c_build_path(name, abs_path, sizeof(abs_path)) != 0) {
        errno = ENAMETOOLONG;
        return NULL;
    }

    int access_mode = flags & O_ACCMODE;
    bool writable = (access_mode == O_WRONLY || access_mode == O_RDWR);
    bool readable = (access_mode == O_RDONLY || access_mode == O_RDWR);
    bool create = (flags & O_CREAT) != 0;
    bool append = (flags & O_APPEND) != 0;
    bool trunc = (flags & O_TRUNC) != 0;

    if ((!readable && !writable) || (trunc && !writable)) {
        errno = EINVAL;
        return NULL;
    }

    n64c_romfs_handle_t *handle = calloc(1, sizeof(*handle));
    if (!handle) {
        errno = ENOMEM;
        return NULL;
    }

    if (writable) {
        handle->io_buffer = malloc(ROMFS_FLASH_SECTOR);
        if (!handle->io_buffer) {
            free(handle);
            errno = ENOMEM;
            return NULL;
        }
    }

    strncpy(handle->path, abs_path, sizeof(handle->path) - 1);
    handle->path[sizeof(handle->path) - 1] = '\0';
    handle->readable = readable;
    handle->writable = writable;
    handle->append = append;

    uint32_t err = ROMFS_NOERR;
    int open_errno = 0;
    bool created = false;

    romfs_entry existing;
    bool exists = romfs_get_entry_path(abs_path, &existing) == ROMFS_NOERR;
    if (exists) {
        if (create && (flags & O_EXCL)) {
            err = ROMFS_ERR_FILE_EXISTS;
        } else if (existing.attr.names.type == ROMFS_TYPE_DIR) {
            open_errno = EISDIR;
        } else if (writable &&
                   (existing.attr.names.mode != ROMFS_MODE_READWRITE ||
                    existing.attr.names.type <= ROMFS_TYPE_FLASHMAP)) {
            open_errno = EACCES;
        }
        if (open_errno != 0)
            err = ROMFS_ERR_OPERATION;
    } else if (create) {
        if (!writable) {
            handle->io_buffer = malloc(ROMFS_FLASH_SECTOR);
            if (!handle->io_buffer) {
                open_errno = ENOMEM;
                err = ROMFS_ERR_OPERATION;
            }
        }
        if (err == ROMFS_NOERR) {
            err = romfs_create_path(abs_path, &handle->file, ROMFS_MODE_READWRITE,
                                    ROMFS_TYPE_MISC, handle->io_buffer, true);
        }
        created = (err == ROMFS_NOERR);
        if (err == ROMFS_ERR_FILE_EXISTS && !(flags & O_EXCL))
            err = ROMFS_NOERR;
    }

    if (err == ROMFS_NOERR && !created) {
        if (writable)
            err = romfs_open_write_path(abs_path, &handle->file, handle->io_buffer);
        else
            err = romfs_open_path(abs_path, &handle->file, NULL);
    }

    if (err == ROMFS_NOERR && created && !writable) {
        err = romfs_close_file(&handle->file);
        if (err == ROMFS_NOERR)
            err = romfs_open_path(abs_path, &handle->file, NULL);
    }
    if (err == ROMFS_NOERR && trunc)
        err = romfs_truncate_file(&handle->file, 0);

    if (err != ROMFS_NOERR) {
        if (open_errno == 0)
            open_errno = n64c_errno_from_romfs(err);
        romfs_close_file(&handle->read_file);
        romfs_close_file(&handle->file);
        free(handle->io_buffer);
        free(handle);
        errno = open_errno;
        return NULL;
    }

    if (!writable) {
        free(handle->io_buffer);
        handle->io_buffer = NULL;
    }
    return handle;
}

static int n64c_fs_close(void *file)
{
    n64c_romfs_handle_t *handle = (n64c_romfs_handle_t *)file;
    if (!handle) {
        errno = EBADF;
        return -1;
    }

    romfs_close_file(&handle->read_file);
    uint32_t err = romfs_close_file(&handle->file);
    free(handle->io_buffer);
    free(handle);
    if (err != ROMFS_NOERR) {
        errno = n64c_errno_from_romfs(err);
        return -1;
    }
    return 0;
}

static int n64c_fs_read(void *file, uint8_t *ptr, int len)
{
    n64c_romfs_handle_t *handle = (n64c_romfs_handle_t *)file;
    if (!handle || !handle->readable) {
        errno = EBADF;
        return -1;
    }
    if (len < 0) {
        errno = EINVAL;
        return -1;
    }

    romfs_file *rf = &handle->file;
    bool from_shadow = (handle->file.op == ROMFS_OP_WRITE);
    uint32_t position = 0;
    if (from_shadow) {
        if (n64c_prepare_read_view(handle, &position) != 0)
            return -1;
        if (position >= handle->read_file.entry.size) {
            romfs_close_file(&handle->read_file);
            return 0;
        }
        rf = &handle->read_file;
    } else if (handle->file.op != ROMFS_OP_READ) {
        errno = EBADF;
        return -1;
    }

    int ret = (int)romfs_read_file(ptr, (uint32_t)len, rf);
    uint32_t read_err = rf->err;
    if (ret == 0 && read_err != ROMFS_NOERR && read_err != ROMFS_ERR_EOF) {
        if (from_shadow)
            romfs_close_file(&handle->read_file);
        errno = n64c_errno_from_romfs(read_err);
        return -1;
    }

    if (from_shadow) {
        uint32_t new_pos = 0;
        uint32_t tell_err = romfs_tell_file(rf, &new_pos);
        romfs_close_file(rf);
        if (tell_err != ROMFS_NOERR || new_pos > INT32_MAX ||
                romfs_seek_file(&handle->file, (int32_t)new_pos, SEEK_SET) != ROMFS_NOERR) {
            errno = EINVAL;
            return -1;
        }
    }

    if (read_err != ROMFS_NOERR && read_err != ROMFS_ERR_EOF)
        errno = n64c_errno_from_romfs(read_err);
    return ret;
}

static int n64c_fs_write(void *file, uint8_t *ptr, int len)
{
    n64c_romfs_handle_t *handle = (n64c_romfs_handle_t *)file;
    if (!handle || !handle->writable || handle->file.op != ROMFS_OP_WRITE) {
        errno = EBADF;
        return -1;
    }
    if (len < 0) {
        errno = EINVAL;
        return -1;
    }
    if (handle->append && romfs_seek_file(&handle->file, 0, SEEK_END) != ROMFS_NOERR) {
        errno = EINVAL;
        return -1;
    }

    int ret = (int)romfs_write_file(ptr, (uint32_t)len, &handle->file);
    if (handle->file.err != ROMFS_NOERR) {
        errno = n64c_errno_from_romfs(handle->file.err);
        return ret > 0 ? ret : -1;
    }
    return ret;
}

static int n64c_fs_ftruncate(void *file, int length)
{
    n64c_romfs_handle_t *handle = (n64c_romfs_handle_t *)file;
    if (!handle || !handle->writable || handle->file.op != ROMFS_OP_WRITE) {
        errno = EBADF;
        return -1;
    }
    if (length < 0) {
        errno = EINVAL;
        return -1;
    }

    uint32_t err = romfs_truncate_file(&handle->file, (uint32_t)length);
    if (err != ROMFS_NOERR) {
        errno = n64c_errno_from_romfs(err);
        return -1;
    }
    return 0;
}

static int n64c_fs_lseek(void *file, int ptr, int dir)
{
    n64c_romfs_handle_t *handle = (n64c_romfs_handle_t *)file;
    if (!handle) {
        errno = EBADF;
        return -1;
    }
    if (romfs_seek_file(&handle->file, ptr, dir) != ROMFS_NOERR) {
        errno = EINVAL;
        return -1;
    }
    uint32_t pos = 0;
    romfs_tell_file(&handle->file, &pos);
    return (int)pos;
}

static int n64c_fs_fstat(void *file, struct stat *st)
{
    n64c_romfs_handle_t *handle = (n64c_romfs_handle_t *)file;
    if (!handle) {
        errno = EBADF;
        return -1;
    }
    n64c_to_stat(&handle->file.entry, st);
    return 0;
}

static int n64c_fs_stat(char *name, struct stat *st)
{
    char abs_path[N64C_ROMFS_MAX_PATH_LEN];
    if (n64c_build_path(name, abs_path, sizeof(abs_path)) != 0) {
        errno = ENAMETOOLONG;
        return -1;
    }

    romfs_entry entry;
    uint32_t err = romfs_get_entry_path(abs_path, &entry);
    if (err != ROMFS_NOERR) {
        errno = n64c_errno_from_romfs(err);
        return -1;
    }
    n64c_to_stat(&entry, st);
    return 0;
}

static int n64c_fs_unlink(char *name)
{
    char abs_path[N64C_ROMFS_MAX_PATH_LEN];
    if (n64c_build_path(name, abs_path, sizeof(abs_path)) != 0) {
        errno = ENAMETOOLONG;
        return -1;
    }

    uint32_t err = romfs_delete_path(abs_path);
    if (err != ROMFS_NOERR) {
        errno = n64c_errno_from_romfs(err);
        return -1;
    }
    return 0;
}

static int n64c_fs_mkdir(char *path, mode_t mode)
{
    (void)mode;
    char abs_path[N64C_ROMFS_MAX_PATH_LEN];
    if (n64c_build_path(path, abs_path, sizeof(abs_path)) != 0) {
        errno = ENAMETOOLONG;
        return -1;
    }

    uint32_t err = romfs_mkdir_path(abs_path, true, NULL);
    if (err != ROMFS_NOERR) {
        errno = n64c_errno_from_romfs(err);
        return -1;
    }
    return 0;
}

static int n64c_fs_utimes(const char *path, const struct timeval times[2])
{
    (void)times;
    char abs_path[N64C_ROMFS_MAX_PATH_LEN];
    if (n64c_build_path(path, abs_path, sizeof(abs_path)) != 0) {
        errno = ENAMETOOLONG;
        return -1;
    }

    romfs_entry entry;
    uint32_t err = romfs_get_entry_path(abs_path, &entry);
    if (err != ROMFS_NOERR) {
        errno = n64c_errno_from_romfs(err);
        return -1;
    }
    return 0;
}

static int n64c_fs_findfirst(char *path, dir_t *dir)
{
    char abs_path[N64C_ROMFS_MAX_PATH_LEN];
    if (n64c_build_path(path, abs_path, sizeof(abs_path)) != 0) {
        errno = ENAMETOOLONG;
        return -1;
    }

    n64c_romfs_dir_cookie_t *cookie = n64c_alloc_cookie();
    if (!cookie) {
        errno = ENFILE;
        return -1;
    }

    uint32_t err;
    if (strcmp(abs_path, "/") == 0)
        err = romfs_dir_root(&cookie->dir);
    else
        err = romfs_dir_open_path(abs_path, &cookie->dir);

    if (err != ROMFS_NOERR) {
        cookie->in_use = false;
        errno = ENOENT;
        return -1;
    }

    err = romfs_list_dir(&cookie->iter, true, &cookie->dir, true);
    if (err == ROMFS_ERR_NO_FREE_ENTRIES) {
        cookie->in_use = false;
        return -1;
    }
    if (err != ROMFS_NOERR) {
        cookie->in_use = false;
        errno = EIO;
        return -1;
    }

    n64c_fill_dir(dir, &cookie->iter);
    dir->d_cookie = (uint32_t)(cookie - n64c_dir_cookies + 1);
    return 0;
}

static int n64c_fs_findnext(dir_t *dir)
{
    n64c_romfs_dir_cookie_t *cookie = n64c_get_cookie(dir->d_cookie);
    if (!cookie) {
        errno = EINVAL;
        return -1;
    }

    uint32_t err = romfs_list_dir(&cookie->iter, false, &cookie->dir, true);
    if (err == ROMFS_NOERR) {
        n64c_fill_dir(dir, &cookie->iter);
        return 0;
    }

    n64c_release_cookie(dir->d_cookie);
    if (err == ROMFS_ERR_NO_FREE_ENTRIES)
        return -1;

    errno = EIO;
    return -1;
}

static int n64c_fs_findnext2(const char *path, dir_t *dir)
{
    (void)path;
    return n64c_fs_findnext(dir);
}

static filesystem_t n64c_romfs_fs = {
    .thread_safe = false,
    .open        = n64c_fs_open,
    .fstat       = n64c_fs_fstat,
    .stat        = n64c_fs_stat,
    .lseek       = n64c_fs_lseek,
    .read        = n64c_fs_read,
    .write       = n64c_fs_write,
    .close       = n64c_fs_close,
    .unlink      = n64c_fs_unlink,
    .findfirst   = n64c_fs_findfirst,
    .findnext    = n64c_fs_findnext,
    .findnext2   = n64c_fs_findnext2,
    .ftruncate   = n64c_fs_ftruncate,
    .mkdir       = n64c_fs_mkdir,
    .ioctl       = NULL,
    .utimes      = n64c_fs_utimes,
};

/* --------------------------------------------------------------------------
 * Public ROMFS lifecycle and helper API
 * -------------------------------------------------------------------------- */

int n64cart_romfs_init(const char *prefix)
{
    if (!prefix)
        prefix = N64C_ROMFS_DEFAULT_PREFIX;

    size_t plen = strlen(prefix);
    if (plen < 3 || plen >= sizeof(n64c_mount_prefix) ||
            prefix[plen - 2] != ':' || prefix[plen - 1] != '/') {
        errno = EINVAL;
        return -1;
    }

    if (n64c_romfs_mounted) {
        if (strcmp(n64c_mount_prefix, prefix) == 0)
            return 0;
        errno = EBUSY;
        return -1;
    }

    n64cart_flash_info_t info;
    if (!n64cart_flash_get_info(&info)) {
        errno = ENODEV;
        return -1;
    }

    uint32_t map_size = 0;
    uint32_t list_size = 0;
    romfs_get_buffers_sizes(info.size_bytes, &map_size, &list_size);
    if (map_size == 0 || list_size == 0) {
        errno = EIO;
        return -1;
    }

    n64c_flash_map = (uint16_t *)malloc(map_size);
    n64c_flash_list = (uint8_t *)malloc(list_size);
    if (!n64c_flash_map || !n64c_flash_list) {
        free(n64c_flash_map);
        free(n64c_flash_list);
        n64c_flash_map = NULL;
        n64c_flash_list = NULL;
        errno = ENOMEM;
        return -1;
    }

    if (!__n64c_romfs_start(info.romfs_start, info.size_bytes, n64c_flash_map, n64c_flash_list)) {
        free(n64c_flash_map);
        free(n64c_flash_list);
        n64c_flash_map = NULL;
        n64c_flash_list = NULL;
        errno = EIO;
        return -1;
    }

    strcpy(n64c_mount_prefix, prefix);
    memset(n64c_dir_cookies, 0, sizeof(n64c_dir_cookies));

    if (attach_filesystem(n64c_mount_prefix, &n64c_romfs_fs) != 0) {
        free(n64c_flash_map);
        free(n64c_flash_list);
        n64c_flash_map = NULL;
        n64c_flash_list = NULL;
        n64c_mount_prefix[0] = '\0';
        errno = EBUSY;
        return -1;
    }

    n64c_romfs_mounted = true;
    return 0;
}

int n64cart_romfs_close(void)
{
    if (!n64c_romfs_mounted) {
        errno = ENODEV;
        return -1;
    }

    (void)romfs_sync();
    int res = detach_filesystem(n64c_mount_prefix);
    free(n64c_flash_map);
    free(n64c_flash_list);
    n64c_flash_map = NULL;
    n64c_flash_list = NULL;
    n64c_mount_prefix[0] = '\0';
    memset(n64c_dir_cookies, 0, sizeof(n64c_dir_cookies));
    n64c_romfs_mounted = false;
    return res;
}

int n64cart_romfs_sync(void)
{
    if (!n64c_romfs_mounted) {
        errno = ENODEV;
        return -1;
    }

    uint32_t err = romfs_sync();
    if (err != ROMFS_NOERR) {
        errno = n64c_errno_from_romfs(err);
        return -1;
    }
    return 0;
}

uint32_t n64cart_romfs_free_bytes(void)
{
    if (!n64c_romfs_mounted)
        return 0;
    return romfs_free();
}

int n64cart_romfs_rename(const char *oldpath, const char *newpath)
{
    if (!n64c_romfs_mounted) {
        errno = ENODEV;
        return -1;
    }
    if (!oldpath || !newpath) {
        errno = EINVAL;
        return -1;
    }

    char old_abs[N64C_ROMFS_MAX_PATH_LEN];
    char new_abs[N64C_ROMFS_MAX_PATH_LEN];
    if (n64c_build_path(oldpath, old_abs, sizeof(old_abs)) != 0 ||
            n64c_build_path(newpath, new_abs, sizeof(new_abs)) != 0) {
        errno = ENAMETOOLONG;
        return -1;
    }

    uint32_t err = romfs_rename_path(old_abs, new_abs, false);
    if (err == ROMFS_ERR_FILE_EXISTS) {
        romfs_entry old_entry, new_entry;
        uint32_t old_err = romfs_get_entry_path(old_abs, &old_entry);
        uint32_t new_err = romfs_get_entry_path(new_abs, &new_entry);
        if (old_err != ROMFS_NOERR || new_err != ROMFS_NOERR) {
            errno = n64c_errno_from_romfs(old_err != ROMFS_NOERR ? old_err : new_err);
            return -1;
        }
        if (old_entry.attr.names.type == ROMFS_TYPE_DIR ||
                new_entry.attr.names.type == ROMFS_TYPE_DIR) {
            errno = EEXIST;
            return -1;
        }
        err = romfs_delete_path(new_abs);
        if (err == ROMFS_NOERR)
            err = romfs_rename_path(old_abs, new_abs, false);
    }

    if (err != ROMFS_NOERR) {
        errno = n64c_errno_from_romfs(err);
        return -1;
    }
    return 0;
}

int n64cart_romfs_rmdir(const char *path)
{
    if (!n64c_romfs_mounted) {
        errno = ENODEV;
        return -1;
    }
    if (!path) {
        errno = EINVAL;
        return -1;
    }

    char abs_path[N64C_ROMFS_MAX_PATH_LEN];
    if (n64c_build_path(path, abs_path, sizeof(abs_path)) != 0) {
        errno = ENAMETOOLONG;
        return -1;
    }

    uint32_t err = romfs_rmdir_path(abs_path);
    if (err != ROMFS_NOERR) {
        errno = n64c_errno_from_romfs(err);
        return -1;
    }
    return 0;
}
