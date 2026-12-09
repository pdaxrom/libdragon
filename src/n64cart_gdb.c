/**
 * @file n64cart_gdb.c
 * @brief GDB Remote Serial Protocol (RSP) server stub over N64cart UART
 * @ingroup n64cart
 */

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "cop0.h"
#include "debug.h"
#include "dma.h"
#include "exception.h"
#include "interrupt.h"
#include "mi.h"
#include "n64cart.h"
#include "n64sys.h"
#include "timer.h"
#include "vi.h"

/* --------------------------------------------------------------------------
 * Configuration & constants
 * -------------------------------------------------------------------------- */

#define GDB_BUF_SIZE            2048
#define GDB_MAX_BREAKPOINTS     32
#define GDB_MAX_STEP_BPS        2
#define GDB_NUM_RAW_REGS        90   /* mips64-elf-gdb raw register table */
#define GDB_POLL_INTERVAL_US    2000  /* 500 Hz poll (<24 B @ 115200, fits 32 B RX FIFO) */

/* MIPS BREAK instructions distinguished by immediate code [25:16] (gas `break N`) */
#define MIPS_BREAK_SW           0x0000000Du /* break 0: GDB Z0 breakpoint */
#define MIPS_BREAK_MANUAL       0x0001000Du /* break 1: n64cart_gdb_breakpoint() */
#define MIPS_BREAK_STEP         0x0002000Du /* break 2: internal single-step */

/* POSIX signal numbers used by GDB RSP */
#define GDB_SIG_INT             2
#define GDB_SIG_ILL             4
#define GDB_SIG_TRAP            5
#define GDB_SIG_FPE             8
#define GDB_SIG_BUS             10
#define GDB_SIG_SEGV            11

/* Defined in inthandler.S */
extern void (*__n64cart_gdb_async_handler)(reg_block_t *regs);
extern volatile uint8_t __n64cart_gdb_async_break;

/* Defined in debug.c (optional console redirection into GDB $O packets) */
extern void (*__n64cart_gdb_console_hook)(const uint8_t *data, int len);

/* Defined in timer.c (keeps active timer deadlines in sync with C0_COUNT) */
extern void __timer_resync(uint32_t now, uint32_t shift);

typedef struct {
    bool active;
    uint32_t addr;
    uint32_t orig_insn;
} gdb_bp_t;

typedef struct {
    bool active;
    uint32_t addr;      /* Original virtual address requested by GDB */
    uint32_t phys_addr; /* Exact physical address (WatchLo masks down to 8-byte) */
    uint32_t len;       /* Watchpoint byte length requested by GDB */
    uint8_t type;       /* 2=write, 3=read, 4=access */
} gdb_watch_t;

static bool gdb_inited = false;
static bool gdb_attached = false;
static bool gdb_in_stub = false;
static bool gdb_use_hw_irq = false;
static bool gdb_use_quiet = false;
static volatile bool gdb_tx_busy = false;
static bool gdb_no_ack = false;
static bool gdb_saw_ctrl_c = false;
static volatile bool gdb_async_from_pkt = false;
static int gdb_pending_char = -1;
static uint8_t gdb_last_signal = GDB_SIG_TRAP;

static exception_handler_t gdb_prev_exc_handler = NULL;
static timer_link_t *gdb_poll_timer = NULL;

static gdb_bp_t gdb_sw_bps[GDB_MAX_BREAKPOINTS];
static gdb_bp_t gdb_step_bps[GDB_MAX_STEP_BPS];
static gdb_watch_t gdb_watch;

/* Re-arm state when stepping past a Z0 breakpoint or completing a precise watchpoint */
static bool gdb_rearm_continue = false;
static bool gdb_watch_pending_report = false;
static bool gdb_user_stepping = false;
static bool gdb_step_ie_masked = false;
static bool gdb_step_was_mtc0_sr = false;
static uint32_t gdb_step_saved_ie = 0;
static int gdb_rearm_sw_bp_idx = -1;

/* Reentrant memory fault guard for safe memory peeks/pokes */
static volatile bool gdb_mem_fault_guard = false;
static volatile bool gdb_mem_fault_occurred = false;

static char gdb_rx_buf[GDB_BUF_SIZE];
static char gdb_tx_buf[GDB_BUF_SIZE];

static const char hex_chars[16] = "0123456789abcdef";

/* --------------------------------------------------------------------------
 * Hex & parsing helpers
 * -------------------------------------------------------------------------- */

static int hex_val(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

static uint64_t parse_hex_u64(const char **p)
{
    uint64_t v = 0;
    while (**p) {
        int d = hex_val(**p);
        if (d < 0)
            break;
        v = (v << 4) | (uint64_t)d;
        (*p)++;
    }
    return v;
}

static char *append_hex_u64_be(char *dst, uint64_t val)
{
    for (int i = 60; i >= 0; i -= 4) {
        *dst++ = hex_chars[(val >> i) & 0xFu];
    }
    return dst;
}

static bool parse_hex_u64_be(const char *src, uint64_t *out)
{
    uint64_t v = 0;
    for (int i = 0; i < 16; i++) {
        int d = hex_val(src[i]);
        if (d < 0)
            return false;
        v = (v << 4) | (uint64_t)d;
    }
    *out = v;
    return true;
}

/* --------------------------------------------------------------------------
 * Low-level UART blocking I/O & RSP packet framing
 * -------------------------------------------------------------------------- */

static uint8_t gdb_uart_getc_blocking(void)
{
    if (gdb_pending_char >= 0) {
        uint8_t c = (uint8_t)gdb_pending_char;
        gdb_pending_char = -1;
        return c;
    }

    int c;
    do {
        c = n64cart_uart_read_byte();
    } while (c < 0);
    return (uint8_t)c;
}

static void gdb_uart_putc_reliable(uint8_t byte)
{
    /* Retry briefly so slow host terminals never truncate a packet */
    for (int attempt = 0; attempt < 50; attempt++) {
        if (n64cart_uart_write_byte(byte))
            return;
    }
}

static void gdb_send_packet(const char *data, size_t len)
{
    uint8_t csum = 0;
    for (size_t i = 0; i < len; i++) {
        csum = (uint8_t)(csum + (uint8_t)data[i]);
    }

    for (int retries = 0; retries < 5; retries++) {
        gdb_uart_putc_reliable('$');
        for (size_t i = 0; i < len; i++) {
            gdb_uart_putc_reliable((uint8_t)data[i]);
        }
        gdb_uart_putc_reliable('#');
        gdb_uart_putc_reliable((uint8_t)hex_chars[(csum >> 4) & 0xFu]);
        gdb_uart_putc_reliable((uint8_t)hex_chars[csum & 0xFu]);

        if (gdb_no_ack)
            return;

        uint8_t ack = gdb_uart_getc_blocking();
        if (ack == '+')
            return;
        if (ack == 0x03) {
            __n64cart_gdb_async_break = 1;
            return;
        }
        if (ack == '$') {
            /* Host already started sending next packet; keep it */
            gdb_pending_char = '$';
            return;
        }
        if (ack != '-')
            return;
    }
}

static void gdb_send_str(const char *s)
{
    gdb_send_packet(s, strlen(s));
}

static int gdb_recv_packet(char *buf, size_t cap)
{
    for (;;) {
        uint8_t c;
        do {
            c = gdb_uart_getc_blocking();
            if (c == 0x03) {
                gdb_saw_ctrl_c = true;
            }
        } while (c != '$');

        uint8_t csum = 0;
        size_t len = 0;
        bool overflow = false;

        for (;;) {
            c = gdb_uart_getc_blocking();
            if (c == '$') {
                /* Restart packet on unescaped '$' */
                csum = 0;
                len = 0;
                overflow = false;
                continue;
            }
            if (c == '#')
                break;

            csum = (uint8_t)(csum + c);
            if (c == '}') {
                uint8_t esc = gdb_uart_getc_blocking();
                csum = (uint8_t)(csum + esc);
                c = (uint8_t)(esc ^ 0x20u);
            }
            if (len + 1 < cap) {
                buf[len++] = (char)c;
            } else {
                overflow = true;
            }
        }

        int hi = hex_val((char)gdb_uart_getc_blocking());
        int lo = hex_val((char)gdb_uart_getc_blocking());
        uint8_t rx_sum = (uint8_t)((hi << 4) | lo);

        if (!overflow && hi >= 0 && lo >= 0 && rx_sum == csum) {
            buf[len] = '\0';
            if (!gdb_no_ack)
                gdb_uart_putc_reliable('+');
            return (int)len;
        }

        if (!gdb_no_ack)
            gdb_uart_putc_reliable('-');
    }
}

/* --------------------------------------------------------------------------
 * Safe memory access & cache maintenance
 * -------------------------------------------------------------------------- */

static bool gdb_is_rdram_kseg0(uint32_t addr, uint32_t len)
{
    uint32_t ram_end = 0x80000000u + (uint32_t)get_memory_size();
    return addr >= 0x80000000u && addr < ram_end && len <= (ram_end - addr);
}

static bool gdb_is_rdram_kseg1(uint32_t addr, uint32_t len)
{
    uint32_t ram_end = 0xA0000000u + (uint32_t)get_memory_size();
    return addr >= 0xA0000000u && addr < ram_end && len <= (ram_end - addr);
}

static bool gdb_is_mmio_or_rom(uint32_t addr, uint32_t len)
{
    if (len == 0)
        return true;
    if (addr < 0xA4000000u || addr >= 0xC0000000u)
        return false;
    if (len > (0xC0000000u - addr))
        return false;
    /* Do not read/write our own UART FIFO registers from GDB memory dumps */
    uint32_t end = addr + len;
    if (addr < 0xBFD01008u && end > 0xBFD01000u)
        return false;
    return true;
}

static bool gdb_safe_read8(uint32_t addr, uint8_t *out)
{
    uint8_t val = 0;
    gdb_mem_fault_occurred = false;
    gdb_mem_fault_guard = true;
    asm volatile(
        ".set push\n"
        ".set noreorder\n"
        "lbu %0, 0(%1)\n"
        ".set pop\n"
        : "=r"(val)
        : "r"(addr)
        : "memory"
    );
    gdb_mem_fault_guard = false;
    if (gdb_mem_fault_occurred)
        return false;
    *out = val;
    return true;
}

static bool gdb_safe_read32(uint32_t addr, uint32_t *out)
{
    uint32_t val = 0;
    gdb_mem_fault_occurred = false;
    gdb_mem_fault_guard = true;
    asm volatile(
        ".set push\n"
        ".set noreorder\n"
        "lw %0, 0(%1)\n"
        ".set pop\n"
        : "=r"(val)
        : "r"(addr)
        : "memory"
    );
    gdb_mem_fault_guard = false;
    if (gdb_mem_fault_occurred)
        return false;
    *out = val;
    return true;
}

static bool gdb_safe_write8(uint32_t addr, uint8_t val)
{
    gdb_mem_fault_occurred = false;
    gdb_mem_fault_guard = true;
    asm volatile(
        ".set push\n"
        ".set noreorder\n"
        "sb %0, 0(%1)\n"
        ".set pop\n"
        :
        : "r"(val), "r"(addr)
        : "memory"
    );
    gdb_mem_fault_guard = false;
    return !gdb_mem_fault_occurred;
}

static bool gdb_safe_write32(uint32_t addr, uint32_t val)
{
    gdb_mem_fault_occurred = false;
    gdb_mem_fault_guard = true;
    asm volatile(
        ".set push\n"
        ".set noreorder\n"
        "sw %0, 0(%1)\n"
        ".set pop\n"
        :
        : "r"(val), "r"(addr)
        : "memory"
    );
    gdb_mem_fault_guard = false;
    return !gdb_mem_fault_occurred;
}

static void gdb_flush_code_word(uint32_t addr)
{
    if (gdb_is_rdram_kseg0(addr, 4)) {
        data_cache_hit_writeback((void *)addr, 4);
        inst_cache_hit_invalidate((void *)addr, 4);
    }
}

static void gdb_flush_code_range(uint32_t addr, uint32_t len)
{
    if (len > 0 && gdb_is_rdram_kseg0(addr, len)) {
        uint32_t start = addr & ~15u;
        uint32_t end = (addr + len + 15u) & ~15u;
        data_cache_hit_writeback((void *)start, end - start);
        inst_cache_hit_invalidate((void *)start, end - start);
    }
}

/* --------------------------------------------------------------------------
 * Software breakpoints, watchpoint, and MIPS single-step decoder
 * -------------------------------------------------------------------------- */

static int gdb_find_sw_bp(uint32_t addr)
{
    for (int i = 0; i < GDB_MAX_BREAKPOINTS; i++) {
        if (gdb_sw_bps[i].active && gdb_sw_bps[i].addr == addr)
            return i;
    }
    return -1;
}

static bool gdb_get_masked_byte(uint32_t addr, uint8_t *out)
{
    uint32_t word_addr = addr & ~3u;
    uint32_t shift = (3u - (addr & 3u)) * 8u;

    for (int i = 0; i < GDB_MAX_STEP_BPS; i++) {
        if (gdb_step_bps[i].active && gdb_step_bps[i].addr == word_addr) {
            *out = (uint8_t)((gdb_step_bps[i].orig_insn >> shift) & 0xFFu);
            return true;
        }
    }
    for (int i = 0; i < GDB_MAX_BREAKPOINTS; i++) {
        if (gdb_sw_bps[i].active && gdb_sw_bps[i].addr == word_addr) {
            *out = (uint8_t)((gdb_sw_bps[i].orig_insn >> shift) & 0xFFu);
            return true;
        }
    }
    return false;
}

static bool gdb_read_orig_insn(uint32_t addr, uint32_t *out)
{
    if ((addr & 3u) != 0)
        return false;

    for (int i = 0; i < GDB_MAX_STEP_BPS; i++) {
        if (gdb_step_bps[i].active && gdb_step_bps[i].addr == addr) {
            *out = gdb_step_bps[i].orig_insn;
            return true;
        }
    }
    for (int i = 0; i < GDB_MAX_BREAKPOINTS; i++) {
        if (gdb_sw_bps[i].active && gdb_sw_bps[i].addr == addr) {
            *out = gdb_sw_bps[i].orig_insn;
            return true;
        }
    }
    if (!gdb_is_rdram_kseg0(addr, 4) && !gdb_is_rdram_kseg1(addr, 4))
        return false;
    return gdb_safe_read32(addr, out);
}

static bool gdb_set_sw_bp(uint32_t addr)
{
    if ((addr & 3u) != 0 || !gdb_is_rdram_kseg0(addr, 4))
        return false;

    if (gdb_find_sw_bp(addr) >= 0)
        return true;

    int slot = -1;
    for (int i = 0; i < GDB_MAX_BREAKPOINTS; i++) {
        if (!gdb_sw_bps[i].active) {
            slot = i;
            break;
        }
    }
    if (slot < 0)
        return false;

    uint32_t orig = 0;
    if (!gdb_safe_read32(addr, &orig))
        return false;
    if (!gdb_safe_write32(addr, MIPS_BREAK_SW))
        return false;

    gdb_flush_code_word(addr);
    gdb_sw_bps[slot].active = true;
    gdb_sw_bps[slot].addr = addr;
    gdb_sw_bps[slot].orig_insn = orig;
    return true;
}

static bool gdb_clear_sw_bp(uint32_t addr)
{
    int idx = gdb_find_sw_bp(addr);
    if (idx < 0)
        return false;

    (void)gdb_safe_write32(gdb_sw_bps[idx].addr, gdb_sw_bps[idx].orig_insn);
    gdb_flush_code_word(gdb_sw_bps[idx].addr);
    gdb_sw_bps[idx].active = false;
    return true;
}

static void gdb_clear_all_step_bps(void)
{
    for (int i = 0; i < GDB_MAX_STEP_BPS; i++) {
        if (gdb_step_bps[i].active) {
            (void)gdb_safe_write32(gdb_step_bps[i].addr, gdb_step_bps[i].orig_insn);
            gdb_flush_code_word(gdb_step_bps[i].addr);
            gdb_step_bps[i].active = false;
        }
    }
}

static void gdb_clear_all_sw_bps(void)
{
    for (int i = 0; i < GDB_MAX_BREAKPOINTS; i++) {
        if (gdb_sw_bps[i].active) {
            (void)gdb_safe_write32(gdb_sw_bps[i].addr, gdb_sw_bps[i].orig_insn);
            gdb_flush_code_word(gdb_sw_bps[i].addr);
            gdb_sw_bps[i].active = false;
        }
    }
}

static void gdb_hw_watch_apply(bool enable)
{
    uint32_t hi = 0;
    asm volatile("mtc0 %0, $19; nop; nop" :: "r"(hi));
    if (enable && gdb_watch.active) {
        uint32_t bits = 0;
        if (gdb_watch.type == 2) bits = 1u;      /* W */
        else if (gdb_watch.type == 3) bits = 2u; /* R */
        else bits = 3u;                          /* R|W */
        uint32_t lo = (gdb_watch.phys_addr & ~7u) | bits;
        asm volatile("mtc0 %0, $18; nop; nop" :: "r"(lo));
    } else {
        uint32_t lo = 0;
        asm volatile("mtc0 %0, $18; nop; nop" :: "r"(lo));
    }
}

/*
 * VR4300 WatchLo matches on 8-byte doubleword boundaries, so writes to an
 * adjacent 4-byte variable (for instance __interrupt_depth next to a global)
 * can trigger false-positive Watch exceptions. Decode the faulting load/store
 * effective address and skip non-overlapping hits locally without stalling GDB.
 */
static bool gdb_watch_matches_insn(const reg_block_t *regs)
{
    uint32_t pc = (regs->cr & C0_CAUSE_BD) ? (regs->epc + 4u) : regs->epc;
    uint32_t insn = 0;
    if (!gdb_read_orig_insn(pc, &insn))
        return true;

    uint32_t op = (insn >> 26) & 0x3Fu;
    uint32_t width = 0;
    switch (op) {
    case 0x20: /* LB */  case 0x24: /* LBU */ case 0x28: /* SB */
        width = 1u; break;
    case 0x21: /* LH */  case 0x25: /* LHU */ case 0x29: /* SH */
        width = 2u; break;
    case 0x22: /* LWL */ case 0x23: /* LW */  case 0x26: /* LWR */ case 0x27: /* LWU */
    case 0x2A: /* SWL */ case 0x2B: /* SW */  case 0x2E: /* SWR */
    case 0x30: /* LL */  case 0x31: /* LWC1 */ case 0x38: /* SC */ case 0x39: /* SWC1 */
        width = 4u; break;
    case 0x1A: /* LDL */ case 0x1B: /* LDR */
    case 0x2C: /* SDL */ case 0x2D: /* SDR */
    case 0x34: /* LLD */ case 0x35: /* LDC1 */ case 0x37: /* LD */
    case 0x3C: /* SCD */ case 0x3D: /* SDC1 */ case 0x3F: /* SD */
        width = 8u; break;
    default:
        return true;
    }

    uint32_t base = (insn >> 21) & 0x1Fu;
    int32_t off = (int32_t)(int16_t)(insn & 0xFFFFu);
    uint32_t eff = (uint32_t)regs->gpr[base] + (uint32_t)off;

    if (op == 0x22 || op == 0x26 || op == 0x2A || op == 0x2E)
        eff &= ~3u;
    else if (op == 0x1A || op == 0x1B || op == 0x2C || op == 0x2D)
        eff &= ~7u;

    uint32_t eff_phys = eff & 0x1FFFFFFFu;
    uint32_t w_phys = gdb_watch.phys_addr;
    uint32_t w_len = gdb_watch.len ? gdb_watch.len : 4u;

    return (eff_phys < (w_phys + w_len)) && ((eff_phys + width) > w_phys);
}

static bool gdb_add_step_bp(uint32_t addr, uint32_t cur_epc)
{
    if ((addr & 3u) != 0 || !gdb_is_rdram_kseg0(addr, 4))
        return false;

    /* Avoid overwriting cur_epc while stepping over a temporarily restored Z0 BP */
    if (gdb_rearm_sw_bp_idx >= 0 && addr == cur_epc)
        return false;

    /* If an armed Z0 breakpoint is already installed at addr, it will trap on its own */
    int sw_idx = gdb_find_sw_bp(addr);
    if (sw_idx >= 0 && sw_idx != gdb_rearm_sw_bp_idx)
        return true;

    for (int i = 0; i < GDB_MAX_STEP_BPS; i++) {
        if (gdb_step_bps[i].active && gdb_step_bps[i].addr == addr)
            return true;
    }
    for (int i = 0; i < GDB_MAX_STEP_BPS; i++) {
        if (!gdb_step_bps[i].active) {
            uint32_t orig = 0;
            if (!gdb_safe_read32(addr, &orig))
                return false;
            if (!gdb_safe_write32(addr, MIPS_BREAK_STEP))
                return false;
            gdb_flush_code_word(addr);
            gdb_step_bps[i].active = true;
            gdb_step_bps[i].addr = addr;
            gdb_step_bps[i].orig_insn = orig;
            return true;
        }
    }
    return false;
}

static bool gdb_arm_single_step(reg_block_t *regs)
{
    gdb_clear_all_step_bps();

    uint32_t epc = regs->epc;
    uint32_t insn = 0;
    if (!gdb_read_orig_insn(epc, &insn)) {
        return gdb_add_step_bp(epc + 4u, epc);
    }

    uint32_t op = (insn >> 26) & 0x3Fu;
    uint32_t target = epc + 4u;
    bool has_branch = false;
    bool conditional = false;

    switch (op) {
    case 0: { /* SPECIAL: JR (8), JALR (9) */
        uint32_t funct = insn & 0x3Fu;
        if (funct == 8u || funct == 9u) {
            uint32_t rs = (insn >> 21) & 0x1Fu;
            target = (uint32_t)regs->gpr[rs];
            has_branch = true;
        }
        break;
    }
    case 1: { /* REGIMM: BLTZ/BGEZ/BLTZL/BGEZL/BLTZAL/BGEZAL/BLTZALL/BGEZALL */
        uint32_t rt = (insn >> 16) & 0x1Fu;
        if (rt == 0u || rt == 1u || rt == 2u || rt == 3u ||
                rt == 16u || rt == 17u || rt == 18u || rt == 19u) {
            int32_t off = (int32_t)(int16_t)(insn & 0xFFFFu) << 2;
            target = (uint32_t)((int32_t)(epc + 4u) + off);
            has_branch = true;
            conditional = true;
        }
        break;
    }
    case 2: /* J */
    case 3: /* JAL */
        target = ((epc + 4u) & 0xF0000000u) | ((insn & 0x03FFFFFFu) << 2);
        has_branch = true;
        break;
    case 4:  /* BEQ */
    case 5:  /* BNE */
    case 6:  /* BLEZ */
    case 7:  /* BGTZ */
    case 20: /* BEQL */
    case 21: /* BNEL */
    case 22: /* BLEZL */
    case 23: /* BGTZL */ {
        int32_t off = (int32_t)(int16_t)(insn & 0xFFFFu) << 2;
        target = (uint32_t)((int32_t)(epc + 4u) + off);
        has_branch = true;
        conditional = true;
        break;
    }
    case 17: /* COP1: BC1F/BC1T/BC1FL/BC1TL (rs == 8) */
        if (((insn >> 21) & 0x1Fu) == 8u) {
            int32_t off = (int32_t)(int16_t)(insn & 0xFFFFu) << 2;
            target = (uint32_t)((int32_t)(epc + 4u) + off);
            has_branch = true;
            conditional = true;
        }
        break;
    default:
        break;
    }

    if (!has_branch) {
        return gdb_add_step_bp(epc + 4u, epc);
    } else if (conditional) {
        uint32_t fallthrough = epc + 8u;
        bool ok1 = gdb_add_step_bp(target, epc);
        bool ok2 = (fallthrough != target) ? gdb_add_step_bp(fallthrough, epc) : ok1;
        return ok1 || ok2;
    } else {
        return gdb_add_step_bp(target, epc);
    }
}

/* --------------------------------------------------------------------------
 * Register marshaling (mips64-elf-gdb 90 x 64-bit big-endian layout)
 * -------------------------------------------------------------------------- */

static uint32_t gdb_read_fcr0(void)
{
    uint32_t fir = 0;
    asm volatile("cfc1 %0, $0" : "=r"(fir));
    return fir;
}

static uint64_t gdb_get_reg(const reg_block_t *regs, int regno)
{
    if (regno == 0) return 0;
    if (regno >= 1 && regno <= 31) return regs->gpr[regno];
    if (regno == 32) return (uint64_t)regs->sr;
    if (regno == 33) return regs->lo;
    if (regno == 34) return regs->hi;
    if (regno == 35) return C0_BADVADDR();
    if (regno == 36) return (uint64_t)regs->cr;
    if (regno == 37) return (uint64_t)(int64_t)(int32_t)regs->epc;
    if (regno >= 38 && regno <= 69) return regs->fpr[regno - 38];
    if (regno == 70) return (uint64_t)regs->fc31;
    if (regno == 71) return (uint64_t)gdb_read_fcr0();
    return 0;
}

static bool gdb_set_reg(reg_block_t *regs, int regno, uint64_t val)
{
    if (regno == 0) return true;
    if (regno >= 1 && regno <= 31) { regs->gpr[regno] = val; return true; }
    if (regno == 32) { regs->sr = (uint32_t)val; return true; }
    if (regno == 33) { regs->lo = val; return true; }
    if (regno == 34) { regs->hi = val; return true; }
    if (regno == 35 || regno == 36) return true; /* read-only */
    if (regno == 37) { regs->epc = (uint32_t)val; return true; }
    if (regno >= 38 && regno <= 69) { regs->fpr[regno - 38] = val; return true; }
    if (regno == 70) { regs->fc31 = (uint32_t)val; return true; }
    if (regno >= 71 && regno < GDB_NUM_RAW_REGS) return true;
    return false;
}

/* --------------------------------------------------------------------------
 * Console output ($O packets) & monitor commands (qRcmd)
 * -------------------------------------------------------------------------- */

static void gdb_irq_arm(bool enable)
{
    if (!gdb_use_hw_irq && !gdb_use_quiet)
        return;

    uint32_t ctrl = gdb_use_quiet ? N64CART_UART_CTRL_QUIET : 0u;
    if (enable && gdb_use_hw_irq)
        ctrl |= N64CART_UART_CTRL_IRQ_EN;
    n64cart_uart_set_ctrl(ctrl);
}

static void gdb_send_console_output(const uint8_t *data, int len)
{
    if (!gdb_attached || len <= 0)
        return;

    /*
     * Use a dedicated tx-busy flag (NOT gdb_in_stub) so the UART poller/IRQ
     * does not steal '+' ACKs, while still allowing Watch/exception handlers to
     * run normally if an ISR fires during UART TX. Also disarm WatchLo across
     * UART TX so adjacent-variable watchpoints cannot stall console output.
     */
    bool was_tx_busy = gdb_tx_busy;
    gdb_tx_busy = true;
    bool restore_watch = (!was_tx_busy && !gdb_in_stub && gdb_watch.active);
    bool pause_hw_irq = (!was_tx_busy && !gdb_in_stub && gdb_use_hw_irq && !gdb_no_ack);
    if (restore_watch)
        gdb_hw_watch_apply(false);
    if (pause_hw_irq)
        gdb_irq_arm(false);

    char obuf[256];
    int off = 0;
    while (off < len) {
        int chunk = len - off;
        if (chunk > 120)
            chunk = 120;
        obuf[0] = 'O';
        char *p = obuf + 1;
        for (int i = 0; i < chunk; i++) {
            uint8_t b = data[off + i];
            *p++ = hex_chars[(b >> 4) & 0xFu];
            *p++ = hex_chars[b & 0xFu];
        }
        gdb_send_packet(obuf, (size_t)(p - obuf));
        off += chunk;
    }

    if (pause_hw_irq && !gdb_in_stub)
        gdb_irq_arm(true);
    if (restore_watch && !gdb_in_stub && gdb_watch.active)
        gdb_hw_watch_apply(true);
    gdb_tx_busy = was_tx_busy;
}

static void gdb_handle_monitor_cmd(const char *hex_cmd)
{
    char cmd[128];
    size_t clen = 0;
    while (hex_cmd[0] && hex_cmd[1] && clen + 1 < sizeof(cmd)) {
        int hi = hex_val(hex_cmd[0]);
        int lo = hex_val(hex_cmd[1]);
        if (hi < 0 || lo < 0)
            break;
        cmd[clen++] = (char)((hi << 4) | lo);
        hex_cmd += 2;
    }
    cmd[clen] = '\0';

    char reply[256];
    if (strcmp(cmd, "info") == 0) {
        uint32_t caps = n64cart_get_hw_caps();
        uint32_t fw_ver = n64cart_get_fw_version();
        uint32_t fw_hash = n64cart_get_fw_hash();
        int active_bps = 0;
        for (int i = 0; i < GDB_MAX_BREAKPOINTS; i++) {
            if (gdb_sw_bps[i].active) active_bps++;
        }
        snprintf(reply, sizeof(reply),
                 "N64cart board=%s caps=0x%08lX fw=v%lu.%02lu(%07lx) ram=%luMB sw_bp=%d/%d watch=%s irq=%s quiet=%s\n",
                 n64cart_get_board_name(n64cart_get_board()),
                 (unsigned long)caps,
                 (unsigned long)((fw_ver >> 8) & 0xFFu),
                 (unsigned long)(fw_ver & 0xFFu),
                 (unsigned long)fw_hash,
                 (unsigned long)(get_memory_size() / (1024u * 1024u)),
                 active_bps, GDB_MAX_BREAKPOINTS,
                 gdb_watch.active ? "on" : "off",
                 gdb_use_hw_irq ? "cart_int" : "timer",
                 gdb_use_quiet ? "on" : "off");
    } else if (strncmp(cmd, "led ", 4) == 0) {
        const char *p = cmd + 4;
        uint32_t val = (uint32_t)parse_hex_u64(&p);
        bool ok = n64cart_led_set(val);
        snprintf(reply, sizeof(reply), "LED <- 0x%06lX (%s)\n",
                 (unsigned long)val, ok ? "ok" : "unavailable");
    } else {
        snprintf(reply, sizeof(reply),
                 "N64cart GDB monitor commands:\n"
                 "  monitor info        - show cartridge, FW, RAM, breakpoint status\n"
                 "  monitor led RRGGBB  - set cartridge LED / RGB LED\n");
    }

    char *dst = gdb_tx_buf;
    for (size_t i = 0; reply[i] && (size_t)(dst - gdb_tx_buf) + 2 < sizeof(gdb_tx_buf); i++) {
        uint8_t b = (uint8_t)reply[i];
        *dst++ = hex_chars[(b >> 4) & 0xFu];
        *dst++ = hex_chars[b & 0xFu];
    }
    *dst = '\0';
    gdb_send_packet(gdb_tx_buf, (size_t)(dst - gdb_tx_buf));
}

/* --------------------------------------------------------------------------
 * Main RSP command loop
 * -------------------------------------------------------------------------- */

static uint8_t gdb_signal_from_exc(exception_code_t code)
{
    switch (code) {
    case EXCEPTION_CODE_INTERRUPT:
        return GDB_SIG_INT;
    case EXCEPTION_CODE_BREAKPOINT:
    case EXCEPTION_CODE_TRAP:
    case EXCEPTION_CODE_WATCH:
        return GDB_SIG_TRAP;
    case EXCEPTION_CODE_RESERVED_INSTRUCTION:
    case EXCEPTION_CODE_COPROCESSOR_UNUSABLE:
        return GDB_SIG_ILL;
    case EXCEPTION_CODE_FLOATING_POINT:
    case EXCEPTION_CODE_ARITHMETIC_OVERFLOW:
        return GDB_SIG_FPE;
    case EXCEPTION_CODE_I_BUS_ERROR:
    case EXCEPTION_CODE_D_BUS_ERROR:
        return GDB_SIG_BUS;
    case EXCEPTION_CODE_TLB_MODIFICATION:
    case EXCEPTION_CODE_TLB_LOAD_I_MISS:
    case EXCEPTION_CODE_TLB_STORE_MISS:
    case EXCEPTION_CODE_LOAD_I_ADDRESS_ERROR:
    case EXCEPTION_CODE_STORE_ADDRESS_ERROR:
        return GDB_SIG_SEGV;
    default:
        return GDB_SIG_TRAP;
    }
}

static void gdb_send_stop_reply(uint8_t sig, bool is_watch_hit, bool is_sw_bp_hit)
{
    if (is_watch_hit && gdb_watch.active) {
        const char *kind = (gdb_watch.type == 2) ? "watch" :
                           (gdb_watch.type == 3) ? "rwatch" : "awatch";
        int n = snprintf(gdb_tx_buf, sizeof(gdb_tx_buf), "T%02x%s:%08lx;",
                         sig, kind, (unsigned long)gdb_watch.addr);
        gdb_send_packet(gdb_tx_buf, (size_t)n);
    } else if (is_sw_bp_hit) {
        int n = snprintf(gdb_tx_buf, sizeof(gdb_tx_buf), "T%02xswbreak:;", sig);
        gdb_send_packet(gdb_tx_buf, (size_t)n);
    } else {
        int n = snprintf(gdb_tx_buf, sizeof(gdb_tx_buf), "S%02x", sig);
        gdb_send_packet(gdb_tx_buf, (size_t)n);
    }
}

static bool gdb_is_mtc0_sr(uint32_t insn)
{
    /* COP0 (0x10), MT (0x04), rd = 12 (C0_SR) */
    return (insn & 0xFFE0F800u) == 0x40806000u;
}

static void gdb_mask_ie_for_step(reg_block_t *regs)
{
    uint32_t insn = 0;
    bool modifies_sr = false;
    if (gdb_read_orig_insn(regs->epc, &insn) && gdb_is_mtc0_sr(insn))
        modifies_sr = true;
    /* Also check branch delay slot when stepping a branch */
    if (!modifies_sr && gdb_read_orig_insn(regs->epc + 4u, &insn) && gdb_is_mtc0_sr(insn))
        modifies_sr = true;

    if (!gdb_step_ie_masked) {
        gdb_step_saved_ie = regs->sr & C0_STATUS_IE;
        regs->sr &= ~C0_STATUS_IE;
        gdb_step_ie_masked = true;
    }
    gdb_step_was_mtc0_sr = modifies_sr;
}

static void gdb_restore_ie_after_step(reg_block_t *regs)
{
    if (gdb_step_ie_masked) {
        if (!gdb_step_was_mtc0_sr) {
            regs->sr = (regs->sr & ~C0_STATUS_IE) | gdb_step_saved_ie;
        }
        gdb_step_ie_masked = false;
        gdb_step_was_mtc0_sr = false;
        gdb_step_saved_ie = 0;
    }
}

static void gdb_prepare_resume(reg_block_t *regs, bool single_step)
{
    gdb_user_stepping = single_step;

    /* If resuming directly on top of a Z0 breakpoint, step over it first */
    int bp_idx = gdb_find_sw_bp(regs->epc);
    if (bp_idx >= 0) {
        (void)gdb_safe_write32(gdb_sw_bps[bp_idx].addr, gdb_sw_bps[bp_idx].orig_insn);
        gdb_flush_code_word(gdb_sw_bps[bp_idx].addr);
        gdb_rearm_sw_bp_idx = bp_idx;
        gdb_rearm_continue = !single_step;
        gdb_hw_watch_apply(false);
        gdb_mask_ie_for_step(regs);
        (void)gdb_arm_single_step(regs);
        return;
    }

    gdb_hw_watch_apply(true);
    if (single_step) {
        gdb_mask_ie_for_step(regs);
        (void)gdb_arm_single_step(regs);
    } else {
        gdb_clear_all_step_bps();
    }
}

static void gdb_restore_timers(uint32_t saved_count, bool single_step)
{
    uint32_t delta = 0;

    if (single_step) {
        /*
         * Let CP0 Count advance modestly during single-stepping (up to 2 ms per
         * step) so C0_COUNT spin loops like wait_ms() make forward progress
         * when GDB runs `s`/`n`. Shift all active timer deadlines by the same
         * delta so timer_poll() neither misses ticks nor wraps by ~91 s.
         */
        uint32_t elapsed = C0_COUNT() - saved_count;
        uint32_t step_max = (uint32_t)TIMER_TICKS(2000);
        delta = (elapsed > step_max) ? step_max : elapsed;
    }

    uint32_t target_count = saved_count + delta;

    /*
     * Freeze CP0 Count across interactive pauses so continuous timers do not
     * accumulate missed ticks, and resync active timer deadlines + C0_COMPARE
     * strictly in the future of target_count (also clears pending IP7 IRQ).
     */
    C0_WRITE_COUNT(target_count);
    __timer_resync(target_count, delta);

    /* Clear stale VI interrupt latched while paused in GDB so next vblank fires on time */
    if (*MI_INTERRUPT & MI_INTERRUPT_VI) {
        *VI_V_CURRENT = 0;
    }
}

static void gdb_enter_loop(reg_block_t *regs, uint8_t sig, bool is_watch_hit, bool suppress_stop_reply)
{
    if (gdb_in_stub)
        return;
    gdb_in_stub = true;

    /* Disarm hardware watchpoint and UART IRQ while inside the stub */
    gdb_hw_watch_apply(false);
    if (gdb_use_hw_irq)
        gdb_irq_arm(false);

    /* Clear temporary step breakpoints and restore IE masked across single-step */
    gdb_clear_all_step_bps();
    gdb_restore_ie_after_step(regs);
    bool was_user_stepping = gdb_user_stepping;
    gdb_user_stepping = false;

    if (gdb_rearm_sw_bp_idx >= 0) {
        int idx = gdb_rearm_sw_bp_idx;
        gdb_rearm_sw_bp_idx = -1;
        if (gdb_sw_bps[idx].active) {
            (void)gdb_safe_write32(gdb_sw_bps[idx].addr, MIPS_BREAK_SW);
            gdb_flush_code_word(gdb_sw_bps[idx].addr);
        }
    }

    if (gdb_rearm_continue && sig == GDB_SIG_TRAP && !is_watch_hit) {
        /* We only stepped 1 instruction internally to re-arm a Z0 breakpoint or skip a neighbor Watch */
        gdb_rearm_continue = false;
        gdb_hw_watch_apply(true);
        if (gdb_use_hw_irq)
            gdb_irq_arm(true);
        gdb_in_stub = false;
        return;
    }
    gdb_rearm_continue = false;

    /*
     * VR4300 Watch exceptions are precise (EPC points at the load/store before
     * it commits) and match on 8-byte doublewords. Step 1 instruction with
     * WatchLo disabled first: if the access was to an adjacent variable in the
     * same 8-byte slot, silently re-arm and continue (or complete user step);
     * otherwise report to GDB after the store has committed so Old/New match.
     */
    if (is_watch_hit && gdb_watch.active) {
        bool exact_match = gdb_watch_matches_insn(regs);
        if (gdb_arm_single_step(regs)) {
            gdb_mask_ie_for_step(regs);
            if (exact_match) {
                gdb_watch_pending_report = true;
            } else if (!was_user_stepping) {
                gdb_rearm_continue = true;
            }
            gdb_in_stub = false;
            return;
        }
    }

    if (gdb_watch_pending_report && sig == GDB_SIG_TRAP) {
        gdb_watch_pending_report = false;
        is_watch_hit = true;
    }

    bool is_sw_bp_hit = (sig == GDB_SIG_TRAP && !is_watch_hit && gdb_find_sw_bp(regs->epc) >= 0);
    gdb_last_signal = sig;

    uint32_t saved_count = C0_COUNT();

    if (suppress_stop_reply) {
        /* Fresh incoming '$' packet (e.g., initial attach or reconnect) starts in ACK mode */
        gdb_no_ack = false;
    } else if (gdb_attached) {
        gdb_send_stop_reply(sig, is_watch_hit, is_sw_bp_hit);
    }

    for (;;) {
        int rxlen = gdb_recv_packet(gdb_rx_buf, sizeof(gdb_rx_buf));
        if (rxlen <= 0)
            continue;

        gdb_attached = true;
        const char *pkt = gdb_rx_buf;

        switch (pkt[0]) {
        case '?':
            gdb_send_stop_reply(gdb_last_signal, is_watch_hit, is_sw_bp_hit);
            break;

        case 'g': {
            char *dst = gdb_tx_buf;
            for (int r = 0; r < GDB_NUM_RAW_REGS; r++) {
                dst = append_hex_u64_be(dst, gdb_get_reg(regs, r));
            }
            *dst = '\0';
            gdb_send_packet(gdb_tx_buf, (size_t)(dst - gdb_tx_buf));
            break;
        }

        case 'G': {
            const char *src = pkt + 1;
            int count = (rxlen - 1) / 16;
            if (count > GDB_NUM_RAW_REGS)
                count = GDB_NUM_RAW_REGS;
            bool ok = true;
            for (int r = 0; r < count; r++) {
                uint64_t val = 0;
                if (!parse_hex_u64_be(src + r * 16, &val) || !gdb_set_reg(regs, r, val)) {
                    ok = false;
                    break;
                }
            }
            gdb_send_str(ok ? "OK" : "E22");
            break;
        }

        case 'p': {
            const char *p = pkt + 1;
            int regno = (int)parse_hex_u64(&p);
            if (regno < 0 || regno >= GDB_NUM_RAW_REGS) {
                gdb_send_str("E22");
            } else {
                char *dst = append_hex_u64_be(gdb_tx_buf, gdb_get_reg(regs, regno));
                *dst = '\0';
                gdb_send_packet(gdb_tx_buf, 16);
            }
            break;
        }

        case 'P': {
            const char *p = pkt + 1;
            int regno = (int)parse_hex_u64(&p);
            if (*p != '=' || regno < 0 || regno >= GDB_NUM_RAW_REGS) {
                gdb_send_str("E22");
                break;
            }
            p++;
            uint64_t val = 0;
            size_t vlen = strlen(p);
            if (vlen == 16) {
                if (!parse_hex_u64_be(p, &val)) {
                    gdb_send_str("E22");
                    break;
                }
            } else if (vlen > 0 && vlen <= 16) {
                val = parse_hex_u64(&p);
            } else {
                gdb_send_str("E22");
                break;
            }
            gdb_send_str(gdb_set_reg(regs, regno, val) ? "OK" : "E22");
            break;
        }

        case 'm': {
            const char *p = pkt + 1;
            uint32_t addr = (uint32_t)parse_hex_u64(&p);
            if (*p != ',') {
                gdb_send_str("E22");
                break;
            }
            p++;
            uint32_t len = (uint32_t)parse_hex_u64(&p);
            if (len * 2u >= sizeof(gdb_tx_buf)) {
                len = (uint32_t)((sizeof(gdb_tx_buf) - 2u) / 2u);
            }

            bool rdram = gdb_is_rdram_kseg0(addr, len) || gdb_is_rdram_kseg1(addr, len);
            bool mmio = !rdram && gdb_is_mmio_or_rom(addr, len);
            if (!rdram && !mmio) {
                gdb_send_str("E14");
                break;
            }

            bool ok = true;
            char *dst = gdb_tx_buf;
            for (uint32_t i = 0; i < len; i++) {
                uint32_t cur = addr + i;
                uint8_t b = 0;
                if (rdram) {
                    if (!gdb_get_masked_byte(cur, &b) && !gdb_safe_read8(cur, &b)) {
                        ok = false;
                        break;
                    }
                } else {
                    uint32_t w = 0;
                    if (!gdb_safe_read32(cur & ~3u, &w)) {
                        ok = false;
                        break;
                    }
                    b = (uint8_t)((w >> ((3u - (cur & 3u)) * 8u)) & 0xFFu);
                }
                *dst++ = hex_chars[(b >> 4) & 0xFu];
                *dst++ = hex_chars[b & 0xFu];
            }
            if (!ok) {
                gdb_send_str("E14");
            } else {
                *dst = '\0';
                gdb_send_packet(gdb_tx_buf, (size_t)(dst - gdb_tx_buf));
            }
            break;
        }

        case 'M': {
            const char *p = pkt + 1;
            uint32_t addr = (uint32_t)parse_hex_u64(&p);
            if (*p != ',') { gdb_send_str("E22"); break; }
            p++;
            uint32_t len = (uint32_t)parse_hex_u64(&p);
            if (*p != ':') { gdb_send_str("E22"); break; }
            p++;

            if (!gdb_is_rdram_kseg0(addr, len) && !gdb_is_rdram_kseg1(addr, len)) {
                gdb_send_str("E14");
                break;
            }

            bool ok = true;
            for (uint32_t i = 0; i < len; i++) {
                int hi = hex_val(p[i * 2]);
                int lo = hex_val(p[i * 2 + 1]);
                if (hi < 0 || lo < 0 || !gdb_safe_write8(addr + i, (uint8_t)((hi << 4) | lo))) {
                    ok = false;
                    break;
                }
            }
            if (ok)
                gdb_flush_code_range(addr, len);
            gdb_send_str(ok ? "OK" : "E14");
            break;
        }

        case 'X': {
            const char *p = pkt + 1;
            uint32_t addr = (uint32_t)parse_hex_u64(&p);
            if (*p != ',') { gdb_send_str("E22"); break; }
            p++;
            uint32_t len = (uint32_t)parse_hex_u64(&p);
            if (*p != ':') { gdb_send_str("E22"); break; }
            p++;

            if (len == 0) {
                gdb_send_str("OK");
                break;
            }
            if (!gdb_is_rdram_kseg0(addr, len) && !gdb_is_rdram_kseg1(addr, len)) {
                gdb_send_str("E14");
                break;
            }
            size_t avail = (size_t)(rxlen - (p - pkt));
            if (avail < len) {
                gdb_send_str("E22");
                break;
            }
            bool ok = true;
            for (uint32_t i = 0; i < len; i++) {
                if (!gdb_safe_write8(addr + i, (uint8_t)p[i])) {
                    ok = false;
                    break;
                }
            }
            if (ok)
                gdb_flush_code_range(addr, len);
            gdb_send_str(ok ? "OK" : "E14");
            break;
        }

        case 'Z':
        case 'z': {
            bool is_set = (pkt[0] == 'Z');
            const char *p = pkt + 1;
            int type = (int)parse_hex_u64(&p);
            if (*p != ',') { gdb_send_str("E22"); break; }
            p++;
            uint32_t addr = (uint32_t)parse_hex_u64(&p);
            uint32_t kind = 4u;
            if (*p == ',') {
                p++;
                kind = (uint32_t)parse_hex_u64(&p);
            }

            if (type == 0) {
                bool ok = is_set ? gdb_set_sw_bp(addr) : gdb_clear_sw_bp(addr);
                gdb_send_str(ok ? "OK" : "E22");
            } else if (type >= 2 && type <= 4) {
                if (is_set) {
                    if (gdb_watch.active) {
                        gdb_send_str("E28"); /* ENOSPC: VR4300 has 1 watchpoint */
                        break;
                    }
                    uint32_t phys = addr & 0x1FFFFFFFu;
                    gdb_watch.active = true;
                    gdb_watch.addr = addr;
                    gdb_watch.phys_addr = phys;
                    gdb_watch.len = kind ? kind : 4u;
                    gdb_watch.type = (uint8_t)type;
                    gdb_send_str("OK");
                } else {
                    if (gdb_watch.active && gdb_watch.addr == addr && gdb_watch.type == (uint8_t)type) {
                        gdb_watch.active = false;
                        gdb_watch_pending_report = false;
                        gdb_hw_watch_apply(false);
                        gdb_send_str("OK");
                    } else {
                        gdb_send_str("E22");
                    }
                }
            } else {
                gdb_send_str("");
            }
            break;
        }

        case 'c':
        case 's': {
            bool step = (pkt[0] == 's');
            if (step && gdb_saw_ctrl_c) {
                gdb_saw_ctrl_c = false;
                gdb_last_signal = GDB_SIG_INT;
                gdb_send_stop_reply(GDB_SIG_INT, false, false);
                break;
            }
            gdb_saw_ctrl_c = false;
            if (pkt[1] != '\0') {
                const char *p = pkt + 1;
                regs->epc = (uint32_t)parse_hex_u64(&p);
            }
            gdb_prepare_resume(regs, step);
            gdb_restore_timers(saved_count, step);
            if (!step && gdb_use_hw_irq)
                gdb_irq_arm(true);
            gdb_in_stub = false;
            return;
        }

        case 'v':
            if (strcmp(pkt, "vCont?") == 0) {
                gdb_send_str("vCont;c;s;C;S");
            } else if (strncmp(pkt, "vCont;", 6) == 0) {
                char act = pkt[6];
                if (act == 'c' || act == 'C' || act == 's' || act == 'S') {
                    bool step = (act == 's' || act == 'S');
                    if (step && gdb_saw_ctrl_c) {
                        gdb_saw_ctrl_c = false;
                        gdb_last_signal = GDB_SIG_INT;
                        gdb_send_stop_reply(GDB_SIG_INT, false, false);
                        break;
                    }
                    gdb_saw_ctrl_c = false;
                    gdb_prepare_resume(regs, step);
                    gdb_restore_timers(saved_count, step);
                    if (!step && gdb_use_hw_irq)
                        gdb_irq_arm(true);
                    gdb_in_stub = false;
                    return;
                }
                gdb_send_str("");
            } else if (strcmp(pkt, "vMustReplyEmpty") == 0) {
                gdb_send_str("");
            } else {
                gdb_send_str("");
            }
            break;

        case 'H':
            gdb_send_str("OK");
            break;

        case 'q':
            if (strncmp(pkt, "qSupported", 10) == 0) {
                gdb_no_ack = false;
                gdb_send_str("PacketSize=7ff;QStartNoAckMode+;swbreak+;vContSupported+");
            } else if (strcmp(pkt, "qAttached") == 0) {
                gdb_send_str("1");
            } else if (strcmp(pkt, "qC") == 0) {
                gdb_send_str("QC1");
            } else if (strcmp(pkt, "qfThreadInfo") == 0) {
                gdb_send_str("m1");
            } else if (strcmp(pkt, "qsThreadInfo") == 0) {
                gdb_send_str("l");
            } else if (strcmp(pkt, "qOffsets") == 0) {
                gdb_send_str("Text=0;Data=0;Bss=0");
            } else if (strncmp(pkt, "qRcmd,", 6) == 0) {
                gdb_handle_monitor_cmd(pkt + 6);
            } else {
                gdb_send_str("");
            }
            break;

        case 'Q':
            if (strcmp(pkt, "QStartNoAckMode") == 0) {
                gdb_send_str("OK");
                gdb_no_ack = true;
            } else {
                gdb_send_str("");
            }
            break;

        case 'D':
            gdb_clear_all_step_bps();
            gdb_clear_all_sw_bps();
            gdb_watch.active = false;
            gdb_watch_pending_report = false;
            gdb_hw_watch_apply(false);
            gdb_send_str("OK");
            gdb_restore_timers(saved_count, false);
            if (gdb_use_hw_irq)
                gdb_irq_arm(true);
            gdb_attached = false;
            gdb_no_ack = false;
            gdb_saw_ctrl_c = false;
            gdb_in_stub = false;
            return;

        case 'k':
            gdb_clear_all_step_bps();
            gdb_clear_all_sw_bps();
            gdb_watch.active = false;
            gdb_watch_pending_report = false;
            gdb_hw_watch_apply(false);
            gdb_restore_timers(saved_count, false);
            if (gdb_use_hw_irq)
                gdb_irq_arm(true);
            gdb_attached = false;
            gdb_no_ack = false;
            gdb_saw_ctrl_c = false;
            gdb_in_stub = false;
            return;

        default:
            gdb_send_str("");
            break;
        }
    }
}

/* --------------------------------------------------------------------------
 * Exception & async Ctrl+C interrupt hooks
 * -------------------------------------------------------------------------- */

static void gdb_exception_handler(exception_t *ex)
{
    if (gdb_mem_fault_guard) {
        gdb_mem_fault_occurred = true;
        ex->regs->epc += 4u;
        return;
    }

    if (gdb_in_stub && ex->code == EXCEPTION_CODE_WATCH) {
        /* Safety net: never return to a Watch exception with WatchLo still armed */
        gdb_hw_watch_apply(false);
        return;
    }

    bool is_watch = (ex->code == EXCEPTION_CODE_WATCH);
    uint8_t sig = gdb_signal_from_exc(ex->code);

    /* Advance past manual n64cart_gdb_breakpoint() (break 1) so continue moves on */
    if (ex->code == EXCEPTION_CODE_BREAKPOINT && !(ex->regs->cr & C0_CAUSE_BD)) {
        uint32_t insn = 0;
        if (gdb_is_rdram_kseg0(ex->regs->epc, 4) && gdb_safe_read32(ex->regs->epc, &insn)) {
            if (insn == MIPS_BREAK_MANUAL) {
                ex->regs->epc += 4u;
            }
        }
    }

    gdb_enter_loop(ex->regs, sig, is_watch, false);
}

static void gdb_async_irq_entry(reg_block_t *regs)
{
    bool from_pkt = gdb_async_from_pkt;
    gdb_async_from_pkt = false;
    gdb_enter_loop(regs, GDB_SIG_INT, false, from_pkt);
}

static void gdb_cart_irq_cb(void)
{
    if (!gdb_inited || !gdb_use_hw_irq)
        return;

    uint32_t ctrl = n64cart_uart_get_ctrl();
    if (!(ctrl & N64CART_UART_CTRL_IRQ_PEND))
        return; /* Shared CART_INT (e.g., USB) — not ours */

    /* Immediately deassert N64_INT and disarm UART IRQ while servicing */
    gdb_irq_arm(false);

    if (gdb_in_stub || gdb_tx_busy)
        return;

    while (n64cart_uart_rx_ready()) {
        int c = n64cart_uart_read_byte();
        if (c == 0x03) {
            gdb_async_from_pkt = false;
            __n64cart_gdb_async_break = 1;
            return;
        }
        if (c == '$') {
            gdb_pending_char = '$';
            gdb_async_from_pkt = true;
            __n64cart_gdb_async_break = 1;
            return;
        }
    }

    /* Non-GDB byte drained — re-arm hardware RX IRQ */
    gdb_irq_arm(true);
}

static void gdb_uart_poll_cb(int ovfl)
{
    (void)ovfl;
    if (!gdb_inited || gdb_in_stub || gdb_tx_busy)
        return;

    while (n64cart_uart_rx_ready()) {
        int c = n64cart_uart_read_byte();
        if (c == 0x03) {
            /* Ctrl+C from GDB: trigger full-frame async break in inthandler.S */
            gdb_async_from_pkt = false;
            __n64cart_gdb_async_break = 1;
            return;
        }
        if (c == '$') {
            /* GDB started a packet while target was running (e.g. initial attach) */
            gdb_pending_char = '$';
            gdb_async_from_pkt = true;
            __n64cart_gdb_async_break = 1;
            return;
        }
    }
}

/* --------------------------------------------------------------------------
 * Public API
 * -------------------------------------------------------------------------- */

bool n64cart_gdb_init(bool wait_for_attach)
{
    if (!n64cart_uart_available())
        return false;

    if (gdb_inited) {
        if (wait_for_attach)
            n64cart_gdb_breakpoint();
        return true;
    }

    memset(gdb_sw_bps, 0, sizeof(gdb_sw_bps));
    memset(gdb_step_bps, 0, sizeof(gdb_step_bps));
    memset(&gdb_watch, 0, sizeof(gdb_watch));
    gdb_attached = false;
    gdb_in_stub = false;
    gdb_tx_busy = false;
    gdb_no_ack = false;
    gdb_saw_ctrl_c = false;
    gdb_async_from_pkt = false;
    gdb_pending_char = -1;
    gdb_rearm_continue = false;
    gdb_watch_pending_report = false;
    gdb_user_stepping = false;
    gdb_step_ie_masked = false;
    gdb_step_was_mtc0_sr = false;
    gdb_step_saved_ie = 0;
    gdb_rearm_sw_bp_idx = -1;
    gdb_use_hw_irq = n64cart_uart_irq_available();
    gdb_use_quiet = n64cart_uart_quiet_available();

    /* Silence RP2040 firmware stdio prints on UART before flushing RX FIFO */
    gdb_irq_arm(false);

    /* Flush any stale bytes from UART RX FIFO before arming IRQ / poller */
    while (n64cart_uart_rx_ready()) {
        (void)n64cart_uart_read_byte();
    }

    gdb_prev_exc_handler = register_exception_handler(gdb_exception_handler);
    __n64cart_gdb_async_handler = gdb_async_irq_entry;
    __n64cart_gdb_async_break = 0;

    /* Route libdragon debugf() / stderr through GDB $O console packets */
    __n64cart_gdb_console_hook = gdb_send_console_output;
    (void)debug_init_uartlog();

    gdb_inited = true;

    if (gdb_use_hw_irq) {
        register_CART_handler(gdb_cart_irq_cb);
        set_CART_interrupt(1);
        if (!wait_for_attach) {
            gdb_irq_arm(true);
        }
    } else {
        timer_init();
        gdb_poll_timer = new_timer(TIMER_TICKS(GDB_POLL_INTERVAL_US), TF_CONTINUOUS, gdb_uart_poll_cb);
    }

    if (wait_for_attach) {
        n64cart_gdb_breakpoint();
    }

    return true;
}

void n64cart_gdb_breakpoint(void)
{
    if (!gdb_inited)
        return;

    asm volatile("break 1" ::: "memory");
}

bool n64cart_gdb_is_active(void)
{
    return gdb_inited;
}

bool n64cart_gdb_is_attached(void)
{
    return gdb_inited && gdb_attached;
}

void n64cart_gdb_close(void)
{
    if (!gdb_inited)
        return;

    disable_interrupts();
    gdb_inited = false;
    if (gdb_use_hw_irq || gdb_use_quiet) {
        n64cart_uart_set_ctrl(0u);
    }
    if (gdb_use_hw_irq) {
        unregister_CART_handler(gdb_cart_irq_cb);
    }
    gdb_use_hw_irq = false;
    gdb_use_quiet = false;
    __n64cart_gdb_async_break = 0;
    __n64cart_gdb_async_handler = NULL;
    __n64cart_gdb_console_hook = NULL;
    gdb_clear_all_step_bps();
    gdb_clear_all_sw_bps();
    gdb_watch.active = false;
    gdb_hw_watch_apply(false);
    register_exception_handler(gdb_prev_exc_handler);
    enable_interrupts();

    if (gdb_poll_timer) {
        delete_timer(gdb_poll_timer);
        gdb_poll_timer = NULL;
        timer_close();
    }
    gdb_attached = false;
    gdb_no_ack = false;
}
