/*
 * Raspberry Pi RP2350 (Arm side) and the raspi-pico2 machine.
 *
 * A functional model for running Pico SDK firmware (MicroPython in
 * particular) without the mask ROM:
 *  - core 0, a Cortex-M33 with FPU, starting Secure at the image's vector
 *    table at the start of flash (the bootrom's job is skipped);
 *  - a synthetic ROM whose function table answers rom_func_lookup() with
 *    stubs calling the "ROM service" device below (flash erase and program,
 *    sys info, reboot...); unknown codes get a stub that logs and returns 0;
 *  - 520 KiB SRAM, 16 MiB XIP flash with its uncached aliases, loaded from
 *    -kernel (UF2 or raw image);
 *  - UART0/1 (PL011), TIMER0/1 (alarms and interrupts), SIO (GPIO, FIFO,
 *    spinlocks), the watchdog (a reset by TRIGGER or by its counter), the
 *    pads' pulls and IO_BANK0's interrupts for core 0 (Pin.irq);
 *  - every other APB/AHB peripheral as register storage honouring the
 *    atomic XOR/SET/CLR aliases, with the ready/done bits the SDK waits on
 *    (resets, oscillators, PLLs, clock muxes).
 *
 * RP2350_DBG in the environment prints the reads only the register storage
 * answers (address, count and guest PC at powers of two: a polling loop
 * stands out) and the ROM lookups.
 *
 * Copper and Code, 2026. Built on the RP2040 machine of this tree
 * (Gilles Grimaud's series, from Alex Bennée's RFC).
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/units.h"
#include "qemu/log.h"
#include "qemu/timer.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "hw/arm/boot.h"
#include "hw/arm/armv7m.h"
#include "hw/char/pl011.h"
#include "hw/i2c/i2c.h"
#include "hw/i2c/designware_i2c.h"
#include "hw/core/boards.h"
#include "hw/core/clock.h"
#include "hw/core/qdev-clock.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/irq.h"
#include "hw/core/sysbus.h"
#include "system/address-spaces.h"
#include "system/reset.h"
#include "system/runstate.h"
#include "system/system.h"
#include "target/arm/cpu.h"
#include "target/arm/cpu-qom.h"
#include "qom/object.h"
#include <sys/mman.h>

#define RP2350_ROM_BASE       0x00000000
#define RP2350_ROM_SIZE       (32 * KiB)
#define RP2350_XIP_BASE       0x10000000
#define RP2350_XIP_SRAM_BASE  0x13ffc000
#define RP2350_XIP_NOCACHE    0x14000000
#define RP2350_XIP_MAINT      0x18000000
#define RP2350_XIP_NOTRANSLATE 0x1c000000
#define RP2350_FLASH_SIZE     (16 * MiB)
#define RP2350_PSRAM_BASE     0x11000000   /* QMI chip select 1 */
#define RP2350_PSRAM_SIZE     (8 * MiB)
#define RP2350_SRAM_BASE      0x20000000
#define RP2350_SRAM_SIZE      0x82000
#define RP2350_APB_BASE       0x40000000
#define RP2350_AHB_BASE       0x50000000
#define RP2350_UART0_BASE     0x40070000
#define RP2350_UART1_BASE     0x40078000
#define RP2350_TIMER0_BASE    0x400b0000
#define RP2350_TIMER1_BASE    0x400b8000
#define RP2350_SIO_BASE       0xd0000000
#define RP2350_SVC_BASE       0x5ffe0000
#define RP2350_PANEL_BASE     0x5ffd0000

/*
 * The panel the VELXIO firmware shows its framebuffer on (modules/rgbpanel of
 * copper-and-code-mcu-boards, in place of the PIO + DMA scan-out), and the
 * file the host reads it from (-machine raspi-pico2,panel-file=PATH, a shared
 * mapping, e.g. in /dev/shm). File layout, little-endian 32-bit words:
 *   0 magic 'VXFB'   4 version (1)   8 frame serial (bumped after the pixels)
 *  12 width  16 height  20 scale (1, or 2: each pixel shown 2x2)
 *  24 format (0: RGB565)  28 backlight (%)
 *  32 touch serial  36 touch x  40 touch y  44 touch pressed   (host -> guest,
 *     in panel coordinates, 0-479)
 *  64 pixels: width * height * 2 bytes
 * then, from version 2, the GPIO block at GPIO_FILE_OFFSET, and from version
 * 3 the edge log after it (see below).
 */
#define PANEL_FILE_HEADER     64
#define GPIO_FILE_OFFSET      (PANEL_FILE_HEADER + 480 * 480 * 2)
#define GPIO_FILE_SIZE        256
#define EDGE_FILE_OFFSET      (GPIO_FILE_OFFSET + GPIO_FILE_SIZE)
#define EDGE_FILE_HEADER      16
#define EDGE_CAPACITY         1024
#define PANEL_FILE_SIZE       (EDGE_FILE_OFFSET + EDGE_FILE_HEADER + 8 * EDGE_CAPACITY)

/*
 * The GPIO block of the panel file: the pads as the host sees them, and the
 * levels the host drives (a circuit on the canvas). Little-endian words:
 *   0 magic 'VXIO'   4 serial (bumped after any change of the words below)
 *   8 out, GPIO0-31  12 out, GPIO32-47    the level on each pad the guest drives
 *  16 oe,  GPIO0-31  20 oe,  GPIO32-47    pads the guest drives (SIO output,
 *                                         or a PWM channel)
 *  24 in,  GPIO0-31  28 in,  GPIO32-47    host -> guest: levels on the pads
 *  32 mask, GPIO0-31 36 mask, GPIO32-47   host -> guest: the pads it drives
 *  40 pull-up, GPIO0-31    44 pull-up, GPIO32-47     the pads' pulls, from
 *  48 pull-down, GPIO0-31  52 pull-down, GPIO32-47   PADS_BANK0 (version 3)
 *  64 duty[48]: per pad, 0..65536 the share of time it is high when a PWM
 *     channel drives it, 0xffffffff when it is not a PWM pad
 * A pad the guest drives reads back its own level; one the host drives reads
 * the host's; any other reads its pull: 1 with a pull-up alone, else 0.
 *
 * The edge log, at EDGE_FILE_OFFSET (version 3): every change of `out` and
 * `oe`, in the order it happened, so a host that looks at the block every
 * few milliseconds still sees each edge of a bit-banged line (a shift
 * register's clock, a stepper driver's STEP). Little-endian:
 *   0 magic 'VXEV'   4 capacity (records)   8 count (records ever written;
 *     record i is at 16 + 8 * (i % capacity))   12 reserved
 *  16 records, 64 bits each: bits 0-5 the pad, bit 6 the value, bit 7 the
 *     kind (0: the level of a driven pad, 1: the pad starts (1) or stops (0)
 *     being driven), bits 8-63 the guest's time in microseconds.
 * A reader further behind than the capacity has lost records and takes the
 * block's `out` and `oe` instead.
 */
#define GPIO_MAGIC            0x4f495856   /* 'VXIO' */
#define EDGE_MAGIC            0x56455856   /* 'VXEV' */
#define RP2350_NUM_GPIO       48
#define RP2350_IO_BANK0_BASE  0x40028000
#define RP2350_PWM_BASE       0x400a8000
#define RP2350_PADS_BANK0_BASE 0x40038000
#define PAD_PDE               (1u << 2)
#define PAD_PUE               (1u << 3)
/* IO_BANK0 interrupts: 8 pads a register, 4 bits a pad (LEVEL_LOW,
 * LEVEL_HIGH, EDGE_LOW, EDGE_HIGH); the raw INTR, then core 0's enable,
 * force and status. */
#define GPIO_IRQ_REGS         6
#define IO_BANK0_INTR0        (RP2350_IO_BANK0_BASE + 0x230)
#define IO_BANK0_PROC0_INTE0  (RP2350_IO_BANK0_BASE + 0x248)
#define IO_BANK0_PROC0_INTF0  (RP2350_IO_BANK0_BASE + 0x260)
#define IO_BANK0_PROC0_INTS0  (RP2350_IO_BANK0_BASE + 0x278)
#define GPIO_IRQ_EDGES        0xccccccccu
#define GPIO_HOST_POLL_US     1000
#define RP2350_PWM_SLICES     12
#define GPIO_FUNC_PWM         4
#define GPIO_FUNC_SIO         5

/* WATCHDOG: CTRL (TIME in bits 23:0), LOAD, REASON, SCRATCH0-7 */
#define WATCHDOG_CTRL         0x400d8000
#define WATCHDOG_LOAD         0x400d8004
#define WATCHDOG_REASON       0x400d8008
#define WATCHDOG_SCRATCH0     0x400d800c
#define WATCHDOG_CTRL_ENABLE  (1u << 30)
#define WATCHDOG_CTRL_TRIGGER (1u << 31)
#define WATCHDOG_REASON_TIMER 1
#define WATCHDOG_REASON_FORCE 2
#define PANEL_MAGIC           0x42465856   /* 'VXFB' */
#define PANEL_REG_MAGIC       0x4e505856   /* 'VXPN' */

#define RP2350_NUM_IRQS       52
#define RP2350_TIMER0_IRQ_0   0
#define RP2350_TIMER1_IRQ_0   4
#define RP2350_IO_BANK0_IRQ   21
#define RP2350_UART0_IRQ      33
#define RP2350_UART1_IRQ      34
#define RP2350_I2C0_BASE      0x40090000
#define RP2350_I2C1_BASE      0x40098000
#define RP2350_I2C0_IRQ       36
#define RP2350_I2C1_IRQ       37
#define RP2350_GT911_ADDR     0x5d

#define RP2350_SYS_HZ         150000000

/* ---- Synthetic ROM ----------------------------------------------------- */

/*
 * One stub: args r0-r3 to the service device, its index to +0x10, the
 * result from +0x14 (arm-none-eabi-as, cortex-m33):
 *   ldr.w ip, base; stmia.w ip, {r0-r3}; movs r0, #N;
 *   str.w r0, [ip, #16]; ldr.w r0, [ip, #20]; bx lr; base: .word SVC
 */
static const uint8_t rp2350_rom_stub[24] = {
    0xdf, 0xf8, 0x10, 0xc0, 0x8c, 0xe8, 0x0f, 0x00, 0x00, 0x20, 0xcc, 0xf8,
    0x10, 0x00, 0xdc, 0xf8, 0x14, 0x00, 0x70, 0x47, 0x00, 0x00, 0xfe, 0x5f
};
#define RP2350_ROM_STUB_IMM      8
#define RP2350_ROM_LOOKUP_OFFSET 0x16   /* BOOTROM_TABLE_LOOKUP_OFFSET (Arm) */
#define RP2350_ROM_LOOKUP_STUB   0x100
#define RP2350_ROM_FUNC_STUBS    0x200
#define RP2350_ROM_MAX_FUNCS     64
#define RP2350_SVC_LOOKUP        0x7f
#define RT_FLAG_DATA             0x0040
/* ROM_DATA_FLASH_DEVINFO16_PTR: the lookup returns the address of a 32-bit
 * pointer literal in ROM, which points at the devinfo halfword in BOOTRAM. */
#define RP2350_ROM_DEVINFO_PTR   0x80
#define RP2350_BOOTRAM_DEVINFO   0x400e03f0

#define ROM_CODE(a, b) ((uint32_t)(a) | ((uint32_t)(b) << 8))

/* ---- Register storage (every peripheral without a model) --------------- */

typedef struct RP2350RegFile {
    GHashTable *regs;          /* address (alias bits cleared) -> value */
    GHashTable *dbg_reads;     /* address -> count, RP2350_DBG only */
} RP2350RegFile;

/* ---- Timer ------------------------------------------------------------- */

typedef struct RP2350Timer {
    QEMUTimer *alarm_timer[4];
    qemu_irq irq[4];
    uint32_t alarm[4];
    uint32_t armed;
    uint32_t intr, inte, intf;
    uint32_t latched_hi;
    int64_t offset_us;
} RP2350Timer;

/* ---- Machine ----------------------------------------------------------- */

#define TYPE_RASPI_PICO2_MACHINE MACHINE_TYPE_NAME("raspi-pico2")
OBJECT_DECLARE_SIMPLE_TYPE(RaspiPico2MachineState, RASPI_PICO2_MACHINE)

struct RaspiPico2MachineState {
    MachineState parent_obj;

    ARMv7MState armv7m;
    PL011State uart[2];
    Clock *sysclk;
    Clock *perclk;

    MemoryRegion rom, sram, flash, xip_sram;
    MemoryRegion flash_nocache, flash_notranslate, xip_maint;
    MemoryRegion psram, psram_nocache, psram_notranslate;
    MemoryRegion apb, ahb, sio, svc;
    MemoryRegion timer_mr[2];
    MemoryRegion panel;

    /* panel */
    char *panel_file;
    bool psram_fitted;  /* -machine raspi-pico2,psram=on: 8 MiB on CS1 */
    uint8_t *panel_map;
    uint32_t panel_fb, panel_w, panel_h, panel_scale, panel_serial;

    uint8_t *flash_ptr;
    RP2350RegFile rf;
    RP2350Timer timer[2];

    /* QMI direct mode: the bytes the guest clocks out, the answers queued */
    uint8_t qmi_cmd;
    uint32_t qmi_index;
    uint8_t qmi_rx[64];
    uint32_t qmi_rx_head, qmi_rx_count;

    /* SIO */
    uint32_t gpio_out, gpio_hi_out, gpio_oe, gpio_hi_oe;
    uint32_t gpio_serial;
    GHashTable *sio_regs;
    /* The pads' pulls (PADS_BANK0), and IO_BANK0's interrupts: the latched
     * edge events of INTR, core 0's enable and force, the level each pad
     * had when last looked at, and what the host drove then. */
    uint32_t pull_up[2], pull_down[2];
    uint32_t gpio_edges[GPIO_IRQ_REGS];
    uint32_t gpio_inte[GPIO_IRQ_REGS], gpio_intf[GPIO_IRQ_REGS];
    uint64_t pad_levels;
    uint32_t host_in[4];
    qemu_irq gpio_irq;
    QEMUTimer *host_timer;
    uint32_t edge_count;

    /* Watchdog: the counter LOAD starts, why the last reset was its own */
    QEMUTimer *wdt_timer;
    uint32_t wdt_load;
    uint32_t wdt_reason;

    /* ROM services */
    uint32_t svc_arg[4];
    uint32_t svc_result;
    uint32_t svc_code[RP2350_ROM_MAX_FUNCS];
    int svc_count;

    bool dbg;
};

static uint32_t rp2350_guest_pc(void)
{
    if (current_cpu) {
        return ARM_CPU(current_cpu)->env.regs[15];
    }
    return 0;
}

/* ---- Register storage ---------------------------------------------------- */

static uint32_t rf_get(RP2350RegFile *rf, uint32_t addr)
{
    return GPOINTER_TO_UINT(g_hash_table_lookup(rf->regs,
                                                GUINT_TO_POINTER(addr)));
}

static void rf_set(RP2350RegFile *rf, uint32_t addr, uint32_t v)
{
    g_hash_table_insert(rf->regs, GUINT_TO_POINTER(addr), GUINT_TO_POINTER(v));
}

/* The value a register without a model reads: what was written, with the
 * status bits the SDK polls for forced to "ready". */
static uint32_t rp2350_gpio_intr(RaspiPico2MachineState *s, int r);

static uint32_t rp2350_ready_bits(RaspiPico2MachineState *s, uint32_t a,
                                  uint32_t v, bool *known)
{
    *known = true;
    if (a >= IO_BANK0_INTR0 && a < IO_BANK0_INTR0 + 4 * GPIO_IRQ_REGS) {
        return rp2350_gpio_intr(s, (a - IO_BANK0_INTR0) / 4);
    }
    if (a >= IO_BANK0_PROC0_INTS0 &&
        a < IO_BANK0_PROC0_INTS0 + 4 * GPIO_IRQ_REGS) {
        int r = (a - IO_BANK0_PROC0_INTS0) / 4;
        return (rp2350_gpio_intr(s, r) | s->gpio_intf[r]) & s->gpio_inte[r];
    }
    switch (a) {
    case 0x40000000:                    /* SYSINFO.CHIP_ID: RP2350 A2 */
        return 0x20004927;
    case 0x40000004:                    /* SYSINFO.PACKAGE_SEL: QFN80, RP2350B */
        return 0;
    case 0x40000008:                    /* SYSINFO.PLATFORM: ASIC */
        return 0x2;
    case 0x40020008:                    /* RESETS.RESET_DONE = ~RESET */
        return ~rf_get(&s->rf, 0x40020000) & 0x1fffffff;
    case 0x40048004:                    /* XOSC.STATUS: stable, enabled */
        return v | 0x80001000;
    case 0x40050000:                    /* PLL_SYS.CS: locked */
    case 0x40058000:                    /* PLL_USB.CS */
        return v | 0x80000000;
    case 0x400e8018:                    /* ROSC.STATUS: stable, enabled */
        return v | 0x80001000;
    case WATCHDOG_CTRL: {               /* TIME: what is left of the counter */
        int64_t left = 0;

        if (timer_pending(s->wdt_timer)) {
            left = ((int64_t)timer_expire_time_ns(s->wdt_timer) -
                    qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL)) / 1000;
        }
        return (v & ~0xffffffu) | (uint32_t)MIN(MAX(left, 0), 0xffffff);
    }
    }
    /* IO_QSPI.GPIO_QSPI_*_STATUS (every 8 bytes from 0x00): the pads idle
     * high, OUTTOPAD set (rp2_flash waits for the deasserted chip select). */
    if (a >= 0x40030000 && a < 0x40030040 && (a & 7) == 0) {
        return v | 0x200;
    }
    /* BOOTRAM.BOOTLOCK0-7 (0x80c-0x828): a read acquires (non-zero), one core: always. */
    if (a >= 0x400e080c && a < 0x400e082c) {
        return 1u << ((a - 0x400e080c) / 4);
    }
    /* CLOCKS.CLK_*_SELECTED: the source CTRL.SRC names, one-hot, on the
     * glitchless muxes (REF: bits 0-1, SYS: bit 0); 1 on the others. Clock
     * order: GPOUT0-3, REF, SYS, PERI, HSTX, USB, ADC; 0xc apart. */
    if (a >= 0x40010008 && a < 0x40010008 + 10 * 0xc && (a - 0x40010008) % 0xc == 0) {
        int clk = (a - 0x40010008) / 0xc;
        uint32_t ctrl = rf_get(&s->rf, a - 8);
        if (clk == 4) {
            return 1u << (ctrl & 3);
        }
        if (clk == 5) {
            return 1u << (ctrl & 1);
        }
        return 1;
    }
    *known = false;
    return v;
}

/*
 * QMI direct mode (XIP_QMI DIRECT_CSR/TX/RX at 0x400d0000/04/08): what
 * flash_do_cmd_cs() clocks out, answered byte for byte. On chip select 1 a
 * READ ID (0x9f) answers as an APS6404L 8 MiB PSRAM (KGD 0x5d, EID 0x26 in
 * bytes 5 and 6), so the SDK finds the PSRAM; on chip select 0 the flash's
 * JEDEC ID (0x9f: Winbond W25Q128) and unique ID (0x4b) answer.
 */
#define QMI_DIRECT_CSR     0x400d0000
#define QMI_DIRECT_TX      0x400d0004
#define QMI_DIRECT_RX      0x400d0008
#define QMI_CSR_BUSY       (1u << 1)
#define QMI_CSR_ASSERT_CS0N (1u << 2)
#define QMI_CSR_ASSERT_CS1N (1u << 3)
#define QMI_CSR_TXFULL     (1u << 10)
#define QMI_CSR_TXEMPTY    (1u << 11)
#define QMI_CSR_RXEMPTY    (1u << 16)
#define QMI_CSR_RXFULL     (1u << 17)

static uint8_t rp2350_qmi_answer(RaspiPico2MachineState *s, uint8_t tx)
{
    uint32_t csr = rf_get(&s->rf, QMI_DIRECT_CSR);
    uint32_t i = s->qmi_index++;
    static const uint8_t psram_id[8] = { 0, 0, 0, 0, 0x0d, 0x5d, 0x26, 0 };
    static const uint8_t flash_jedec[4] = { 0, 0xef, 0x40, 0x18 };
    static const uint8_t flash_uid[8] = { 0xe6, 0x63, 0x50, 0x02, 0x35, 0x0c, 0xaf, 0xee };

    if (i == 0) {
        s->qmi_cmd = tx;
        return 0;
    }
    if (csr & QMI_CSR_ASSERT_CS1N) {
        return s->psram_fitted && s->qmi_cmd == 0x9f && i < 8 ? psram_id[i] : 0;
    }
    if (s->qmi_cmd == 0x9f && i < 4) {
        return flash_jedec[i];
    }
    if (s->qmi_cmd == 0x4b && i >= 5 && i < 13) {
        return flash_uid[i - 5];
    }
    return 0;
}

static uint64_t rp2350_rf_read(void *opaque, hwaddr off, unsigned size,
                               uint32_t base)
{
    RaspiPico2MachineState *s = opaque;
    uint32_t a = (base + off) & ~0x3000u & ~3u;
    bool known;

    if (a == QMI_DIRECT_CSR) {
        uint32_t v = rf_get(&s->rf, a) & ~(QMI_CSR_BUSY | QMI_CSR_TXFULL |
                                           QMI_CSR_RXEMPTY | QMI_CSR_RXFULL |
                                           (7u << 18) | (7u << 12));
        v |= QMI_CSR_TXEMPTY;
        if (s->qmi_rx_count == 0) {
            v |= QMI_CSR_RXEMPTY;
        }
        v |= MIN(s->qmi_rx_count, 7u) << 18;
        return v >> ((off & 3) * 8);
    }
    if (a == QMI_DIRECT_RX) {
        uint32_t v = 0;
        if (s->qmi_rx_count) {
            v = s->qmi_rx[s->qmi_rx_head];
            s->qmi_rx_head = (s->qmi_rx_head + 1) % sizeof(s->qmi_rx);
            s->qmi_rx_count--;
        }
        return v;
    }
    uint32_t v = rp2350_ready_bits(s, a, rf_get(&s->rf, a), &known);

    if (s->dbg && !known) {
        gpointer key = GUINT_TO_POINTER(a);
        guint n = GPOINTER_TO_UINT(g_hash_table_lookup(s->rf.dbg_reads, key)) + 1;
        g_hash_table_insert(s->rf.dbg_reads, key, GUINT_TO_POINTER(n));
        if ((n & (n - 1)) == 0) {
            fprintf(stderr, "RP2350DBG read %08x = %08x x%u pc=%08x\n",
                    a, v, n, rp2350_guest_pc());
        }
    }
    return v >> ((off & 3) * 8);
}

/* ---- Watchdog ------------------------------------------------------------ */

/*
 * What machine.reset() and machine.WDT need: CTRL.TRIGGER resets at once
 * (watchdog_reboot() with no delay), and with CTRL.ENABLE the counter that
 * LOAD starts resets when it runs out (microseconds: the SDK gives the
 * watchdog a 1 MHz tick). REASON says which one it was, and with the
 * scratch registers it is what a reset leaves alone.
 */
static void rp2350_watchdog_reset(RaspiPico2MachineState *s, uint32_t reason)
{
    s->wdt_reason = reason;
    qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
}

static void rp2350_watchdog_expired(void *opaque)
{
    rp2350_watchdog_reset(opaque, WATCHDOG_REASON_TIMER);
}

static void rp2350_watchdog_start(RaspiPico2MachineState *s)
{
    timer_mod(s->wdt_timer,
              qemu_clock_get_us(QEMU_CLOCK_VIRTUAL) + s->wdt_load);
}

static void rp2350_gpio_publish(RaspiPico2MachineState *s);
static void rp2350_gpio_irq_update(RaspiPico2MachineState *s);

static void rp2350_rf_write(void *opaque, hwaddr off, uint64_t value,
                            unsigned size, uint32_t base)
{
    RaspiPico2MachineState *s = opaque;
    uint32_t addr = base + off;
    uint32_t a = addr & ~0x3000u & ~3u;
    uint32_t old = rf_get(&s->rf, a);
    uint32_t v = value << ((addr & 3) * 8);

    switch ((addr >> 12) & 3) {
    case 1: v = old ^ v; break;
    case 2: v = old | v; break;
    case 3: v = old & ~v; break;
    default:
        if (size < 4) {
            uint32_t mask = (size == 1 ? 0xffu : 0xffffu) << ((addr & 3) * 8);
            v = (old & ~mask) | (v & mask);
        }
        break;
    }
    if (a == QMI_DIRECT_CSR) {
        uint32_t cs = QMI_CSR_ASSERT_CS0N | QMI_CSR_ASSERT_CS1N;
        if ((v & cs) && !(old & cs)) {
            /* a chip select goes down: a new command */
            s->qmi_index = 0;
            s->qmi_rx_head = s->qmi_rx_count = 0;
        }
    } else if (a == QMI_DIRECT_TX) {
        if (s->qmi_rx_count < sizeof(s->qmi_rx)) {
            uint32_t tail = (s->qmi_rx_head + s->qmi_rx_count) % sizeof(s->qmi_rx);
            s->qmi_rx[tail] = rp2350_qmi_answer(s, value & 0xff);
            if (s->dbg) {
                fprintf(stderr, "RP2350DBG qmi csr=%08x tx[%u]=%02x rx=%02x\n",
                        rf_get(&s->rf, QMI_DIRECT_CSR), s->qmi_index - 1,
                        (unsigned)(value & 0xff), s->qmi_rx[tail]);
            }
            s->qmi_rx_count++;
        }
        return;
    }
    if (a == WATCHDOG_REASON) {
        return;                                          /* read-only */
    }
    if (a >= IO_BANK0_INTR0 && a < IO_BANK0_INTR0 + 4 * GPIO_IRQ_REGS) {
        /* the edge events: written 1 to clear (gpio_acknowledge_irq) */
        uint32_t written = (uint32_t)value << ((addr & 3) * 8);

        s->gpio_edges[(a - IO_BANK0_INTR0) / 4] &= ~(written & GPIO_IRQ_EDGES);
        rp2350_gpio_irq_update(s);
        return;
    }
    if (a >= IO_BANK0_PROC0_INTS0 &&
        a < IO_BANK0_PROC0_INTS0 + 4 * GPIO_IRQ_REGS) {
        return;                                          /* read-only */
    }
    if (a == WATCHDOG_CTRL) {
        if (v & WATCHDOG_CTRL_TRIGGER) {
            v &= ~WATCHDOG_CTRL_TRIGGER;                 /* self-clearing */
            rp2350_watchdog_reset(s, WATCHDOG_REASON_FORCE);
        }
        if (!(v & WATCHDOG_CTRL_ENABLE)) {
            timer_del(s->wdt_timer);
        } else if (!(old & WATCHDOG_CTRL_ENABLE)) {
            rp2350_watchdog_start(s);
        }
    } else if (a == WATCHDOG_LOAD) {
        s->wdt_load = v & 0xffffff;
        if (rf_get(&s->rf, WATCHDOG_CTRL) & WATCHDOG_CTRL_ENABLE) {
            rp2350_watchdog_start(s);                    /* watchdog_update() */
        }
    }
    rf_set(&s->rf, a, v);
    if ((a >= RP2350_IO_BANK0_BASE && a < RP2350_IO_BANK0_BASE + 8 * RP2350_NUM_GPIO + 8) ||
        (a >= RP2350_PWM_BASE && a < RP2350_PWM_BASE + 0x14 * RP2350_PWM_SLICES)) {
        rp2350_gpio_publish(s);
    } else if (a >= RP2350_PADS_BANK0_BASE + 4 &&
               a < RP2350_PADS_BANK0_BASE + 4 + 4 * RP2350_NUM_GPIO) {
        int n = (a - RP2350_PADS_BANK0_BASE - 4) / 4;
        uint32_t bit = 1u << (n & 31);

        s->pull_up[n >> 5] = (s->pull_up[n >> 5] & ~bit) | (v & PAD_PUE ? bit : 0);
        s->pull_down[n >> 5] = (s->pull_down[n >> 5] & ~bit) | (v & PAD_PDE ? bit : 0);
        rp2350_gpio_publish(s);
        rp2350_gpio_irq_update(s);
    } else if (a >= IO_BANK0_PROC0_INTE0 &&
               a < IO_BANK0_PROC0_INTE0 + 4 * GPIO_IRQ_REGS) {
        s->gpio_inte[(a - IO_BANK0_PROC0_INTE0) / 4] = v;
        rp2350_gpio_irq_update(s);
    } else if (a >= IO_BANK0_PROC0_INTF0 &&
               a < IO_BANK0_PROC0_INTF0 + 4 * GPIO_IRQ_REGS) {
        s->gpio_intf[(a - IO_BANK0_PROC0_INTF0) / 4] = v;
        rp2350_gpio_irq_update(s);
    }
}

static uint64_t rp2350_apb_read(void *opaque, hwaddr off, unsigned size)
{
    return rp2350_rf_read(opaque, off, size, RP2350_APB_BASE);
}

static void rp2350_apb_write(void *opaque, hwaddr off, uint64_t v, unsigned size)
{
    rp2350_rf_write(opaque, off, v, size, RP2350_APB_BASE);
}

static uint64_t rp2350_ahb_read(void *opaque, hwaddr off, unsigned size)
{
    return rp2350_rf_read(opaque, off, size, RP2350_AHB_BASE);
}

static void rp2350_ahb_write(void *opaque, hwaddr off, uint64_t v, unsigned size)
{
    rp2350_rf_write(opaque, off, v, size, RP2350_AHB_BASE);
}

static const MemoryRegionOps rp2350_apb_ops = {
    .read = rp2350_apb_read,
    .write = rp2350_apb_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

static const MemoryRegionOps rp2350_ahb_ops = {
    .read = rp2350_ahb_read,
    .write = rp2350_ahb_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

/* Writes to the XIP cache maintenance window: nothing to maintain. */
static uint64_t rp2350_ignore_read(void *opaque, hwaddr off, unsigned size)
{
    return 0;
}

static void rp2350_ignore_write(void *opaque, hwaddr off, uint64_t v,
                                unsigned size)
{
}

static const MemoryRegionOps rp2350_ignore_ops = {
    .read = rp2350_ignore_read,
    .write = rp2350_ignore_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

/* ---- Timer ------------------------------------------------------------- */

static uint64_t rp2350_timer_now(RP2350Timer *t)
{
    return qemu_clock_get_us(QEMU_CLOCK_VIRTUAL) + t->offset_us;
}

static void rp2350_timer_update_irq(RP2350Timer *t)
{
    uint32_t ints = (t->intr | t->intf) & t->inte;

    for (int i = 0; i < 4; i++) {
        qemu_set_irq(t->irq[i], (ints >> i) & 1);
    }
}

static void rp2350_timer_arm(RP2350Timer *t, int n)
{
    uint64_t now = rp2350_timer_now(t);
    uint32_t delta = t->alarm[n] - (uint32_t)now;
    int64_t when = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) +
                   (int64_t)delta * 1000;

    timer_mod_ns(t->alarm_timer[n], when);
}

typedef struct RP2350AlarmCb {
    RP2350Timer *t;
    int n;
} RP2350AlarmCb;

static void rp2350_timer_alarm_cb(void *opaque)
{
    RP2350AlarmCb *cb = opaque;
    RP2350Timer *t = cb->t;

    if (t->armed & (1u << cb->n)) {
        t->armed &= ~(1u << cb->n);
        t->intr |= 1u << cb->n;
        rp2350_timer_update_irq(t);
    }
}

static uint64_t rp2350_timer_read(void *opaque, hwaddr off, unsigned size)
{
    RP2350Timer *t = opaque;
    uint64_t now = rp2350_timer_now(t);

    switch (off & 0xfff) {
    case 0x08: return t->latched_hi;                     /* TIMEHR */
    case 0x0c: t->latched_hi = now >> 32; return (uint32_t)now;  /* TIMELR */
    case 0x10: case 0x14: case 0x18: case 0x1c:
        return t->alarm[((off & 0xfff) - 0x10) / 4];
    case 0x20: return t->armed;
    case 0x24: return now >> 32;                         /* TIMERAWH */
    case 0x28: return (uint32_t)now;                     /* TIMERAWL */
    case 0x3c: return t->intr;
    case 0x40: return t->inte;
    case 0x44: return t->intf;
    case 0x48: return (t->intr | t->intf) & t->inte;
    default: return 0;
    }
}

static uint32_t rp2350_alias_op(hwaddr off, uint32_t old, uint32_t v)
{
    switch ((off >> 12) & 3) {
    case 1: return old ^ v;
    case 2: return old | v;
    case 3: return old & ~v;
    default: return v;
    }
}

static void rp2350_timer_write(void *opaque, hwaddr off, uint64_t value,
                               unsigned size)
{
    RP2350Timer *t = opaque;
    uint32_t v = value;
    hwaddr r = off & 0xfff;

    switch (r) {
    case 0x04: {                                         /* TIMELW */
        uint64_t now = rp2350_timer_now(t);
        uint64_t want = ((uint64_t)t->latched_hi << 32) | v;
        t->offset_us += want - now;
        break;
    }
    case 0x00: t->latched_hi = v; break;                 /* TIMEHW */
    case 0x10: case 0x14: case 0x18: case 0x1c: {
        int n = (r - 0x10) / 4;
        t->alarm[n] = rp2350_alias_op(off, t->alarm[n], v);
        t->armed |= 1u << n;
        rp2350_timer_arm(t, n);
        break;
    }
    case 0x20:                                           /* ARMED: w1c */
        t->armed &= ~v;
        for (int n = 0; n < 4; n++) {
            if (v & (1u << n)) {
                timer_del(t->alarm_timer[n]);
            }
        }
        break;
    case 0x3c: t->intr &= ~v; break;                     /* INTR: w1c */
    case 0x40: t->inte = rp2350_alias_op(off, t->inte, v); break;
    case 0x44: t->intf = rp2350_alias_op(off, t->intf, v); break;
    default: break;
    }
    rp2350_timer_update_irq(t);
}

static const MemoryRegionOps rp2350_timer_ops = {
    .read = rp2350_timer_read,
    .write = rp2350_timer_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

/* ---- GPIO pads, as the host sees them ------------------------------------ */

static uint32_t rp2350_gpio_funcsel(RaspiPico2MachineState *s, int n)
{
    return rf_get(&s->rf, RP2350_IO_BANK0_BASE + 4 + 8 * n) & 0x1f;
}

/* The share of time PWM drives pad n high, 0..65536 (RP2350 datasheet,
 * 12.5: GPIO0-31 on slices 0-7, two pads per slice and wrapping at 16;
 * GPIO32-47 on slices 8-11, wrapping at 8; even pads channel A, odd ones
 * B). The SDK's PWM_GPIO_SLICE_NUM. */
static uint32_t rp2350_pwm_duty(RaspiPico2MachineState *s, int n)
{
    int slice = n < 32 ? (n >> 1) & 7 : 8 + ((n >> 1) & 3);
    uint32_t base = RP2350_PWM_BASE + 0x14 * slice;
    uint32_t csr = rf_get(&s->rf, base + 0x00);
    uint32_t cc = rf_get(&s->rf, base + 0x0c);
    uint32_t top = rf_get(&s->rf, base + 0x10) & 0xffff;
    uint32_t level = n & 1 ? cc >> 16 : cc & 0xffff;
    bool inv = csr & (n & 1 ? 1u << 3 : 1u << 2);
    uint64_t duty;

    if (!(csr & 1)) {                    /* slice off: the output holds low */
        duty = 0;
    } else {
        duty = MIN((uint64_t)level * 65536 / ((uint64_t)top + 1), 65536);
    }
    return inv ? 65536 - (uint32_t)duty : (uint32_t)duty;
}

/* GPIO_IN (hi = GPIO32-47): a pad the guest drives reads its own level, a
 * pad the host drives the host's, any other its pull (1 with a pull-up
 * alone: Pin.PULL_UP with nothing on the pad). */
static uint32_t rp2350_gpio_in(RaspiPico2MachineState *s, int hi)
{
    uint32_t out = hi ? s->gpio_hi_out : s->gpio_out;
    uint32_t oe = hi ? s->gpio_hi_oe : s->gpio_oe;
    uint32_t in = 0, mask = 0;

    if (s->panel_map) {
        uint8_t *g = s->panel_map + GPIO_FILE_OFFSET;
        in = ldl_le_p(g + (hi ? 28 : 24));
        mask = ldl_le_p(g + (hi ? 36 : 32));
    }
    return ((out & oe) | (in & mask & ~oe) |
            (s->pull_up[hi] & ~s->pull_down[hi] & ~mask & ~oe)) &
           (hi ? 0xffff : 0xffffffff);
}

/* INTR register r: the edge events latched since they were last cleared,
 * and the level events as the pads are now. */
static uint32_t rp2350_gpio_intr(RaspiPico2MachineState *s, int r)
{
    uint32_t v = s->gpio_edges[r];

    for (int i = 0; i < 8; i++) {
        v |= ((s->pad_levels >> (8 * r + i)) & 1 ? 2u : 1u) << (4 * i);
    }
    return v;
}

/* Look at the pads again: latch an edge event for each one that changed
 * (Pin.irq), and drive IO_IRQ_BANK0 from what core 0 enabled. Called after
 * anything that can move a pad or the enables. */
static void rp2350_gpio_irq_update(RaspiPico2MachineState *s)
{
    uint64_t now = rp2350_gpio_in(s, 0) | ((uint64_t)rp2350_gpio_in(s, 1) << 32);
    uint64_t changed = now ^ s->pad_levels;
    bool pending = false;

    while (changed) {
        int n = ctz64(changed);

        changed &= changed - 1;
        s->gpio_edges[n >> 3] |= ((now >> n) & 1 ? 8u : 4u) << (4 * (n & 7));
    }
    s->pad_levels = now;
    for (int r = 0; r < GPIO_IRQ_REGS; r++) {
        if ((rp2350_gpio_intr(s, r) | s->gpio_intf[r]) & s->gpio_inte[r]) {
            pending = true;
        }
    }
    qemu_set_irq(s->gpio_irq, pending);
}

/* The levels the host drives change in the file without a word to the
 * machine: look at them a thousand times a second of guest time. */
static void rp2350_host_poll(void *opaque)
{
    RaspiPico2MachineState *s = opaque;
    uint8_t *g = s->panel_map + GPIO_FILE_OFFSET;
    uint32_t now[4] = { ldl_le_p(g + 24), ldl_le_p(g + 28),
                        ldl_le_p(g + 32), ldl_le_p(g + 36) };

    if (memcmp(now, s->host_in, sizeof(now))) {
        memcpy(s->host_in, now, sizeof(now));
        rp2350_gpio_irq_update(s);
    }
    timer_mod(s->host_timer,
              qemu_clock_get_us(QEMU_CLOCK_VIRTUAL) + GPIO_HOST_POLL_US);
}

/* One more record in the edge log. */
static void rp2350_edge_log(RaspiPico2MachineState *s, int pad, bool direction,
                            bool value)
{
    uint8_t *e = s->panel_map + EDGE_FILE_OFFSET;
    uint64_t rec = (uint64_t)pad | (value ? 0x40 : 0) | (direction ? 0x80 : 0) |
                   ((uint64_t)qemu_clock_get_us(QEMU_CLOCK_VIRTUAL) << 8);

    stq_le_p(e + EDGE_FILE_HEADER + 8 * (s->edge_count % EDGE_CAPACITY), rec);
    smp_wmb();
    stl_le_p(e + 8, ++s->edge_count);
}

static void rp2350_sio_gpio_write(RaspiPico2MachineState *s, hwaddr off,
                                  uint32_t v)
{
    switch (off) {
    case 0x010: s->gpio_out = v; break;
    case 0x014: s->gpio_hi_out = v; break;
    case 0x018: s->gpio_out |= v; break;
    case 0x01c: s->gpio_hi_out |= v; break;
    case 0x020: s->gpio_out &= ~v; break;
    case 0x024: s->gpio_hi_out &= ~v; break;
    case 0x028: s->gpio_out ^= v; break;
    case 0x02c: s->gpio_hi_out ^= v; break;
    case 0x030: s->gpio_oe = v; break;
    case 0x034: s->gpio_hi_oe = v; break;
    case 0x038: s->gpio_oe |= v; break;
    case 0x03c: s->gpio_hi_oe |= v; break;
    case 0x040: s->gpio_oe &= ~v; break;
    case 0x044: s->gpio_hi_oe &= ~v; break;
    case 0x048: s->gpio_oe ^= v; break;
    case 0x04c: s->gpio_hi_oe ^= v; break;
    }
}

/* Write the pads into the GPIO block; bump its serial when they changed. */
static void rp2350_gpio_publish(RaspiPico2MachineState *s)
{
    uint32_t out[2] = { 0, 0 }, oe[2] = { 0, 0 }, duty[RP2350_NUM_GPIO];
    uint8_t *g;
    bool changed = false;

    if (!s->panel_map) {
        return;
    }
    g = s->panel_map + GPIO_FILE_OFFSET;
    for (int n = 0; n < RP2350_NUM_GPIO; n++) {
        uint32_t f = rp2350_gpio_funcsel(s, n), bit = 1u << (n & 31);
        int w = n >> 5;

        duty[n] = 0xffffffff;
        if (f == GPIO_FUNC_PWM) {
            duty[n] = rp2350_pwm_duty(s, n);
            oe[w] |= bit;
            if (duty[n] >= 32768) {
                out[w] |= bit;
            }
        } else {
            uint32_t sio_oe = w ? s->gpio_hi_oe : s->gpio_oe;
            uint32_t sio_out = w ? s->gpio_hi_out : s->gpio_out;
            /* FUNCSEL resets to NULL (31); MicroPython selects SIO for a
             * Pin, but count an SIO output with any function but PWM as
             * driven, as the model never gated SIO on FUNCSEL. */
            if (sio_oe & bit) {
                oe[w] |= bit;
                out[w] |= sio_out & bit;
            }
        }
    }
    for (int w = 0; w < 2; w++) {
        uint32_t was_out = ldl_le_p(g + 8 + 4 * w), was_oe = ldl_le_p(g + 16 + 4 * w);
        uint32_t dir = was_oe ^ oe[w];
        /* a level is an edge on a pad that is driven: when it changes, and
         * when the pad starts being driven */
        uint32_t level = ((was_out ^ out[w]) | dir) & oe[w];

        if (was_out != out[w] || dir) {
            for (uint32_t m = dir; m; m &= m - 1) {
                rp2350_edge_log(s, 32 * w + ctz32(m), true, (oe[w] >> ctz32(m)) & 1);
            }
            for (uint32_t m = level; m; m &= m - 1) {
                rp2350_edge_log(s, 32 * w + ctz32(m), false, (out[w] >> ctz32(m)) & 1);
            }
            stl_le_p(g + 8 + 4 * w, out[w]);
            stl_le_p(g + 16 + 4 * w, oe[w]);
            changed = true;
        }
        if (ldl_le_p(g + 40 + 4 * w) != s->pull_up[w] ||
            ldl_le_p(g + 48 + 4 * w) != s->pull_down[w]) {
            stl_le_p(g + 40 + 4 * w, s->pull_up[w]);
            stl_le_p(g + 48 + 4 * w, s->pull_down[w]);
            changed = true;
        }
    }
    for (int n = 0; n < RP2350_NUM_GPIO; n++) {
        if (ldl_le_p(g + 64 + 4 * n) != duty[n]) {
            stl_le_p(g + 64 + 4 * n, duty[n]);
            changed = true;
        }
    }
    if (changed) {
        smp_wmb();
        stl_le_p(g + 4, ++s->gpio_serial);
    }
}

/* ---- SIO --------------------------------------------------------------- */

static uint64_t rp2350_sio_read(void *opaque, hwaddr off, unsigned size)
{
    RaspiPico2MachineState *s = opaque;

    off &= 0x1ffff;
    switch (off) {
    case 0x000: return 0;                                /* CPUID: core 0 */
    case 0x004: return rp2350_gpio_in(s, 0);             /* GPIO_IN */
    case 0x008: return rp2350_gpio_in(s, 1) & 0xffff;
    case 0x010: return s->gpio_out;
    case 0x014: return s->gpio_hi_out;
    case 0x030: return s->gpio_oe;
    case 0x034: return s->gpio_hi_oe;
    case 0x050: return 0x2;                              /* FIFO_ST: RDY */
    case 0x058: return 0;                                /* FIFO_RD */
    case 0x05c: return 0;                                /* SPINLOCK_ST */
    }
    if (off >= 0x100 && off < 0x180) {
        return 1u << ((off - 0x100) / 4);                /* spinlock taken */
    }
    return GPOINTER_TO_UINT(g_hash_table_lookup(s->sio_regs,
                                                GUINT_TO_POINTER(off)));
}

static void rp2350_sio_write(void *opaque, hwaddr off, uint64_t value,
                             unsigned size)
{
    RaspiPico2MachineState *s = opaque;
    uint32_t v = value;

    off &= 0x1ffff;
    if (off >= 0x010 && off <= 0x04c) {
        uint32_t was[4] = { s->gpio_out, s->gpio_hi_out, s->gpio_oe, s->gpio_hi_oe };

        rp2350_sio_gpio_write(s, off, v);
        if (was[0] != s->gpio_out || was[1] != s->gpio_hi_out ||
            was[2] != s->gpio_oe || was[3] != s->gpio_hi_oe) {
            rp2350_gpio_publish(s);
            rp2350_gpio_irq_update(s);
        }
        return;
    }
    if (off >= 0x100 && off < 0x180) {
        return;                                          /* spinlock release */
    }
    g_hash_table_insert(s->sio_regs, GUINT_TO_POINTER((uint32_t)off),
                        GUINT_TO_POINTER(v));
}

static const MemoryRegionOps rp2350_sio_ops = {
    .read = rp2350_sio_read,
    .write = rp2350_sio_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    /* get_core_num() reads CPUID with a byte load */
    .valid = { .min_access_size = 1, .max_access_size = 4 },
    .impl = { .min_access_size = 4, .max_access_size = 4 },
};

/* ---- Panel ------------------------------------------------------------- */

static void rp2350_panel_show(RaspiPico2MachineState *s)
{
    uint32_t bytes = s->panel_w * s->panel_h * 2;

    if (!s->panel_map || bytes == 0 ||
        bytes > PANEL_FILE_SIZE - PANEL_FILE_HEADER) {
        return;
    }
    address_space_read(&address_space_memory, s->panel_fb,
                       MEMTXATTRS_UNSPECIFIED,
                       s->panel_map + PANEL_FILE_HEADER, bytes);
    stl_le_p(s->panel_map + 12, s->panel_w);
    stl_le_p(s->panel_map + 16, s->panel_h);
    stl_le_p(s->panel_map + 20, s->panel_scale ? s->panel_scale : 1);
    stl_le_p(s->panel_map + 24, 0);
    smp_wmb();
    stl_le_p(s->panel_map + 8, ++s->panel_serial);
}

static uint64_t rp2350_panel_read(void *opaque, hwaddr off, unsigned size)
{
    RaspiPico2MachineState *s = opaque;

    switch (off) {
    case 0x00: return PANEL_REG_MAGIC;
    case 0x04: return s->panel_fb;
    case 0x08: return s->panel_w;
    case 0x0c: return s->panel_h;
    case 0x10: return s->panel_scale;
    case 0x18:                              /* FRAMES: 60 Hz */
        return qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL) / 16666667;
    default: return 0;
    }
}

static void rp2350_panel_write(void *opaque, hwaddr off, uint64_t value,
                               unsigned size)
{
    RaspiPico2MachineState *s = opaque;

    switch (off) {
    case 0x04: s->panel_fb = value; break;
    case 0x08: s->panel_w = MIN(value, 480u); break;
    case 0x0c: s->panel_h = MIN(value, 480u); break;
    case 0x10: s->panel_scale = value; break;
    case 0x14: rp2350_panel_show(s); break;
    case 0x1c:
        if (s->panel_map) {
            stl_le_p(s->panel_map + 28, value);
        }
        break;
    }
}

static const MemoryRegionOps rp2350_panel_ops = {
    .read = rp2350_panel_read,
    .write = rp2350_panel_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void rp2350_panel_map_file(RaspiPico2MachineState *s)
{
    int fd;

    if (!s->panel_file || !*s->panel_file) {
        return;
    }
    fd = open(s->panel_file, O_RDWR | O_CREAT, 0600);
    if (fd < 0 || ftruncate(fd, PANEL_FILE_SIZE) < 0) {
        error_report("raspi-pico2: panel-file %s: %s", s->panel_file,
                     strerror(errno));
        exit(1);
    }
    s->panel_map = mmap(NULL, PANEL_FILE_SIZE, PROT_READ | PROT_WRITE,
                        MAP_SHARED, fd, 0);
    close(fd);
    if (s->panel_map == MAP_FAILED) {
        error_report("raspi-pico2: cannot map %s", s->panel_file);
        exit(1);
    }
    memset(s->panel_map, 0, PANEL_FILE_HEADER);
    stl_le_p(s->panel_map + 0, PANEL_MAGIC);
    stl_le_p(s->panel_map + 4, 3);
    memset(s->panel_map + GPIO_FILE_OFFSET, 0,
           GPIO_FILE_SIZE + EDGE_FILE_HEADER + 8 * EDGE_CAPACITY);
    stl_le_p(s->panel_map + EDGE_FILE_OFFSET + 4, EDGE_CAPACITY);
    stl_le_p(s->panel_map + EDGE_FILE_OFFSET, EDGE_MAGIC);
    /* The GPIO magic last: it is what tells the host the block and the log
     * are there to be read and written. */
    smp_wmb();
    stl_le_p(s->panel_map + GPIO_FILE_OFFSET, GPIO_MAGIC);
    rp2350_gpio_publish(s);
}

/* ---- GT911 touch controller (I2C1, 0x5d) -------------------------------- */

/*
 * The board's capacitive touch: a 16-bit register pointer, then reads that
 * auto-increment. Product ID "911", the status register (0x80, buffer ready,
 * with the number of points) and point 1, from the touch the host writes in
 * the panel file (raspi-pico2's panel-file, words 9-11: x, y, pressed).
 */
#define TYPE_RP2350_GT911 "rp2350-gt911"
OBJECT_DECLARE_SIMPLE_TYPE(RP2350Gt911State, RP2350_GT911)

struct RP2350Gt911State {
    I2CSlave parent_obj;
    uint16_t ptr;
    int ptr_bytes;
    uint8_t **panel_map;
};

static uint8_t rp2350_gt911_reg(RP2350Gt911State *g, uint16_t reg)
{
    uint8_t *map = g->panel_map ? *g->panel_map : NULL;
    uint32_t x = map ? ldl_le_p(map + 36) : 0;
    uint32_t y = map ? ldl_le_p(map + 40) : 0;
    bool pressed = map && ldl_le_p(map + 44);

    switch (reg) {
    case 0x8140: return '9';
    case 0x8141: return '1';
    case 0x8142: return '1';
    case 0x8143: return 0;
    case 0x814e: return 0x80 | (pressed ? 1 : 0);
    case 0x8150: return x & 0xff;
    case 0x8151: return x >> 8;
    case 0x8152: return y & 0xff;
    case 0x8153: return y >> 8;
    case 0x8154: return pressed ? 30 : 0;
    default: return 0;
    }
}

static int rp2350_gt911_event(I2CSlave *i2c, enum i2c_event event)
{
    RP2350Gt911State *g = RP2350_GT911(i2c);

    if (event == I2C_START_SEND) {
        g->ptr_bytes = 0;
    }
    return 0;
}

static int rp2350_gt911_send(I2CSlave *i2c, uint8_t data)
{
    RP2350Gt911State *g = RP2350_GT911(i2c);

    if (g->ptr_bytes < 2) {
        g->ptr = g->ptr_bytes ? (g->ptr & 0xff00) | data : data << 8;
        g->ptr_bytes++;
    } else {
        g->ptr++;           /* register writes (status clear, command): kept nowhere */
    }
    return 0;
}

static uint8_t rp2350_gt911_recv(I2CSlave *i2c)
{
    RP2350Gt911State *g = RP2350_GT911(i2c);

    return rp2350_gt911_reg(g, g->ptr++);
}

static void rp2350_gt911_class_init(ObjectClass *oc, const void *data)
{
    I2CSlaveClass *k = I2C_SLAVE_CLASS(oc);

    k->event = rp2350_gt911_event;
    k->send = rp2350_gt911_send;
    k->recv = rp2350_gt911_recv;
}

static const TypeInfo rp2350_gt911_info = {
    .name = TYPE_RP2350_GT911,
    .parent = TYPE_I2C_SLAVE,
    .instance_size = sizeof(RP2350Gt911State),
    .class_init = rp2350_gt911_class_init,
};

/* ---- ROM services ------------------------------------------------------ */

static const char *rp2350_rom_name(uint32_t code)
{
    static char buf[3];
    buf[0] = code & 0xff;
    buf[1] = (code >> 8) & 0xff;
    buf[2] = 0;
    return buf;
}

static uint32_t rp2350_rom_lookup(RaspiPico2MachineState *s, uint32_t code,
                                  uint32_t flags)
{
    int i;

    if (flags & RT_FLAG_DATA) {
        if (s->dbg) {
            fprintf(stderr, "RP2350DBG rom data lookup %s (flags %x)\n",
                    rp2350_rom_name(code), flags);
        }
        if (code == ROM_CODE('F', 'D')) {
            return RP2350_ROM_DEVINFO_PTR;
        }
        return 0;
    }
    for (i = 0; i < s->svc_count; i++) {
        if (s->svc_code[i] == code) {
            break;
        }
    }
    if (i == s->svc_count) {
        if (s->svc_count == RP2350_ROM_MAX_FUNCS) {
            return 0;
        }
        s->svc_code[s->svc_count++] = code;
    }
    if (s->dbg) {
        fprintf(stderr, "RP2350DBG rom lookup %s -> stub %d\n",
                rp2350_rom_name(code), i);
    }
    return (RP2350_ROM_FUNC_STUBS + i * sizeof(rp2350_rom_stub)) | 1;
}

static uint32_t rp2350_rom_call(RaspiPico2MachineState *s, uint32_t code)
{
    uint32_t *a = s->svc_arg;

    switch (code) {
    case ROM_CODE('I', 'F'):    /* connect_internal_flash */
    case ROM_CODE('E', 'X'):    /* flash_exit_xip */
    case ROM_CODE('F', 'C'):    /* flash_flush_cache */
    case ROM_CODE('C', 'X'):    /* flash_enter_cmd_xip */
    case ROM_CODE('X', 'M'):    /* flash_select_xip_read_mode */
    case ROM_CODE('R', 'A'):    /* flash_reset_address_trans */
    case ROM_CODE('S', 'R'):    /* bootrom_state_reset */
        return 0;
    case ROM_CODE('R', 'E'):    /* flash_range_erase(addr, count, ...) */
        if (a[0] < RP2350_FLASH_SIZE && a[1] <= RP2350_FLASH_SIZE - a[0]) {
            memset(s->flash_ptr + a[0], 0xff, a[1]);
        }
        return 0;
    case ROM_CODE('R', 'P'):    /* flash_range_program(addr, data, count) */
        if (a[0] < RP2350_FLASH_SIZE && a[2] <= RP2350_FLASH_SIZE - a[0]) {
            g_autofree uint8_t *buf = g_malloc(a[2]);
            address_space_read(&address_space_memory, a[1],
                               MEMTXATTRS_UNSPECIFIED, buf, a[2]);
            for (uint32_t i = 0; i < a[2]; i++) {
                s->flash_ptr[a[0] + i] &= buf[i];
            }
        }
        return 0;
    case ROM_CODE('R', 'B'):    /* reboot */
        qemu_system_reset_request(SHUTDOWN_CAUSE_GUEST_RESET);
        return 0;
    case ROM_CODE('G', 'S'): {  /* get_sys_info(buf, words, flags) */
        /* SYS_INFO_CHIP_INFO (0x1): package, device id, wafer id.
         * SYS_INFO_BOOT_INFO (0x40): a normal boot (type 0) with no
         * partition and no diagnostics, which is what makes
         * watchdog_caused_reboot() believe WATCHDOG.REASON. */
        uint32_t flags = a[2] & 0x41, out[8], n = 0;

        out[n++] = flags;
        if (flags & 0x1) {
            out[n++] = 0;
            out[n++] = 0x2350cafe;
            out[n++] = 0x0c0ffee0;
        }
        if (flags & 0x40) {
            out[n++] = 0x00ff00ff;      /* partitions: none; boot type 0 */
            out[n++] = 0;
            out[n++] = 0;
            out[n++] = 0;
        }
        n = MIN(n, a[1]);
        address_space_write(&address_space_memory, a[0],
                            MEMTXATTRS_UNSPECIFIED, out, n * 4);
        return n;
    }
    default:
        if (s->dbg) {
            fprintf(stderr, "RP2350DBG rom call %s (%08x %08x %08x %08x): "
                    "not modelled, returns 0\n", rp2350_rom_name(code),
                    a[0], a[1], a[2], a[3]);
        }
        return 0;
    }
}

static uint64_t rp2350_svc_read(void *opaque, hwaddr off, unsigned size)
{
    RaspiPico2MachineState *s = opaque;

    if (off < 16) {
        return s->svc_arg[off / 4];
    }
    return off == 0x14 ? s->svc_result : 0;
}

static void rp2350_svc_write(void *opaque, hwaddr off, uint64_t value,
                             unsigned size)
{
    RaspiPico2MachineState *s = opaque;

    if (off < 16) {
        s->svc_arg[off / 4] = value;
    } else if (off == 0x10) {
        if (value == RP2350_SVC_LOOKUP) {
            s->svc_result = rp2350_rom_lookup(s, s->svc_arg[0], s->svc_arg[1]);
        } else if (value < (uint64_t)s->svc_count) {
            s->svc_result = rp2350_rom_call(s, s->svc_code[value]);
        } else {
            s->svc_result = 0;
        }
    }
}

static const MemoryRegionOps rp2350_svc_ops = {
    .read = rp2350_svc_read,
    .write = rp2350_svc_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 4, .max_access_size = 4 },
};

static void rp2350_build_rom(uint8_t *rom)
{
    uint16_t lookup = RP2350_ROM_LOOKUP_STUB | 1;

    memset(rom, 0, RP2350_ROM_SIZE);
    rom[0x10] = 'M';
    rom[0x11] = 'u';
    rom[0x12] = 2;      /* RP2350 */
    rom[0x13] = 2;      /* ROM version: A2 */
    memcpy(rom + RP2350_ROM_LOOKUP_OFFSET, &lookup, sizeof(lookup));
    /* and at 0x18, where the RISC-V entry and older SDKs look */
    memcpy(rom + 0x18, &lookup, sizeof(lookup));
    stl_le_p(rom + RP2350_ROM_DEVINFO_PTR, RP2350_BOOTRAM_DEVINFO);
    memcpy(rom + RP2350_ROM_LOOKUP_STUB, rp2350_rom_stub, sizeof(rp2350_rom_stub));
    rom[RP2350_ROM_LOOKUP_STUB + RP2350_ROM_STUB_IMM] = RP2350_SVC_LOOKUP;
    for (int i = 0; i < RP2350_ROM_MAX_FUNCS; i++) {
        uint8_t *p = rom + RP2350_ROM_FUNC_STUBS + i * sizeof(rp2350_rom_stub);
        memcpy(p, rp2350_rom_stub, sizeof(rp2350_rom_stub));
        p[RP2350_ROM_STUB_IMM] = i;
    }
}

/* ---- Firmware image ---------------------------------------------------- */

#define UF2_MAGIC0 0x0a324655
#define UF2_MAGIC1 0x9e5d5157
#define UF2_MAGIC_END 0x0ab16f30

static void rp2350_load_image(RaspiPico2MachineState *s, const char *path)
{
    g_autofree gchar *data = NULL;
    gsize len;
    GError *gerr = NULL;

    if (!g_file_get_contents(path, &data, &len, &gerr)) {
        error_report("raspi-pico2: cannot read %s: %s", path, gerr->message);
        g_error_free(gerr);
        exit(1);
    }
    if (len >= 512 && ldl_le_p(data) == UF2_MAGIC0 &&
        ldl_le_p(data + 4) == UF2_MAGIC1) {
        for (gsize off = 0; off + 512 <= len; off += 512) {
            const uint8_t *b = (const uint8_t *)data + off;
            uint32_t flags = ldl_le_p(b + 8), target = ldl_le_p(b + 12);
            uint32_t size = ldl_le_p(b + 16);

            if (ldl_le_p(b) != UF2_MAGIC0 || ldl_le_p(b + 508) != UF2_MAGIC_END ||
                (flags & 1) || size > 476) {
                continue;
            }
            if (target >= RP2350_XIP_BASE &&
                target + size <= RP2350_XIP_BASE + RP2350_FLASH_SIZE) {
                memcpy(s->flash_ptr + target - RP2350_XIP_BASE, b + 32, size);
            }
        }
    } else {
        memcpy(s->flash_ptr, data, MIN(len, (gsize)RP2350_FLASH_SIZE));
    }
}

/* ---- Machine ----------------------------------------------------------- */

/*
 * A reset of the chip (its watchdog, the ROM's reboot): the registers, the
 * pads and the timers start over, so a pad the firmware was driving (a PWM
 * channel on a motor) is let go and the host sees it. The watchdog's
 * scratch registers and its REASON are what a reset keeps. The CPU, the
 * UARTs and the I2C controllers reset themselves.
 */
static void rp2350_machine_reset(void *opaque)
{
    RaspiPico2MachineState *s = opaque;
    uint32_t scratch[8];

    for (int i = 0; i < 8; i++) {
        scratch[i] = rf_get(&s->rf, WATCHDOG_SCRATCH0 + 4 * i);
    }
    g_hash_table_remove_all(s->rf.regs);
    g_hash_table_remove_all(s->sio_regs);
    for (int i = 0; i < 8; i++) {
        if (scratch[i]) {
            rf_set(&s->rf, WATCHDOG_SCRATCH0 + 4 * i, scratch[i]);
        }
    }
    if (s->wdt_reason) {
        rf_set(&s->rf, WATCHDOG_REASON, s->wdt_reason);
    }
    s->wdt_reason = 0;
    s->wdt_load = 0;
    timer_del(s->wdt_timer);

    s->gpio_out = s->gpio_hi_out = s->gpio_oe = s->gpio_hi_oe = 0;
    memset(s->pull_up, 0, sizeof(s->pull_up));
    memset(s->pull_down, 0, sizeof(s->pull_down));
    memset(s->gpio_edges, 0, sizeof(s->gpio_edges));
    memset(s->gpio_inte, 0, sizeof(s->gpio_inte));
    memset(s->gpio_intf, 0, sizeof(s->gpio_intf));
    s->qmi_cmd = 0;
    s->qmi_index = 0;
    s->qmi_rx_head = s->qmi_rx_count = 0;

    for (int t = 0; t < 2; t++) {
        RP2350Timer *tm = &s->timer[t];

        for (int n = 0; n < 4; n++) {
            timer_del(tm->alarm_timer[n]);
            tm->alarm[n] = 0;
        }
        tm->armed = tm->intr = tm->inte = tm->intf = 0;
        tm->latched_hi = 0;
        tm->offset_us = -qemu_clock_get_us(QEMU_CLOCK_VIRTUAL);   /* counts from 0 */
        rp2350_timer_update_irq(tm);
    }
    rp2350_gpio_publish(s);
    rp2350_gpio_irq_update(s);
    memset(s->gpio_edges, 0, sizeof(s->gpio_edges));     /* not the reset's own */
    rp2350_gpio_irq_update(s);
}

static void raspi_pico2_init(MachineState *machine)
{
    RaspiPico2MachineState *s = RASPI_PICO2_MACHINE(machine);
    MemoryRegion *sysmem = get_system_memory();
    DeviceState *armv7m;
    static const hwaddr uart_base[2] = { RP2350_UART0_BASE, RP2350_UART1_BASE };
    static const int uart_irq[2] = { RP2350_UART0_IRQ, RP2350_UART1_IRQ };
    static RP2350AlarmCb alarm_cb[2][4];

    s->dbg = getenv("RP2350_DBG") != NULL;
    s->rf.regs = g_hash_table_new(NULL, NULL);
    s->rf.dbg_reads = g_hash_table_new(NULL, NULL);
    s->sio_regs = g_hash_table_new(NULL, NULL);
    s->wdt_timer = timer_new_us(QEMU_CLOCK_VIRTUAL, rp2350_watchdog_expired, s);

    s->sysclk = clock_new(OBJECT(machine), "sysclk");
    clock_set_hz(s->sysclk, RP2350_SYS_HZ);
    s->perclk = clock_new(OBJECT(machine), "perclk");
    clock_set_hz(s->perclk, RP2350_SYS_HZ);

    /* Memory */
    memory_region_init_rom(&s->rom, NULL, "rp2350.rom", RP2350_ROM_SIZE,
                           &error_fatal);
    rp2350_build_rom(memory_region_get_ram_ptr(&s->rom));
    memory_region_add_subregion(sysmem, RP2350_ROM_BASE, &s->rom);

    memory_region_init_ram(&s->sram, NULL, "rp2350.sram", RP2350_SRAM_SIZE,
                           &error_fatal);
    memory_region_add_subregion(sysmem, RP2350_SRAM_BASE, &s->sram);

    memory_region_init_rom(&s->flash, NULL, "rp2350.flash", RP2350_FLASH_SIZE,
                           &error_fatal);
    s->flash_ptr = memory_region_get_ram_ptr(&s->flash);
    memset(s->flash_ptr, 0xff, RP2350_FLASH_SIZE);
    memory_region_add_subregion(sysmem, RP2350_XIP_BASE, &s->flash);
    memory_region_init_alias(&s->flash_nocache, NULL, "rp2350.flash-nocache",
                             &s->flash, 0, RP2350_FLASH_SIZE);
    memory_region_add_subregion(sysmem, RP2350_XIP_NOCACHE, &s->flash_nocache);
    memory_region_init_alias(&s->flash_notranslate, NULL,
                             "rp2350.flash-notranslate", &s->flash, 0,
                             RP2350_FLASH_SIZE);
    memory_region_add_subregion(sysmem, RP2350_XIP_NOTRANSLATE,
                                &s->flash_notranslate);
    /* PSRAM on chip select 1 (an APS6404L on the U9 footprint), cached and
     * uncached windows; only with psram=on */
    memory_region_init_ram(&s->psram, NULL, "rp2350.psram",
                           s->psram_fitted ? RP2350_PSRAM_SIZE : 4 * KiB,
                           &error_fatal);
    if (s->psram_fitted) {
        memory_region_add_subregion(sysmem, RP2350_PSRAM_BASE, &s->psram);
        memory_region_init_alias(&s->psram_nocache, NULL, "rp2350.psram-nocache",
                                 &s->psram, 0, RP2350_PSRAM_SIZE);
        memory_region_add_subregion(sysmem, RP2350_XIP_NOCACHE + 16 * MiB,
                                    &s->psram_nocache);
        memory_region_init_alias(&s->psram_notranslate, NULL,
                                 "rp2350.psram-notranslate", &s->psram, 0,
                                 RP2350_PSRAM_SIZE);
        memory_region_add_subregion(sysmem, RP2350_XIP_NOTRANSLATE + 16 * MiB,
                                    &s->psram_notranslate);
    }
    memory_region_init_io(&s->xip_maint, NULL, &rp2350_ignore_ops, s,
                          "rp2350.xip-maintenance", 64 * MiB);
    memory_region_add_subregion(sysmem, RP2350_XIP_MAINT, &s->xip_maint);
    memory_region_init_ram(&s->xip_sram, NULL, "rp2350.xip-sram", 16 * KiB,
                           &error_fatal);
    memory_region_add_subregion(sysmem, RP2350_XIP_SRAM_BASE, &s->xip_sram);

    /* Peripherals without a model: register storage, under the models */
    memory_region_init_io(&s->apb, NULL, &rp2350_apb_ops, s, "rp2350.apb",
                          0x10000000);
    memory_region_add_subregion_overlap(sysmem, RP2350_APB_BASE, &s->apb, -10);
    memory_region_init_io(&s->ahb, NULL, &rp2350_ahb_ops, s, "rp2350.ahb",
                          0x0fff0000);
    memory_region_add_subregion_overlap(sysmem, RP2350_AHB_BASE, &s->ahb, -10);
    memory_region_init_io(&s->svc, NULL, &rp2350_svc_ops, s,
                          "rp2350.rom-services", 0x100);
    memory_region_add_subregion(sysmem, RP2350_SVC_BASE, &s->svc);
    rp2350_panel_map_file(s);
    memory_region_init_io(&s->panel, NULL, &rp2350_panel_ops, s,
                          "rp2350.velxio-panel", 0x100);
    memory_region_add_subregion(sysmem, RP2350_PANEL_BASE, &s->panel);
    memory_region_init_io(&s->sio, NULL, &rp2350_sio_ops, s, "rp2350.sio",
                          0x40000);
    memory_region_add_subregion(sysmem, RP2350_SIO_BASE, &s->sio);

    /* Core 0 */
    object_initialize_child(OBJECT(machine), "proc0", &s->armv7m, TYPE_ARMV7M);
    armv7m = DEVICE(&s->armv7m);
    qdev_prop_set_string(armv7m, "cpu-type", ARM_CPU_TYPE_NAME("cortex-m33"));
    qdev_prop_set_uint32(armv7m, "num-irq", RP2350_NUM_IRQS);
    qdev_prop_set_uint32(armv7m, "init-svtor", RP2350_XIP_BASE);
    qdev_prop_set_uint32(armv7m, "init-nsvtor", RP2350_XIP_BASE);
    qdev_connect_clock_in(armv7m, "cpuclk", s->sysclk);
    object_property_set_link(OBJECT(&s->armv7m), "memory", OBJECT(sysmem),
                             &error_abort);
    sysbus_realize(SYS_BUS_DEVICE(&s->armv7m), &error_fatal);

    /* GPIO interrupts (Pin.irq), and the look at what the host drives */
    s->gpio_irq = qdev_get_gpio_in(armv7m, RP2350_IO_BANK0_IRQ);
    if (s->panel_map) {
        s->host_timer = timer_new_us(QEMU_CLOCK_VIRTUAL, rp2350_host_poll, s);
        timer_mod(s->host_timer,
                  qemu_clock_get_us(QEMU_CLOCK_VIRTUAL) + GPIO_HOST_POLL_US);
    }

    /* UARTs */
    for (int i = 0; i < 2; i++) {
        g_autofree char *name = g_strdup_printf("uart%d", i);
        DeviceState *dev;

        object_initialize_child(OBJECT(machine), name, &s->uart[i], TYPE_PL011);
        dev = DEVICE(&s->uart[i]);
        qdev_prop_set_chr(dev, "chardev", serial_hd(i));
        qdev_prop_set_bit(dev, "rx-timeout", true);
        qdev_connect_clock_in(dev, "clk", s->perclk);
        sysbus_realize(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, uart_base[i]);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 1, uart_base[i] + 0x1000);
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           qdev_get_gpio_in(armv7m, uart_irq[i]));
    }

    /* I2C0, I2C1 (DesignWare); the GT911 on I2C1 */
    for (int i = 0; i < 2; i++) {
        DeviceState *dev = qdev_new(TYPE_DESIGNWARE_I2C);
        qdev_prop_set_bit(dev, "tx-empty-after-stop", true);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
        sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0,
                        i ? RP2350_I2C1_BASE : RP2350_I2C0_BASE);
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), 0,
                           qdev_get_gpio_in(armv7m,
                                            i ? RP2350_I2C1_IRQ : RP2350_I2C0_IRQ));
        if (i == 1) {
            I2CSlave *gt = i2c_slave_create_simple(DESIGNWARE_I2C(dev)->bus,
                                                   TYPE_RP2350_GT911,
                                                   RP2350_GT911_ADDR);
            RP2350_GT911(gt)->panel_map = &s->panel_map;
        }
    }

    /* Timers */
    for (int t = 0; t < 2; t++) {
        RP2350Timer *tm = &s->timer[t];
        int irq0 = t ? RP2350_TIMER1_IRQ_0 : RP2350_TIMER0_IRQ_0;

        for (int n = 0; n < 4; n++) {
            alarm_cb[t][n].t = tm;
            alarm_cb[t][n].n = n;
            tm->alarm_timer[n] = timer_new_ns(QEMU_CLOCK_VIRTUAL,
                                              rp2350_timer_alarm_cb,
                                              &alarm_cb[t][n]);
            tm->irq[n] = qdev_get_gpio_in(armv7m, irq0 + n);
        }
        memory_region_init_io(&s->timer_mr[t], NULL, &rp2350_timer_ops, tm,
                              t ? "rp2350.timer1" : "rp2350.timer0", 0x4000);
        memory_region_add_subregion(sysmem,
                                    t ? RP2350_TIMER1_BASE : RP2350_TIMER0_BASE,
                                    &s->timer_mr[t]);
    }

    if (machine->kernel_filename) {
        rp2350_load_image(s, machine->kernel_filename);
    }
    /* The image's vector table is at the start of flash, where SVTOR points. */
    armv7m_load_kernel(s->armv7m.cpu, NULL, 0, 0);
    qemu_register_reset(rp2350_machine_reset, s);
}

static char *raspi_pico2_get_panel_file(Object *obj, Error **errp)
{
    return g_strdup(RASPI_PICO2_MACHINE(obj)->panel_file ?: "");
}

static void raspi_pico2_set_panel_file(Object *obj, const char *value,
                                       Error **errp)
{
    RaspiPico2MachineState *s = RASPI_PICO2_MACHINE(obj);

    g_free(s->panel_file);
    s->panel_file = g_strdup(value);
}

static bool raspi_pico2_get_psram(Object *obj, Error **errp)
{
    return RASPI_PICO2_MACHINE(obj)->psram_fitted;
}

static void raspi_pico2_set_psram(Object *obj, bool value, Error **errp)
{
    RASPI_PICO2_MACHINE(obj)->psram_fitted = value;
}

static void raspi_pico2_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    object_class_property_add_bool(oc, "psram", raspi_pico2_get_psram,
                                   raspi_pico2_set_psram);
    object_class_property_set_description(oc, "psram",
        "Fit an 8 MiB APS6404L PSRAM on QMI chip select 1 (default off)");

    object_class_property_add_str(oc, "panel-file", raspi_pico2_get_panel_file,
                                  raspi_pico2_set_panel_file);
    object_class_property_set_description(oc, "panel-file",
        "Shared file the panel's frames go to and the touch comes from");

    mc->desc = "Raspberry Pi Pico 2 / RP2350 (Cortex-M33), functional model";
    mc->init = raspi_pico2_init;
    mc->default_cpus = 1;
    mc->min_cpus = 1;
    mc->max_cpus = 1;
    mc->ignore_memory_transaction_failures = false;
}

static const TypeInfo raspi_pico2_info = {
    .name = TYPE_RASPI_PICO2_MACHINE,
    .parent = TYPE_MACHINE,
    .instance_size = sizeof(RaspiPico2MachineState),
    .class_init = raspi_pico2_class_init,
};

static void raspi_pico2_register(void)
{
    type_register_static(&rp2350_gt911_info);
    type_register_static(&raspi_pico2_info);
}
type_init(raspi_pico2_register)
