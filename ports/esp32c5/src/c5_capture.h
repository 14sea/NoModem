/* SPDX-License-Identifier: GPL-3.0-or-later */
/* Timed captures for the LTE scanner on the ESP32-C5. Receive only: this code tunes the receiver and starts the dump
 * engine that ESP-SDR uses for CAP. families/c5_c6_c61/receiver.c includes this file.
 *
 *   nm_capture_at       up to 16380 words in RF bank 1 (IQ_BUFFER), as CAP
 *   nm_capture_long_at  16384 words in RF bank 1, then up to 8192 more in RF bank 2, without a gap: more than one LTE
 *                       subframe at 20 MS/s (20000 words)
 *
 * This file reserves 0x40850000-0x4085f000 in bank 2. While the RF owns a bank, the CPU cannot use any address of it,
 * and the heap, the task stacks and ROM data are in bank 2. Thus the second function runs from IRAM with interrupts
 * masked, on a stack in LP SRAM, and puts the ROM data above 0x4085f000 back afterwards. The stack in LP SRAM is an
 * idea of hpux735 (ESP-SDR pull request 24). */
#pragma once
#include <math.h>
#include <stdlib.h>
#include "esp_attr.h"
#include "esp_private/hw_stack_guard.h"

SOC_RESERVE_MEMORY_REGION(0x40850000, 0x4085f000, nomodem_bank2);

#define NM_DUMP_CONTROL 0x600a9004u /* bits 16:0 count, 17 ring, 18 reset or done, 19 trigger, 31 run */
#define NM_DUMP_CONFIG  0x600a9008u /* read: bits 16:0 write index */
#define NM_DUMP_PACKING 0x600a9018u

/* One capture of n words by a software trigger: the register writes of ESP-IDF's adctrig(n - 1, 0, 0, 2 * divider, 0,
 * 0, 0, 0, 0) in the same order, without its phy_printf, with the time of the trigger, and with a limit of 50 ms. */
static uint32_t nm_trigger_cycles; /* the CPU's cycle counter right after the trigger */
static bool nm_dump(unsigned n, unsigned divider) {
    REG_WRITE(NM_DUMP_CONFIG, (REG_READ(NM_DUMP_CONFIG) & 0xff1fffffu) | ((divider << 21) & 0x00e00000u));
    REG_WRITE(0x600a9c04u, 0xffffffffu);
    REG_WRITE(0x600a0800u, REG_READ(0x600a0800u) | 4u);
    REG_WRITE(NM_DUMP_CONTROL, (REG_READ(NM_DUMP_CONTROL) & 0xfffe0000u) | (n & 0x1ffffu));
    REG_WRITE(NM_DUMP_CONTROL, REG_READ(NM_DUMP_CONTROL) & ~BIT(17));
    REG_WRITE(NM_DUMP_PACKING,
              (REG_READ(NM_DUMP_PACKING) & 0xff000000u) | (27u << 18) | (26u << 12) | (25u << 6) | 24u | BIT(24));
    REG_WRITE(SRAM_OWNER_REG, (REG_READ(SRAM_OWNER_REG) & 0xfffff0ffu) | 0x200u);
    REG_WRITE(SRAM_OWNER_REG, REG_READ(SRAM_OWNER_REG) | 0x10000u);
    REG_WRITE(NM_DUMP_CONTROL, REG_READ(NM_DUMP_CONTROL) & 0xffcfffffu);
    REG_WRITE(0x600a20b4u, REG_READ(0x600a20b4u) & ~BIT(0)); /* in the BT block: ESP-SDR keeps its clock on */
    REG_WRITE(NM_DUMP_CONFIG, REG_READ(NM_DUMP_CONFIG) | 0x001e0000u);
    REG_WRITE(NM_DUMP_CONTROL, REG_READ(NM_DUMP_CONTROL) | BIT(31));
    REG_WRITE(NM_DUMP_CONTROL, REG_READ(NM_DUMP_CONTROL) | BIT(19));
    REG_WRITE(NM_DUMP_CONTROL, REG_READ(NM_DUMP_CONTROL) & ~BIT(19));
    nm_trigger_cycles = esp_cpu_get_cycle_count();
    const int64_t t0 = esp_timer_get_time();
    bool done;
    while (!(done = (REG_READ(NM_DUMP_CONTROL) & BIT(18)) != 0) && esp_timer_get_time() - t0 < 50000) {
    }
    REG_WRITE(NM_DUMP_CONTROL, REG_READ(NM_DUMP_CONTROL) & ~BIT(31));
    REG_WRITE(SRAM_OWNER_REG, REG_READ(SRAM_OWNER_REG) & 0xfffff0ffu);
    REG_WRITE(SRAM_OWNER_REG, REG_READ(SRAM_OWNER_REG) & ~0x10000u);
    return done;
}

/* One capture of n words that starts when esp_timer reaches at_us, with the checks of acquire_iq(). Interrupts are
 * masked for the last part of the wait and for the capture. *start_us: when it started. nm_trigger_us: when the engine
 * was triggered: 2 us later if the code was in the flash cache, 6 to 10 us if not. Use it for all timing. */
static double nm_trigger_us;
static bool nm_capture_at(unsigned n, unsigned divider, int64_t at_us, int64_t *start_us) {
    prepare_rx();
    for (unsigned j = 0; j < n; j++) IQ_BUFFER[j] = 0xa5a0055au;
    for (unsigned j = 0; j < 4; j++) IQ_BUFFER[n + j] = 0x5a5aa5a5u ^ j;
    unsigned analog_saved[2];
    rx_analog_apply(analog_saved);
    const uint32_t owner = REG_READ(SRAM_OWNER_REG);
    while (esp_timer_get_time() < at_us - 200) {
    }
    const UBaseType_t mask = portSET_INTERRUPT_MASK_FROM_ISR();
    int64_t now;
    while ((now = esp_timer_get_time()) < at_us) {
    }
    const uint32_t cycles = esp_cpu_get_cycle_count();
    const bool done = nm_dump(n, divider);
    nm_trigger_us = (double)now + (double)(nm_trigger_cycles - cycles) / CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ;
    portCLEAR_INTERRUPT_MASK_FROM_ISR(mask);
    *start_us = now;
    REG_WRITE(SRAM_OWNER_REG, owner);
    rx_analog_restore(analog_saved);
    if (!done) return false;
    for (unsigned j = 0; j < n; j++)
        if (IQ_BUFFER[j] == 0xa5a0055au) return false;
    for (unsigned j = 0; j < 4; j++)
        if (IQ_BUFFER[n + j] != (0x5a5aa5a5u ^ j)) return false;
    return true;
}

/* ---- two banks ---- */

#define NM_LONG_MAX   8192u /* words in bank 2 at most */
#define NM_BANK1      ((volatile uint32_t *)0x40830000u) /* where the RF writes in bank 1: IQ_BUFFER */
#define NM_BANK2      ((volatile uint32_t *)0x40850000u) /* and in bank 2: area B of nm_port.c */
#define NM_ROM        ((volatile uint32_t *)0x4085f000u) /* ROM data and the end of the heap */
#define NM_ROM_WORDS  1024u
#define NM_LONG_STACK 1024u /* words */
#define NM_MARK       0xa5c33c5au

/* In LP SRAM: the CPU can use it whichever bank the RF owns. */
static RTC_NOINIT_ATTR uint32_t nm_rom_save[NM_ROM_WORDS];
static RTC_NOINIT_ATTR uint32_t nm_long_stack[NM_LONG_STACK] __attribute__((aligned(16)));
_Static_assert(sizeof(nm_rom_save) + sizeof(nm_long_stack) <= 0x3fe0, "LP SRAM is 16 KiB less its reserved end");

static struct {
    int64_t at, start; /* esp_timer, us: asked for, and done */
    uint32_t end;      /* words in bank 2 */
    uint32_t seam;     /* the first words of bank 2 came before the switch and are lost: 0 in the buffer */
    uint32_t timeout, rom_changed;
} nm_long;

static uint32_t IRAM_ATTR nm_ring_wait(uint32_t lo, uint32_t hi, unsigned start) {
    uint32_t i;
    do {
        i = REG_READ(NM_DUMP_CONFIG) & 0x1ffffu;
        if (esp_cpu_get_cycle_count() - start > CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ * 20000u) {
            nm_long.timeout++;
            break;
        }
    } while (i < lo || i >= hi);
    return i;
}

/* The engine runs as a ring of 16384 words in bank 1; right after it wraps, bank 2 becomes the RF's bank. */
static void IRAM_ATTR nm_long_run(void) {
    for (unsigned j = 0; j < NM_ROM_WORDS; j++) nm_rom_save[j] = NM_ROM[j];
    for (unsigned j = 0; j < 16384u; j++) NM_BANK1[j] = NM_MARK;
    for (unsigned j = 0; j < nm_long.end; j++) NM_BANK2[j] = NM_MARK;
    const uint32_t owner = REG_READ(SRAM_OWNER_REG), base = owner & ~0xf00u, ring = 16384u | BIT(17);
    REG_WRITE(NM_DUMP_CONTROL, 0);
    REG_WRITE(SRAM_OWNER_REG, base | 0x10200u);
    (void)REG_READ(SRAM_OWNER_REG);
    REG_WRITE(NM_DUMP_CONTROL, ring | BIT(18));
    REG_WRITE(NM_DUMP_CONTROL, ring);
    int64_t now;
    while ((now = esp_timer_get_time()) < nm_long.at) {
    }
    const unsigned start = esp_cpu_get_cycle_count();
    REG_WRITE(NM_DUMP_CONTROL, ring | BIT(31));
    nm_ring_wait(15000u, 16384u, start);
    nm_ring_wait(0u, 8000u, start); /* wrapped: from here the words go to bank 2 */
    REG_WRITE(SRAM_OWNER_REG, base | 0x10400u);
    (void)REG_READ(SRAM_OWNER_REG);
    nm_ring_wait(nm_long.end, 16384u, start);
    REG_WRITE(NM_DUMP_CONTROL, 0);
    REG_WRITE(SRAM_OWNER_REG, owner);
    (void)REG_READ(SRAM_OWNER_REG);
    nm_long.start = now;
    nm_long.rom_changed = 0;
    for (unsigned j = 0; j < NM_ROM_WORDS; j++) nm_long.rom_changed += NM_ROM[j] != nm_rom_save[j];
    if (nm_long.rom_changed)
        for (unsigned j = 0; j < NM_ROM_WORDS; j++) NM_ROM[j] = nm_rom_save[j];
    uint32_t seam = 0;
    while (seam < nm_long.end && NM_BANK2[seam] == NM_MARK) seam++;
    nm_long.seam = seam;
    for (unsigned j = 0; j < seam; j++) { /* written after the wrap, before the switch */
        NM_BANK2[j] = NM_BANK1[j];
        NM_BANK1[j] = 0;
    }
}

/* Calls fn on another stack. The call clobbers the caller-saved registers. */
static void IRAM_ATTR nm_call_on_stack(uint32_t *top, void (*fn)(void)) {
    __asm__ volatile(
        "mv s1, sp\n"
        "mv sp, %0\n"
        "jalr ra, %1, 0\n"
        "mv sp, s1\n"
        :: "r"(top), "r"(fn)
        : "s1", "ra", "t0", "t1", "t2", "t3", "t4", "t5", "t6", "a0", "a1", "a2", "a3", "a4", "a5", "a6", "a7",
          "memory");
}

/* 16384 + end words from at_us on: the first 16384 in IQ_BUFFER, the rest at NM_BANK2. false: the engine did not run,
 * or the switch came too late. */
static bool nm_capture_long_at(unsigned end, unsigned divider, int64_t at_us) {
    prepare_rx();
    unsigned analog_saved[2];
    rx_analog_apply(analog_saved);
    const uint32_t owner = REG_READ(SRAM_OWNER_REG);
    const bool set_up = nm_dump(256, divider); /* sets the engine's rate and packing */
    REG_WRITE(SRAM_OWNER_REG, owner);
    nm_long.at = at_us;
    nm_long.end = end;
    nm_long.timeout = 0;
    while (esp_timer_get_time() < at_us - 1200) {
    }
    const UBaseType_t mask = portSET_INTERRUPT_MASK_FROM_ISR();
    esp_hw_stack_guard_monitor_stop();
    nm_call_on_stack(nm_long_stack + NM_LONG_STACK, nm_long_run);
    esp_hw_stack_guard_monitor_start();
    portCLEAR_INTERRUPT_MASK_FROM_ISR(mask);
    rx_analog_restore(analog_saved);
    return set_up && !nm_long.timeout && nm_long.seam < 256 && NM_BANK1[16383] != NM_MARK &&
           NM_BANK2[end - 1] != NM_MARK;
}

/* ---- tuning ---- */

/* What CSWEEP, CBAND and CINFO change, as the FREQ, FOFS and BANDWIDTH commands set it. */
struct nm_rx_state {
    unsigned mhz, mode;
    int offset_khz, analog;
};

static struct nm_rx_state nm_rx_save(void) {
    return (struct nm_rx_state){frequency_mhz, rx_channel_mode, nm_offset_khz, rx_analog_filter};
}

static void nm_rx_restore(const struct nm_rx_state *s) {
    frequency_mhz = s->mhz;
    rx_channel_mode = s->mode;
    nm_offset_khz = s->offset_khz;
    rx_analog_filter = s->analog;
    rx_ready = false;
    prepare_rx();
}

static void nm_set_bandwidth(unsigned mhz) {
    rx_analog_filter = rx_bandwidth_dcap(mhz);
    const unsigned mode = rx_bandwidth_phy_mode(mhz);
    if (mode != rx_channel_mode) {
        rx_channel_mode = mode;
        rx_ready = false;
        prepare_rx();
    }
}

/* FREQ to the nearest MHz and FOFS for the rest (within +-500 kHz). */
static void nm_tune_khz(int64_t khz) {
    const unsigned mhz = (unsigned)((khz + 500) / 1000);
    frequency_mhz = mhz;
    nm_offset_khz = (int)(khz - (int64_t)mhz * 1000);
    rx_ready = false;
    prepare_rx();
}
