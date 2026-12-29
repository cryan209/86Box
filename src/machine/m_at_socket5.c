/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          Implementation of Socket 5 machines.
 *
 * Authors: Miran Grca, <mgrca8@gmail.com>
 *
 *          Copyright 2016-2025 Miran Grca.
 */
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <wchar.h>
#include <86box/86box.h>
#include <86box/mem.h>
#include <86box/io.h>
#include <86box/rom.h>
#include <86box/pci.h>
#include <86box/pic.h>
#include <86box/nmi.h>
#include <86box/device.h>
#include <86box/chipset.h>
#include <86box/fdc_ext.h>
#include <86box/hdc.h>
#include <86box/hdc_ide.h>
#include "cpu.h"
#include <86box/timer.h>
#include <86box/pit.h>
#include <86box/pit_fast.h>
#include <86box/fdd.h>
#include <86box/fdc.h>
#include <86box/keyboard.h>
#include <86box/flash.h>
#include <86box/nvr.h>
#include <86box/scsi_ncr53c8xx.h>
#include <86box/scsi.h>
#include <86box/eisa.h>
#include <86box/dma.h>
#include <86box/sio.h>
#include <86box/video.h>
#include <86box/machine.h>
#include <86box/ioapic_routes.h>
#include <86box/sound.h>
#include <86box/network.h>

/* Compaq management port, partial model:
 * the indexed management port has only an idle status and a byte latch.
 * No security, reset, SMBus or GPIO behavior is inferred. */
static uint8_t cpq_e15_cm_idx, cpq_e15_cm_regs[256];
static uint8_t cpq_e15_cm_eeprom[512], cpq_e15_cm_ready, cpq_e15_cm_reply;

static uint8_t
cpq_e15_cm_read(uint16_t port, void *priv)
{
    (void) priv;
    if (!(port & 1))
        return cpq_e15_cm_ready ? 1 : 0; /* bit 0 output ready; bit 1 input busy */
    if (cpq_e15_cm_ready) {
        cpq_e15_cm_ready = 0;
        return cpq_e15_cm_reply;
    }
    return cpq_e15_cm_regs[cpq_e15_cm_idx];
}

static void
cpq_e15_cm_write(uint16_t port, uint8_t val, void *priv)
{
    (void) priv;
    if (port & 1) {
        cpq_e15_cm_regs[cpq_e15_cm_idx] = val;
        /* Inferred word-addressed EEPROM transactions (486G 98d8-9a71).
           The ROM sets E2 = word index, E3/E4 = high/low bytes,
           E1=6 to read; E1=5 commits. Starts erased and is not saved. */
        if (cpq_e15_cm_idx == 0xe1 && val == 5) {
            unsigned i               = (unsigned) cpq_e15_cm_regs[0xe2] * 2;
            cpq_e15_cm_eeprom[i]     = cpq_e15_cm_regs[0xe4];
            cpq_e15_cm_eeprom[i + 1] = cpq_e15_cm_regs[0xe3];
        }
    } else {
        cpq_e15_cm_idx = val;
        if (cpq_e15_cm_regs[0xe1] == 6 && (val == 0x63 || val == 0x64)) {
            unsigned i       = (unsigned) cpq_e15_cm_regs[0xe2] * 2;
            cpq_e15_cm_reply = cpq_e15_cm_eeprom[i + (val == 0x63)];
            cpq_e15_cm_ready = 1;
        } else if (val == 0xad || val == 0xae) {
            cpq_e15_cm_ready = 0;
        }
    }
}

static void
cpq_e15_management_init(void)
{
    cpq_e15_cm_idx = cpq_e15_cm_ready = cpq_e15_cm_reply = 0;
    memset(cpq_e15_cm_regs, 0, sizeof(cpq_e15_cm_regs));
    memset(cpq_e15_cm_eeprom, 0xff, sizeof(cpq_e15_cm_eeprom));
    io_sethandler(0xc50, 2, cpq_e15_cm_read, NULL, NULL,
                  cpq_e15_cm_write, NULL, NULL, NULL);
}

static uint8_t
cpq_e15_eisa_id(uint16_t port, void *priv)
{
    (void) priv;
    return eisa_slot_id(0, port & 3);
}

/* Compaq board registers used by E15 initialization and the SCU
 * resource descriptors. C94 selects a register group, C98..C9B are
 * its four byte registers. C7B and DC7B are independent control latches.
 * Banks 0 and 1 route the serial ports, bank 2 the parallel port and
 * bank 3 their interrupt trigger modes; the rest are only stored. */
static uint8_t  cpq_e15_bank, cpq_e15_bank_regs[256][7], cpq_e15_c7b, cpq_e15_dc7b;
static void    *cpq_e15_sio, *cpq_e15_kbc;
static uint8_t  cpq_e15_c6d;
static uint16_t cpq_e15_uart_base[2];
static uint8_t  cpq_e15_uart_irq[2], cpq_e15_uart_enabled[2];
static uint8_t  cpq_e15_lpt_irq = 0xff, cpq_e15_lpt_dma = 0xff;
static uint16_t cpq_e15_lpt_base;

/* E15 PCI interrupt steering. Original ROM F000:8C3F-8DA6 and
 * CA37 use indexed ports C00-C02. The exact zero-based link wiring
 * is stored at F000:C95E (raw ROM offset 1C95E). The PCI core uses
 * one-based routing IDs, so index n corresponds to route n+1.
 * Register C02 is retained, but its electrical semantics are unknown. */
static uint8_t cpq_e15_pirq_sel, cpq_e15_pirq[8], cpq_e15_pirq_ctrl;

static uint8_t
cpq_e15_pirq_read(uint16_t port, void *priv)
{
    (void) priv;
    if (port == 0xc00)
        return cpq_e15_pirq_sel;
    if (port == 0xc01)
        return cpq_e15_pirq[cpq_e15_pirq_sel & 7];
    return cpq_e15_pirq_ctrl;
}

static void
cpq_e15_pirq_write(uint16_t port, uint8_t val, void *priv)
{
    (void) priv;
    if (port == 0xc00)
        cpq_e15_pirq_sel = val & 7;
    else if (port == 0xc01) {
        unsigned int link  = cpq_e15_pirq_sel;
        cpq_e15_pirq[link] = val;
        pci_set_irq_level(link + 1, 1);
        pci_set_irq_routing(link + 1, (val & 1) ? PCI_IRQ_DISABLED : val >> 4);
    } else {
        cpq_e15_pirq_ctrl = val;
    }
}

static void
cpq_e15_pirq_install(void)
{
    cpq_e15_pirq_sel = cpq_e15_pirq_ctrl = 0;
    memset(cpq_e15_pirq, 1, sizeof(cpq_e15_pirq));
    for (unsigned int link = 0; link < 8; link++) {
        pci_set_irq_level(link + 1, 1);
        pci_set_irq_routing(link + 1, PCI_IRQ_DISABLED);
    }
    io_sethandler(0xc00, 3, cpq_e15_pirq_read, NULL, NULL,
                  cpq_e15_pirq_write, NULL, NULL, NULL);
}

/* CPQSER1M/CPQPAR1S bank 3, C9B bits 0..3 specify the
 * trigger modes for IRQ4, IRQ3, IRQ5 and IRQ7. Apply them to the
 * active embedded routes only; unrelated PCI/EISA IRQs retain the
 * values installed by their own resource configuration. */
static void
cpq_e15_trigger_update(void)
{
    uint8_t used = 0;
    for (unsigned i = 0; i < 2; i++) {
        if (cpq_e15_uart_enabled[i] == 1)
            used |= 1 << cpq_e15_uart_irq[i];
    }
    if (cpq_e15_lpt_irq != 0xff)
        used |= 1 << cpq_e15_lpt_irq;

    const uint8_t reg   = cpq_e15_bank_regs[3][6];
    const uint8_t level = ((reg & 1) << 4) | ((reg & 2) << 2) | ((reg & 4) << 3) | ((reg & 8) << 4);
    const uint8_t old   = pic_elcr_read(0x4d0, &pic);
    const uint8_t next  = (old & ~used) | (level & used);
    if (next != old)
        pic_elcr_write(0x4d0, next, &pic);
    if (cpq_e15_lpt_irq != 0xff)
        fdc37c6xx_lpt_irq_level(cpq_e15_sio, !!(level & (1 << cpq_e15_lpt_irq)));
}

/* Native SCU CPQSER1M/CPQSER2M describe bank 0/1 address and IRQ.
 * E15 POST F000:1DC2 temporarily clears C9B bit0 while checking
 * for another UART. The board must actually remove the decode. */
static void
cpq_e15_uart_update(unsigned bank)
{
    if (!cpq_e15_sio || bank > 1)
        return;
    uint8_t *regs   = cpq_e15_bank_regs[bank];
    uint16_t base   = regs[3] | ((uint16_t) regs[4] << 8);
    uint8_t  code   = regs[6] & 7;
    uint8_t  irq    = (code == 1) ? 4 : ((code == 3) ? 3 : ((code == 5) ? 5 : 0));
    uint8_t  enable = irq != 0 && (base == 0x3f8 || base == 0x2f8 || base == 0x3e8 || base == 0x2e8);
    if (cpq_e15_uart_base[bank] == base && cpq_e15_uart_irq[bank] == irq && cpq_e15_uart_enabled[bank] == enable)
        return;
    cpq_e15_uart_base[bank]    = base;
    cpq_e15_uart_irq[bank]     = irq;
    cpq_e15_uart_enabled[bank] = enable;
    fdc37c6xx_uart_route(cpq_e15_sio, bank, base, irq, enable);
    cpq_e15_trigger_update();
}

/* CPQPAR1S.CMN in the original SCU: bank 2 selects 378/278h
 * and IRQ7/5; bit 0 of C9B enables the decode. The zero DMA
 * encoding is shared by DMA0 and no DMA, so treat it as disabled
 * until another register distinguishes the two choices. */
static void
cpq_e15_lpt_update(void)
{
    if (!cpq_e15_sio)
        return;

    uint8_t      *regs       = cpq_e15_bank_regs[2];
    uint16_t      base       = regs[3] | ((uint16_t) regs[4] << 8);
    uint8_t       code       = regs[6] & 3;
    uint8_t       irq        = (code == 3) ? 7 : ((code == 1) ? 5 : 0xff);
    uint8_t       dma_code   = cpq_e15_c7b & 0x0f;
    uint8_t       dma        = (dma_code == 2) ? 1 : ((dma_code == 6) ? 3 : 0xff);
    int           enable     = (irq != 0xff) && ((base == 0x378) || (base == 0x278));
    const uint8_t active_irq = enable ? irq : 0xff;
    if ((cpq_e15_lpt_base != base) || (cpq_e15_lpt_irq != active_irq) || (cpq_e15_lpt_dma != dma)) {
        fdc37c6xx_lpt_route(cpq_e15_sio, base, irq, dma, enable);
        cpq_e15_lpt_base = base;
        cpq_e15_lpt_irq  = active_irq;
        cpq_e15_lpt_dma  = dma;
    }
    cpq_e15_trigger_update();
}

/* CPQPNTR.CMN describes an independent gate for the auxiliary
 * interrupt, not for the data port. Keep the KBC's auxiliary data path
 * intact even when IRQ12 has been made available to another device. */
static void
cpq_e15_aux_write(uint16_t port, uint8_t val, void *priv)
{
    (void) port;
    (void) priv;
    int old_enabled = (cpq_e15_c6d & 3) == 3;
    int enabled     = (val & 3) == 3;
    cpq_e15_c6d     = val;
    if (cpq_e15_kbc && old_enabled != enabled)
        kbc_at_set_irq(1, enabled ? 12 : 0xffff, cpq_e15_kbc);
}

static uint8_t
cpq_e15_aux_read(uint16_t port, void *priv)
{
    (void) port;
    (void) priv;
    return cpq_e15_c6d;
}

static uint8_t
cpq_e15_boardread(uint16_t port, void *priv)
{
    (void) priv;
    if (port == 0xc94)
        return cpq_e15_bank;
    if (port == 0xc7b)
        return cpq_e15_c7b;
    if (port == 0xdc7b)
        return cpq_e15_dc7b;
    return cpq_e15_bank_regs[cpq_e15_bank][port - 0xc95];
}

static void
cpq_e15_boardwrite(uint16_t port, uint8_t val, void *priv)
{
    (void) priv;
    if (port == 0xc94)
        cpq_e15_bank = val;
    else if (port == 0xc7b) {
        cpq_e15_c7b = val;
        cpq_e15_lpt_update();
    } else if (port == 0xdc7b)
        cpq_e15_dc7b = val;
    else {
        cpq_e15_bank_regs[cpq_e15_bank][port - 0xc95] = val;
        if (port >= 0xc98) {
            if (cpq_e15_bank == 2)
                cpq_e15_lpt_update();
            else if ((cpq_e15_bank == 3) && (port == 0xc9b))
                cpq_e15_trigger_update();
            else
                cpq_e15_uart_update(cpq_e15_bank);
        }
    }
}

static void
cpq_e15_boardinstall(void)
{
    memset(cpq_e15_bank_regs, 0, sizeof(cpq_e15_bank_regs));
    cpq_e15_bank = cpq_e15_c7b = cpq_e15_dc7b = 0;
    cpq_e15_lpt_irq = cpq_e15_lpt_dma = 0xff;
    cpq_e15_lpt_base                  = 0xffff;
    /* The power-on strap has not been read from a physical machine;
       preserve the KBC's normal IRQ12 route until firmware programs C6D. */
    cpq_e15_c6d = 3;
    io_sethandler(0xc6d, 1, cpq_e15_aux_read, NULL, NULL, cpq_e15_aux_write, NULL, NULL, NULL);
    memset(cpq_e15_uart_enabled, 0xff, sizeof(cpq_e15_uart_enabled));
    if (cpq_e15_sio)
        for (unsigned i = 0; i < 2; i++)
            cpq_e15_uart_update(i);
    cpq_e15_lpt_update();
    io_sethandler(0xc94, 8, cpq_e15_boardread, NULL, NULL, cpq_e15_boardwrite, NULL, NULL, NULL);
    io_sethandler(0xc7b, 1, cpq_e15_boardread, NULL, NULL, cpq_e15_boardwrite, NULL, NULL, NULL);
    io_sethandler(0xdc7b, 1, cpq_e15_boardread, NULL, NULL, cpq_e15_boardwrite, NULL, NULL, NULL);
}

/* CPQFEATI.CMN exposes software, fail-safe and bus timeout NMI
 * enables at 0461h. Use the standard EISA extended NMI status
 * layout and secondary interval timer; there is no modeled bus
 * arbitration interval that could raise the timeout status. */
static uint8_t cpq_e15_nmi_status;

static void
cpq_e15_nmi_event(uint8_t status)
{
    cpq_e15_nmi_status |= status;
    nmi            = 1;
    nmi_auto_clear = 1;
}

static uint8_t
cpq_e15_nmi_read(uint16_t port, void *priv)
{
    (void) priv;
    return port == 0x461 ? cpq_e15_nmi_status : 0xff;
}

static void
cpq_e15_nmi_write(uint16_t port, uint8_t val, void *priv)
{
    (void) priv;
    if (port == 0x462) {
        if (cpq_e15_nmi_status & 2)
            cpq_e15_nmi_event(0x20);
        return;
    }

    const uint8_t old  = cpq_e15_nmi_status;
    cpq_e15_nmi_status = (old & 0xf0) | (val & 0x0f);
    if (!(val & 2))
        cpq_e15_nmi_status &= ~0x20;
    if (!(val & 4))
        cpq_e15_nmi_status &= ~0x80;
    if (!(val & 8))
        cpq_e15_nmi_status &= ~0x50;
    if ((val & 1) && !(old & 1))
        eisa_reset();
}

static void
cpq_e15_fail_safe(int new_out, int old_out, void *priv)
{
    (void) priv;
    if (new_out && !old_out && (cpq_e15_nmi_status & 4))
        cpq_e15_nmi_event(0x80);
}

static void
cpq_e15_nmi_install(void)
{
    cpq_e15_nmi_status = 0;
    io_sethandler(0x461, 2, cpq_e15_nmi_read, NULL, NULL,
                  cpq_e15_nmi_write, NULL, NULL, NULL);

    if (pit_devs[0].set_out_func == pit_fast_intf.set_out_func) {
        pit_devs[1]      = pit_fast_intf;
        pit_devs[1].data = device_add(&i8254_sec_fast_device);
    } else {
        pit_devs[1]      = pit_classic_intf;
        pit_devs[1].data = device_add(&i8254_sec_device);
    }
    pit_devs[1].set_gate(pit_devs[1].data, 0, 1);
    pit_devs[1].set_clock_div(pit_devs[1].data, 0, 4);
    pit_devs[1].set_out_func(pit_devs[1].data, 0, cpq_e15_fail_safe);
}

/* E15 ASR timer: original F000:2754 tests mode 4 / binary
 * count and D2 readback. F000:2807 issues EA status then D2 count.
 * The E000:D754 recovery path writes CDC=08, CDB=08 and CD8=01,00
 * and waits for hardware reset. F000:2807 reads CDC bit 0 before
 * deciding whether the previous reset was an ASR timeout, and
 * F000:D207 writes the CDC value back. Compaq's recovery manual
 * describes watchdog expiration resetting the system by default.
 * NT SSD 2.10A SYSMGMT writes CDC=04 for FeatureASR=0E11h (NMI
 * crash-dump selection), while the BIOS writes 08 to force reset.
 * The driver's live timing factor is 50625 ticks per 30 minutes:
 * 28.125 Hz, consistent with a 1.8432 MHz / 65536 divider. */
#define CPQ_ASR_TICK_US (1000000.0 / 28.125)
static uint16_t   cpq_asr_reload, cpq_asr_latch, cpq_asr_write_latch;
static uint8_t    cpq_asr_access, cpq_asr_write_hi, cpq_asr_read_hi, cpq_asr_latched;
static uint8_t    cpq_asr_mode, cpq_asr_bcd, cpq_asr_status, cpq_asr_status_latched;
static uint8_t    cpq_asr_running, cpq_asr_loaded, cpq_asr_cdc;
static uint8_t    cpq_asr_reset_cause, cpq_asr_reset_pending, cpq_asr_cold_reset, cpq_asr_nmi_cause;
static uint64_t   cpq_asr_start;
static pc_timer_t cpq_asr_timer;

static uint16_t
cpq_asr_count(void)
{
    if (!cpq_asr_running)
        return cpq_asr_loaded ? 0 : cpq_asr_reload;
    const double cycles_per_us = (double) TIMER_USEC / 4294967296.0;
    if (cycles_per_us <= 0 || tsc < cpq_asr_start)
        return cpq_asr_reload;
    const uint64_t elapsed = (uint64_t) ((double) (tsc - cpq_asr_start) / cycles_per_us / CPQ_ASR_TICK_US);
    const uint32_t reload  = cpq_asr_reload ? cpq_asr_reload : 65536;
    return elapsed >= reload ? 0 : (uint16_t) (reload - elapsed);
}

static void
cpq_asr_expire(void *priv)
{
    (void) priv;
    cpq_asr_running = 0;
    if ((cpq_asr_cdc & 4) && !(cpq_asr_cdc & 8)) {
        /* Selected crash-dump NMI, not normal ASR recovery. */
        cpq_asr_nmi_cause = 8;
        nmi               = 1;
        nmi_auto_clear    = 1;
        return;
    }
    /* Default ASR operation is a board reset. Carry the cause over
     * the emulator's hard reset, but let the actual ROM acknowledge
     * it and update its own health records. */
    cpq_asr_reset_pending = 1;
    cpq_asr_cdc           = 0;
    pc_reset_hard();
}

static void
cpq_asr_count_latch(void)
{
    if (!cpq_asr_latched) {
        cpq_asr_latch   = cpq_asr_count();
        cpq_asr_latched = 1;
        cpq_asr_read_hi = 0;
    }
}

static uint8_t
cpq_asr_read(uint16_t port, void *priv)
{
    (void) priv;
    if (port == 0xcdc)
        return cpq_asr_cdc | cpq_asr_reset_cause | cpq_asr_nmi_cause;
    if (port != 0xcd8)
        return 0xff;
    if (cpq_asr_status_latched) {
        cpq_asr_status_latched = 0;
        return cpq_asr_status;
    }
    uint16_t value = cpq_asr_latched ? cpq_asr_latch : cpq_asr_count();
    uint8_t  high  = cpq_asr_access == 2 || (cpq_asr_access == 3 && cpq_asr_read_hi);
    uint8_t  ret   = high ? value >> 8 : value & 255;
    if (cpq_asr_access == 3)
        cpq_asr_read_hi ^= 1;
    if (cpq_asr_access != 3 || !cpq_asr_read_hi)
        cpq_asr_latched = 0;
    return ret;
}

static void
cpq_asr_write(uint16_t port, uint8_t val, void *priv)
{
    (void) priv;
    if (port == 0xcdc) {
        /* Status writeback of 0Ch acknowledges the NMI cause and
         * leaves the requested NMI mode selected. Explicit 08h with
         * bit 2 clear selects the ROM's reset path. */
        cpq_asr_cdc = (val & 4) ? 4 : (val & 8);
        if (val & 1)
            cpq_asr_reset_cause = 0;
        if (val & 8)
            cpq_asr_nmi_cause = 0;
        return;
    }
    if (port == 0xcdb) {
        if ((val & 0xc0) == 0xc0) {
            if (val & 2) {
                if (!(val & 0x20))
                    cpq_asr_count_latch();
                if (!(val & 0x10) && !cpq_asr_status_latched) {
                    /* Mode 4 OUT is high except for its terminal strobe. */
                    cpq_asr_status         = 0x80 | (!cpq_asr_loaded ? 0x40 : 0) | (cpq_asr_access << 4) | (cpq_asr_mode << 1) | cpq_asr_bcd;
                    cpq_asr_status_latched = 1;
                }
            }
        } else if (!(val & 0xc0)) {
            if (!(val & 0x30)) {
                cpq_asr_count_latch();
            } else {
                cpq_asr_access   = (val >> 4) & 3;
                cpq_asr_mode     = (val >> 1) & 7;
                cpq_asr_bcd      = val & 1;
                cpq_asr_write_hi = cpq_asr_read_hi = cpq_asr_latched = 0;
                cpq_asr_status_latched = cpq_asr_running = cpq_asr_loaded = 0;
                timer_stop(&cpq_asr_timer);
            }
        }
    } else if (port == 0xcd8 && cpq_asr_access) {
        if (cpq_asr_access == 3 && !cpq_asr_write_hi) {
            cpq_asr_write_latch = val;
            cpq_asr_write_hi    = 1;
            return;
        }
        if (cpq_asr_access == 3)
            cpq_asr_reload = cpq_asr_write_latch | ((uint16_t) val << 8);
        else if (cpq_asr_access == 2)
            cpq_asr_reload = (uint16_t) val << 8;
        else
            cpq_asr_reload = val;
        cpq_asr_write_hi = 0;
        timer_stop(&cpq_asr_timer);
        /* Only the binary mode-4 path is established by the E15 ROM.
         * The firmware's 19h command stops the timer after POST. */
        if (cpq_asr_mode == 4 && !cpq_asr_bcd) {
            cpq_asr_start   = tsc;
            cpq_asr_running = cpq_asr_loaded = 1;
            timer_on_auto(&cpq_asr_timer, (cpq_asr_reload ? cpq_asr_reload : 65536) * CPQ_ASR_TICK_US);
        }
    }
}

/* E15 reads F0 bit7 as the reset/initialization history latch. The
 * ASR path tests it before logging a timeout. It reads clear after a
 * full hardware reset (power-on or ASR expiry) until firmware writes the
 * port. Keyboard and port 92h resets do not reach here, so stay warm. */
static uint8_t
cpq_asr_f0_read(uint16_t port, void *priv)
{
    (void) port;
    (void) priv;
    return cpq_asr_cold_reset ? 0x7f : 0xff;
}

static void
cpq_asr_f0_write(uint16_t port, uint8_t val, void *priv)
{
    (void) port;
    (void) priv;
    (void) val;
    cpq_asr_cold_reset = 0;
}

static void
cpq_asr_install(void)
{
    cpq_asr_reload         = 0;
    cpq_asr_latch          = 0;
    cpq_asr_write_latch    = 0;
    cpq_asr_access         = 0;
    cpq_asr_write_hi       = 0;
    cpq_asr_read_hi        = 0;
    cpq_asr_latched        = 0;
    cpq_asr_running        = 0;
    cpq_asr_loaded         = 0;
    cpq_asr_mode           = 0;
    cpq_asr_bcd            = 0;
    cpq_asr_status         = 0;
    cpq_asr_status_latched = 0;
    cpq_asr_cdc            = 0;
    cpq_asr_nmi_cause      = 0;
    cpq_asr_reset_cause    = cpq_asr_reset_pending;
    cpq_asr_reset_pending  = 0;
    cpq_asr_cold_reset     = 1;
    timer_add(&cpq_asr_timer, cpq_asr_expire, NULL, 0);
    io_sethandler(0xcd8, 1, cpq_asr_read, NULL, NULL, cpq_asr_write, NULL, NULL, NULL);
    io_sethandler(0xcdb, 1, NULL, NULL, NULL, cpq_asr_write, NULL, NULL, NULL);
    io_sethandler(0xcdc, 1, cpq_asr_read, NULL, NULL, cpq_asr_write, NULL, NULL, NULL);
    io_sethandler(0xf0, 1, cpq_asr_f0_read, NULL, NULL, cpq_asr_f0_write, NULL, NULL, NULL);
}

/* E15 board's paged configuration RAM. Original firmware helpers at
 * F000:C53E/C557 select an 8-bit page with OUT 0820h and read/write
 * one byte in 0800h..081Fh. All 256 pages are accessible (8192 bytes).
 * Erased starting state, with native guest writes read back unmodified. */
static uint8_t cpq_e15_nvram[8192], cpq_e15_nvpage;

static uint8_t
cpq_e15_nvread(uint16_t port, void *priv)
{
    (void) priv;
    uint8_t val = port == 0x820 ? cpq_e15_nvpage : cpq_e15_nvram[((unsigned) cpq_e15_nvpage << 5) | (port & 31)];
    return val;
}

static void
cpq_e15_nvwrite(uint16_t port, uint8_t val, void *priv)
{
    (void) priv;
    if (port == 0x820)
        cpq_e15_nvpage = val;
    else
        cpq_e15_nvram[((unsigned) cpq_e15_nvpage << 5) | (port & 31)] = val;
}

static void
cpq_e15_nvsave(void *priv)
{
    (void) priv;
    FILE *fp = nvr_fopen("prosignia300-eisa.nvr", "wb");
    if (fp) {
        fwrite(cpq_e15_nvram, 1, sizeof(cpq_e15_nvram), fp);
        fclose(fp);
    }
}

static void *
cpq_e15_nvinit(const device_t *info)
{
    (void) info;
    memset(cpq_e15_nvram, 0, sizeof(cpq_e15_nvram));
    cpq_e15_nvpage = 0;
    FILE *fp       = nvr_fopen("prosignia300-eisa.nvr", "rb");
    if (fp) {
        if (fread(cpq_e15_nvram, 1, sizeof(cpq_e15_nvram), fp) != sizeof(cpq_e15_nvram))
            memset(cpq_e15_nvram, 0, sizeof(cpq_e15_nvram));
        fclose(fp);
    }
    io_sethandler(0x800, 0x21, cpq_e15_nvread, NULL, NULL, cpq_e15_nvwrite, NULL, NULL, NULL);
    return cpq_e15_nvram;
}

static const device_t cpq_e15_nvram_device = {
    .name          = "Compaq EISA configuration RAM",
    .internal_name = "cpq_e15_nvram",
    .init          = cpq_e15_nvinit,
    .close         = cpq_e15_nvsave
};

int
machine_at_prosignia300_init(const machine_t *model)
{
    int ret = bios_load_linear("roms/machines/prosignia300/CPQ053X0.BIN",
                               0x000e0000, 131072, 0);
    if (bios_only || !ret)
        return ret;

    machine_at_common_init(model);
    pci_init(PCI_CONFIG_TYPE_1);
    pci_register_slot(0x00, PCI_CARD_NORTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x0f, PCI_CARD_SOUTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x0b, PCI_CARD_NETWORK, 0, 2, 0, 0);
    pci_register_slot(0x0c, PCI_CARD_SCSI, 1, 0, 0, 0);
    /* Slot 5 (0Dh) is PCI only; slot 4 (0Eh) takes a PCI or an EISA card.
       Cards fill slots in this order, so list slot 5 first to leave slot 4
       to EISA until a second PCI card needs it. Nothing stops both kinds
       claiming slot 4; that still needs a board option. */
    pci_register_slot(0x0d, PCI_CARD_NORMAL, 7, 8, 7, 8);
    pci_register_slot(0x0e, PCI_CARD_NORMAL, 5, 6, 5, 6);
    eisa_init(4);
    uint8_t id[4];
    eisa_make_id(id, "CPQ", 0x0541, 0);
    eisa_set_board_id(id);
    io_sethandler(0xc80, 4, cpq_e15_eisa_id, NULL, NULL, NULL, NULL, NULL, NULL);

    device_add(&i430nx_device);
    device_add(&sio_zb_device);
    /* The EISA board needs the extended DMA registers beyond those
       installed by the PCI/ISA SIO compatibility device. */
    dma_eisa_init();
    cpq_e15_pirq_install();
    if (scsi_card_current[0] == SCSI_CARD_INTERNAL)
        device_add(machine_get_scsi_device(machine));

    cpq_e15_kbc = device_add_params(machine_get_kbc_device(machine), (void *) model->kbc_params);
    device_add(&integrated_cpu_lapic_device);
    cpq_e15_sio = device_add_params(&fdc37c6xx_device, (void *) FDC37C665);
    device_add(&cpq_e15_nvram_device);
    cpq_e15_boardinstall();
    cpq_e15_management_init();
    cpq_e15_nmi_install();
    cpq_asr_install();

    if (gfxcard[0] == VID_INTERNAL)
        device_add(machine_get_vid_device(machine));
    if (net_cards_conf[0].device_num == NET_INTERNAL)
        device_add(machine_get_net_device(machine));

    return ret;
}

/* i430NX */
int
machine_at_p54np4_init(const machine_t *model)
{
    int ret;

    ret = bios_load_linear("roms/machines/p54np4/asus-642accdebcb75833703472.bin",
                           0x000e0000, 131072, 0);

    if (bios_only || !ret)
        return ret;

    machine_at_common_init(model);
    device_add(&ide_vlb_device);

    pci_init(PCI_CONFIG_TYPE_2 | PCI_CAN_SWITCH_TYPE);
    pci_register_slot(0x00, PCI_CARD_NORTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x07, PCI_CARD_NORMAL,      1, 2, 3, 4); /* 07 = Slot 1 */
    pci_register_slot(0x06, PCI_CARD_NORMAL,      2, 3, 4, 1); /* 06 = Slot 2 */
    pci_register_slot(0x05, PCI_CARD_NORMAL,      3, 4, 1, 2); /* 05 = Slot 3 */
    pci_register_slot(0x04, PCI_CARD_NORMAL,      4, 1, 2, 3); /* 04 = Slot 4 */
    pci_register_slot(0x02, PCI_CARD_SOUTHBRIDGE, 0, 0, 0, 0);

    device_add(&i430nx_device);
    device_add(&sio_zb_device);
    device_add_params(machine_get_kbc_device(machine), (void *) model->kbc_params);
    device_add_params(&fdc37c6xx_device, (void *) (FDC37C665 | FDC37C6XX_IDE_PRI));
    device_add(&intel_flash_bxt_device);

    return ret;
}

/* i430NX, with the 82379AB SIO.A in place of the P54NP4's 82378ZB */
int
machine_at_p54np4d_init(const machine_t *model)
{
    static const ioapic_legacy_irq_routing_t p54np4d_irq_routing = {
        .irq_to_intin = IOAPIC_LEGACY_IRQ_ROUTE_SIOA
    };
    void *sio;
    void *ioapic;
    int   ret;

    ret = bios_load_linear("roms/machines/p54np4d/IN5I0207.AWD",
                           0x000e0000, 131072, 0);

    if (bios_only || !ret)
        return ret;

    machine_at_common_init(model);
    device_add(&ide_vlb_device);

    /* The BIOS's own slot table (F000:0933) lists devices 07h, 06h, 05h and
       04h, whose INTA# it routes to PIRQ0-3 in turn and each further INT#
       to the next PIRQ (F000:1216). */
    pci_init(PCI_CONFIG_TYPE_2 | PCI_CAN_SWITCH_TYPE);
    pci_register_slot(0x00, PCI_CARD_NORTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x07, PCI_CARD_NORMAL,      1, 2, 3, 4); /* 07 = Slot 1 */
    pci_register_slot(0x06, PCI_CARD_NORMAL,      2, 3, 4, 1); /* 06 = Slot 2 */
    pci_register_slot(0x05, PCI_CARD_NORMAL,      3, 4, 1, 2); /* 05 = Slot 3 */
    pci_register_slot(0x04, PCI_CARD_NORMAL,      4, 1, 2, 3); /* 04 = Slot 4 */
    pci_register_slot(0x02, PCI_CARD_SOUTHBRIDGE, 0, 0, 0, 0);

    device_add(&i430nx_device);
    sio = device_add(&sio_a_device);
    /* The SIO.A's I/O APIC: the BIOS gives it ID 2 at FEC00000h and lists
       the ISA IRQs on it in its MP table (Award: its last POST code before
       booting is FFh). */
    ioapic = device_add_params(&ioapic_validated_up_device,
                               (void *) (IOAPIC_TOPOLOGY_UP_APIC_DEFAULT | IOAPIC_VARIANT_ESC));
    ioapic_set_legacy_irq_routing(ioapic, &p54np4d_irq_routing);
    sio_a_set_ioapic(sio, ioapic);
    device_add_params(machine_get_kbc_device(machine), (void *) model->kbc_params);
    device_add_params(&fdc37c6xx_device, (void *) (FDC37C665 | FDC37C6XX_IDE_PRI));
    device_add(&intel_flash_bxt_device);

    return ret;
}

int
machine_at_586ip_init(const machine_t *model)
{
    int ret;

    ret = bios_load_linear("roms/machines/586ip/IP.20",
                           0x000e0000, 131072, 0);

    if (bios_only || !ret)
        return ret;

    machine_at_award_common_init(model);

    device_add(&i430nx_device);

    return ret;
}

static const device_config_t plato_config[] = {
    // clang-format off
    {
        .name           = "bios",
        .description    = "BIOS Version",
        .type           = CONFIG_BIOS,
        .default_string = "plato",
        .default_int    = 0,
        .file_filter    = NULL,
        .spinner        = { 0 },
        .selection      = { { 0 } },
        .bios           = {
            {
                .name          = "Intel AMIBIOS - Revision 1.00.02.AX1P (AMBRA DP90 PCI)",
                .internal_name = "ambradp90",
                .bios_type     = BIOS_NORMAL,
                .files_no      = 2,
                .local         = 0,
                .size          = 131072,
                .files         = { "roms/machines/plato/1002AX1P.BIO", "roms/machines/plato/1002AX1P.BI1", "" }
            },
            {
                .name          = "Intel AMIBIOS - Revision 1.00.16.AX1",
                .internal_name = "plato",
                .bios_type     = BIOS_NORMAL,
                .files_no      = 2,
                .local         = 0,
                .size          = 131072,
                .files         = { "roms/machines/plato/1016ax1_.bio", "roms/machines/plato/1016ax1_.bi1", "" }
            },
            {
                .name          = "Intel AMIBIOS - Revision 1.00.16.AX1J (Dell Dimension XPS P___)",
                .internal_name = "dellplato",
                .bios_type     = BIOS_NORMAL,
                .files_no      = 2,
                .local         = 0,
                .size          = 131072,
                .files         = { "roms/machines/plato/1016AX1J.BIO", "roms/machines/plato/1016AX1J.BI1", "" }
            },
            { .files_no = 0 }
        }
    },
    { .name = "", .description = "", .type = CONFIG_END }
    // clang-format on
};

const device_t plato_device = {
    .name          = "Intel Premiere/PCI II",
    .internal_name = "plato",
    .flags         = 0,
    .local         = 0,
    .init          = NULL,
    .close         = NULL,
    .reset         = NULL,
    .available     = NULL,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = plato_config
};

int
machine_at_plato_init(const machine_t *model)
{
    int         ret = 0;
    const char *fn;

    /* No ROMs available */
    if (!device_available(model->device))
        return ret;

    device_context(model->device);
    fn  = device_get_bios_file(machine_get_device(machine), device_get_config_bios("bios"), 0);
    ret = bios_load_intel(fn, NULL, 131072, 1);
    device_context_restore();

    machine_at_premiere_common_init(model, PCI_CAN_SWITCH_TYPE);

    device_add(&i430nx_device);

    return ret;
}

static const device_config_t d842_config[] = {
    // clang-format off
    {
        .name           = "bios",
        .description    = "BIOS Version",
        .type           = CONFIG_BIOS,
        .default_string = "d842",
        .default_int    = 0,
        .file_filter    = NULL,
        .spinner        = { 0 },
        .selection      = { { 0 } },
        .bios           = {
            {
                .name          = "PhoenixBIOS Pentium 1.03 - Revision 1.03.842",
                .internal_name = "d842_103",
                .bios_type     = BIOS_NORMAL,
                .files_no      = 1,
                .local         = 0,
                .size          = 131072,
                .files         = { "roms/machines/d842/d842.BIN", "" }
            },
            {
                .name          = "PhoenixBIOS Pentium 1.03 - Revision 1.09.842",
                .internal_name = "d842_109",
                .bios_type     = BIOS_NORMAL,
                .files_no      = 1,
                .local         = 0,
                .size          = 131072,
                .files         = { "roms/machines/d842/d842_jul96.bin", "" }
            },
            {
                .name          = "PhoenixBIOS Pentium 1.03 - Revision 1.10.842",
                .internal_name = "d842",
                .bios_type     = BIOS_NORMAL,
                .files_no      = 1,
                .local         = 0,
                .size          = 131072,
                .files         = { "roms/machines/d842/d842_jun98_1.bin", "" }
            },
            {
                .name          = "PhoenixBIOS 4.04 - Revision 1.05.842",
                .internal_name = "d842_105",
                .bios_type     = BIOS_NORMAL,
                .files_no      = 1,
                .local         = 0,
                .size          = 131072,
                .files         = { "roms/machines/d842/d842_mar96.bin", "" }
            },
            {
                .name          = "PhoenixBIOS 4.04 - Revision 1.06.842",
                .internal_name = "d842_106",
                .bios_type     = BIOS_NORMAL,
                .files_no      = 1,
                .local         = 0,
                .size          = 131072,
                .files         = { "roms/machines/d842/d842_apr98.bin", "" }
            },
            {
                .name          = "PhoenixBIOS 4.04 - Revision 1.07.842",
                .internal_name = "d842_107",
                .bios_type     = BIOS_NORMAL,
                .files_no      = 1,
                .local         = 0,
                .size          = 131072,
                .files         = { "roms/machines/d842/d842_jun98.BIN", "" }
            },
            { .files_no = 0 }
        }
    },
    { .name = "", .description = "", .type = CONFIG_END }
    // clang-format on
};

const device_t d842_device = {
    .name          = "Siemens-Nixdorf D842",
    .internal_name = "d842",
    .flags         = 0,
    .local         = 0,
    .init          = NULL,
    .close         = NULL,
    .reset         = NULL,
    .available     = NULL,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = d842_config
};

int
machine_at_d842_init(const machine_t *model)
{
    int         ret = 0;
    const char *fn;

    /* No ROMs available */
    if (!device_available(model->device))
        return ret;

    device_context(model->device);
    fn  = device_get_bios_file(machine_get_device(machine), device_get_config_bios("bios"), 0);
    ret = bios_load_linear(fn, 0x000e0000, 131072, 0);
    device_context_restore();

    machine_at_common_init(model);

    device_add(&ide_pci_2ch_device);
    pci_init(PCI_CONFIG_TYPE_2 | PCI_NO_IRQ_STEERING);
    pci_register_slot(0x00, PCI_CARD_NORTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x01, PCI_CARD_SOUTHBRIDGE, 0, 0, 0, 0); /* Onboard */
    pci_register_slot(0x03, PCI_CARD_VIDEO,       4, 0, 0, 0); /* Onboard */
    pci_register_slot(0x0C, PCI_CARD_NORMAL,      1, 3, 2, 4); /* Slot 01 */
    pci_register_slot(0x0E, PCI_CARD_NORMAL,      2, 1, 3, 4); /* Slot 02 */

    device_add_params(machine_get_kbc_device(machine), (void *) model->kbc_params);
    device_add(&i430nx_device);
    device_add(&sio_zb_device);
    device_add_params(&fdc37c6xx_device, (void *) FDC37C665);
    device_add(&intel_flash_bxt_device);

    return ret;
}

int
machine_at_tek932_init(const machine_t *model)
{
    int ret;

    ret = bios_load_linear("roms/machines/tek932/B932_019.BIN",
                           0x000e0000, 131072, 0);

    if (bios_only || !ret)
        return ret;

    machine_at_common_init(model);

    pci_init(PCI_CONFIG_TYPE_2 | PCI_CAN_SWITCH_TYPE);
    pci_register_slot(0x00, PCI_CARD_NORTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x02, PCI_CARD_SOUTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x0F, PCI_CARD_NORMAL,      2, 3, 4, 1);
    pci_register_slot(0x0E, PCI_CARD_NORMAL,      3, 4, 1, 2);
    pci_register_slot(0x0D, PCI_CARD_NORMAL,      4, 1, 2, 3);
    pci_register_slot(0x0C, PCI_CARD_NORMAL,      1, 3, 2, 4);

    machine_force_ps2(1);

    device_add_params(machine_get_kbc_device(machine), (void *) model->kbc_params);
    device_add(&i430nx_device);
    device_add(&sio_zb_device);
    device_add(&ide_vlb_device);
    device_add_params(&fdc37c6xx_device, (void *) (FDC37C665 | FDC37C6XX_IDE_PRI));
    device_add(&intel_flash_bxt_ami_device);

    return ret;
}

/* i430FX */
int
machine_at_acerv30_init(const machine_t *model)
{
    int ret;

    ret = bios_load_linear("roms/machines/acerv30/V30R01N9.BIN",
                           0x000e0000, 131072, 0);

    if (bios_only || !ret)
        return ret;

    machine_at_common_init(model);

    pci_init(PCI_CONFIG_TYPE_1);
    pci_register_slot(0x00, PCI_CARD_NORTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x07, PCI_CARD_SOUTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x12, PCI_CARD_NORMAL,      1, 2, 3, 4);
    pci_register_slot(0x11, PCI_CARD_NORMAL,      2, 3, 4, 1);
    pci_register_slot(0x14, PCI_CARD_NORMAL,      3, 4, 1, 2);
    pci_register_slot(0x13, PCI_CARD_NORMAL,      4, 1, 2, 3);

    device_add(&i430fx_device);
    device_add(&piix_device);
    device_add_params(machine_get_kbc_device(machine), (void *) model->kbc_params);
    device_add_params(&fdc37c6xx_device, (void *) FDC37C665);

    device_add(&sst_flash_29ee010_device);

    return ret;
}

int
machine_at_apollo_init(const machine_t *model)
{
    int ret;

    ret = bios_load_linear("roms/machines/apollo/S728P.ROM",
                           0x000e0000, 131072, 0);

    if (bios_only || !ret)
        return ret;

    machine_at_common_init(model);

    pci_init(PCI_CONFIG_TYPE_1);
    pci_register_slot(0x00, PCI_CARD_NORTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x08, PCI_CARD_NORMAL,      1, 2, 3, 4);
    pci_register_slot(0x09, PCI_CARD_NORMAL,      2, 3, 4, 1);
    pci_register_slot(0x0A, PCI_CARD_NORMAL,      3, 4, 1, 2);
    pci_register_slot(0x0B, PCI_CARD_NORMAL,      4, 1, 2, 3);
    pci_register_slot(0x07, PCI_CARD_SOUTHBRIDGE, 0, 0, 0, 0);

    device_add_params(machine_get_kbc_device(machine), (void *) model->kbc_params);
    device_add(&i430fx_device);
    device_add(&piix_device);
    device_add_params(&pc873xx_device, (void *) (PC87332 | PCX730X_398));
    device_add(&intel_flash_bxt_device);

    return ret;
}

int
machine_at_optiplexgxl_init(const machine_t *model)
{
    int ret;

    ret = bios_load_linear("roms/machines/optiplexgxl/DELL.ROM",
                           0x000e0000, 131072, 0);

    if (bios_only || !ret)
        return ret;

    machine_at_common_init(model);

    pci_init(PCI_CONFIG_TYPE_1);
    pci_register_slot(0x00, PCI_CARD_NORTHBRIDGE, 1, 2, 3, 4);
    pci_register_slot(0x0C, PCI_CARD_NORMAL,      1, 2, 3, 4);
    pci_register_slot(0x0D, PCI_CARD_NORMAL,      3, 4, 2, 1);
    pci_register_slot(0x10, PCI_CARD_VIDEO,       0, 0, 0, 0);
    pci_register_slot(0x07, PCI_CARD_SOUTHBRIDGE, 0, 0, 0, 0);

    if (gfxcard[0] == VID_INTERNAL)
        device_add(machine_get_vid_device(machine));

    if (sound_card_current[0] == SOUND_INTERNAL)
        machine_snd = device_add(machine_get_snd_device(machine));

    device_add_params(machine_get_kbc_device(machine), (void *) model->kbc_params);
    if ((net_cards_conf[0].device_num == NET_INTERNAL) && machine_get_net_device(machine))
        device_add(machine_get_net_device(machine));

    device_add(&i430fx_device);
    device_add(&piix_device);
    device_add_params(&pc873xx_device, (void *) (PC87332 | PCX730X_02E));
    device_add(&dell_jumper_device);
    device_add(&intel_flash_bxt_device);

    return ret;
}

static const device_config_t pt2000_config[] = {
    // clang-format off
    {
        .name           = "bios",
        .description    = "BIOS Version",
        .type           = CONFIG_BIOS,
        .default_string = "pt2000",
        .default_int    = 0,
        .file_filter    = NULL,
        .spinner        = { 0 },
        .selection      = { { 0 } },
        .bios           = {
            {
                .name          = "AwardBIOS v4.50GP - Revision T1.01",
                .internal_name = "pt2000",
                .bios_type     = BIOS_NORMAL,
                .files_no      = 1,
                .local         = 0,
                .size          = 131072,
                .files         = { "roms/machines/ficpt2000/PT2000_v1.01.BIN", "" }
            },
            {
                .name          = "AwardBIOS v4.51PG - Revision 3.072C806",
                .internal_name = "pt2000_451pg",
                .bios_type     = BIOS_NORMAL,
                .files_no      = 1,
                .local         = 0,
                .size          = 131072,
                .files         = { "roms/machines/ficpt2000/3072c806.bin", "" }
            },
            { .files_no = 0 }
        },
    },
    { .name = "", .description = "", .type = CONFIG_END }
    // clang-format on
};

const device_t pt2000_device = {
    .name          = "FIC PT-2000",
    .internal_name = "pt2000",
    .flags         = 0,
    .local         = 0,
    .init          = NULL,
    .close         = NULL,
    .reset         = NULL,
    .available     = NULL,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = pt2000_config
};

int
machine_at_pt2000_init(const machine_t *model)
{
    int         ret = 0;
    const char *fn;

    /* No ROMs available */
    if (!device_available(model->device))
        return ret;

    device_context(model->device);
    fn  = device_get_bios_file(machine_get_device(machine), device_get_config_bios("bios"), 0);
    ret = bios_load_linear(fn, 0x000e0000, 131072, 0);
    device_context_restore();

    machine_at_common_init(model);

    pci_init(PCI_CONFIG_TYPE_1);
    pci_register_slot(0x00, PCI_CARD_NORTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x08, PCI_CARD_NORMAL,      1, 2, 3, 4);
    pci_register_slot(0x09, PCI_CARD_NORMAL,      2, 3, 4, 1);
    pci_register_slot(0x0A, PCI_CARD_NORMAL,      3, 4, 1, 2);
    pci_register_slot(0x0B, PCI_CARD_NORMAL,      4, 1, 2, 3);
    pci_register_slot(0x07, PCI_CARD_SOUTHBRIDGE, 0, 0, 0, 0);

    device_add_params(machine_get_kbc_device(machine), (void *) model->kbc_params);
    device_add(&i430fx_device);
    device_add(&piix_device);
    device_add_params(&pc873xx_device, (void *) (PC87332 | PCX730X_398));
    device_add(&intel_flash_bxt_device);

    return ret;
}

static void
machine_at_morrison32_gpio_init(void)
{
    uint32_t gpio = 0xffffe2ff;

    /* Register 0x0079: */
    /* Bit 7: 0 = Clear password, 1 = Keep password. */
    /* Bit 6: 0 = NVRAM cleared by jumper, 1 = NVRAM normal. */
    /* Bit 5: 0 = CMOS Setup disabled, 1 = CMOS Setup enabled. */
    /* Bit 4: External CPU clock (Switch 8). */
    /* Bit 3: External CPU clock (Switch 7). */
    /*        50 MHz: Switch 7 = Off, Switch 8 = Off. */
    /*        60 MHz: Switch 7 = On, Switch 8 = Off. */
    /*        66 MHz: Switch 7 = Off, Switch 8 = On. */
    /* Bit 2: 0 = No onboard audio, 1 = Onboard audio present. */
    /* Bit 1: 0 = Soft Off capable power supply, 1 = Standard power supply. */
    /* Bit 0: 2x multiplier, 1 = 1.5x multiplier (Switch 6). */
    /* NOTE: A bit is read as 1 if switch is off, and as 0 if switch is on. */
    if (cpu_busspeed <= 50000000)
        gpio |= 0xffff00ff;
    else if ((cpu_busspeed > 50000000) && (cpu_busspeed <= 60000000))
        gpio |= 0xffff08ff;
    else if (cpu_busspeed > 60000000)
        gpio |= 0xffff10ff;

    if (cpu_dmulti <= 1.5)
        gpio |= 0xffff01ff;
    else
        gpio |= 0xffff00ff;

    if (sound_card_current[0] == SOUND_INTERNAL)
        gpio |= 0xffff04ff;

    machine_set_gpio_default(gpio);
}

int
machine_at_morrison32_init(const machine_t *model)
{
    int ret;

    ret = bios_load_intel("roms/machines/morrison32/1011BT0L.BIO", NULL,
                          131072, 1);

    if (bios_only || !ret)
        return ret;

    machine_at_common_init(model);
    machine_at_morrison32_gpio_init();

    pci_init(PCI_CONFIG_TYPE_1);
    pci_register_slot(0x00, PCI_CARD_NORTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x08, PCI_CARD_VIDEO,       4, 0, 0, 0);
    pci_register_slot(0x11, PCI_CARD_NORMAL,      1, 2, 3, 4);
    pci_register_slot(0x13, PCI_CARD_NORMAL,      2, 3, 4, 1);
    pci_register_slot(0x07, PCI_CARD_SOUTHBRIDGE, 0, 0, 0, 0);

    if (gfxcard[0] == VID_INTERNAL)
        device_add(machine_get_vid_device(machine));

    if (sound_card_current[0] == SOUND_INTERNAL)
        machine_snd = device_add(machine_get_snd_device(machine));

    device_add(&i430fx_device);
    device_add(&piix_device);
    device_add_params(&pc87306_device, (void *) PCX730X_AMI);
    device_add(&intel_flash_bxt_ami_device);

    return ret;
}

/* Some stuff taken from Monaco */
static void
machine_at_morrison64_gpio_init(void)
{
    uint32_t gpio = 0xffffe0cf;

    /* Return to this after CS4232 PnP is working. */
    /* Register 0x0078 (Undocumented): */
    /* Bit 5,4: Vibra 16S base address: 0 = 220h, 1 = 260h, 2 = 240h, 3 = 280h. */
    /*device_context(machine_get_snd_device(machine));
    addr = device_get_config_hex16("base");
    switch (addr) {
        case 0x0220:
            gpio |= 0xffff00cf;
            break;
        case 0x0240:
            gpio |= 0xffff00ef;
            break;
        case 0x0260:
            gpio |= 0xffff00df;
            break;
        case 0x0280:
            gpio |= 0xffff00ff;
            break;
    }
    device_context_restore();*/

    /* Register 0x0079: */
    /* Bit 7: 0 = Clear password, 1 = Keep password. */
    /* Bit 6: 0 = NVRAM cleared by jumper, 1 = NVRAM normal. */
    /* Bit 5: 0 = CMOS Setup disabled, 1 = CMOS Setup enabled. */
    /* Bit 4: External CPU clock (Switch 8). */
    /* Bit 3: External CPU clock (Switch 7). */
    /*        50 MHz: Switch 7 = Off, Switch 8 = Off. */
    /*        60 MHz: Switch 7 = On, Switch 8 = Off. */
    /*        66 MHz: Switch 7 = Off, Switch 8 = On. */
    /* Bit 2: 0 = On-board audio absent, 1 = On-board audio present. */
    /* Bit 1: 0 = Soft-off capable power supply present, 1 = Soft-off capable power supply absent. */
    /* Bit 0: 0 = 2x multiplier, 1 = 1.5x multiplier (Switch 6). */
    /* NOTE: A bit is read as 1 if switch is off, and as 0 if switch is on. */
    if (cpu_busspeed <= 50000000)
        gpio |= 0xffff0000;
    else if ((cpu_busspeed > 50000000) && (cpu_busspeed <= 60000000))
        gpio |= 0xffff0800;
    else if (cpu_busspeed > 60000000)
        gpio |= 0xffff1000;

    if (sound_card_current[0] == SOUND_INTERNAL)
        gpio |= 0xffff0400;

    if (cpu_dmulti <= 1.5)
        gpio |= 0xffff01af;
    else if (cpu_dmulti <= 2.0)
        gpio |= 0xffffe2af;
    else if ((cpu_dmulti > 2.0) && (cpu_dmulti <= 2.5))
        gpio |= 0xffffe5cf;

    machine_set_gpio_default(gpio);
}

int
machine_at_pc330_65x6_init(const machine_t *model)
{
    int ret;

    ret = bios_load_linear("roms/machines/pc330_65x6/intel.bin",
                           0x000c0000, 262144, 0);

    if (bios_only || !ret)
        return ret;
    
    machine_at_common_init(model);
    machine_at_morrison64_gpio_init();

    pci_init(PCI_CONFIG_TYPE_1);
    pci_register_slot(0x00, PCI_CARD_NORTHBRIDGE, 0, 0, 0, 0);
	pci_register_slot(0x07, PCI_CARD_SOUTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x08, PCI_CARD_VIDEO,       4, 0, 0, 0);
    pci_register_slot(0x0B, PCI_CARD_NORMAL,      1, 2, 3, 4);
    pci_register_slot(0x11, PCI_CARD_NORMAL,      1, 3, 2, 4);
    pci_register_slot(0x13, PCI_CARD_NORMAL, 	  2, 1, 3, 4);
    device_add(&i430fx_device);
    device_add(&piix_device);
    device_add_params(&pc87306_device, (void *) PCX730X_AMI);
    device_add(&intel_flash_bxt_ami_device);
	
	if (gfxcard[0] == VID_INTERNAL)
        device_add(machine_get_vid_device(machine));

    return ret;
}

static void
machine_at_zappa_gpio_init(void)
{
    uint32_t gpio = 0xffffe6ff;

    /* Register 0x0079: */
    /* Bit 7: 0 = Clear password, 1 = Keep password. */
    /* Bit 6: 0 = NVRAM cleared by jumper, 1 = NVRAM normal. */
    /* Bit 5: 0 = CMOS Setup disabled, 1 = CMOS Setup enabled. */
    /* Bit 4: External CPU clock (Switch 8). */
    /* Bit 3: External CPU clock (Switch 7). */
    /*        50 MHz: Switch 7 = Off, Switch 8 = Off. */
    /*        60 MHz: Switch 7 = On, Switch 8 = Off. */
    /*        66 MHz: Switch 7 = Off, Switch 8 = On. */
    /* Bit 2: No Connect. */
    /* Bit 1: No Connect. */
    /* Bit 0: 2x multiplier, 1 = 1.5x multiplier (Switch 6). */
    /* NOTE: A bit is read as 1 if switch is off, and as 0 if switch is on. */
    if (cpu_busspeed <= 50000000)
        gpio |= 0xffff00ff;
    else if ((cpu_busspeed > 50000000) && (cpu_busspeed <= 60000000))
        gpio |= 0xffff08ff;
    else if (cpu_busspeed > 60000000)
        gpio |= 0xffff10ff;

    if (cpu_dmulti <= 1.5)
        gpio |= 0xffff01ff;
    else
        gpio |= 0xffff00ff;

    machine_set_gpio_default(gpio);
}

static const device_config_t zappa_config[] = {
    // clang-format off
    {
        .name           = "bios",
        .description    = "BIOS Version",
        .type           = CONFIG_BIOS,
        .default_string = "zappa",
        .default_int    = 0,
        .file_filter    = NULL,
        .spinner        = { 0 },
        .selection      = { { 0 } },
        .bios           = {
            {
                .name          = "Intel AMIBIOS - Revision 1.00.06.BS0",
                .internal_name = "zappa",
                .bios_type     = BIOS_NORMAL,
                .files_no      = 2,
                .local         = 0,
                .size          = 131072,
                .files         = { "roms/machines/zappa/1006bs0_.bio", "roms/machines/zappa/1006bs0_.bi1", "" }
            },
            {
                .name          = "Intel AMIBIOS - Revision 1.00.11.BS0T (Gateway 2000)",
                .internal_name = "zappa_gw2k",
                .bios_type     = BIOS_NORMAL,
                .files_no      = 2,
                .local         = 0,
                .size          = 131072,
                .files         = { "roms/machines/zappa/1011BS0T.BIO", "roms/machines/zappa/1011BS0T.BI1", "" }
            },
            { .files_no = 0 }
        }
    },
    { .name = "", .description = "", .type = CONFIG_END }
    // clang-format on
};

const device_t zappa_device = {
    .name          = "Intel Advanced/ZP",
    .internal_name = "zappa",
    .flags         = 0,
    .local         = 0,
    .init          = NULL,
    .close         = NULL,
    .reset         = NULL,
    .available     = NULL,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = zappa_config
};

int
machine_at_zappa_init(const machine_t *model)
{
    int         ret = 0;
    const char *fn;

    /* No ROMs available */
    if (!device_available(model->device))
        return ret;

    device_context(model->device);
    fn  = device_get_bios_file(machine_get_device(machine), device_get_config_bios("bios"), 0);
    ret = bios_load_intel(fn, NULL, 131072, 1);
    device_context_restore();

    machine_at_common_init(model);
    machine_at_zappa_gpio_init();

    pci_init(PCI_CONFIG_TYPE_1);
    pci_register_slot(0x00, PCI_CARD_NORTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x0D, PCI_CARD_NORMAL,      1, 2, 3, 4);
    pci_register_slot(0x0E, PCI_CARD_NORMAL,      3, 4, 1, 2);
    pci_register_slot(0x0F, PCI_CARD_NORMAL,      2, 3, 4, 1);
    pci_register_slot(0x07, PCI_CARD_SOUTHBRIDGE, 0, 0, 0, 0);

    device_add(&i430fx_device);
    device_add(&piix_device);
    device_add_params(&pc87306_device, (void *) PCX730X_AMI);
    device_add(&intel_flash_bxt_ami_device);

    return ret;
}

static const device_config_t powermatev_config[] = {
    // clang-format off
    {
        .name           = "bios",
        .description    = "BIOS Version",
        .type           = CONFIG_BIOS,
        .default_string = "powermatev",
        .default_int    = 0,
        .file_filter    = NULL,
        .spinner        = { 0 },
        .selection      = { { 0 } },
        .bios           = {
            {
                .name          = "PhoenixBIOS Version 4.05.M - Revision 00.04.08",
                .internal_name = "powermatev_122195",
                .bios_type     = BIOS_NORMAL,
                .files_no      = 1,
                .local         = 0,
                .size          = 131072,
                .files         = { "roms/machines/powermatev/B50NM00M.ROM", "" }
            },
            {
                .name          = "PhoenixBIOS Version 4.05.V - Revision 00.04.15",
                .internal_name = "powermatev",
                .bios_type     = BIOS_NORMAL,
                .files_no      = 1,
                .local         = 0,
                .size          = 131072,
                .files         = { "roms/machines/powermatev/B50NM00V.ROM", "" }
            },      
            { .files_no = 0 }            
        }
    },
    { .name = "", .description = "", .type = CONFIG_END }
    // clang-format on
};

const device_t powermatev_device = {
    .name          = "NEC PowerMate Vxxx",
    .internal_name = "powermatev",
    .flags         = 0,
    .local         = 0,
    .init          = NULL,
    .close         = NULL,
    .reset         = NULL,
    .available     = NULL,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = powermatev_config
};

int
machine_at_powermatev_init(const machine_t *model)
{
    int         ret = 0;
    const char *fn;

    /* No ROMs available */
    if (!device_available(model->device))
        return ret;

    device_context(model->device);
    fn  = device_get_bios_file(machine_get_device(machine), device_get_config_bios("bios"), 0);
    ret = bios_load_linear(fn, 0x000e0000, 131072, 0);
    device_context_restore();

    machine_at_common_init(model);

    pci_init(PCI_CONFIG_TYPE_1);
    pci_register_slot(0x00, PCI_CARD_NORTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x07, PCI_CARD_SOUTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x08, PCI_CARD_NORMAL,      0, 0, 0, 0);
    pci_register_slot(0x11, PCI_CARD_NORMAL,      1, 2, 3, 4);
    pci_register_slot(0x13, PCI_CARD_NORMAL,      2, 3, 4, 1);

    if (sound_card_current[0] == SOUND_INTERNAL)
        machine_snd = device_add(machine_get_snd_device(machine));

    device_add_params(machine_get_kbc_device(machine), (void *) model->kbc_params);
    device_add(&i430fx_device);
    device_add(&piix_device);
    device_add_params(&fdc37c6xx_device, (void *) FDC37C665);
    device_add(&intel_flash_bxt_device);

    return ret;
}

int
machine_at_pb570_init(const machine_t *model)
{
    int ret;

    ret = bios_load_intel("roms/machines/pb570/1007BY0R.BIO", NULL,
                           131072, 1);

    if (bios_only || !ret)
        return ret;

    machine_at_common_init(model);

    pci_init(PCI_CONFIG_TYPE_1);
    pci_register_slot(0x00, PCI_CARD_NORTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x08, PCI_CARD_VIDEO,       4, 0, 0, 0);
    pci_register_slot(0x0B, PCI_CARD_NORMAL,      3, 2, 1, 4);
    pci_register_slot(0x11, PCI_CARD_NORMAL,      1, 3, 2, 4);
    pci_register_slot(0x13, PCI_CARD_NORMAL,      2, 1, 3, 4);
    pci_register_slot(0x07, PCI_CARD_SOUTHBRIDGE, 0, 0, 0, 0);

    if (gfxcard[0] == VID_INTERNAL)
        device_add(machine_get_vid_device(machine));

    device_add(&i430fx_device);
    device_add(&piix_device);
    device_add_params(&pc87306_device, (void *) PCX730X_AMI);
    device_add(&intel_flash_bxt_ami_device);

    return ret;
}

int
machine_at_sjp54csr_init(const machine_t *model)
{
    int ret;

    ret = bios_load_linear("roms/machines/sjp54csr/suk-jung-p54csr-100-lg28c010-at-dip32-6a497095d09a4579208079.BIN",
                           0x000e0000, 131072, 0);

    if (bios_only || !ret)
        return ret;

    machine_at_common_init(model);

    pci_init(PCI_CONFIG_TYPE_1);
    pci_register_slot(0x00, PCI_CARD_NORTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x07, PCI_CARD_SOUTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x08, PCI_CARD_NORMAL,      2, 3, 4, 1);
    pci_register_slot(0x09, PCI_CARD_NORMAL,      3, 4, 1, 2);
    pci_register_slot(0x0A, PCI_CARD_NORMAL,      4, 1, 2, 3);

    device_add(&i430fx_device);
    device_add(&piix_device);
    device_add_params(machine_get_kbc_device(machine), (void *) model->kbc_params);
    device_add_params(&um866x_device, (void *) UM8663AF);
    device_add(&intel_flash_bxt_device);

    return ret;
}

int
machine_at_hawk_init(const machine_t *model)
{
    int ret;

    ret = bios_load_linear("roms/machines/hawk/HAWK.ROM",
                           0x000e0000, 131072, 0);

    if (bios_only || !ret)
        return ret;

    machine_at_common_init(model);

    pci_init(PCI_CONFIG_TYPE_1);
    pci_register_slot(0x00, PCI_CARD_NORTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x14, PCI_CARD_NORMAL,      1, 2, 3, 4);
    pci_register_slot(0x13, PCI_CARD_NORMAL,      2, 3, 4, 1);
    pci_register_slot(0x12, PCI_CARD_NORMAL,      3, 4, 1, 2);
    pci_register_slot(0x07, PCI_CARD_SOUTHBRIDGE, 0, 0, 0, 0);

    device_add_params(machine_get_kbc_device(machine), (void *) model->kbc_params);
    device_add(&i430fx_device);
    device_add(&piix_device);
    device_add_params(&fdc37c6xx_device, (void *) FDC37C665);
    device_add(&intel_flash_bxt_device);

    return ret;
}

/* OPTi 547 */
int
machine_at_ncselp90_init(const machine_t *model)
{
    int ret;

    ret = bios_load_linear("roms/machines/ncselp90/elegancep90.bin",
                           0x000e0000, 131072, 0);

    if (bios_only || !ret)
        return ret;

    machine_at_common_init(model);

    pci_init(PCI_CONFIG_TYPE_1);
    pci_register_slot(0x10, PCI_CARD_NORTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x11, PCI_CARD_NORMAL,      1, 2, 3, 4);
    pci_register_slot(0x12, PCI_CARD_NORMAL,      2, 3, 4, 1);
    pci_register_slot(0x13, PCI_CARD_NORMAL,      3, 4, 1, 2);

    device_add(&opti5x7_pci_device);
    device_add(&opti822_device);
    device_add(&sst_flash_29ee010_device);
    device_add_params(machine_get_kbc_device(machine), (void *) model->kbc_params);
    device_add(machine_get_ide_device(machine));
    device_add_params(&fdc37c6xx_device, (void *) (FDC37C665 | FDC37C6XX_IDE_SEC));
    device_add(&ide_vlb_2ch_device);

    return ret;
}

/* OPTi 571 */
int
machine_at_pci54pl_init(const machine_t *model)
{
    int ret;

    ret = bios_load_linear("roms/machines/pci54pl/PCI58PL.BIN",
                           0x000e0000, 131072, 0);

    if (bios_only || !ret)
        return ret;

    machine_at_common_init(model);

    pci_init(PCI_CONFIG_TYPE_1);
    pci_register_slot(0x10, PCI_CARD_NORTHBRIDGE, 0,  0,  0,  0);
    pci_register_slot(0x11, PCI_CARD_NORMAL,      1,  2,  3,  4);
    pci_register_slot(0x12, PCI_CARD_NORMAL,      5,  6,  7,  8);
    pci_register_slot(0x13, PCI_CARD_NORMAL,      9,  10, 11, 12);
    pci_register_slot(0x14, PCI_CARD_NORMAL,      13, 14, 15, 16);

    device_add(&opti5x7_pci_device);
    device_add(&opti822_device);
    device_add(&sst_flash_29ee010_device);
    device_add_params(machine_get_kbc_device(machine), (void *) model->kbc_params);

    if (fdc_current[0] == FDC_INTERNAL)
        device_add(&fdc_at_device);

    return ret;
}

int
machine_at_hot543_init(const machine_t *model)
{
    int ret;

    ret = bios_load_linear("roms/machines/hot543/543_R21.BIN",
                           0x000e0000, 131072, 0);

    if (bios_only || !ret)
        return ret;

    machine_at_common_init(model);

    pci_init(PCI_CONFIG_TYPE_1);
    pci_register_slot(0x10, PCI_CARD_NORTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x11, PCI_CARD_NORMAL,      1, 2, 3, 4);
    pci_register_slot(0x12, PCI_CARD_NORMAL,      2, 3, 4, 1);
    pci_register_slot(0x13, PCI_CARD_NORMAL,      3, 4, 1, 2);

    device_add(&opti5x7_pci_device);
    device_add(&opti822_device);
    device_add(&sst_flash_29ee010_device);
    device_add_params(machine_get_kbc_device(machine), (void *) model->kbc_params);

    if (fdc_current[0] == FDC_INTERNAL)
        device_add(&fdc_at_device);

    return ret;
}

int
machine_at_pat54pv_init(const machine_t *model)
{
    int ret;

    ret = bios_load_linear("roms/machines/pat54pv/PAT54PV.bin",
                           0x000f0000, 65536, 0);

    if (bios_only || !ret)
        return ret;

    machine_at_common_init(model);

    device_add(&opti5x7_device);

    machine_force_ps2(1);
    device_add_params(machine_get_kbc_device(machine), (void *) model->kbc_params);

    if (fdc_current[0] == FDC_INTERNAL)
        device_add(&fdc_at_device);

    return ret;
}

/* OPTi Viper */
int
machine_at_acerm1_init(const machine_t *model)
{
    int ret;

    ret = bios_load_linear("roms/machines/acerm1/acerm1.bin",
                           0x000e0000, 131072, 0);

    if (bios_only || !ret)
        return ret;

    machine_at_common_init(model);

    pci_init(PCI_CONFIG_TYPE_1);
    pci_register_slot(0x00, PCI_CARD_NORTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x01, PCI_CARD_SOUTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x02, PCI_CARD_NORMAL,      1, 2, 3, 4);
    pci_register_slot(0x03, PCI_CARD_NORMAL,      2, 3, 4, 1);
    pci_register_slot(0x04, PCI_CARD_NORMAL,      3, 4, 1, 2);
    pci_register_slot(0x05, PCI_CARD_NORMAL,      4, 1, 2, 3);
    pci_register_slot(0x06, PCI_CARD_IDE,         0, 0, 0, 0);
    pci_register_slot(0x07, PCI_CARD_SCSI,        4, 0, 0, 0);
    device_add(&opti55x_noide_device);
    device_add_params(machine_get_kbc_device(machine), (void *) model->kbc_params);
    device_add_params(&fdc37c6xx_device, (void *) FDC37C665);
    device_add(machine_get_ide_device(machine));
    device_add(&intel_flash_bxt_device);

    return ret;
}

int
machine_at_bristol_init(const machine_t *model)
{
    int ret;

    ret = bios_load_linear_inverted("roms/machines/bristol/GEM4530.ROM",
                           0x000e0000, 131072, 0);

    if (bios_only || !ret)
        return ret;

    machine_at_common_init(model);

    pci_init(PCI_CONFIG_TYPE_1);
    pci_register_slot(0x00, PCI_CARD_NORTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x01, PCI_CARD_SOUTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x02, PCI_CARD_NORMAL,      2, 3, 4, 1);
    pci_register_slot(0x03, PCI_CARD_NORMAL,      3, 4, 1, 2);
    pci_register_slot(0x04, PCI_CARD_NORMAL,      4, 1, 2, 3);
    pci_register_slot(0x08, PCI_CARD_IDE,         0, 0, 0, 0);
    device_add(&opti55x_noide_device);
    device_add_params(machine_get_kbc_device(machine), (void *) model->kbc_params);
    device_add_params(&fdc37c6xx_device, (void *) FDC37C665);
    device_add(&intel_flash_bxt_ami_device);
    device_add(machine_get_ide_device(machine));

    return ret;
}

int
machine_at_g586opa_init(const machine_t *model)
{
    int ret;

    ret = bios_load_linear("roms/machines/g586opa/G586opa8.bin",
                           0x000e0000, 131072, 0);

    if (bios_only || !ret)
        return ret;

    machine_at_common_init(model);

    pci_init(PCI_CONFIG_TYPE_1);
    pci_register_slot(0x00, PCI_CARD_NORTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x01, PCI_CARD_SOUTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x02, PCI_CARD_NORMAL,      2, 3, 4, 1);
    pci_register_slot(0x03, PCI_CARD_NORMAL,      3, 4, 1, 2);
    pci_register_slot(0x04, PCI_CARD_NORMAL,      4, 1, 2, 3);
    pci_register_slot(0x05, PCI_CARD_NORMAL,      1, 2, 3, 4);
    pci_register_slot(0x0F, PCI_CARD_IDE,         4, 0, 0, 0);
    device_add(&opti55x_noide_device);
    device_add(machine_get_ide_device(machine));
    device_add_params(machine_get_kbc_device(machine), (void *) model->kbc_params);
    device_add_params(&pc873xx_device, (void *) (PC87332 | PCX730X_398));
    device_add(&winbond_flash_w29c010_device);

    return ret;
}

/* SiS 501 */
int
machine_at_p54sp4_init(const machine_t *model)
{
    int ret;

    ret = bios_load_linear("roms/machines/p54sp4/SI5I0204.AWD",
                           0x000e0000, 131072, 0);

    if (bios_only || !ret)
        return ret;

    machine_at_sp4_common_init(model);

    return ret;
}

int
machine_at_sq588_init(const machine_t *model)
{
    int ret;

    ret = bios_load_linear("roms/machines/sq588/sq588b03.rom",
                           0x000e0000, 131072, 0);

    if (bios_only || !ret)
        return ret;

    machine_at_common_init(model);

    pci_init(PCI_CONFIG_TYPE_1 | FLAG_TRC_CONTROLS_CPURST);
    pci_register_slot(0x00, PCI_CARD_NORTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x01, PCI_CARD_SOUTHBRIDGE, 0, 0, 0, 0);
    /* Correct: 0D (01), 0F (02), 11 (03), 13 (04) */
    pci_register_slot(0x02, PCI_CARD_IDE,         1, 2, 3, 4);
    pci_register_slot(0x0D, PCI_CARD_NORMAL,      1, 2, 3, 4);
    pci_register_slot(0x0F, PCI_CARD_NORMAL,      2, 3, 4, 1);
    pci_register_slot(0x11, PCI_CARD_NORMAL,      3, 4, 1, 2);
    pci_register_slot(0x13, PCI_CARD_NORMAL,      4, 1, 2, 3);

    device_add(&sis_85c50x_device);
    device_add(machine_get_ide_device(machine));
    device_add_params(machine_get_kbc_device(machine), (void *) model->kbc_params);
    device_add_params(&fdc37c6xx_device, (void *) (FDC37C665 | FDC37C6XX_IDE_SEC));
    device_add(&sst_flash_29ee010_device);

    return ret;
}

int
machine_at_p54sps_init(const machine_t *model)
{
    int ret;

    ret = bios_load_linear("roms/machines/p54sps/35s106.bin",
                           0x000e0000, 131072, 0);

    if (bios_only || !ret)
        return ret;

    machine_at_common_init(model);

    pci_init(PCI_CONFIG_TYPE_1 | FLAG_TRC_CONTROLS_CPURST);
    pci_register_slot(0x00, PCI_CARD_NORTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x01, PCI_CARD_SOUTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x06, PCI_CARD_NORMAL,      1, 2, 3, 4);
    pci_register_slot(0x07, PCI_CARD_NORMAL,      2, 3, 4, 1);
    pci_register_slot(0x08, PCI_CARD_NORMAL,      3, 4, 1, 2);
    pci_register_slot(0x09, PCI_CARD_NORMAL,      4, 1, 2, 3);

    device_add(&sis_85c50x_device);
    device_add(&ide_pci_2ch_device);
    device_add_params(machine_get_kbc_device(machine), (void *) model->kbc_params);
    device_add_params(&w837x7_device, (void *) (W83787F | W837X7_KEY_89));
    device_add(&sst_flash_29ee010_device);

    return ret;
}

int
machine_at_ms5109_init(const machine_t *model)
{
    int ret;

    ret = bios_load_linear("roms/machines/ms5109/A778.ROM",
                           0x000e0000, 131072, 0);

    if (bios_only || !ret)
        return ret;

    machine_at_common_init(model);

    pci_init(PCI_CONFIG_TYPE_1 | FLAG_TRC_CONTROLS_CPURST);
    pci_register_slot(0x00, PCI_CARD_NORTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x01, PCI_CARD_SOUTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x07, PCI_CARD_IDE,         0, 0, 0, 0);
    pci_register_slot(0x0D, PCI_CARD_NORMAL,      1, 3, 2, 4);
    pci_register_slot(0x0F, PCI_CARD_NORMAL,      2, 1, 3, 4);
    pci_register_slot(0x11, PCI_CARD_NORMAL,      3, 3, 2, 4);
    pci_register_slot(0x13, PCI_CARD_NORMAL,      4, 1, 2, 3);

    device_add(&sis_85c50x_device);
    device_add(machine_get_ide_device(machine));
    device_add_params(machine_get_kbc_device(machine), (void *) model->kbc_params);
    device_add_params(&w837x7_device, (void *) (W83787F | W837X7_KEY_89));
    device_add(&sst_flash_29ee010_device);

    return ret;
}

/* SiS 5501 */
int
machine_at_torino_init(const machine_t *model)
{
    int ret;

    ret = bios_load_linear_inverted("roms/machines/torino/PER113.ROM",
                                    0x000e0000, 131072, 0);

    if (bios_only || !ret)
        return ret;

    machine_at_common_init(model);

    pci_init(PCI_CONFIG_TYPE_1 | FLAG_TRC_CONTROLS_CPURST);
    pci_register_slot(0x00, PCI_CARD_NORTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x01, PCI_CARD_SOUTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x08, PCI_CARD_VIDEO,       0, 0, 0, 0);
    pci_register_slot(0x03, PCI_CARD_NORMAL,      1, 2, 3, 4);
    pci_register_slot(0x0A, PCI_CARD_NORMAL,      4, 1, 2, 3);
    pci_register_slot(0x0B, PCI_CARD_NORMAL,      3, 4, 1, 2);

    if (gfxcard[0] == VID_INTERNAL)
        device_add(machine_get_vid_device(machine));

    device_add(&sis_550x_85c503_device);
    device_add(machine_get_ide_device(machine));
    device_add_params(machine_get_kbc_device(machine), (void *) model->kbc_params);
    device_add_params(&fdc37c6xx_device, (void *) FDC37C665);
    device_add(&intel_flash_bxt_ami_device);

    return ret;
}

/* UMC 889x */
int
machine_at_pl5600d_init(const machine_t *model)
{
    int ret;

    ret = bios_load_linear("roms/machines/pl5600d/586_B1.140",
                           0x000e0000, 131072, 0);

    if (bios_only || !ret)
        return ret;

    machine_at_common_init(model);

    pci_init(PCI_CONFIG_TYPE_1);
    pci_register_slot(0x00, PCI_CARD_NORTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x12, PCI_CARD_SOUTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x0C, PCI_CARD_NORMAL,      1, 2, 3, 4);
    pci_register_slot(0x0D, PCI_CARD_NORMAL,      4, 1, 2, 3);
    pci_register_slot(0x13, PCI_CARD_VIDEO,       0, 0, 0, 0);

    device_add(&umc_8890_device);
    device_add(&umc_8886af_device);
    device_add(&sst_flash_29ee010_device);
    device_add_params(machine_get_kbc_device(machine), (void *) model->kbc_params);
    device_add_params(&um866x_device, (void *) UM8663AF);

    if (gfxcard[0] == VID_INTERNAL)
        device_add(machine_get_vid_device(machine));

    if (sound_card_current[0] == SOUND_INTERNAL)
        machine_snd = device_add(machine_get_snd_device(machine));

    return ret;
}

int
machine_at_hot539_init(const machine_t *model)
{
    int ret;

    ret = bios_load_linear("roms/machines/hot539/539_R17.ROM",
                           0x000e0000, 131072, 0);

    if (bios_only || !ret)
        return ret;

    machine_at_common_init(model);

    pci_init(PCI_CONFIG_TYPE_1);
    pci_register_slot(0x00, PCI_CARD_NORTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x12, PCI_CARD_SOUTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x0C, PCI_CARD_NORMAL,      1, 2, 3, 4);
    pci_register_slot(0x15, PCI_CARD_NORMAL,      1, 2, 3, 4);
    pci_register_slot(0x0D, PCI_CARD_NORMAL,      2, 3, 4, 1);
    pci_register_slot(0x16, PCI_CARD_NORMAL,      2, 3, 4, 1);
    pci_register_slot(0x0E, PCI_CARD_NORMAL,      3, 4, 1, 2);
    pci_register_slot(0x0F, PCI_CARD_NORMAL,      4, 1, 2, 3);

    device_add(&umc_8890_device);
    device_add(&umc_8886af_device);
    device_add(&sst_flash_29ee010_device);
    device_add_params(machine_get_kbc_device(machine), (void *) model->kbc_params);
    device_add_params(&um866x_device, (void *) UM8663AF);

    return ret;
}

/* VLSI SuperCore */
static const device_config_t bravoms586_config[] = {
    // clang-format off
    {
        .name           = "bios",
        .description    = "BIOS Version",
        .type           = CONFIG_BIOS,
        .default_string = "bravoms586",
        .default_int    = 0,
        .file_filter    = NULL,
        .spinner        = { 0 },
        .selection      = { { 0 } },
        .bios           = {
            {
                .name          = "Award AST BIOS - Revision 1.03 (November 1994)",
                .internal_name = "bravoms586_103",
                .bios_type     = BIOS_NORMAL,
                .files_no      = 1,
                .local         = 0,
                .size          = 131072,
                .files         = { "roms/machines/bravoms586/asttest.bin", "" }
            },
            {
                .name          = "Award AST BIOS - Revision 2.02 (December 1995)",
                .internal_name = "bravoms586",
                .bios_type     = BIOS_NORMAL,
                .files_no      = 1,
                .local         = 0,
                .size          = 131072,
                .files         = { "roms/machines/bravoms586/bravoms586-v202.bin", "" }
            },
            { .files_no = 0 }
        }
    },
    { .name = "", .description = "", .type = CONFIG_END }
    // clang-format on
};

const device_t bravoms586_device = {
    .name          = "AST Bravo MS",
    .internal_name = "bravoms586",
    .flags         = 0,
    .local         = 0,
    .init          = NULL,
    .close         = NULL,
    .reset         = NULL,
    .available     = NULL,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = bravoms586_config
};

int
machine_at_bravoms586_init(const machine_t *model)
{
    int         ret = 0;
    const char *fn;

    /* No ROMs available */
    if (!device_available(model->device))
        return ret;

    device_context(model->device);
    fn  = device_get_bios_file(machine_get_device(machine), device_get_config_bios("bios"), 0);
    ret = bios_load_linear(fn, 0x000e0000, 131072, 0);
    device_context_restore();

    machine_at_common_init(model);

    pci_init(PCI_CONFIG_TYPE_1);
    pci_register_slot(0x00, PCI_CARD_NORTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x01, PCI_CARD_SOUTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x06, PCI_CARD_IDE,         2, 0, 0, 0);
    pci_register_slot(0x08, PCI_CARD_VIDEO,       4, 0, 0, 0);
    pci_register_slot(0x09, PCI_CARD_NORMAL,      1, 2, 3, 4);
    pci_register_slot(0x0A, PCI_CARD_NORMAL,      2, 3, 4, 1);
    pci_register_slot(0x0B, PCI_CARD_NORMAL,      3, 4, 1, 2);
    pci_register_slot(0x0C, PCI_CARD_NORMAL,      4, 1, 2, 3);

    device_add(&vl82c59x_device);
    device_add(&intel_flash_bxt_device);
    device_add_params(machine_get_kbc_device(machine), (void *) model->kbc_params);
    device_add_params(&fdc37c6xx_device, (void *) (FDC37C665 | FDC37C6XX_IDE_SEC));
    device_add(machine_get_ide_device(machine));

    if (gfxcard[0] == VID_INTERNAL)
        device_add(machine_get_vid_device(machine));

    device_add(&ast_readout_device); /* AST custom jumper readout */
    device_add(&ast_nvr_device);     /* AST custom secondary NVR device */

    return ret;
}

static const device_config_t m54si_config[] = {
    // clang-format off
    {
        .name           = "bios",
        .description    = "BIOS Version",
        .type           = CONFIG_BIOS,
        .default_string = "m54si",
        .default_int    = 0,
        .file_filter    = NULL,
        .spinner        = { 0 },
        .selection      = { { 0 } },
        .bios           = {
            {
                .name          = "PhoenixBIOS 4.04 - Revision M54Si-03",
                .internal_name = "m54si",
                .bios_type     = BIOS_NORMAL,
                .files_no      = 1,
                .local         = 0,
                .size          = 131072,
                .files         = { "roms/machines/m54si/M54SI.03", "" }
            },
            {
                .name          = "PhoenixBIOS 4.04 - Revision M54Si-09pm (Micron OEM)",
                .internal_name = "diablo",
                .bios_type     = BIOS_NORMAL,
                .files_no      = 1,
                .local         = 0,
                .size          = 131072,
                .files         = { "roms/machines/m54si/M54si_09.pm", "" }
            },
            { .files_no = 0 }
        }
    },
    { .name = "", .description = "", .type = CONFIG_END }
    // clang-format on
};

const device_t m54si_device = {
    .name          = "Micronics M54Si",
    .internal_name = "m54si",
    .flags         = 0,
    .local         = 0,
    .init          = NULL,
    .close         = NULL,
    .reset         = NULL,
    .available     = NULL,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = m54si_config
};

int
machine_at_m54si_init(const machine_t *model)
{
    int         ret = 0;
    const char *fn;

    /* No ROMs available */
    if (!device_available(model->device))
        return ret;

    device_context(model->device);
    fn  = device_get_bios_file(machine_get_device(machine), device_get_config_bios("bios"), 0);
    ret = bios_load_linear(fn, 0x000e0000, 131072, 0);
    device_context_restore();

    machine_at_common_init(model);

    pci_init(PCI_CONFIG_TYPE_1);
    pci_register_slot(0x00, PCI_CARD_NORTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x01, PCI_CARD_SOUTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x0D, PCI_CARD_IDE, 0, 0, 0, 0); /* Onboard device */
    pci_register_slot(0x10, PCI_CARD_NORMAL, 1, 2, 3, 4);
    pci_register_slot(0x11, PCI_CARD_NORMAL, 2, 3, 4, 1);
    pci_register_slot(0x12, PCI_CARD_NORMAL, 3, 4, 1, 2);

    /* Slots are a guess since this BIOS won't work with pcireg */
    device_add(&vl82c59x_device);
    device_add(&intel_flash_bxt_device);
    device_add_params(machine_get_kbc_device(machine), (void *) model->kbc_params);
    device_add_params(&fdc37c6xx_device, (void *) (FDC37C665 | FDC37C6XX_IDE_SEC));
    device_add(machine_get_ide_device(machine));

    return ret;
}

int
machine_at_pb600_init(const machine_t *model)
{
    int ret;

    ret = bios_load_linear("roms/machines/pb600/BIOS.ROM",
                           0x000e0000, 131072, 0);

    if (bios_only || !ret)
        return ret;

    machine_at_common_init(model);

    pci_init(PCI_CONFIG_TYPE_1);
    pci_register_slot(0x00, PCI_CARD_NORTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x06, PCI_CARD_SOUTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x0A, PCI_CARD_VIDEO, 4, 0, 0, 0);
    pci_register_slot(0x0D, PCI_CARD_IDE, 4, 0, 0, 0);
    pci_register_slot(0x0B, PCI_CARD_NORMAL, 3, 4, 1, 2);
    pci_register_slot(0x11, PCI_CARD_NORMAL, 1, 2, 3, 4);
    pci_register_slot(0x13, PCI_CARD_NORMAL, 2, 3, 4, 1);

    device_add(&vl82c59x_device);
    device_add(&intel_flash_bxt_device);
    device_add_params(machine_get_kbc_device(machine), (void *) model->kbc_params);
    device_add_params(&fdc37c6xx_device, (void *) FDC37C665);
    device_add(&phoenix_486_jumper_pci_pb600_device);
    device_add(machine_get_ide_device(machine));

    if (gfxcard[0] == VID_INTERNAL)
        device_add(machine_get_vid_device(machine));

    return ret;
}

/* VLSI Wildcat */
int
machine_at_globalyst620_init(const machine_t *model)
{
    int ret;

    ret = bios_load_linear("roms/machines/globalyst620/p107.bin",
                           0x000e0000, 131072, 0);

    if (bios_only || !ret)
        return ret;

    machine_at_common_init(model);

    pci_init(PCI_CONFIG_TYPE_1);
    pci_register_slot(0x00, PCI_CARD_NORTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x01, PCI_CARD_SOUTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x0F, PCI_CARD_VIDEO, 0, 0, 0, 0); /* Onboard device */
    pci_register_slot(0x10, PCI_CARD_IDE, 0, 0, 0, 0); /* Onboard device */
    pci_register_slot(0x11, PCI_CARD_NORMAL, 1, 2, 3, 4); /* Slot 04 */
    pci_register_slot(0x12, PCI_CARD_NORMAL, 2, 3, 4, 1); /* Slot 05 */
    pci_register_slot(0x13, PCI_CARD_NORMAL, 3, 4, 1, 2); /* Slot 06 */

    device_add(&vl82c59x_wildcat_device);
    device_add(&intel_flash_bxt_device);
    device_add_params(machine_get_kbc_device(machine), (void *) model->kbc_params);
    device_add(machine_get_ide_device(machine));
    device_add_params(&fdc37c6xx_device, (void *) (FDC37C665 | FDC37C6XX_IDE_SEC));

    if (gfxcard[0] == VID_INTERNAL)
        device_add(machine_get_vid_device(machine));

    return ret;
}

int
machine_at_g586vpmc_init(const machine_t *model)
{
    int ret;

    ret = bios_load_linear("roms/machines/g586vpmc/Vpm_c3.bin",
                           0x000e0000, 131072, 0);

    if (bios_only || !ret)
        return ret;

    machine_at_common_init(model);

    pci_init(PCI_CONFIG_TYPE_1);
    pci_register_slot(0x00, PCI_CARD_NORTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x01, PCI_CARD_SOUTHBRIDGE, 0, 0, 0, 0);
    pci_register_slot(0x02, PCI_CARD_NORMAL, 1, 2, 3, 4);
    pci_register_slot(0x04, PCI_CARD_NORMAL, 2, 3, 4, 1);
    pci_register_slot(0x06, PCI_CARD_NORMAL, 3, 4, 1, 2);
    pci_register_slot(0x08, PCI_CARD_NORMAL, 4, 1, 2, 3);
    pci_register_slot(0x0A, PCI_CARD_IDE, 0, 0, 0, 0);

    device_add(&vl82c59x_wildcat_device);
    device_add(&sst_flash_29ee010_device);
    device_add_params(machine_get_kbc_device(machine), (void *) model->kbc_params);
    device_add_params(&pc873xx_device, (void *) (PC87332 | PCX730X_398));
    device_add(machine_get_ide_device(machine));
    return ret;
}
