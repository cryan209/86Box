/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          Implementation of the Compaq ProSignia 300 and 500, which share
 *          the E15 BIOS.
 *
 * Authors: Cryan209
 *
 *          Copyright 2026 Cryan209.
 */
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <wchar.h>
#include <86box/86box.h>
#include "cpu.h"
#include <86box/timer.h>
#include <86box/io.h>
#include <86box/device.h>
#include <86box/mem.h>
#include <86box/rom.h>
#include <86box/pci.h>
#include <86box/pic.h>
#include <86box/pit.h>
#include <86box/pit_fast.h>
#include <86box/nmi.h>
#include <86box/dma.h>
#include <86box/chipset.h>
#include <86box/eisa.h>
#include <86box/fdd.h>
#include <86box/fdc.h>
#include <86box/keyboard.h>
#include <86box/nvr.h>
#include <86box/scsi.h>
#include <86box/scsi_ncr53c8xx.h>
#include <86box/sio.h>
#include <86box/video.h>
#include <86box/network.h>
#include <86box/machine.h>
#include <86box/plat_unused.h>

/* The saved files belong to one model, so that changing between the two does
   not hand one the other's EISA configuration. */
static FILE *
cpq_e15_fopen(const char *what, char *mode)
{
    char fn[64];
    snprintf(fn, sizeof(fn), "%s-%s.nvr", machine_get_internal_name(), what);
    return nvr_fopen(fn, mode);
}

/* Indexed management port. Only the status, the register file and the
   EEPROM behind it are implemented. */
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
        /* EEPROM access: E2 is the word index, E3 and E4 the high and low
           bytes. E1 = 5 writes the word, E1 = 6 reads it. */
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
cpq_e15_cm_close(UNUSED(void *priv))
{
    FILE *fp = cpq_e15_fopen("eeprom", "wb");
    if (fp) {
        fwrite(cpq_e15_cm_eeprom, 1, sizeof(cpq_e15_cm_eeprom), fp);
        fclose(fp);
    }
}

static void *
cpq_e15_cm_init(UNUSED(const device_t *info))
{
    cpq_e15_cm_idx = cpq_e15_cm_ready = cpq_e15_cm_reply = 0;
    memset(cpq_e15_cm_regs, 0, sizeof(cpq_e15_cm_regs));
    memset(cpq_e15_cm_eeprom, 0xff, sizeof(cpq_e15_cm_eeprom));
    FILE *fp = cpq_e15_fopen("eeprom", "rb");
    if (fp) {
        if (fread(cpq_e15_cm_eeprom, 1, sizeof(cpq_e15_cm_eeprom), fp) != sizeof(cpq_e15_cm_eeprom))
            memset(cpq_e15_cm_eeprom, 0xff, sizeof(cpq_e15_cm_eeprom));
        fclose(fp);
    }
    io_sethandler(0xc50, 2, cpq_e15_cm_read, NULL, NULL,
                  cpq_e15_cm_write, NULL, NULL, NULL);
    return cpq_e15_cm_eeprom;
}

static const device_t cpq_e15_cm_device = {
    .name          = "Compaq management port",
    .internal_name = "cpq_e15_cm",
    .init          = cpq_e15_cm_init,
    .close         = cpq_e15_cm_close
};

static uint8_t
cpq_e15_eisa_id(uint16_t port, void *priv)
{
    (void) priv;
    return eisa_slot_id(0, port & 3);
}

/* Board registers. C94 selects a bank and C98 to C9B are its registers.
   Banks 0 and 1 route the serial ports, bank 2 the parallel port and bank
   3 their interrupt trigger modes; the rest are only stored. C7B and DC7B
   are separate latches. */
static uint8_t  cpq_e15_bank, cpq_e15_bank_regs[256][7], cpq_e15_c7b, cpq_e15_dc7b;
static void    *cpq_e15_sio, *cpq_e15_kbc;
static uint8_t  cpq_e15_c6d;
static uint16_t cpq_e15_uart_base[2];
static uint8_t  cpq_e15_uart_irq[2], cpq_e15_uart_enabled[2];
static uint8_t  cpq_e15_lpt_irq = 0xff, cpq_e15_lpt_dma = 0xff;
static uint16_t cpq_e15_lpt_base;

/* PCI interrupt steering, index C00 and data C01. The slot wiring comes
   from the BIOS's table at F000:C95E, which counts links from 0 where the
   PCI core counts from 1. What C02 does is not known. */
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

/* Bank 3 C9B bits 0 to 3 make IRQ 4, 3, 5 and 7 level-triggered. Only the
   interrupts the onboard ports use are changed. */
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

/* Banks 0 and 1 hold the address and interrupt of each serial port. POST
   clears C9B bit 0 to look for another UART at the same address. */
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

/* Bank 2 selects 378h or 278h and IRQ 7 or 5; C9B bit 0 enables the port.
   The setup utility uses 0 for both DMA 0 and no DMA; it is taken as no
   DMA here. */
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

/* C6D disconnects the mouse interrupt from IRQ 12. The mouse data itself
   still gets through. */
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
    /* The power-on value is not known. Leave IRQ 12 connected until the BIOS
       writes it. */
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

/* EISA extended NMI: software (0462h) and fail-safe timer. A bus timeout
   never happens here. */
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

/* Automatic Server Recovery: an 8254-style counter at CD8/CDB that resets
   the machine when the system stops reloading it. CDC bit 0 tells the BIOS
   that ASR caused the reset; writing 04h there selects an NMI instead, for
   the NT crash dump. The NT driver counts 50625 ticks in 30 minutes, which
   is 28.125 Hz (1.8432 MHz / 65536). */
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
        cpq_asr_nmi_cause = 8;
        nmi               = 1;
        nmi_auto_clear    = 1;
        return;
    }
    /* Keep the cause across the reset for the BIOS to read. */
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
        /* Bit 2 selects the NMI, bit 3 alone the reset. Bit 3 also clears
           the NMI cause and bit 0 the reset cause. */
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
        /* The BIOS starts the timer in binary mode 4 only, and stops it
           with a 19h command. */
        if (cpq_asr_mode == 4 && !cpq_asr_bcd) {
            cpq_asr_start   = tsc;
            cpq_asr_running = cpq_asr_loaded = 1;
            timer_on_auto(&cpq_asr_timer, (cpq_asr_reload ? cpq_asr_reload : 65536) * CPQ_ASR_TICK_US);
        }
    }
}

/* Bit 7 reads 0 after a hardware reset until the BIOS writes the port.
   The BIOS checks it before logging an ASR timeout. */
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

/* EISA configuration RAM: 256 pages of 32 bytes at 0800h, selected by
   0820h. */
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
    FILE *fp = cpq_e15_fopen("eisa", "wb");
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
    FILE *fp       = cpq_e15_fopen("eisa", "rb");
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

/* True for the ProSignia 300 and 500, for the shared chips they wire up in
   their own way. */
int
machine_is_cpq_e15(void)
{
    return (machines[machine].init == machine_at_prosignia300_init) || (machines[machine].init == machine_at_prosignia500_init);
}

static int
cpq_e15_init(const machine_t *model, uint16_t board_id)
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
    eisa_make_id(id, "CPQ", board_id, 0);
    eisa_set_board_id(id);
    io_sethandler(0xc80, 4, cpq_e15_eisa_id, NULL, NULL, NULL, NULL, NULL, NULL);

    device_add(&i430nx_device);
    device_add(&sio_zb_device);
    /* The SIO device does not provide the EISA extended DMA registers. */
    dma_eisa_init();
    cpq_e15_pirq_install();
    if (scsi_card_current[0] == SCSI_CARD_INTERNAL)
        device_add(machine_get_scsi_device(machine));

    cpq_e15_kbc = device_add_params(machine_get_kbc_device(machine), (void *) model->kbc_params);
    device_add(&integrated_cpu_lapic_device);
    cpq_e15_sio = device_add_params(&fdc37c6xx_device, (void *) FDC37C665);
    device_add(&cpq_e15_nvram_device);
    cpq_e15_boardinstall();
    device_add(&cpq_e15_cm_device);
    cpq_e15_nmi_install();
    cpq_asr_install();

    if (gfxcard[0] == VID_INTERNAL)
        device_add(machine_get_vid_device(machine));
    if (net_cards_conf[0].device_num == NET_INTERNAL)
        device_add(machine_get_net_device(machine));

    return ret;
}

int
machine_at_prosignia300_init(const machine_t *model)
{
    return cpq_e15_init(model, 0x0541);
}

int
machine_at_prosignia500_init(const machine_t *model)
{
    return cpq_e15_init(model, 0x0531);
}
