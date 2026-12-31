/*
 * 86Box    A hypervisor and IBM PC system emulator that specializes in
 *          running old operating systems and software designed for IBM
 *          PC systems and compatibles from 1981 through fairly recent
 *          system designs based on the PCI bus.
 *
 *          This file is part of the 86Box distribution.
 *
 *          Implementation of the Compaq ProSignia 300 and 500, which share
 *          the E15 BIOS, and of the ProSignia VS, a 486 server with the E11
 *          BIOS and some of the same board logic.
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

/* Automatic Server Recovery: an 8254-style counter at CD8/CDB (C58/C5B on
   the ProSignia VS) that resets the machine when the system stops
   reloading it. CDC bit 0 tells the BIOS that ASR caused the reset;
   writing 04h there selects an NMI instead, for the NT crash dump. The NT
   driver counts 50625 ticks in 30 minutes, which is 28.125 Hz (1.8432 MHz
   / 65536). */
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
    port &= 7;
    if (port == 4)
        return cpq_asr_cdc | cpq_asr_reset_cause | cpq_asr_nmi_cause;
    if (port != 0)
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
    port &= 7;
    if (port == 4) {
        /* Bit 2 selects the NMI, bit 3 alone the reset. Bit 3 also clears
           the NMI cause and bit 0 the reset cause. */
        cpq_asr_cdc = (val & 4) ? 4 : (val & 8);
        if (val & 1)
            cpq_asr_reset_cause = 0;
        if (val & 8)
            cpq_asr_nmi_cause = 0;
        return;
    }
    if (port == 3) {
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
    } else if (port == 0 && cpq_asr_access) {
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
cpq_asr_install(uint16_t base)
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
    io_sethandler(base, 1, cpq_asr_read, NULL, NULL, cpq_asr_write, NULL, NULL, NULL);
    io_sethandler(base + 3, 1, NULL, NULL, NULL, cpq_asr_write, NULL, NULL, NULL);
    io_sethandler(base + 4, 1, cpq_asr_read, NULL, NULL, cpq_asr_write, NULL, NULL, NULL);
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
    cpq_asr_install(0xcd8);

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

/* The ProSignia VS (E11 BIOS). What follows comes from its BIOS and Compaq's
   setup files, not from chip documentation.

   Memory controller: a table maps the first eight 128 KB pages, then each
   1 MB up to 128 MB, to 128 KB blocks of a memory bank. While C62 bit 1 is
   set, a memory write stores C60 in the entry of the page written; with
   address bit 2 or 8 set it only selects the entry to read back from C60. */
#define CPQ_VS_PAGES       135
#define CPQ_VS_LOW_PAGES   8
#define CPQ_VS_BLOCK       0x007f
#define CPQ_VS_WPROTECT    0x0080
#define CPQ_VS_BANK(e)     (((e) >> 8) & 0x0f)
#define CPQ_VS_UNMAPPED    0x2000
#define CPQ_VS_UNCACHED    0x8000
#define CPQ_VS_CACHE_SIZE  0x40000
#define CPQ_VS_CACHE_LINES (CPQ_VS_CACHE_SIZE >> 4)

static uint16_t      cpq_vs_table[CPQ_VS_PAGES], cpq_vs_entry, cpq_vs_mem_end;
static uint8_t       cpq_vs_table_ctrl, cpq_vs_shadow, cpq_vs_cache_ctrl;
static uint32_t      cpq_vs_page, cpq_vs_bank_base[16], cpq_vs_bank_size[16];
static mem_mapping_t cpq_vs_mapping[CPQ_VS_PAGES], cpq_vs_table_mapping, cpq_vs_ctrl_mapping;

/* The BIOS tests the cache by mapping memory twice, cached and not, and
   expects stale data on the cached side. Only while such a double mapping
   exists do cached reads go through this write-through cache. */
static uint8_t  cpq_vs_cache_active, cpq_vs_cache[CPQ_VS_CACHE_SIZE];
static uint32_t cpq_vs_cache_tag[CPQ_VS_CACHE_LINES];

/* Board registers C00 to CFF, and the optional 256 KB cache module. */
static uint8_t cpq_vs_regs[256], cpq_vs_cache_fitted;

static uint8_t cpq_vs_rom_ctrl, cpq_vs_rom_high[0x8000];

static uint32_t
cpq_vs_page_index(uint32_t addr)
{
    addr &= 0x07ffffff;
    return (addr < 0x100000) ? (addr >> 17) : ((addr >> 20) + CPQ_VS_LOW_PAGES - 1);
}

static uint32_t
cpq_vs_page_base(uint32_t page)
{
    return (page < CPQ_VS_LOW_PAGES) ? (page << 17) : ((page - CPQ_VS_LOW_PAGES + 1) << 20);
}

static uint32_t
cpq_vs_page_size(uint32_t page)
{
    return (page < CPQ_VS_LOW_PAGES) ? 0x20000 : 0x100000;
}

static uint8_t *
cpq_vs_ram(uint32_t addr)
{
    const uint32_t page   = cpq_vs_page_index(addr);
    const uint16_t entry  = cpq_vs_table[page];
    const uint8_t  bank   = CPQ_VS_BANK(entry);
    const uint32_t mask   = cpq_vs_page_size(page) - 1;
    const uint32_t offset = (((uint32_t) (entry & CPQ_VS_BLOCK) << 17) & ~mask) | (addr & mask);

    return &ram[cpq_vs_bank_base[bank] + (offset & (cpq_vs_bank_size[bank] - 1))];
}

static void
cpq_vs_cache_flush(void)
{
    memset(cpq_vs_cache_tag, 0, sizeof(cpq_vs_cache_tag));
}

/* A tag is the address of the line with bit 0 set. */
static int
cpq_vs_cache_hit(uint32_t addr)
{
    return cpq_vs_cache_tag[(addr >> 4) & (CPQ_VS_CACHE_LINES - 1)] == ((addr & ~0x0f) | 1);
}

/* Where a read of len bytes comes from. */
static uint8_t *
cpq_vs_read_ptr(uint32_t addr, uint32_t len)
{
    uint8_t       *ptr  = cpq_vs_ram(addr);
    const uint32_t line = (addr >> 4) & (CPQ_VS_CACHE_LINES - 1);

    if (!cpq_vs_cache_active) {
        addreadlookup_remapped(mem_logical_addr, addr, (uint32_t) (ptr - ram));
        return ptr;
    }

    if ((((addr & 0x0f) + len) > 16) || (addr < 0x100000) || (cpq_vs_table[cpq_vs_page_index(addr)] & CPQ_VS_UNCACHED))
        return ptr;

    if (!cpq_vs_cache_hit(addr)) {
        memcpy(&cpq_vs_cache[line << 4], cpq_vs_ram(addr & ~0x0f), 16);
        cpq_vs_cache_tag[line] = (addr & ~0x0f) | 1;
    }

    return &cpq_vs_cache[addr & (CPQ_VS_CACHE_SIZE - 1)];
}

/* Whether a write reaches the RAM. */
static int
cpq_vs_write_start(uint32_t addr, uint32_t val, uint32_t len)
{
    const uint16_t entry = cpq_vs_table[cpq_vs_page_index(addr)];

    /* The shadowed ROM at E0000h has its own write protection. */
    if ((addr >> 17) == 7) {
        if (!(cpq_vs_shadow & 2))
            return 0;
    } else if (entry & CPQ_VS_WPROTECT)
        return 0;

    /* Only RAM stored at its own address gets a write lookup entry: when code
       is compiled, mem_flush_write_page() takes any entry for ram[addr] to be
       the page at addr. The first 640 KB are not stored there. */
    if (!cpq_vs_cache_active) {
        if (cpq_vs_ram(addr) == &ram[addr])
            addwritelookup(mem_logical_addr, addr);
    } else if (!(entry & CPQ_VS_UNCACHED) && cpq_vs_cache_hit(addr))
        memcpy(&cpq_vs_cache[addr & (CPQ_VS_CACHE_SIZE - 1)], &val, len);

    return 1;
}

static uint8_t
cpq_vs_mem_readb(uint32_t addr, UNUSED(void *priv))
{
    return *cpq_vs_read_ptr(addr, 1);
}

static uint16_t
cpq_vs_mem_readw(uint32_t addr, UNUSED(void *priv))
{
    return *(uint16_t *) cpq_vs_read_ptr(addr, 2);
}

static uint32_t
cpq_vs_mem_readl(uint32_t addr, UNUSED(void *priv))
{
    return *(uint32_t *) cpq_vs_read_ptr(addr, 4);
}

static void
cpq_vs_mem_writeb(uint32_t addr, uint8_t val, UNUSED(void *priv))
{
    if (cpq_vs_write_start(addr, val, 1))
        mem_write_ramb_page(addr, val, &pages[addr >> 12]);
}

static void
cpq_vs_mem_writew(uint32_t addr, uint16_t val, UNUSED(void *priv))
{
    if (cpq_vs_write_start(addr, val, 2))
        mem_write_ramw_page(addr, val, &pages[addr >> 12]);
}

static void
cpq_vs_mem_writel(uint32_t addr, uint32_t val, UNUSED(void *priv))
{
    if (cpq_vs_write_start(addr, val, 4))
        mem_write_raml_page(addr, val, &pages[addr >> 12]);
}

static void
cpq_vs_map_page(uint32_t page)
{
    const uint16_t entry  = cpq_vs_table[page];
    const uint32_t base   = cpq_vs_page_base(page);
    const uint32_t size   = cpq_vs_page_size(page);
    const uint32_t blocks = cpq_vs_mem_end & 0x03ff;
    const uint32_t end    = ((blocks == 0x03ff) ? 0x0400 : blocks) << 17;
    const int      mapped = !(entry & CPQ_VS_UNMAPPED) && cpq_vs_bank_size[CPQ_VS_BANK(entry)];
    uint32_t       state  = mapped ? (MEM_READ_INTERNAL | MEM_WRITE_INTERNAL) : (MEM_READ_EXTANY | MEM_WRITE_EXTANY);
    uint32_t       used   = size;

    if (mapped) {
        mem_mapping_set_exec(&cpq_vs_mapping[page], cpq_vs_ram(base));
        mem_mapping_enable(&cpq_vs_mapping[page]);
    } else
        mem_mapping_disable(&cpq_vs_mapping[page]);

    /* Read the ROM at E0000h, but write the RAM under it. */
    if ((page == 7) && mapped && (cpq_vs_shadow & 1))
        state = MEM_READ_EXTANY | MEM_WRITE_INTERNAL;

    /* Extended memory ends where C48 says. 3FFh is taken as no limit: the BIOS
       writes it before sizing the memory and leaves it there for 128 MB. */
    if (page >= CPQ_VS_LOW_PAGES)
        used = (end <= base) ? 0 : MIN(end - base, size);
    if (used > 0)
        mem_set_mem_state(base, used, state);
    if (used < size)
        mem_set_mem_state(base + used, size - used, MEM_READ_EXTANY | MEM_WRITE_EXTANY);

    flushmmucache_nopc();
}

/* Have the recompiler follow writes to the RAM now behind a page. */
static void
cpq_vs_track_page(uint32_t page)
{
    const uint16_t entry  = cpq_vs_table[page];
    const uint32_t base   = cpq_vs_page_base(page);
    const int      mapped = !(entry & CPQ_VS_UNMAPPED) && cpq_vs_bank_size[CPQ_VS_BANK(entry)];

    mem_set_ram_alias(base, mapped ? (uint32_t) (cpq_vs_ram(base) - ram) : 0, cpq_vs_page_size(page), mapped);
}

static void
cpq_vs_cache_find_alias(void)
{
    const uint8_t old = cpq_vs_cache_active;

    cpq_vs_cache_active = 0;
    for (uint32_t i = CPQ_VS_LOW_PAGES; (i < CPQ_VS_PAGES) && !cpq_vs_cache_active; i++) {
        if (cpq_vs_table[i] & CPQ_VS_UNMAPPED)
            continue;
        for (uint32_t j = i + 1; j < CPQ_VS_PAGES; j++) {
            /* The same memory, with only one of the two cached. */
            if (((cpq_vs_table[i] ^ cpq_vs_table[j]) & 0xaf7f) == CPQ_VS_UNCACHED) {
                cpq_vs_cache_active = 1;
                break;
            }
        }
    }

    if (cpq_vs_cache_active && !old)
        cpq_vs_cache_flush();
}

static void
cpq_vs_table_write(uint32_t addr)
{
    cpq_vs_page = cpq_vs_page_index(addr);
    if (!(addr & 0x104) && (cpq_vs_table[cpq_vs_page] != cpq_vs_entry)) {
        cpq_vs_table[cpq_vs_page] = cpq_vs_entry;
        cpq_vs_map_page(cpq_vs_page);
        cpq_vs_track_page(cpq_vs_page);
        cpq_vs_cache_find_alias();
    }
}

static void
cpq_vs_table_writeb(uint32_t addr, UNUSED(uint8_t val), UNUSED(void *priv))
{
    cpq_vs_table_write(addr);
}

static void
cpq_vs_table_writew(uint32_t addr, UNUSED(uint16_t val), UNUSED(void *priv))
{
    cpq_vs_table_write(addr);
}

static void
cpq_vs_table_writel(uint32_t addr, UNUSED(uint32_t val), UNUSED(void *priv))
{
    cpq_vs_table_write(addr);
}

/* C48 and C49 hold the end of memory in 128 KB units, C60 and C61 a table
   entry, and C62 bit 1 opens the table for writing. */
static uint8_t
cpq_vs_mem_ctrl_read(uint16_t port, UNUSED(void *priv))
{
    switch (port) {
        case 0xc48:
            return cpq_vs_mem_end & 0xff;
        case 0xc49:
            return cpq_vs_mem_end >> 8;
        case 0xc60:
            return cpq_vs_table[cpq_vs_page] & 0xff;
        case 0xc61:
            return cpq_vs_table[cpq_vs_page] >> 8;
        case 0xc62:
            return cpq_vs_table_ctrl;
        default:
            return 0xff;
    }
}

static void
cpq_vs_mem_ctrl_write(uint16_t port, uint8_t val, UNUSED(void *priv))
{
    switch (port) {
        case 0xc48:
        case 0xc49:
            if (port & 1)
                cpq_vs_mem_end = (cpq_vs_mem_end & 0x00ff) | (val << 8);
            else
                cpq_vs_mem_end = (cpq_vs_mem_end & 0xff00) | val;
            for (uint32_t i = CPQ_VS_LOW_PAGES; i < CPQ_VS_PAGES; i++)
                cpq_vs_map_page(i);
            break;
        case 0xc60:
            cpq_vs_entry = (cpq_vs_entry & 0xff00) | val;
            break;
        case 0xc61:
            cpq_vs_entry = (cpq_vs_entry & 0x00ff) | (val << 8);
            break;
        case 0xc62:
            if ((val ^ cpq_vs_table_ctrl) & 2) {
                if (val & 2)
                    mem_mapping_enable(&cpq_vs_table_mapping);
                else
                    mem_mapping_disable(&cpq_vs_table_mapping);
                flushmmucache_nopc();
            }
            cpq_vs_table_ctrl = val;
            break;
        default:
            break;
    }
}

static void
cpq_vs_cache_update(void)
{
    /* This only sets the timing, and only while the CPU's own cache is off. */
    cpu_cache_ext_enabled = cpq_vs_cache_fitted && (cpq_vs_cache_ctrl & 0x40);
    cpu_update_waitstates();
}

/* 80C00000 bits 0 and 1 show the ROM at E0000h and allow writes to the RAM
   under it. 80C00002 bit 6 turns the cache module on, as on the Deskpro 386;
   INT 16h function F4h reads and changes it. */
static uint8_t
cpq_vs_ctrl_readb(uint32_t addr, UNUSED(void *priv))
{
    switch (addr & 0x0fff) {
        case 0x0000:
            return cpq_vs_shadow;
        case 0x0002:
            return cpq_vs_cache_ctrl;
        default:
            return 0x00;
    }
}

static void
cpq_vs_ctrl_writeb(uint32_t addr, uint8_t val, UNUSED(void *priv))
{
    uint8_t changed;

    switch (addr & 0x0fff) {
        case 0x0000:
            changed       = val ^ cpq_vs_shadow;
            cpq_vs_shadow = val;
            if (changed & 3) {
                cpq_vs_map_page(7);
                mem_invalidate_range(0xe0000, 0xfffff);
            }
            break;
        case 0x0002:
            cpq_vs_cache_ctrl = val;
            cpq_vs_cache_update();
            break;
        default:
            break;
    }
}

static void
cpq_vs_ctrl_writew(uint32_t addr, uint16_t val, void *priv)
{
    cpq_vs_ctrl_writeb(addr, val & 0xff, priv);
}

static void
cpq_vs_ctrl_writel(uint32_t addr, uint32_t val, void *priv)
{
    cpq_vs_ctrl_writeb(addr, val & 0xff, priv);
}

static void
cpq_vs_mem_install(void)
{
    uint32_t left = mem_size >> 10;
    uint32_t base = 0;

    /* Banks 15 and 14 are the 8 MB on the board, which the BIOS takes for
       4 MB each. The memory modules start at bank 13. */
    memset(cpq_vs_bank_size, 0, sizeof(cpq_vs_bank_size));
    for (int bank = 15; (bank >= 6) && (left > 0); bank--) {
        uint32_t mb = (bank >= 14) ? 4 : 16;
        while (mb > left)
            mb >>= 1;
        cpq_vs_bank_base[bank] = base;
        cpq_vs_bank_size[bank] = mb << 20;
        base += mb << 20;
        left -= mb;
    }

    cpq_vs_entry        = 0x0000;
    cpq_vs_page         = 0;
    cpq_vs_mem_end      = 0xffff;
    cpq_vs_table_ctrl   = 0x00;
    cpq_vs_shadow       = 0xff;
    cpq_vs_cache_ctrl   = 0x00;
    cpq_vs_cache_active = 0;
    cpq_vs_cache_flush();

    mem_mapping_disable(&ram_low_mapping);
    mem_mapping_disable(&ram_mid_mapping);
    mem_mapping_disable(&ram_high_mapping);

    for (uint32_t i = 0; i < CPQ_VS_PAGES; i++) {
        /* 640 KB from the first bank. */
        cpq_vs_table[i] = (i < 5) ? (0x0f00 | i) : (CPQ_VS_UNCACHED | CPQ_VS_UNMAPPED);
        mem_mapping_add(&cpq_vs_mapping[i], cpq_vs_page_base(i), cpq_vs_page_size(i),
                        cpq_vs_mem_readb, cpq_vs_mem_readw, cpq_vs_mem_readl,
                        cpq_vs_mem_writeb, cpq_vs_mem_writew, cpq_vs_mem_writel,
                        ram, MEM_MAPPING_INTERNAL, NULL);
        mem_mapping_disable(&cpq_vs_mapping[i]);
    }
    mem_mapping_add(&cpq_vs_table_mapping, 0x00000000, 0x08000000,
                    NULL, NULL, NULL,
                    cpq_vs_table_writeb, cpq_vs_table_writew, cpq_vs_table_writel,
                    NULL, 0, NULL);
    mem_mapping_disable(&cpq_vs_table_mapping);
    mem_mapping_add(&cpq_vs_ctrl_mapping, 0x80c00000, 0x1000,
                    cpq_vs_ctrl_readb, NULL, NULL,
                    cpq_vs_ctrl_writeb, cpq_vs_ctrl_writew, cpq_vs_ctrl_writel,
                    NULL, MEM_MAPPING_INTERNAL, NULL);
    mem_set_mem_state(0x80c00000, 0x1000, MEM_READ_INTERNAL | MEM_WRITE_INTERNAL);

    for (uint32_t i = 0; i < CPQ_VS_PAGES; i++) {
        cpq_vs_map_page(i);
        cpq_vs_track_page(i);
    }

    io_sethandler(0xc48, 2, cpq_vs_mem_ctrl_read, NULL, NULL, cpq_vs_mem_ctrl_write, NULL, NULL, NULL);
    io_sethandler(0xc60, 3, cpq_vs_mem_ctrl_read, NULL, NULL, cpq_vs_mem_ctrl_write, NULL, NULL, NULL);
}

/* C63 bits 0 and 1 identify the cache module (1 = fitted, 0 = none). C6A
   controls the cache. The others are only stored; the BIOS sets C64 bit 1
   to tell a warm restart from power on. */
static uint8_t
cpq_vs_board_read(uint16_t port, UNUSED(void *priv))
{
    if (port == 0xc63)
        return cpq_vs_cache_fitted;

    return cpq_vs_regs[port & 0xff];
}

static void
cpq_vs_board_write(uint16_t port, uint8_t val, UNUSED(void *priv))
{
    cpq_vs_regs[port & 0xff] = val;

    if (port == 0xc6a) {
        if (val & 0x10)
            cpq_vs_cache_flush();
        /* POST ends by setting bit 2 if the cache passed its test and was on
           before the restart, so this is taken to turn it on again. */
        if (val & 0x04) {
            cpq_vs_cache_ctrl |= 0x40;
            cpq_vs_cache_update();
        }
    }
}

/* DCA4 bit 1 clear shows the second 32 KB of the ROM at F8000h. */
static uint8_t
cpq_vs_rom_read(UNUSED(uint16_t port), UNUSED(void *priv))
{
    return cpq_vs_rom_ctrl;
}

static void
cpq_vs_rom_write(UNUSED(uint16_t port), uint8_t val, UNUSED(void *priv))
{
    if ((val ^ cpq_vs_rom_ctrl) & 2) {
        memcpy(&rom[0x18000], (val & 2) ? cpq_vs_rom_high : &rom[0x8000], sizeof(cpq_vs_rom_high));
        mem_invalidate_range(0xf8000, 0xfffff);
        flushmmucache_nopc();
    }
    cpq_vs_rom_ctrl = val;
}

static void
cpq_vs_board_install(void)
{
    static const uint8_t regs[] = { 0x63, 0x64, 0x67, 0x6a, 0x6f, 0x70 };

    memset(cpq_vs_regs, 0, sizeof(cpq_vs_regs));
    for (uint8_t i = 0; i < sizeof(regs); i++)
        io_sethandler(0xc00 | regs[i], 1, cpq_vs_board_read, NULL, NULL, cpq_vs_board_write, NULL, NULL, NULL);

    cpq_vs_rom_ctrl = 0xff;
    memcpy(cpq_vs_rom_high, &rom[0x18000], sizeof(cpq_vs_rom_high));
    io_sethandler(0xdca4, 1, cpq_vs_rom_read, NULL, NULL, cpq_vs_rom_write, NULL, NULL, NULL);
}

static const device_config_t prosigniavs_config[] = {
    // clang-format off
    {
        .name           = "cache",
        .description    = "256 KB cache module",
        .type           = CONFIG_BINARY,
        .default_string = NULL,
        .default_int    = 0,
        .file_filter    = NULL,
        .spinner        = { 0 },
        .selection      = { { 0 } },
        .bios           = { { 0 } }
    },
    { .name = "", .description = "", .type = CONFIG_END }
    // clang-format on
};

const device_t prosigniavs_device = {
    .name          = "Compaq ProSignia VS",
    .internal_name = "prosigniavs",
    .flags         = 0,
    .local         = 0,
    .init          = NULL,
    .close         = NULL,
    .reset         = NULL,
    .available     = NULL,
    .speed_changed = NULL,
    .force_redraw  = NULL,
    .config        = prosigniavs_config
};

int
machine_at_prosigniavs_init(const machine_t *model)
{
    int ret = bios_load_linear("roms/machines/prosigniavs/CPQ07X10.BIN",
                               0x000e0000, 131072, 0);
    if (bios_only || !ret)
        return ret;

    device_context(model->device);
    cpq_vs_cache_fitted = !!device_get_config_int("cache");
    device_context_restore();

    machine_at_common_init(model);
    /* Slots 1 to 5, and the onboard SCSI as slot 8. */
    eisa_init(8);
    uint8_t id[4];
    /* 0701 is the board with Ethernet, 0711 the one without. */
    eisa_make_id(id, "CPQ", 0x0701, 0);
    eisa_set_board_id(id);
    io_sethandler(0xc80, 4, cpq_e15_eisa_id, NULL, NULL, NULL, NULL, NULL, NULL);

    cpq_vs_mem_install();
    cpq_vs_board_install();

    /* The EISA parts of the DMA and interrupt controllers, which the
       ProSignia 300 gets from its Intel bridge. The BIOS programs them. */
    dma_set_params(1, 0xffffffff);
    dma_ext_mode_init();
    dma_high_page_init();
    dma_eisa_init();
    pic_elcr_set_enabled(1);
    pic_elcr_io_handler(1);

    if (scsi_card_current[0] == SCSI_CARD_INTERNAL)
        device_add(machine_get_scsi_device(machine));

    cpq_e15_kbc = device_add_params(machine_get_kbc_device(machine), (void *) model->kbc_params);
    cpq_e15_sio = device_add_params(&fdc37c6xx_device, (void *) FDC37C665);
    device_add(&cpq_e15_nvram_device);
    cpq_e15_boardinstall();
    cpq_e15_nmi_install();
    cpq_asr_install(0xc58);

    if (gfxcard[0] == VID_INTERNAL)
        device_add(machine_get_vid_device(machine));
    if (net_cards_conf[0].device_num == NET_INTERNAL)
        device_add(machine_get_net_device(machine));

    return ret;
}
