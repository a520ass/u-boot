/* SPDX-License-Identifier: GPL-2.0+ */
/*
 * Config header for ZTE ZX279128S based boards (ZXHN GM630).
 *
 * This is a 2nd-stage U-Boot loaded by the stock U-Boot via "bootm".
 * DDR is already initialized by the stock loader; only the SDRAM base
 * is needed here.  Everything else comes from the device tree / Kconfig.
 */

#ifndef __ZX279128S_CONFIG_H
#define __ZX279128S_CONFIG_H

/* Physical memory map: 512 MiB DDR at 0x40000000 */
#define CFG_SYS_SDRAM_BASE		0x40000000

/*
 * Cortex-A9 global timer (64-bit) at 0x800200.  lib/time.c only reads the
 * low 32-bit counter at CFG_SYS_TIMER_COUNTER, which is fine for U-Boot's
 * get_timer()/udelay().  Clock measured on hardware: during one
 * udelay(200000) - which waits exactly 100M GT ticks at the old 500 MHz
 * setting - the TWD watchdog drained ~298.6M of its 300M ticks, i.e. the
 * WDT:GT clock ratio is ~3:1.  The stock "watchdog reset 1000" loads
 * 300M ticks for 1000 ms, so the WDT runs at 300 MHz and the global
 * timer at ~100 MHz (PERIPHCLK = 200 MHz / 2).  The earlier 500 MHz
 * guess (CPU/2) made every U-Boot delay 5x too long (bootdelay=3 took
 * ~15 s of wall time).
 */
#define CFG_SYS_TIMER_COUNTER	0x00800200
#define CFG_SYS_TIMER_RATE	100000000

/* Watchdog (A9 TWD) used for reset */
#define ZX_WDT_BASE		0x00800620

/* Top CRM: USB clock gates / reset deassert (see board.c usb_crm_force_on) */
#define ZX_TOP_CRM_BASE		0x94000000

/*
 * Default network settings.  The environment is nowhere (nothing persists
 * across resets), so bake the lab defaults in: every boot starts ready for
 * "tftpboot"/"dhcp" against 192.168.1.3.  "setenv" at runtime still
 * overrides these; a successful "dhcp" rewrites ipaddr/serverip/gatewayip.
 */
#define CFG_EXTRA_ENV_SETTINGS \
	"ipaddr=192.168.1.63\0" \
	"serverip=192.168.1.3\0" \
	"netmask=255.255.255.0\0" \
	"gatewayip=192.168.1.1\0"

#endif /* __ZX279128S_CONFIG_H */
