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
 * get_timer()/udelay().  Kept at the original 500 MHz (CPU/2) per user
 * preference: hardware cross-checks suggested ~100 MHz, but the user finds
 * the resulting pace natural (the 500 MHz setting makes bootdelay=3 run
 * ~15 s, which is what they are used to).
 */
#define CFG_SYS_TIMER_COUNTER	0x00800200
#define CFG_SYS_TIMER_RATE	500000000

/* Watchdog (A9 TWD) used for reset */
#define ZX_WDT_BASE		0x00800620

/* Top CRM: USB clock gates / reset deassert (see board.c usb_crm_force_on) */
#define ZX_TOP_CRM_BASE		0x94000000

/*
 * Default network settings.  The environment is nowhere (nothing persists
 * across resets), so bake the lab defaults in: every boot starts ready for
 * "tftpboot"/"dhcp" against 192.168.1.3.  "setenv" at runtime still
 * overrides these; a successful "dhcp" rewrites ipaddr/serverip/gatewayip.
 *
 * The *_addr_r variables are the distro-boot convention names that the
 * bootstd bootmeths (extlinux, pxe, script) look up - bootstd does NOT
 * derive them from CONFIG_SYS_LOAD_ADDR, so without them "boot" fails with
 * "missing environment variable: kernel_addr_r" even for a perfectly good
 * bootable USB stick.  Layout inside the 512 MiB at 0x40000000:
 *
 *   0x44000000  kernel_addr_r   (= SYS_LOAD_ADDR, 32 MiB to 0x46000000)
 *   0x46c00000  fdtoverlay_addr_r
 *   0x46e00000  pxefile_addr_r
 *   0x46f00000  scriptaddr
 *   0x47000000  fdt_addr_r      (1 MiB)
 *   0x48000000  ramdisk_addr_r  (up to 0x50000000)
 *   0x50000000  gmac DMA arena  (16 MiB, drivers/net/zx279128s_gmac.c)
 *   0x5f......  U-Boot itself after relocation, malloc pool and stack
 *
 * so nothing above may cross 0x50000000.
 */
#define CFG_EXTRA_ENV_SETTINGS \
	"ipaddr=192.168.1.63\0" \
	"serverip=192.168.1.3\0" \
	"netmask=255.255.255.0\0" \
	"gatewayip=192.168.1.1\0" \
	"kernel_addr_r=0x44000000\0" \
	"fdtoverlay_addr_r=0x46c00000\0" \
	"pxefile_addr_r=0x46e00000\0" \
	"scriptaddr=0x46f00000\0" \
	"fdt_addr_r=0x47000000\0" \
	"ramdisk_addr_r=0x48000000\0" \
	"bootkernel=bootm ${loadaddr} - ${fdtcontroladdr}\0" \
	/*\
	 * Reached when bootcmd ran out of systems to try (no uImage in\
	 * kernel0/kernel1, or boot_production failed).  Serves the recovery\
	 * console over all GMAC ports with its own DHCP server.\
	 */\
	"web_recovery=echo No bootable system - starting web recovery.; httpd dhcp || httpd dhcp\0"

/*
 * Default JFFS2 partition for the fsload/fsls/fsinfo commands.  Resolved by
 * label through the MTD layer (same table as "mtd list"), so it always
 * matches the device tree; "setenv jffs2part <label>" overrides it per boot.
 * usercfg is the vendor's read/write configuration area, 8 MiB at 0x4c00000.
 */
#define CONFIG_JFFS2_DEFAULT_PART	"usercfg"

#endif /* __ZX279128S_CONFIG_H */
