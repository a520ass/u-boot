// SPDX-License-Identifier: GPL-2.0+
/*
 * Board support for ZTE ZX279128S based boards (ZXHN GM630).
 *
 * This is a 2nd-stage U-Boot loaded by the stock U-Boot via "bootm".
 * The stock U-Boot has already brought up DDR, PLLs, pinmux and the UART,
 * so there is no low-level init to do here - DRAM size comes straight
 * from the DT memory node.
 */

#include <button.h>
#include <dm.h>
#include <env.h>
#include <init.h>
#include <fdtdec.h>
#include <malloc.h>
#include <mtd.h>
#include <stdio.h>
#include <asm/global_data.h>
#include <asm/io.h>
#include <asm/unaligned.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/kconfig.h>
#include <linux/err.h>

DECLARE_GLOBAL_DATA_PTR;

/*
 * The Cortex-A9 global timer is the timebase for the non-DM udelay/get_timer
 * path (CFG_SYS_TIMER_COUNTER).  It is disabled out of reset; the stock
 * first-stage loader does not necessarily leave it running.  Without this,
 * __udelay() spins forever waiting for a counter that never advances and the
 * boot hangs inside nand_init() right after printing "NAND:  ".
 *
 * This runs in board_init_f() (before nand_init in board_init_r), which is
 * early enough.  The control register is at counter address + 0x08; setting
 * bit 0 enables the 64-bit counter (same as the mainline arm_global_timer
 * driver: writel(0x01, &global_timer->ctl)).
 */
int timer_init(void)
{
	writel(1, (void *)(CFG_SYS_TIMER_COUNTER + 0x08));
	return 0;
}

int dram_init(void)
{
	return fdtdec_setup_mem_size_base();
}

int dram_init_banksize(void)
{
	fdtdec_setup_memory_banksize();
	return 0;
}

/*
 * The USB controller blocks (DWC2 @0x9000000 and DWC3 @0x9100000) are clock-
 * gated and held in reset in the Top CRM.  We do not have a ZX279128S clock
 * driver in U-Boot, so reproduce the vendor / mainline-kernel force-on
 * sequence verbatim (see clk-zx279128s.c zx279128s_topcrm_init).  Without
 * this, dwc2_probe() reads an invalid GSNPSID and returns -ENODEV, which
 * shows up as "Bus usb@9000000: Port not available.".
 *
 * The staged writes on CRM+0x08 let the USB2.0 UTMI PHY PLL settle; a single
 * shot write leaves high-speed devices dropping the link mid-enumeration.
 * udelay() needs the timer enabled (done in timer_init above).
 */
static void usb_crm_force_on(void)
{
	void __iomem *crm = (void __iomem *)ZX_TOP_CRM_BASE;
	u32 v;

	/* 1. Deassert all USB reset lines (bits 0..17): vendor writes 0x3cfff. */
	writel(0x3cfff, crm + 0x4c);
	udelay(1000);

	/* 2. Staged enable of USB module clock gates on CRM+0x08. */
	v = readl(crm + 0x08);
	v |= BIT(16);                 /* USB2 UTMI ref clock */
	writel(v, crm + 0x08);
	v |= BIT(20);                 /* USB2 AHB/HCLK */
	writel(v, crm + 0x08);
	udelay(1000);
	v |= BIT(22);
	writel(v, crm + 0x08);
	v |= BIT(21);                 /* USB3 aclk */
	writel(v, crm + 0x08);
	udelay(1000);
	v |= BIT(23) | BIT(24);
	writel(v, crm + 0x08);
	udelay(1000);
	/* Drive the remaining module gates the vendor BSP leaves on. */
	v |= 0x1ff7ffff & ~0x01ff0000;
	writel(v, crm + 0x08);
	udelay(1000);

	/* 3. USB3.0 ref/suspend/aclk gates on CRM+0x48 (bits 19/20/21). */
	v = readl(crm + 0x48);
	v |= BIT(19) | BIT(20) | BIT(21);
	writel(v, crm + 0x48);
	udelay(1000);
}

/*
 * GE PHY reference clock.
 *
 * The vendor U-Boot programs this fractional PLL right before "Net:" init
 * (inside its ref_clk_set()).  It feeds the reference clock of the four
 * ZX5201 GE PHYs.  Without it the PHYs still answer on MDIO, but their PMD
 * side never comes up, so every port reports a bogus link state.
 *
 * Field layout and the final values were recovered two independent ways:
 *   1. disassembly of the vendor 2013.04 U-Boot pll_cfg_fractional (47F2EC50)
 *   2. reading back the registers on hardware right after the vendor U-Boot
 *      configured them:
 *        0x94000050 = 0x0004176b  FBDIV=1 PD=0x5d bits[5:3]=5 bits[6:4]=3
 *        0x94000054 = 0x144fdf3b  frac=0x4fdf3b bit28=1 bit26=1
 */
static void zx_ge_ref_clk_set(void)
{
	void __iomem *pll = (void __iomem *)0x94000050;
	u32 v;

	/* assert reset, then program the integer part */
	v = readl(pll); v |= BIT(31);                  writel(v, pll);
	v = readl(pll); v &= ~BIT(27);                 writel(v, pll);
	v = readl(pll); v &= ~BIT(24);                 writel(v, pll);
	v = readl(pll); v &= ~GENMASK(25, 18);         v |= 1u << 18;   writel(v, pll);
	v = readl(pll); v &= ~GENMASK(17, 6);          v |= 0x5du << 6; writel(v, pll);
	v = readl(pll); v &= ~GENMASK(5, 3);           v |= 5u << 3;    writel(v, pll);
	v = readl(pll); v &= ~GENMASK(6, 4);           v |= 3u << 4;    writel(v, pll);

	/* fractional part and enable bits */
	v = readl(pll + 4); v &= ~BIT(27);             writel(v, pll + 4);
	v = readl(pll + 4); v |= BIT(28) | BIT(26);    writel(v, pll + 4);
	v = readl(pll + 4); v &= ~(BIT(25) | BIT(24)); writel(v, pll + 4);
	v = readl(pll + 4); v = (v & 0xff000000u) | 0x004fdf3bu;
	writel(v, pll + 4);

	mdelay(100);

	/* release reset - the PLL starts here */
	v = readl(pll); v &= ~BIT(31);                 writel(v, pll);
}

int board_init(void)
{
	zx_ge_ref_clk_set();
	usb_crm_force_on();
	return 0;
}

int print_cpuinfo(void)
{
	printf("CPU:   ZTE ZX279128S (Cortex-A9, 1 GHz)\n");
	return 0;
}

/*
 * Hard-reset the SoC.  Both mechanisms below were VERIFIED on hardware by
 * typing them at the U-Boot prompt; reset_cpu() simply reproduces them:
 *
 *  1) Top CRM software reset (primary, fires immediately):
 *       mw.l 0x94000044 1
 *     This is the same bit the kernel's syscon-reboot writes.  A plain
 *     value write (no read-modify-write), so the normal case never
 *     returns from reset_cpu().
 *
 *  2) Cortex-A9 TWD watchdog @0x800620 (fallback if CRM is ever masked):
 *       mw.l 0x800634 0x12345678   # unlock, disable watchdog mode
 *       mw.l 0x800634 0x87654321   # enable watchdog mode
 *       mw.l 0x800628 0            # stop counter
 *       mw.l 0x80062c 1            # clear int status
 *       mw.l 0x800630 1            # clear int
 *       mw.l 0x800620 0x11e1a300   # LOAD (~600 ms @ 500 MHz)
 *       mw.l 0x800624 0x11e1a300   # VALUE preload - counter starts now
 *       mw.l 0x800628 9            # CTRL: enable + reset-on-expiry
 *     Register map (matches the vendor kernel watchdog-zx279128s.c and
 *     the stock U-Boot's own watchdog reset): +0x00 LOAD, +0x04 VALUE
 *     (down-counter), +0x08 CTRL (bit3 reset-on-expiry + bit0 enable),
 *     +0x0c INT STATUS, +0x10 INT CLEAR, +0x14 LOCK.
 *
 * If neither fires, a raw-UART trace (bypassing the console/stdio layer,
 * which is torn down by do_reset() -> disable_interrupts()) says so.
 */
/*
 * ---- Diagnostic UART output that bypasses the console/stdio layer --------
 *
 * do_reset() calls disable_interrupts() before reset_cpu().  On this board
 * the DM serial console stops emitting characters after that point, which is
 * why none of the earlier printf() diagnostics ever appeared.  These helpers
 * poke the ZTE UART registers directly (PL011-like, but DR=0x04 / FR=0x14 /
 * TXFF=bit5) so the trace is guaranteed to reach the serial line even with
 * interrupts off and stdio torn down.  The stock U-Boot has already brought
 * the UART up, so no init is needed here.
 */
#define RESET_UART_BASE	0x94404000
#define RESET_UART_DR	0x04
#define RESET_UART_FR	0x14
#define RESET_UART_TXFF	BIT(5)

static void rst_putc(char c)
{
	void __iomem *uart = (void __iomem *)RESET_UART_BASE;
	int guard = 100000;	/* avoid hanging forever if the UART is wedged */

	while ((readl(uart + RESET_UART_FR) & RESET_UART_TXFF) && guard--)
		;
	writel((u32)c, uart + RESET_UART_DR);
}

static void rst_puts(const char *s)
{
	while (*s)
		rst_putc(*s++);
}

void reset_cpu(void)
{
	void __iomem *wdt = (void __iomem *)ZX_WDT_BASE;
	void __iomem *crm = (void __iomem *)ZX_TOP_CRM_BASE;

	/* --- 1. Top CRM software reset: what the kernel's syscon-reboot
	 *    writes.  VERIFIED on hardware: `mw.l 0x94000044 1` reboots
	 *    immediately, so in the normal case we never return from the
	 *    writel below.  No read-modify-write: the register takes the
	 *    plain value the manual sequence writes. */
	rst_puts("\n[RESET] CRM soft reset (0x94000044 <- 1)\n");
	writel(1, crm + 0x44);
	__asm__ volatile("dsb sy" : : : "memory");
	__asm__ volatile("isb" : : : "memory");

	/* --- 2. Fallback: Cortex-A9 TWD watchdog - the stock firmware's
	 *    "watchdog reset 1000" sequence, VERIFIED on hardware:
	 *    unlock (0x12345678) -> enable watchdog mode (0x87654321) ->
	 *    stop -> clear int status -> clear int -> LOAD -> VALUE
	 *    preload -> CTRL=9 (enable + reset-on-expiry). */
	rst_puts("[RESET] CRM did not take; arming TWD watchdog\n");
	writel(0x12345678, wdt + 0x14);
	writel(0x87654321, wdt + 0x14);
	writel(0, wdt + 0x08);            /* stop */
	writel(1, wdt + 0x0c);            /* clear int status */
	writel(1, wdt + 0x10);            /* clear int */
	writel(0x11e1a300, wdt + 0x00);   /* LOAD ~600 ms @ 500 MHz */
	writel(0x11e1a300, wdt + 0x04);   /* VALUE preload (counter starts now) */
	writel(9, wdt + 0x08);            /* enable + reset-on-expiry */
	__asm__ volatile("dsb sy" : : : "memory");
	__asm__ volatile("isb" : : : "memory");

	udelay(500000);
	rst_puts("[RESET] still alive 500ms after CRM+WDT - HW reset not firing\n");
	while (1)
		;
}

/*
 * The vendor boot chain accepts either NAND slot.  Every image starts with the
 * same 16-byte ZTE marker, but what sits behind it differs per board (see
 * platform.sh in the openwrt tree):
 *
 *   GM630     a gen-B slot header with the uImage at 0x1e0, booted by bootm
 *   F673AV9A  a 512-byte head followed by a JFFS2 volume at 0x20000 that holds
 *             the file "0uImage", which the loader extracts by name
 *
 * So 0x1e0 carries an uImage magic on one board and JFFS2 area on the other;
 * each board has to test its own marker or it would call a good system empty
 * (and drop into the web console on every boot).
 */
#define SLOT_HEADER_LEN		0x200
#define SLOT_UIMAGE_OFFSET	0x1e0
#define SLOT_UIMAGE_MAGIC	0x27051956
static const u8 slot_marker[16] = {
	0x99, 0x99, 0x99, 0x99, 0x44, 0x44, 0x44, 0x44,
	0x55, 0x55, 0x55, 0x55, 0xaa, 0xaa, 0xaa, 0xaa,
};

static bool slot_has_image(const char *part)
{
	struct mtd_info *mtd = get_mtd_device_nm(part);
	size_t len = SLOT_HEADER_LEN;
	u8 *buf;
	bool found = false;
	int ret;

	if (IS_ERR(mtd))
		return false;
	buf = malloc(len);
	if (!buf)
		goto out;
	ret = mtd_read(mtd, 0, len, &len, buf);
	if (!ret) {
		if (IS_ENABLED(CONFIG_TARGET_ZX279128S_F673AV9A)) {
			/* The kernel is not at a fixed offset: only the head tells. */
			found = len >= sizeof(slot_marker) &&
				!memcmp(buf, slot_marker, sizeof(slot_marker));
		} else {
			found = len > SLOT_UIMAGE_OFFSET + 4 &&
				get_unaligned_be32(buf + SLOT_UIMAGE_OFFSET) ==
					SLOT_UIMAGE_MAGIC;
		}
	}
	free(buf);
out:
	put_mtd_device(mtd);
	return found;
}

/*
 * The front-panel reset button, described by the "keys" node in the device
 * tree (gpio-keys-polled, see the keys node of each board).  button-gpio
 * already applies the active-low polarity, so a held button reads as
 * BUTTON_ON.
 * A missing node or driver simply reports "not pressed".
 */
#define RECOVERY_BUTTON_SAMPLES	4
#define RECOVERY_BUTTON_GAP_MS	10

/*
 * Polled, never interrupt driven: the ZTE GPIO block has no irq_chip, and a
 * shared-line handler over it is what trips the RCU stall.  Four samples
 * 10 ms apart reject a bouncing or still-ramping supply pin at power on.
 */
static bool recovery_button_held(void)
{
	struct udevice *dev;
	int i, ret;

	ret = button_get_by_label("reset", &dev);
	if (ret)
		return false;

	for (i = 0; i < RECOVERY_BUTTON_SAMPLES; i++) {
		if (button_get_state(dev) != BUTTON_ON)
			return false;
		mdelay(RECOVERY_BUTTON_GAP_MS);
	}

	return true;
}

/*
 * Decide whether autoboot may go straight to the system.  Setting
 * recovery_forced (in RAM only, so it is re-evaluated on every boot) makes
 * bootcmd skip boot_production and go to "run web_recovery" instead.
 */
static const char *const kernel_slots[] = { "kernel0", "kernel1", "kernel2" };

int board_late_init(void)
{
	bool has_system = false;
	int i;

	if (env_get("recovery_forced"))
		return 0;

	if (recovery_button_held()) {
		puts("Recovery button held: starting web recovery.\n");
		env_set("recovery_forced", "1");
		return 0;
	}

	mtd_probe_devices();

	/*
	 * Both boards keep the stock kernel inside a ZTE gen-B header in a
	 * "kernelN" partition, but the numbering differs: the GM630 has
	 * kernel0/kernel1, the F673AV9A has kernel1/kernel2.  Probe the union
	 * and treat any hit as a bootable system; a missing partition simply
	 * reports false through get_mtd_device_nm().
	 */
	for (i = 0; i < ARRAY_SIZE(kernel_slots); i++) {
		if (slot_has_image(kernel_slots[i])) {
			has_system = true;
			break;
		}
	}

	if (!has_system) {
		puts("No uImage in any kernel slot: starting web recovery.\n");
		env_set("recovery_forced", "1");
	}

	return 0;
}
