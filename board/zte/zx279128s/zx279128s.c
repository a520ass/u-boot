// SPDX-License-Identifier: GPL-2.0+
/*
 * Board support for ZTE ZX279128S based boards (ZXHN GM630).
 *
 * This is a 2nd-stage U-Boot loaded by the stock U-Boot via "bootm".
 * The stock U-Boot has already brought up DDR, PLLs, pinmux and the UART,
 * so there is no low-level init to do here - DRAM size comes straight
 * from the DT memory node.
 */

#include <init.h>
#include <fdtdec.h>
#include <stdio.h>
#include <asm/global_data.h>
#include <asm/io.h>
#include <linux/bitops.h>
#include <linux/delay.h>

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

int board_init(void)
{
	usb_crm_force_on();
	return 0;
}

int print_cpuinfo(void)
{
	printf("CPU:   ZTE ZX279128S (Cortex-A9, 1 GHz)\n");
	return 0;
}

/*
 * Hard-reset the SoC: combine every reset mechanism known to work on this
 * SoC and print a register-level trace so a failing board tells us exactly
 * which stage it hangs at.
 *
 *  1) ZTE / Cortex-A9 TWD watchdog @0x800620. Register map (verified against
 *     the vendor kernel watchdog-zx279128s.c and the stock U-Boot log):
 *       +0x00 LOAD, +0x04 VALUE (down-counter), +0x08 CTRL
 *       (bit3 reset-on-expiry + bit0 enable = 9), +0x0c INTCLR,
 *       +0x10 STATUS, +0x14 LOCK (unlock: 0x12345678 then 0x87654321).
 *     The stock "watchdog reset 100000" command produced:
 *       00800620: fc23ac00 adcde7e7 00000009 00000000
 *     We reproduce the FULL vendor feed sequence (unlock -> disable ->
 *     clear int/status -> load -> enable) this time; the earlier version
 *     skipped disable/clear, which can leave reset-on-expiry latched off.
 *  2) Top CRM syscon-reboot: CRM+0x44 bit0 (the kernel's reboot method).
 *
 * Diagnosis printed before hanging:
 *   CTRL / VALUE right after arming, then VALUE again after ~200 ms.  If
 *   VALUE does not decrease the watchdog clock/counter is not running; if
 *   it decreases but the board still does not reboot, the reset signal is
 *   not wired in this environment.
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

static void rst_puthex(u32 v)
{
	static const char hex[] = "0123456789abcdef";
	int i;

	rst_putc('0');
	rst_putc('x');
	for (i = 28; i >= 0; i -= 4)
		rst_putc(hex[(v >> i) & 0xf]);
}

void reset_cpu(void)
{
	void __iomem *wdt = (void __iomem *)ZX_WDT_BASE;
	void __iomem *crm = (void __iomem *)ZX_TOP_CRM_BASE;
	u32 ctrl, val0, val1;

	/* Raw UART trace - visible even after disable_interrupts(). */
	rst_puts("\n[RESET] entered reset_cpu (raw-UART diag)\n");

	/* --- 1. ZTE watchdog: full vendor sequence ------------------------ */
	/* unlock */
	writel(0x12345678, wdt + 0x14);
	writel(0x87654321, wdt + 0x14);
	/* disable + clear interrupt/status */
	writel(0, wdt + 0x08);
	writel(1, wdt + 0x0c);
	writel(1, wdt + 0x10);
	/* ~1 s timeout: 1000 ms * 300000 ticks/ms = 0x11e1a300 */
	writel(300000000, wdt + 0x00);
	/* reset-on-expiry + enable */
	writel(9, wdt + 0x08);
	__asm__ volatile("dsb" : : : "memory");

	rst_puts("[RESET] WDT armed: CTRL=");
	ctrl = readl(wdt + 0x08);
	rst_puthex(ctrl);
	rst_puts(" VALUE=");
	val0 = readl(wdt + 0x04);
	rst_puthex(val0);
	rst_putc('\n');

	udelay(200000);                 /* 200 ms */
	val1 = readl(wdt + 0x04);
	rst_puts("[RESET] after 200ms: VALUE=");
	rst_puthex(val1);
	rst_puts(val1 != val0 ? " (counting)\n" : " (NOT counting)\n");

	/* --- 2. Top CRM syscon-reboot (kernel method) --------------------- */
	{
		u32 v = readl(crm + 0x44);
		v |= 1;
		writel(v, crm + 0x44);
		__asm__ volatile("dsb" : : : "memory");
		rst_puts("[RESET] CRM+0x44=");
		rst_puthex(v);
		rst_putc('\n');
	}

	/* Let either mechanism take effect. */
	udelay(500000);                 /* 500 ms */
	rst_puts("[RESET] still alive 700ms after WDT+CRM - HW reset not firing\n");

	while (1)
		;
}
