// SPDX-License-Identifier: GPL-2.0+
/*
 * ZTE ZX279128S / ZX279127 UART driver for U-Boot
 *
 * The UART on ZTE ZX27912x SoCs is PL011-like, but uses a completely
 * different register map from the ARM PL011:
 *
 *   register   PL011   ZTE
 *   DR         0x00    0x04
 *   FR         0x18    0x14
 *   IBRD       0x24    0x24
 *   FBRD       0x28    0x28
 *   LCRH       0x2c    0x30
 *   CR         0x30    0x34
 *   IFLS       0x34    0x38
 *   IMSC       0x38    0x40
 *   RIS        0x3c    0x44
 *   MIS        0x40    0x48
 *   ICR        0x44    0x4c
 *   DMACR      0x48    0x50
 *
 * and the flag register bits differ too: BUSY is bit 8 (not 3), DSR is
 * bit 3 (not 1), CTS is bit 1 (not 0).  This is exactly why the standard
 * "pl011" earlycon writes to the wrong offsets and dies right after
 * "Starting kernel ...".  This driver provides both a DM serial driver
 * and a DEBUG_UART implementation with the correct ZTE offsets.
 *
 * Register offsets/bits are taken from the mainline Linux amba-pl011.c
 * ZTE zx29 vendor data (include/linux/amba/serial.h ZX_UART011_* macros).
 */

#include <dm.h>
#include <errno.h>
#include <serial.h>
#include <asm/global_data.h>
#include <linux/bitops.h>

DECLARE_GLOBAL_DATA_PTR;

struct zte_uart_regs {
	u32	reserved0;	/* 0x00 */
	u32	dr;		/* 0x04 Data register */
	u32	reserved1[3];	/* 0x08 - 0x10 */
	u32	fr;		/* 0x14 Flag register */
	u32	reserved2[3];	/* 0x18 - 0x20 */
	u32	ibrd;		/* 0x24 Integer baud rate divisor */
	u32	fbrd;		/* 0x28 Fractional baud rate divisor */
	u32	reserved3;	/* 0x2c */
	u32	lcrh;		/* 0x30 Line control register */
	u32	cr;		/* 0x34 Control register */
	u32	ifls;		/* 0x38 Interrupt FIFO level select */
	u32	reserved4;	/* 0x3c */
	u32	imsc;		/* 0x40 Interrupt mask */
	u32	ris;		/* 0x44 Raw interrupt status */
	u32	mis;		/* 0x48 Masked interrupt status */
	u32	icr;		/* 0x4c Interrupt clear */
	u32	dmacr;		/* 0x50 DMA control */
};

/* Flag register bits (ZTE layout) */
#define ZTE_UART_FR_RI		BIT(0)
#define ZTE_UART_FR_CTS		BIT(1)
#define ZTE_UART_FR_DSR		BIT(3)
#define ZTE_UART_FR_RXFE	BIT(4)
#define ZTE_UART_FR_TXFF	BIT(5)
#define ZTE_UART_FR_RXFF	BIT(6)
#define ZTE_UART_FR_TXFE	BIT(7)
#define ZTE_UART_FR_BUSY	BIT(8)

/* Line control / control register bits */
#define ZTE_UART_LCRH_WLEN_8	(3 << 5)
#define ZTE_UART_LCRH_FEN	BIT(4)
#define ZTE_UART_CR_UARTEN	BIT(0)
#define ZTE_UART_CR_TXE		BIT(8)
#define ZTE_UART_CR_RXE		BIT(9)
#define ZTE_UART_CR_RTS		BIT(11)

struct zte_uart_priv {
	struct zte_uart_regs *regs;
};

struct zte_uart_plat {
	ulong	base;
	ulong	clock;
	bool	skip_init;
};

static int zte_uart_putc(struct zte_uart_regs *regs, char c)
{
	/* Wait until there is space in the transmit FIFO */
	if (readl(&regs->fr) & ZTE_UART_FR_TXFF)
		return -EAGAIN;

	writel(c, &regs->dr);
	return 0;
}

static int zte_uart_getc(struct zte_uart_regs *regs)
{
	unsigned int data;

	if (readl(&regs->fr) & ZTE_UART_FR_RXFE)
		return -EAGAIN;

	data = readl(&regs->dr);
	if (data & 0xffffff00)
		return -1;

	return (int)data;
}

static int zte_uart_tstc(struct zte_uart_regs *regs)
{
	return !(readl(&regs->fr) & ZTE_UART_FR_RXFE);
}

static void zte_uart_setbrg(struct zte_uart_regs *regs, ulong clock,
			    int baudrate)
{
	if (clock && baudrate) {
		ulong temp = 16 * baudrate;
		ulong divider = clock / temp;
		ulong remainder = clock % temp;
		ulong fraction = (8 * remainder) / baudrate;

		fraction = (fraction >> 1) + (fraction & 1);
		writel(divider, &regs->ibrd);
		writel(fraction, &regs->fbrd);
	}

	/* 8N1, FIFO enabled */
	writel(ZTE_UART_LCRH_WLEN_8 | ZTE_UART_LCRH_FEN, &regs->lcrh);
	/* Enable UART, TX and RX */
	writel(ZTE_UART_CR_UARTEN | ZTE_UART_CR_TXE | ZTE_UART_CR_RXE |
	       ZTE_UART_CR_RTS, &regs->cr);
}

static int zte_uart_setbrg_dev(struct udevice *dev, int baudrate)
{
	struct zte_uart_plat *plat = dev_get_plat(dev);
	struct zte_uart_priv *priv = dev_get_priv(dev);

	if (!plat->skip_init)
		zte_uart_setbrg(priv->regs, plat->clock, baudrate);

	return 0;
}

static int zte_uart_probe(struct udevice *dev)
{
	struct zte_uart_plat *plat = dev_get_plat(dev);
	struct zte_uart_priv *priv = dev_get_priv(dev);

	priv->regs = (struct zte_uart_regs *)plat->base;

	if (!plat->skip_init)
		zte_uart_setbrg(priv->regs, plat->clock, gd->baudrate);

	return 0;
}

static int zte_uart_putc_dev(struct udevice *dev, const char ch)
{
	struct zte_uart_priv *priv = dev_get_priv(dev);

	return zte_uart_putc(priv->regs, ch);
}

static int zte_uart_getc_dev(struct udevice *dev)
{
	struct zte_uart_priv *priv = dev_get_priv(dev);

	return zte_uart_getc(priv->regs);
}

static int zte_uart_pending(struct udevice *dev, bool input)
{
	struct zte_uart_priv *priv = dev_get_priv(dev);
	u32 fr = readl(&priv->regs->fr);

	if (input)
		return zte_uart_tstc(priv->regs);

	/* Output-side contract: "number of waiting characters, 0 for
	 * none".  TXFE (FIFO empty) means nothing is waiting.  The old
	 * code returned !TXFF ("FIFO not full"), which is 1 almost
	 * always, so _serial_flush()'s while (pending > 0) spun forever
	 * whenever the FIFO had room: do_reset() hung in its flush()
	 * before ever reaching reset_cpu(), leaving `reset` silently
	 * dead ("resetting ..." then nothing).  Same polarity as
	 * pl01x (FR_TXFE) and ns16550 (LSR_THRE). */
	return (fr & ZTE_UART_FR_TXFE) ? 0 : 1;
}

static const struct dm_serial_ops zte_uart_ops = {
	.putc = zte_uart_putc_dev,
	.getc = zte_uart_getc_dev,
	.pending = zte_uart_pending,
	.setbrg = zte_uart_setbrg_dev,
};

static int zte_uart_of_to_plat(struct udevice *dev)
{
	struct zte_uart_plat *plat = dev_get_plat(dev);

	plat->base = dev_read_addr(dev);
	if (plat->base == FDT_ADDR_T_NONE)
		return -EINVAL;

	plat->clock = dev_read_u32_default(dev, "clock", 0);
	plat->skip_init = dev_read_bool(dev, "skip-init");

	return 0;
}

static const struct udevice_id zte_uart_ids[] = {
	{ .compatible = "zte,zx279127-uart" },
	{ /* sentinel */ }
};

U_BOOT_DRIVER(serial_zte_uart) = {
	.name		= "serial_zte_uart",
	.id		= UCLASS_SERIAL,
	.of_match	= zte_uart_ids,
	.of_to_plat	= zte_uart_of_to_plat,
	.plat_auto	= sizeof(struct zte_uart_plat),
	.priv_auto	= sizeof(struct zte_uart_priv),
	.probe		= zte_uart_probe,
	.ops		= &zte_uart_ops,
	.flags		= DM_FLAG_PRE_RELOC,
};

#ifdef CONFIG_DEBUG_UART_ZTE
#include <debug_uart.h>

static inline void _debug_uart_init(void)
{
	/* The stock U-Boot has already configured the UART, so leave it
	 * alone unless an explicit debug UART clock is provided. */
	if (CONFIG_DEBUG_UART_CLOCK)
		zte_uart_setbrg((struct zte_uart_regs *)CONFIG_VAL(DEBUG_UART_BASE),
				CONFIG_DEBUG_UART_CLOCK, CONFIG_BAUDRATE);
}

static inline void _debug_uart_putc(int ch)
{
	struct zte_uart_regs *regs =
		(struct zte_uart_regs *)CONFIG_VAL(DEBUG_UART_BASE);

	while (zte_uart_putc(regs, ch) == -EAGAIN)
		;
}

DEBUG_UART_FUNCS
#endif
