// SPDX-License-Identifier: GPL-2.0+
/*
 * ZTE ZX279128S GPIO controller (driver model).
 *
 * Six banks of 16 lines, one register per bank at 0x94407000 + bank * 0x40.
 * Every register carries one bit per line:
 *
 *   +0x00  DIR    1 = output, 0 = input
 *   +0x14  DATA   line level, read only
 *   +0x18  SET    write 1 to drive the line high
 *   +0x1c  CLEAR  write 1 to drive the line low
 *
 * The bank's register clock is gated by bit 0 of LSP0 CRM + 0x1c.  The stock
 * first-stage U-Boot never sets it, and touching a gated bank aborts on the
 * bus, so probe opens the gate before anything else.  This mirrors
 * clk-zx279128s.c in the active OpenWrt tree, where the gate is registered
 * with bit 0 = enabled (LSP_PCLK_EN).
 */

#include <dm.h>
#include <asm-generic/gpio.h>
#include <asm/io.h>
#include <linux/bitops.h>
#include <linux/delay.h>

#define ZX_GPIO_DIR		0x00
#define ZX_GPIO_DATA		0x14
#define ZX_GPIO_SET		0x18
#define ZX_GPIO_CLEAR		0x1c

#define ZX_LSP0_CRM_BASE	0x94400000
#define ZX_LSP0_GPIO_GATE	0x1c
#define ZX_LSP0_GPIO_PCLK	BIT(0)

#define ZX_GPIO_LINES_PER_BANK	16

struct zx_gpio_priv {
	void __iomem *base;
};

static int zx_gpio_direction_input(struct udevice *dev, unsigned int offset)
{
	struct zx_gpio_priv *priv = dev_get_priv(dev);

	clrbits_le32(priv->base + ZX_GPIO_DIR, BIT(offset));

	return 0;
}

static int zx_gpio_direction_output(struct udevice *dev, unsigned int offset,
				    int value)
{
	struct zx_gpio_priv *priv = dev_get_priv(dev);

	/* Drive the level first so the line never glitches on the switch. */
	writel(BIT(offset), priv->base +
	       (value ? ZX_GPIO_SET : ZX_GPIO_CLEAR));
	setbits_le32(priv->base + ZX_GPIO_DIR, BIT(offset));

	return 0;
}

static int zx_gpio_get_value(struct udevice *dev, unsigned int offset)
{
	struct zx_gpio_priv *priv = dev_get_priv(dev);

	return !!(readl(priv->base + ZX_GPIO_DATA) & BIT(offset));
}

static int zx_gpio_set_value(struct udevice *dev, unsigned int offset,
			     int value)
{
	struct zx_gpio_priv *priv = dev_get_priv(dev);

	writel(BIT(offset), priv->base +
	       (value ? ZX_GPIO_SET : ZX_GPIO_CLEAR));

	return 0;
}

static int zx_gpio_get_function(struct udevice *dev, unsigned int offset)
{
	struct zx_gpio_priv *priv = dev_get_priv(dev);

	if (readl(priv->base + ZX_GPIO_DIR) & BIT(offset))
		return GPIOF_OUTPUT;

	return GPIOF_INPUT;
}

static int zx_gpio_probe(struct udevice *dev)
{
	struct gpio_dev_priv *uc_priv = dev_get_uclass_priv(dev);
	struct zx_gpio_priv *priv = dev_get_priv(dev);

	priv->base = dev_read_addr_ptr(dev);
	if (!priv->base)
		return -EINVAL;

	setbits_le32((void __iomem *)(ZX_LSP0_CRM_BASE + ZX_LSP0_GPIO_GATE),
		     ZX_LSP0_GPIO_PCLK);
	/* Let the register block settle before the first read. */
	udelay(10);

	/*
	 * gpio_xlate_offs_flags() rejects any line >= gpio_count, so a bank
	 * that leaves this at zero cannot resolve a single devicetree GPIO.
	 */
	uc_priv->gpio_count = ZX_GPIO_LINES_PER_BANK;
	uc_priv->bank_name = "GPIO";

	return 0;
}

static const struct dm_gpio_ops zx_gpio_ops = {
	.direction_input	= zx_gpio_direction_input,
	.direction_output	= zx_gpio_direction_output,
	.get_value		= zx_gpio_get_value,
	.set_value		= zx_gpio_set_value,
	.get_function		= zx_gpio_get_function,
};

static const struct udevice_id zx_gpio_ids[] = {
	{ .compatible = "zte,zx279128s-gpio" },
	{ }
};

U_BOOT_DRIVER(zx279128s_gpio) = {
	.name		= "zx279128s_gpio",
	.id		= UCLASS_GPIO,
	.of_match	= zx_gpio_ids,
	.ops		= &zx_gpio_ops,
	.probe		= zx_gpio_probe,
	.priv_auto	= sizeof(struct zx_gpio_priv),
};
