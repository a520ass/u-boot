// SPDX-License-Identifier: GPL-2.0+
/*
 * ZTE ZX279128S SPI flash controller (spifc) driver.
 *
 * The block sits at 0x94406000 and speaks to SPI-NAND through a 16-entry
 * 32-bit FIFO.  It has no notion of a chip select or of per-transfer byte
 * counting beyond one command: every access programs a command byte, an
 * optional address, an optional dummy phase and a byte count, then pulses
 * START and waits for CMD_END.  That maps one-to-one onto spi_mem_op, so the
 * driver implements exec_op instead of trying to fake up spi_xfer.
 *
 * Register layout and programming sequence follow the vendor kernel driver
 * (drivers/spi/spi-zx.c in the OpenWrt sanechips target), which is the only
 * documentation for this block.  The kernel version also supports DMA; this
 * one stays on PIO, which is what a bootloader needs and what the vendor
 * driver falls back to whenever a DMA channel is unavailable.
 */

#include <dm.h>
#include <dm/device_compat.h>
#include <linux/bitops.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>
#include <linux/string.h>
#include <spi.h>
#include <spi-mem.h>

#define ZX_QSPI_FIFO_SIZE			16

/* Register offsets */
#define ZX_QSPI_VER_REG				0x00
#define ZX_QSPI_START_REG			0x04
#define ZX_QSPI_EN_REG				0x08
#define ZX_QSPI_CTRL0_REG			0x0c
#define ZX_QSPI_CTRL1_REG			0x10
#define ZX_QSPI_CTRL2_REG			0x14
#define ZX_QSPI_BYTE_NUM_REG			0x18
#define ZX_QSPI_ADDR_REG			0x1c
#define ZX_QSPI_INS_REG				0x20
#define ZX_QSPI_TIMING_REG			0x24
#define ZX_QSPI_INT_EN_REG			0x28
#define ZX_QSPI_INT_RAW_REG			0x2c
#define ZX_QSPI_INT_SW_CLR_REG			0x30
#define ZX_QSPI_SW_REG				0x34
#define ZX_QSPI_DATA_REG			0x38

/* START */
#define ZX_QSPI_START				BIT(0)

/* EN */
#define ZX_QSPI_EN				BIT(0)
#define ZX_QSPI_EN_BACK				BIT(1)

/* CTRL0 */
#define ZX_QSPI_SCLK_PAUSE_CLR_ALLOW		BIT(17)
#define ZX_QSPI_SCLK_PAUSE_EN			BIT(16)
#define ZX_QSPI_TXFIFO_CLR			BIT(15)
#define ZX_QSPI_RXFIFO_CLR			BIT(14)
#define ZX_QSPI_TXFIFO_THRES			BIT(10)
#define ZX_QSPI_RXFIFO_THRES			BIT(6)
#define ZX_QSPI_TX_DMA_EN			BIT(5)
#define ZX_QSPI_RX_DMA_EN			BIT(4)
#define ZX_QSPI_WDOG_EN				BIT(3)
#define ZX_QSPI_SPI_MODE			BIT(1)
#define ZX_QSPI_WR_PROTECT			BIT(0)

/* CTRL1 */
#define ZX_QSPI_ADDR_TX_EN			BIT(4)
#define ZX_QSPI_DUMMY_TX_EN			BIT(2)
#define ZX_QSPI_READ_DATA_EN			BIT(1)
#define ZX_QSPI_WRITE_DATA_EN			BIT(0)

/* CTRL2 */
#define ZX_QSPI_DUMMY_BYTE_NUM			12	/* [15:12] */
#define ZX_QSPI_DUMMY_BIT_NUM			8	/* [10:8] */
#define ZX_QSPI_ADDR_BYTE_NUM			5	/* [6:5] */
/* bit 4 = ADDR_MULTI_LINE_EN is deliberately not defined: the vendor driver
 * never sets it (address phases are single-line on this controller) and an
 * untested multi-line address mode is not worth carrying. */
#define ZX_QSPI_DATA_MULTI_LINE_EN		BIT(2)
#define ZX_QSPI_TRANS_MOD			BIT(0)

#define ADDR_BYTE_WIDTH_8			0
#define ADDR_BYTE_WIDTH_16			1
#define ADDR_BYTE_WIDTH_24			2
#define ADDR_BYTE_WIDTH_32			3

/* TIMING */
#define ZX_QSPI_T_CS_SETUP			11	/* [13:11] */
#define ZX_QSPI_T_CS_HOLD			6	/* [10:6] */
#define ZX_QSPI_T_CS_DESEL			0	/* [3:0] */

/* INT_EN / INT_RAW / INT_SW_CLR */
#define ZX_QSPI_INT_TX_BYD_THRES		BIT(7)
#define ZX_QSPI_INT_RX_BYD_THRES		BIT(6)
#define ZX_QSPI_INT_TX_UNDERRUN			BIT(5)
#define ZX_QSPI_INT_RX_OVERRUN			BIT(4)
#define ZX_QSPI_INT_WDOG_OVERRUN		BIT(2)
#define ZX_QSPI_INT_FMT_ERR			BIT(1)
#define ZX_QSPI_INT_CMD_END			BIT(0)
#define ZX_QSPI_INT_ALL_MASK			GENMASK(7, 0)

/* SW */
#define ZX_QSPI_TX_FIFO_CNT_MASK		GENMASK(20, 16)
#define ZX_QSPI_RX_FIFO_CNT_MASK		GENMASK(12, 8)

/*
 * LSP0 clock gate for the SPI block.  The controller is unusable until both
 * its register clock and its work clock are ungated; nothing else in U-Boot
 * owns the ZX clock tree, so the driver does it itself the same way the board
 * file brings up the USB gates.  Bit 0 gates the register clock, bit 1 the
 * work clock, [16:11] divides the 100 MHz LSP source (value N means N+1).
 */
#define ZX_LSP0_BASE				0x94400000
#define ZX_LSP0_SPI_CLK				0x18
#define ZX_LSP_SPI_PCLK_EN			BIT(0)
#define ZX_LSP_SPI_WCLK_EN			BIT(1)
#define ZX_LSP_SPI_WCLK_DIV_SHIFT		11
#define ZX_LSP_SPI_WCLK_DIV_WIDTH		6
#define ZX_LSP_SPI_WCLK_PARENT_HZ		100000000

/* One command can move at most this much data; BYTE_NUM is a 12-bit field. */
#define ZX_QSPI_MAX_DATA			4096

struct zx_qspi_priv {
	struct udevice *dev;
	void __iomem *base;
	void __iomem *clk;
	u32 speed_hz;
};

/*
 * The FIFO only moves whole 32-bit words, so a transfer whose length is not a
 * multiple of 4 needs its tail word split (read) or assembled (write) in a
 * local variable.  Rounding the length up with ALIGN(len, 4) and indexing the
 * caller's buffer directly - which is what the vendor driver does - touches up
 * to 3 bytes past its end; harmless only as long as every transfer happens to
 * be 4-aligned (page 2048, OOB 64 and 40 all are, but OOB sizes like 42 are
 * legal and would overrun).
 */
static int zx_qspi_read_fifo(struct zx_qspi_priv *priv, u32 len, void *buf)
{
	u32 full = len / 4;
	u32 *p = buf;
	u32 cnt = 0;
	u32 sw;
	int ret;

	while (cnt < full) {
		ret = readl_poll_timeout(priv->base + ZX_QSPI_SW_REG, sw,
					 sw & ZX_QSPI_RX_FIFO_CNT_MASK, 30000);
		if (ret) {
			dev_err(priv->dev, "rx fifo timeout (len %u, sw %#x)\n",
				len, sw);
			return ret;
		}

		sw = min((u32)((sw & ZX_QSPI_RX_FIFO_CNT_MASK) >> 8),
			 full - cnt);
		while (sw--)
			p[cnt++] = readl(priv->base + ZX_QSPI_DATA_REG);
	}

	if (len & 3) {
		u32 tail;

		ret = readl_poll_timeout(priv->base + ZX_QSPI_SW_REG, sw,
					 sw & ZX_QSPI_RX_FIFO_CNT_MASK, 30000);
		if (ret) {
			dev_err(priv->dev, "rx fifo timeout on tail (len %u, sw %#x)\n",
				len, sw);
			return ret;
		}

		tail = readl(priv->base + ZX_QSPI_DATA_REG);
		memcpy((u8 *)buf + full * 4, &tail, len & 3);
	}

	return 0;
}

static int zx_qspi_write_fifo(struct zx_qspi_priv *priv, u32 len,
			      const void *buf)
{
	u32 full = len / 4;
	const u32 *p = buf;
	u32 cnt = 0;
	u32 sw;
	int ret;

	while (cnt < full) {
		ret = readl_poll_timeout(priv->base + ZX_QSPI_SW_REG, sw,
					 sw & ZX_QSPI_TX_FIFO_CNT_MASK, 30000);
		if (ret) {
			dev_err(priv->dev, "tx fifo timeout (len %u, sw %#x)\n",
				len, sw);
			return ret;
		}

		sw = min((u32)((sw & ZX_QSPI_TX_FIFO_CNT_MASK) >> 16),
			 full - cnt);
		while (sw--)
			writel(p[cnt++], priv->base + ZX_QSPI_DATA_REG);
	}

	if (len & 3) {
		u32 tail = 0;

		ret = readl_poll_timeout(priv->base + ZX_QSPI_SW_REG, sw,
					 sw & ZX_QSPI_TX_FIFO_CNT_MASK, 30000);
		if (ret) {
			dev_err(priv->dev, "tx fifo timeout on tail (len %u, sw %#x)\n",
				len, sw);
			return ret;
		}

		/* The controller clocks out only BYTE_NUM bytes, so the padded
		 * bytes of this word never reach the flash. */
		memcpy(&tail, (const u8 *)buf + full * 4, len & 3);
		writel(tail, priv->base + ZX_QSPI_DATA_REG);
	}

	return 0;
}

static int zx_qspi_set_speed(struct udevice *bus, uint speed)
{
	struct zx_qspi_priv *priv = dev_get_priv(bus);
	u32 div;

	if (!speed || speed > ZX_LSP_SPI_WCLK_PARENT_HZ)
		return -EINVAL;

	if (priv->speed_hz == speed)
		return 0;

	/* The divider is (register + 1), and must stay within its field. */
	div = DIV_ROUND_UP(ZX_LSP_SPI_WCLK_PARENT_HZ, speed);
	if (div > (1 << ZX_LSP_SPI_WCLK_DIV_WIDTH))
		return -EINVAL;

	clrsetbits_le32(priv->clk,
			GENMASK(ZX_LSP_SPI_WCLK_DIV_SHIFT +
				ZX_LSP_SPI_WCLK_DIV_WIDTH - 1,
				ZX_LSP_SPI_WCLK_DIV_SHIFT),
			(div - 1) << ZX_LSP_SPI_WCLK_DIV_SHIFT);

	priv->speed_hz = ZX_LSP_SPI_WCLK_PARENT_HZ / div;

	return 0;
}

static int zx_qspi_set_mode(struct udevice *bus, uint mode)
{
	/* The controller only ever drives mode 0; nothing to program. */
	if ((mode & SPI_MODE_3) == SPI_MODE_3) {
		dev_err(bus, "SPI mode 3 is not supported\n");
		return -EINVAL;
	}

	return 0;
}

static int zx_qspi_claim_bus(struct udevice *dev)
{
	struct zx_qspi_priv *priv = dev_get_priv(dev->parent);

	/* A single CS is wired to the SPI-NAND die; just enable the block. */
	writel(ZX_QSPI_EN, priv->base + ZX_QSPI_EN_REG);

	return 0;
}

static int zx_qspi_release_bus(struct udevice *dev)
{
	return 0;
}

static int zx_qspi_exec_op(struct spi_slave *slave,
			   const struct spi_mem_op *op)
{
	struct udevice *bus = slave->dev->parent;
	struct zx_qspi_priv *priv = dev_get_priv(bus);
	u32 ctrl0, ctrl1 = 0, ctrl2 = 0, status;
	int ret;

	if (op->data.nbytes > ZX_QSPI_MAX_DATA)
		return -EINVAL;

	ctrl0 = readl(priv->base + ZX_QSPI_CTRL0_REG);
	ctrl0 &= ~(ZX_QSPI_TX_DMA_EN | ZX_QSPI_RX_DMA_EN);
	ctrl0 |= ZX_QSPI_RXFIFO_CLR | ZX_QSPI_TXFIFO_CLR;
	ctrl0 |= ZX_QSPI_TXFIFO_THRES | ZX_QSPI_RXFIFO_THRES;
	ctrl0 |= ZX_QSPI_SCLK_PAUSE_EN;

	if (op->addr.nbytes && op->addr.buswidth) {
		ctrl1 |= ZX_QSPI_ADDR_TX_EN;
		switch (op->addr.buswidth * op->addr.nbytes) {
		case 1:
			ctrl2 |= ADDR_BYTE_WIDTH_8 << ZX_QSPI_ADDR_BYTE_NUM;
			break;
		case 2:
			ctrl2 |= ADDR_BYTE_WIDTH_16 << ZX_QSPI_ADDR_BYTE_NUM;
			break;
		case 3:
			ctrl2 |= ADDR_BYTE_WIDTH_24 << ZX_QSPI_ADDR_BYTE_NUM;
			break;
		case 4:
			ctrl2 |= ADDR_BYTE_WIDTH_32 << ZX_QSPI_ADDR_BYTE_NUM;
			break;
		default:
			dev_err(bus, "bad address width %u\n",
				op->addr.buswidth * op->addr.nbytes);
			return -EIO;
		}
	}

	if (op->dummy.nbytes && op->dummy.buswidth) {
		ctrl1 |= ZX_QSPI_DUMMY_TX_EN;
		ctrl2 |= 0x1 << ZX_QSPI_DUMMY_BYTE_NUM;
	}

	if (op->data.nbytes) {
		if (op->data.dir == SPI_MEM_DATA_IN)
			ctrl1 |= ZX_QSPI_READ_DATA_EN;
		else
			ctrl1 |= ZX_QSPI_WRITE_DATA_EN;

		if (op->data.buswidth == 4)
			ctrl2 |= ZX_QSPI_DATA_MULTI_LINE_EN | ZX_QSPI_TRANS_MOD;
		else if (op->data.buswidth == 2)
			ctrl2 |= ZX_QSPI_DATA_MULTI_LINE_EN;
	}

	writel(ctrl0, priv->base + ZX_QSPI_CTRL0_REG);
	writel(ctrl1, priv->base + ZX_QSPI_CTRL1_REG);
	writel(ctrl2, priv->base + ZX_QSPI_CTRL2_REG);

	writel(ZX_QSPI_INT_ALL_MASK, priv->base + ZX_QSPI_INT_SW_CLR_REG);

	if (op->data.nbytes)
		writel(op->data.nbytes - 1, priv->base + ZX_QSPI_BYTE_NUM_REG);

	if (op->addr.nbytes && op->addr.buswidth)
		writel(op->addr.val, priv->base + ZX_QSPI_ADDR_REG);

	writel(op->cmd.opcode, priv->base + ZX_QSPI_INS_REG);

	writel(ZX_QSPI_START, priv->base + ZX_QSPI_START_REG);

	/* With PIO the FIFO has to be drained while the command is running. */
	if (op->data.nbytes) {
		if (op->data.dir == SPI_MEM_DATA_IN)
			ret = zx_qspi_read_fifo(priv, op->data.nbytes,
						op->data.buf.in);
		else
			ret = zx_qspi_write_fifo(priv, op->data.nbytes,
						 op->data.buf.out);
		if (ret)
			return ret;
	}

	ret = readl_poll_timeout(priv->base + ZX_QSPI_INT_RAW_REG, status,
				 status & ZX_QSPI_INT_CMD_END, 100000);
	if (ret) {
		dev_err(bus, "transfer did not complete (status %#x)\n", status);
		return ret;
	}

	if (status & ZX_QSPI_INT_FMT_ERR) {
		dev_err(bus, "controller reported a format error (%#x)\n",
			status);
		return -EIO;
	}

	return 0;
}

static bool zx_qspi_supports_op(struct spi_slave *slave,
				const struct spi_mem_op *op)
{
	if (!spi_mem_default_supports_op(slave, op))
		return false;

	/*
	 * The block can drive the address phase on two or four lines, but the
	 * boards here only ever ask for single-line addressing with up to
	 * 4-byte addresses and single/dual data phases.
	 */
	if (op->addr.nbytes > 4)
		return false;
	if (op->data.nbytes > ZX_QSPI_MAX_DATA)
		return false;
	if (op->data.buswidth > 4)
		return false;

	return true;
}

static int zx_qspi_adjust_op_size(struct spi_slave *slave,
				  struct spi_mem_op *op)
{
	if (op->data.nbytes > ZX_QSPI_MAX_DATA)
		op->data.nbytes = ZX_QSPI_MAX_DATA;

	return 0;
}

static const struct spi_controller_mem_ops zx_qspi_mem_ops = {
	.exec_op = zx_qspi_exec_op,
	.supports_op = zx_qspi_supports_op,
	.adjust_op_size = zx_qspi_adjust_op_size,
};

static const struct dm_spi_ops zx_qspi_ops = {
	.claim_bus = zx_qspi_claim_bus,
	.release_bus = zx_qspi_release_bus,
	.set_speed = zx_qspi_set_speed,
	.set_mode = zx_qspi_set_mode,
	.mem_ops = &zx_qspi_mem_ops,
};

static int zx_qspi_probe(struct udevice *dev)
{
	struct zx_qspi_priv *priv = dev_get_priv(dev);
	u32 reg;
	int ret;

	priv->dev = dev;
	priv->base = dev_read_addr_ptr(dev);
	if (!priv->base)
		return -EINVAL;

	priv->clk = (void __iomem *)ZX_LSP0_BASE + ZX_LSP0_SPI_CLK;

	/* Ungate both clocks before touching the controller. */
	setbits_le32(priv->clk, ZX_LSP_SPI_PCLK_EN | ZX_LSP_SPI_WCLK_EN);
	udelay(10);

	writel(ZX_QSPI_EN, priv->base + ZX_QSPI_EN_REG);
	ret = readl_poll_timeout(priv->base + ZX_QSPI_EN_REG, reg,
				 reg & ZX_QSPI_EN_BACK, 10000);
	if (ret) {
		dev_err(dev, "controller refused to start (EN=%#x)\n", reg);
		return ret;
	}

	writel(ZX_QSPI_SCLK_PAUSE_EN, priv->base + ZX_QSPI_CTRL0_REG);
	writel(0, priv->base + ZX_QSPI_INT_EN_REG);

	/* Ensure a sane sampling point, as the vendor driver does. */
	reg = readl(priv->base + ZX_QSPI_TIMING_REG);
	if (!((reg >> 16) & GENMASK(1, 0))) {
		reg |= 1 << 16;
		writel(reg, priv->base + ZX_QSPI_TIMING_REG);
	}

	/* Default to 50 MHz until the slave asks for something else. */
	priv->speed_hz = 0;
	zx_qspi_set_speed(dev, 50000000);

	ret = readl(priv->base + ZX_QSPI_SW_REG) >> 16;
	if (ret != ZX_QSPI_FIFO_SIZE)
		dev_info(dev, "unexpected FIFO depth %d\n", ret);

	return 0;
}

static const struct udevice_id zx_qspi_ids[] = {
	{ .compatible = "zte,zx279128s-spifc" },
	{ .compatible = "zte,zx29-qspi" },
	{ }
};

U_BOOT_DRIVER(zx_qspi) = {
	.name	= "zx_qspi",
	.id	= UCLASS_SPI,
	.of_match = zx_qspi_ids,
	.ops	= &zx_qspi_ops,
	.priv_auto = sizeof(struct zx_qspi_priv),
	.probe	= zx_qspi_probe,
};
