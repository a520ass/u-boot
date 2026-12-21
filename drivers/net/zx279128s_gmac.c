// SPDX-License-Identifier: GPL-2.0+
/*
 * ZTE ZX279128S GMAC driver for U-Boot
 *
 * The ZX279128S integrates a five-port gigabit switch with a traffic manager
 * (TM), a buffer management unit (BMU), a packet processor (PP) and a DMA
 * engine.  All frames pass through buffers of the BMU pool, which lives in a
 * 16 MiB DMA arena.  This is a minimal, U-Boot-appropriate port of the vendor
 * Linux driver (zx279128s-eth.c, Copyright 2026 Navid Ghahremani): only one
 * port is exposed, there are no interrupts/NAPI (U-Boot polls), and no PPE
 * flow offload.  The initialization sequence and descriptor layouts are kept
 * byte-for-byte compatible with the Linux driver and the stock firmware.
 *
 * The ZX5201 integrated PHY is driven through a private MDIO controller.  Its
 * config_init() sequence (SerDes + LED setup from the vendor firmware) is
 * applied before the link is used.
 */

#include <cpu_func.h>
#include <dm.h>
#include <env.h>
#include <log.h>
#include <malloc.h>
#include <miiphy.h>
#include <net.h>
#include <net-common.h>
#include <wait_bit.h>
#include <asm/cache.h>
#include <asm/global_data.h>
#include <dm/device_compat.h>
#include <linux/bitfield.h>
#include <linux/bitops.h>
#include <linux/byteorder/generic.h>
#include <linux/delay.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/kernel.h>

DECLARE_GLOBAL_DATA_PTR;

/* Top CRM: the traffic manager (TM) inside the GMAC is held in reset out
 * of the bootloader.  The vendor Linux driver drops it via
 * resets = <&topcrm ZX279128S_RESET_TM> (reset_control_reset) before it
 * touches any MAC/TM register.  ZX279128S_RESET_TM is reset-line index 5,
 * which maps to CRM+0x08 mask BIT(3) (see zx279128s_top_resets[] in
 * clk-zx279128s.c); deassert = set bit.  Without this, the first read of a
 * MAC-port register (base + 0x200000) takes a data abort because that
 * register domain is still reset/gated. */
#define ZX_TOP_CRM_BASE		0x94000000
#define ZX_CRM_TM_RESET_REG	0x08
#define ZX_CRM_TM_RESET		BIT(3)

/* ---- GMAC register offsets (from block base 0x92000000) ------------- */
#define ZX_GLB_RESET		0x000008
#define ZX_GLB_CLK_CTRL		0x040018
#define ZX_GLB_CLK_CTRL_BITS	GENMASK(1, 0)
#define ZX_GLB_PORT_CLK_EN	0x04001c

#define ZX_SW_PORT_FILTER(p)	(0x1c0060 + 4 * (p))
#define ZX_SW_PORT_FILTER_BITS	GENMASK(25, 23)
#define ZX_SW_FWD_CTRL		0x1cc000
#define ZX_SW_FWD_CTRL_ON	17

#define ZX_SPA_UP_REG_PKT_EN	0x1d4000
#define ZX_SPA_DN_REG_PKT_EN	0x1d4040
#define ZX_SPA_TRAP_DMAC	0x1d41a0
#define ZX_SPA_TRAP_PROTO	0x1d41c0
#define ZX_SPA_TRAP_ETH_TYPE	0x1d41c4
#define ZX_SPA_PORT_EN(i)	(0x1d428c + 4 * (i))

/* MAC ports 0-4 */
#define ZX_MAC_BASE		0x200000
#define ZX_PORT_STRIDE		0x040000
#define ZX_MAC_PORT(p)		(ZX_MAC_BASE + (p) * ZX_PORT_STRIDE)
#define ZX_MAC_CTRL		0x000
#define ZX_MAC_CTRL_EN		GENMASK(1, 0)
/* Vendor's per-port default word: 100M/full RGMII plus the port-mode bits.
 * Speed/duplex are overwritten from the PHY right after link comes up. */
#define ZX_PORT_CTRL_DEFAULT	0x00bbe000
#define ZX_MAC_CTRL_FD		BIT(13)
#define ZX_MAC_CTRL_100		BIT(14)
#define ZX_MAC_CTRL_MII		BIT(15)

/* Traffic manager */
#define ZX_TM_BASE		0x340000
#define ZX_TM_CTRL		(ZX_TM_BASE + 0x00)
#define ZX_TM_CTRL_BIT6		BIT(6)
#define ZX_TM_CONFIG_START	(ZX_TM_BASE + 0x04)
#define ZX_TM_TAB0_ADDR		(ZX_TM_BASE + 0xe8)
#define ZX_TM_TAB1_ADDR		(ZX_TM_BASE + 0xec)
#define ZX_TM_BUF_F0		(ZX_TM_BASE + 0xf0)
#define ZX_TM_BUF_START		(ZX_TM_BASE + 0xf4)
#define ZX_TM_BUF_END		(ZX_TM_BASE + 0xf8)
#define ZX_TM_TAB_LIMIT		(ZX_TM_BASE + 0xfc)
#define ZX_TM_INT_STATUS	(ZX_TM_BASE + 0x100)
#define ZX_TM_INT_MASK		(ZX_TM_BASE + 0x104)
#define ZX_TM_INT_RX		GENMASK(1, 0)

#define ZX_TM_IND_CMD		(ZX_TM_BASE + 0x4014)
#define ZX_TM_IND_INDEX		GENMASK(21, 0)
#define ZX_TM_IND_TABLE		GENMASK(26, 22)
#define ZX_TM_IND_READ		BIT(27)
#define ZX_TM_IND_STATUS	(ZX_TM_BASE + 0x4018)
#define ZX_TM_IND_READY		BIT(0)
#define ZX_TM_IND_DATA(i)	(ZX_TM_BASE + 0x401c + 4 * (i))
#define ZX_TM_TABLE_QUEUE	0
#define ZX_TM_TABLE_QUEUE_USE	1
#define ZX_TM_TABLE_RED		2
#define ZX_TM_TABLE_SCHED	4

#define ZX_RX_REL_CTRL		(ZX_TM_BASE + 0x4064)
#define ZX_RX_REL_BUSY		BIT(0)
#define ZX_RX_REL_DATA		(ZX_TM_BASE + 0x4068)
#define ZX_RX_REL_QUEUE		GENMASK(2, 0)
#define ZX_RX_REL_CLASS		BIT(3)
#define ZX_RX_REL_COUNT		GENMASK(13, 4)

/* Buffer management unit */
#define ZX_BMU_BASE		(ZX_TM_BASE + 0x8000)
#define ZX_BMU_CTRL		(ZX_BMU_BASE + 0x00)
#define ZX_BMU_CTRL_EN		BIT(0)
#define ZX_BMU_CFG1		(ZX_BMU_BASE + 0x04)
#define ZX_BMU_CFG2		(ZX_BMU_BASE + 0x08)
#define ZX_BMU_BUF_ID		(ZX_BMU_BASE + 0x0c)
#define ZX_BMU_BUF_ID_VALID	BIT(31)
#define ZX_BMU_BUF_ID_BP	GENMASK(15, 0)
#define ZX_BMU_BUF_FREE		(ZX_BMU_BASE + 0x10)
#define ZX_BMU_BUF_ALLOC	(ZX_BMU_BASE + 0x14)
#define ZX_BMU_BUF_ALLOC_REQ	BIT(0)
#define ZX_BMU_BUF_ALLOC_BUSY	GENMASK(1, 0)
#define ZX_BMU_FREE_STATUS	(ZX_BMU_BASE + 0xdc)
#define ZX_BMU_FREE_SLOTS	GENMASK(8, 3)
#define ZX_BMU_THRES1		(ZX_BMU_BASE + 0x48)
#define ZX_BMU_THRES2		(ZX_BMU_BASE + 0x4c)
#define ZX_BMU_PTR_RD		GENMASK(15, 0)
#define ZX_BMU_LIMIT1		(ZX_BMU_BASE + 0x58)
#define ZX_BMU_LIMIT2		(ZX_BMU_BASE + 0x5c)

/* DMA engine */
#define ZX_DMA_BASE		(ZX_TM_BASE + 0x10000)
#define ZX_DMA_CTRL		(ZX_DMA_BASE + 0x00)
#define ZX_DMA_CTRL_EN		GENMASK(19, 16)
#define ZX_DMA_CTRL_BIT21	BIT(21)
#define ZX_DMA_RX_IRQ_TIMER	(ZX_DMA_BASE + 0x30)
#define ZX_DMA_RX_IRQ_FRAMES	(ZX_DMA_BASE + 0x34)
#define ZX_DMA_RING_CFG		(ZX_DMA_BASE + 0x3c)
#define ZX_DMA_AREA50		(ZX_DMA_BASE + 0x50)
#define ZX_DMA_TX_RING		(ZX_DMA_BASE + 0x60)
#define ZX_DMA_TX_START		(ZX_DMA_BASE + 0x64)
#define ZX_DMA_TX_DONE		(ZX_DMA_BASE + 0x68)
#define ZX_DMA_RX_QUEUE_CNT(q)	(ZX_DMA_BASE + 0x100 + ((q) * 4))

/* Packet processor / bridge */
#define ZX_PP_RESET		0x380000
#define ZX_SBRG_PORT_CTRL	0x388004
#define ZX_SBRG_LEARN		0x3881c0
#define ZX_SBRG_IND_CMD		0x388014
#define ZX_SBRG_IND_DONE	0x388018
#define ZX_SBRG_IND_DATA(i)	(0x38801c + 4 * (i))
#define ZX_SBRG_MEM_VLAN	4
#define ZX_SBRG_VLAN_VALID	BIT(0)
#define ZX_SBRG_VLAN_MEMBER(bp)	(1 << (2 * (bp) + 2))
#define ZX_BRPORT(p)		((p) + 1)

/* ---- Sizes / arena layout ------------------------------------------ */
#define ZX_NUM_PORTS		5
#define ZX_PORT_TX_QUEUE(p)	(40 + (p))
#define ZX_NUM_BUFFERS		4096
#define ZX_BUF_SIZE		2048
#define ZX_BUF_POOL_SIZE	(ZX_NUM_BUFFERS * ZX_BUF_SIZE)
#define ZX_TAB0_ENTRIES		ZX_NUM_BUFFERS
#define ZX_TAB1_ENTRIES		512
#define ZX_NUM_TX_DESC		1024
#define ZX_TX_QUEUE_LIMIT	256
#define ZX_RX_IRQ_FRAMES	64
#define ZX_RX_IRQ_USECS		500
#define ZX_NUM_RX_DESC		1024
#define ZX_DESC_SIZE		16
#define ZX_RX_QUEUE_STRIDE	0x4000
#define ZX_RX_QUEUES		8
#define ZX_BMU_FIRST_FILL_MAX	256

#define ZX_DMA_ARENA_SIZE	0x1000000
#define ZX_TAB0_OFFSET		0x800000
#define ZX_TAB1_OFFSET		0x808000
#define ZX_RX_OFFSET		0xa00000
#define ZX_AREA50_OFFSET	0xb00000
#define ZX_TX_OFFSET		0xc00000

#define ETH_ZLEN		60
#define ETH_HLEN		14

/* ---- MDIO controller (private) ------------------------------------- */
#define MDIO_BASE		0x9a101000
#define ZX_MDIO_DATA_WR		0x04
#define ZX_MDIO_DATA_RD		0x08
#define ZX_MDIO_CFG		0x0c
#define ZX_MDIO_STATUS		0x10
#define ZX_MDIO_STATUS_DONE	BIT(0)
#define ZX_MDIO_CMD		0x14
#define ZX_MDIO_CMD_REG		GENMASK(4, 0)
#define ZX_MDIO_CMD_ADDR	GENMASK(9, 5)
#define ZX_MDIO_CMD_WR		BIT(10)
#define ZX_MDIO_CMD_RD		BIT(11)
#define ZX_MDIO_CMD_CLK_DIV	BIT(12)
#define ZX_MDIO_CMD_START	BIT(14)

/* ZX5201 PHY */
#define PHY_ID_ZX5201		0x84b95011
#define ZX5201_REG18		18
#define ZX5201_EXT_ADDR		16
#define ZX5201_EXT_DATA		17
#define ZX5201_REG29		29
#define ZX5201_SDS_WDATA_LO	16
#define ZX5201_SDS_WDATA_HI	17
#define ZX5201_SDS_CMD		18
#define ZX5201_SDS_RDATA_LO	20
#define ZX5201_SDS_RDATA_HI	21
#define ZX5201_SDS_REG22	22
#define ZX5201_SDS_REG27	27

/* Standard PHY register numbers (values reused from miiphy.h where present).
 * Use ZX_-prefixed bit names to avoid clashing with the BMCR and BMSR bit
 * macros defined by miiphy.h. */
#define ZX_MII_BMCR		0x00
#define ZX_MII_BMSR		0x01
#define ZX_BMCR_ANENABLE	BIT(12)
#define ZX_BMCR_ANRESTART	BIT(9)
#define ZX_BMCR_RESET		BIT(15)
#define ZX_BMSR_LINK_STATUS	BIT(2)
#define ZX_BMSR_ANEGCOMPLETE	BIT(5)

/* GM630 exposes four RJ45 ports through the internal 5-port switch:
 *   port0 = WAN  (PHY 10), port1..3 = LAN1..3 (PHY 11..13),
 *   port4 = CPU/DMA port.  All four copper PHYs are ZX5201 GbE PHYs.
 * The switch VLAN bridges all four ports (see zx_sw_init_vlans), so a link
 * on ANY port reaches the CPU port.  We drive all four PHYs here so U-Boot
 * works no matter which port the cable is plugged into.
 *
 * ZX_UBOOT_PORT / ZX_UBOOT_PHYADDR are only the default for the single
 * netdev's trap-DMAC setup; phy_port[]/phy_addr[] drive all four. */
#define ZX_UBOOT_PORT		0
#define ZX_UBOOT_PHYADDR	10
#define ZX_NUM_PHY_PORTS	4
static const u8 zx_phy_port[ZX_NUM_PHY_PORTS] = { 0, 1, 2, 3 };
static const u8 zx_phy_addr[ZX_NUM_PHY_PORTS] = { 10, 11, 12, 13 };

struct zx_gmac_priv {
	void __iomem *base;
	void __iomem *mdio;
	u8 *arena;		/* 16 MiB DMA arena, cache-line aligned */
	u32 arena_dma;		/* physical address of arena */
	u16 *tab0;
	u32 tab0_dma;
	u16 *tab1;
	u32 tab1_dma;
	u8 *rx_ring;
	u32 rx_ring_dma;
	u8 *tx_ring;
	u32 tx_ring_dma;
	u8 *buf_pool;
	u32 buf_pool_dma;
	u32 tx_cur;
	u32 tx_pending;
	u32 rx_cur;
	u32 bmu_free_slots;
	u8 mac_addr[6];
	int phyaddr;
	int active_port;	/* egress port that last had RX traffic */
	bool phys_inited;	/* PHYs configured + ANEG kicked once */
	u8 aneg_retries;	/* hard-reset/re-arm attempts this boot */
	struct mii_dev *mii_bus;	/* MDIO bus exposed to the mii command */
};

/* ---- small helpers -------------------------------------------------- */
static inline u32 zx_read(void __iomem *base, u32 off)
{
	return readl(base + off);
}

static inline void zx_write(void __iomem *base, u32 off, u32 val)
{
	writel(val, base + off);
}

/* MDIO bit-bang via the private controller */
static int zx_mdio_xfer(void __iomem *mdio, u32 op, int addr, int reg, u16 data)
{
	u32 cmd, val;

	zx_write(mdio, ZX_MDIO_CMD, zx_read(mdio, ZX_MDIO_CMD) & ~ZX_MDIO_CMD_START);
	zx_write(mdio, ZX_MDIO_STATUS, 0);

	cmd = zx_read(mdio, ZX_MDIO_CMD);
	cmd &= ~(ZX_MDIO_CMD_WR | ZX_MDIO_CMD_RD | ZX_MDIO_CMD_ADDR |
		 ZX_MDIO_CMD_REG);
	cmd |= op | FIELD_PREP(ZX_MDIO_CMD_ADDR, addr) |
	       FIELD_PREP(ZX_MDIO_CMD_REG, reg);
	if (op == ZX_MDIO_CMD_WR)
		zx_write(mdio, ZX_MDIO_DATA_WR, data);
	zx_write(mdio, ZX_MDIO_CMD, cmd | ZX_MDIO_CMD_START);

	if (readl_poll_timeout(mdio + ZX_MDIO_STATUS, val,
			       val & ZX_MDIO_STATUS_DONE, 2000))
		return -ETIMEDOUT;

	zx_write(mdio, ZX_MDIO_STATUS, 0);
	zx_write(mdio, ZX_MDIO_CMD, zx_read(mdio, ZX_MDIO_CMD) & ~ZX_MDIO_CMD_START);
	return 0;
}

static int zx_mdio_read(void __iomem *mdio, int addr, int reg)
{
	if (zx_mdio_xfer(mdio, ZX_MDIO_CMD_RD, addr, reg, 0))
		return -ETIMEDOUT;
	return zx_read(mdio, ZX_MDIO_DATA_RD) & 0xffff;
}

static int zx_mdio_write(void __iomem *mdio, int addr, int reg, u16 val)
{
	return zx_mdio_xfer(mdio, ZX_MDIO_CMD_WR, addr, reg, val);
}

/*
 * The block above speaks to the PHY through the GMAC's private MDIO engine.
 * Register it as an mii bus too, so that "mii info/read/write" work instead
 * of reporting "NULL device name!" (nothing else ever calls mdio_register()
 * on this SoC).
 */
static int zx_mdio_bus_read(struct mii_dev *bus, int addr, int devad, int reg)
{
	struct zx_gmac_priv *priv = bus->priv;

	return zx_mdio_read(priv->mdio, addr, reg);
}

static int zx_mdio_bus_write(struct mii_dev *bus, int addr, int devad, int reg,
			     u16 val)
{
	struct zx_gmac_priv *priv = bus->priv;

	return zx_mdio_write(priv->mdio, addr, reg, val);
}

/* ZX5201 PHY config_init: sequence from the vendor firmware / Linux driver.
 * The SerDes interface lives at PHY address + 1. */
static int zx5201_config_init(void __iomem *mdio, int addr)
{
	static const u16 led_regs[] = { 0xb409, 0xb407, 0xb406, 0xb408 };
	int i, hi, lo, ret;
	int sds = addr + 1;

	zx_mdio_write(mdio, addr, ZX5201_REG18, 0x8402);
	zx_mdio_write(mdio, sds, ZX5201_SDS_REG22, 0x0a0f);
	zx_mdio_write(mdio, sds, ZX5201_SDS_REG27, 0x0800);
	zx_mdio_write(mdio, addr, ZX5201_REG29, 0x0355);

	/* ext write: address reg 16, data reg 17 */
	zx_mdio_write(mdio, addr, ZX5201_EXT_ADDR, 0xb62d);
	zx_mdio_write(mdio, addr, ZX5201_EXT_DATA, 0x0006);

	/* Indirect RMW of SerDes register 4 */
	zx_mdio_write(mdio, sds, ZX5201_SDS_CMD, 0x0004);
	hi = zx_mdio_read(mdio, sds, ZX5201_SDS_RDATA_HI);
	lo = zx_mdio_read(mdio, sds, ZX5201_SDS_RDATA_LO);
	if (hi >= 0 && lo >= 0) {
		zx_mdio_write(mdio, sds, ZX5201_SDS_WDATA_HI,
			      (hi & 0xc1ff) | 0x2800);
		zx_mdio_write(mdio, sds, ZX5201_SDS_WDATA_LO, lo);
		zx_mdio_write(mdio, sds, ZX5201_SDS_CMD, 0x0204);
	}
	ret = zx_mdio_read(mdio, sds, ZX5201_SDS_REG22);
	if (ret >= 0)
		zx_mdio_write(mdio, sds, ZX5201_SDS_REG22, (ret & 0xfff3) | 0x0004);

	for (i = 0; i < ARRAY_SIZE(led_regs); i++) {
		zx_mdio_write(mdio, addr, ZX5201_EXT_ADDR, led_regs[i]);
		zx_mdio_write(mdio, addr, ZX5201_EXT_DATA, 0);
	}
	return 0;
}

/* ---- BMU / TM helpers ---------------------------------------------- */
static void zx_bmu_table_init(u16 *tab, unsigned int entries)
{
	unsigned int i;

	for (i = 0; i < entries; i++)
		tab[i] = i < ZX_BMU_FIRST_FILL_MAX ? cpu_to_le16(i) : cpu_to_be16(i);
}

static void zx_bmu_table_fixup_one(struct zx_gmac_priv *priv, u16 *tab,
				   unsigned int entries, u32 ptr_reg)
{
	unsigned int i, done, prev, tries = 100;

	done = zx_read(priv->base, ptr_reg) & ZX_BMU_PTR_RD;
	do {
		prev = done;
		udelay(100);
		done = zx_read(priv->base, ptr_reg) & ZX_BMU_PTR_RD;
	} while (done != prev && --tries);

	if (!tries || done >= ZX_BMU_FIRST_FILL_MAX)
		done = 0;

	for (i = done; i < min(entries, ZX_BMU_FIRST_FILL_MAX); i++)
		tab[i] = cpu_to_be16(i);
}

static int zx_tm_write(struct zx_gmac_priv *priv, u32 table, u32 index,
		       const u32 data[4])
{
	void __iomem *base = priv->base;
	u32 val;

	if (readl_poll_timeout(base + ZX_TM_IND_STATUS, val,
			       val & BIT(0), 1000))
		return -ETIMEDOUT;
	zx_write(base, ZX_TM_IND_CMD,
		 FIELD_PREP(ZX_TM_IND_INDEX, index) |
		 FIELD_PREP(ZX_TM_IND_TABLE, table));
	zx_write(base, ZX_TM_IND_DATA(3), data[3]);
	zx_write(base, ZX_TM_IND_DATA(2), data[2]);
	zx_write(base, ZX_TM_IND_DATA(1), data[1]);
	zx_write(base, ZX_TM_IND_DATA(0), data[0]);
	return 0;
}

static int zx_tm_read0(struct zx_gmac_priv *priv, u32 table, u32 index, u32 *data)
{
	void __iomem *base = priv->base;
	u32 val;

	if (readl_poll_timeout(base + ZX_TM_IND_STATUS, val, val & BIT(0), 1000))
		return -ETIMEDOUT;
	zx_write(base, ZX_TM_IND_CMD,
		 FIELD_PREP(ZX_TM_IND_INDEX, index) |
		 FIELD_PREP(ZX_TM_IND_TABLE, table) | ZX_TM_IND_READ);
	if (readl_poll_timeout(base + ZX_TM_IND_STATUS, val, val & BIT(0), 1000))
		return -ETIMEDOUT;
	*data = zx_read(base, ZX_TM_IND_DATA(0));
	return 0;
}

static int zx_tm_init(struct zx_gmac_priv *priv)
{
	static const u32 queue[4] = { 0x00800400, 0, 0, 0 };
	static const u32 red[4] = { 0x00200020, 0, 0, 0 };
	static const u32 scheduler[4] = {
		0xff803fff, 0x0100ff80, 0x00100200, 32
	};
	u32 cpu_queue[4] = { 0, 0, 0, 0 };
	u32 used, limit;
	int i, ret;

	/* CPU queues 0-15 feed the RX ring.  Account for frames a prior TFTP
	 * left counted so a TFTP-booted U-Boot can still receive. */
	for (i = 0; i < 16; i++) {
		ret = zx_tm_read0(priv, 1, i, &used);
		if (ret)
			return ret;
		used = (used & 0x7ff) + ((used >> 11) & 0x7fff);
		limit = 1023 + used;
		cpu_queue[0] = min(limit, 0x7ffU) |
			       (limit - min(limit, 0x7ffU)) << 11;
		ret = zx_tm_write(priv, 0, i, cpu_queue);
		if (ret)
			return ret;
	}
	for (i = 16; i < 400; i++) {
		ret = zx_tm_write(priv, 0, i, queue);
		if (ret)
			return ret;
	}
	for (i = 0; i < 384; i++) {
		ret = zx_tm_write(priv, 2, i, red);
		if (ret)
			return ret;
		ret = zx_tm_write(priv, 4, i, scheduler);
		if (ret)
			return ret;
	}
	return 0;
}

static void zx_pp_init(struct zx_gmac_priv *priv)
{
	void __iomem *base = priv->base;

	zx_write(base, ZX_PP_RESET, 2);
	udelay(2000);
	zx_write(base, ZX_SBRG_PORT_CTRL, 0x000200ff);
	zx_write(base, 0x388008, 0x0000dfdf);
	zx_write(base, ZX_SBRG_LEARN, 0x00000000);
	zx_write(base, 0x388340, 0xff5ffdff);
	zx_write(base, 0x388344, 0x0000003e);
	zx_write(base, 0x388380, 0x0000003f);
	zx_write(base, 0x38863c, 0xaaaaaaaa);
	zx_write(base, 0x3881c4, 0x00005555);
	zx_write(base, 0x388188, 0x000bf874);
	zx_write(base, 0x3882c0, 0x000000ff);
	zx_write(base, 0x388300, 0x0000ffff);
	zx_write(base, 0x388304, 0x0000003e);
	zx_write(base, 0x38c080, 0x0000309a);
	zx_write(base, 0x38c088, 0);
	zx_write(base, 0x38c0cc, 1);
	zx_write(base, 0x3a0010, 0);
	zx_write(base, 0x3a0014, 0);
}

static void zx_sw_init_vlans(struct zx_gmac_priv *priv)
{
	void __iomem *base = priv->base;
	u32 entry = ZX_SBRG_VLAN_VALID;
	int i, vid;

	for (i = 0; i < ZX_NUM_PORTS; i++)
		entry |= ZX_SBRG_VLAN_MEMBER(ZX_BRPORT(i));
	for (vid = 2; vid < 4094; vid++) {
		/* zx_sbrg_ind(): write command, then wait for DONE bit. */
		zx_write(base, ZX_SBRG_IND_CMD, ZX_SBRG_MEM_VLAN << 22 | vid);
		if (readl_poll_timeout(base + ZX_SBRG_IND_DONE, i,
				       i & 1, 1000))
			return;
		zx_write(base, ZX_SBRG_IND_DATA(0), entry);
	}
}

static int zx_hw_init(struct zx_gmac_priv *priv)
{
	void __iomem *base = priv->base;
	static const int port_to_sw_idx[8] = { 0, 1, 2, 3, 4, -1, 5, 6 };
	void __iomem *crm = (void __iomem *)ZX_TOP_CRM_BASE;
	u32 val;
	int i, ret;

	/* 0a. Deassert the traffic-manager reset in Top CRM (kernel's
	 * reset_control_reset): assert (clear bit), 1 ms, deassert (set bit).
	 * This also clears the TM's stale queue usage from any prior TFTP.
	 * Must happen BEFORE touching any GMAC MAC/TM register, otherwise
	 * those (still-gated) reads generate a data abort. */
	val = readl(crm + ZX_CRM_TM_RESET_REG);
	writel(val & ~ZX_CRM_TM_RESET, crm + ZX_CRM_TM_RESET_REG);
	udelay(1000);
	val = readl(crm + ZX_CRM_TM_RESET_REG);
	writel(val | ZX_CRM_TM_RESET, crm + ZX_CRM_TM_RESET_REG);
	udelay(10);

	/* 0. Master reset, quiesce ports/DMA/BMU */
	zx_write(base, ZX_GLB_RESET, 0);
	udelay(10);
	zx_write(base, ZX_GLB_RESET, 0xffffffff);
	for (i = 0; i < ZX_NUM_PORTS; i++)
		zx_write(base, ZX_MAC_PORT(i) + ZX_MAC_CTRL,
			 zx_read(base, ZX_MAC_PORT(i) + ZX_MAC_CTRL) & ~ZX_MAC_CTRL_EN);
	val = zx_read(base, ZX_DMA_CTRL);
	zx_write(base, ZX_DMA_CTRL, (val & ~ZX_DMA_CTRL_EN) | ZX_DMA_CTRL_BIT21);
	zx_write(base, ZX_BMU_CTRL, 0);
	zx_write(base, ZX_TM_INT_MASK, ~0);
	mdelay(20);

	/* 1. Clock gating */
	zx_write(base, ZX_GLB_CLK_CTRL,
		 zx_read(base, ZX_GLB_CLK_CTRL) & ~ZX_GLB_CLK_CTRL_BITS);
	zx_write(base, ZX_GLB_PORT_CLK_EN, GENMASK(ZX_NUM_PORTS - 1, 0));
	zx_pp_init(priv);
	zx_sw_init_vlans(priv);

	/* 2. Free-buffer tables + TM tables */
	zx_bmu_table_init(priv->tab0, ZX_TAB0_ENTRIES);
	zx_bmu_table_init(priv->tab1, ZX_TAB1_ENTRIES);
	ret = zx_tm_init(priv);
	if (ret)
		return ret;

	/* 3. TM buffer pool */
	zx_write(base, ZX_TM_TAB0_ADDR, priv->tab0_dma);
	zx_write(base, ZX_TM_TAB1_ADDR, priv->tab1_dma);
	zx_write(base, ZX_TM_TAB_LIMIT, 0x08000800);
	zx_write(base, ZX_TM_BUF_START, priv->buf_pool_dma);
	zx_write(base, ZX_TM_BUF_END, priv->buf_pool_dma + ZX_BUF_POOL_SIZE);
	zx_write(base, ZX_TM_BUF_F0, priv->rx_ring_dma);
	zx_write(base, ZX_TM_CONFIG_START, 16);

	zx_write(base, ZX_DMA_BASE + 0x28, 1);
	zx_write(base, ZX_DMA_BASE + 0x2c, 1);
	zx_write(base, ZX_DMA_RX_IRQ_TIMER, ZX_RX_IRQ_USECS * 50);
	zx_write(base, ZX_DMA_RX_IRQ_FRAMES, ZX_RX_IRQ_FRAMES);
	zx_write(base, ZX_DMA_BASE + 0x04, 0x7f);
	zx_write(base, ZX_DMA_BASE + 0x20, 32);
	zx_write(base, ZX_DMA_BASE + 0x24, 32);
	zx_write(base, ZX_DMA_BASE + 0x388, 0x00131217);
	zx_write(base, ZX_TM_CTRL, zx_read(base, ZX_TM_CTRL) | ZX_TM_CTRL_BIT6);

	/* 4. BMU */
	zx_write(base, ZX_BMU_CTRL, 0);
	zx_write(base, ZX_BMU_CFG1, 0x0104c040);
	zx_write(base, ZX_BMU_CFG2, 0x0104c040);
	zx_write(base, ZX_BMU_LIMIT1, ZX_NUM_BUFFERS / 32 - 1);
	zx_write(base, ZX_BMU_LIMIT2, 15);
	zx_write(base, ZX_BMU_THRES1, ZX_NUM_BUFFERS << 16);
	zx_write(base, ZX_BMU_THRES2, 0x2000000);
	zx_write(base, ZX_BMU_BUF_ALLOC, 0);
	zx_write(base, ZX_BMU_CTRL, ZX_BMU_CTRL_EN);
	zx_bmu_table_fixup_one(priv, priv->tab0, ZX_TAB0_ENTRIES, ZX_BMU_THRES1);
	zx_bmu_table_fixup_one(priv, priv->tab1, ZX_TAB1_ENTRIES, ZX_BMU_THRES2);
	zx_write(base, 0x3a00e0, 17);

	/* 5. DMA descriptor rings */
	memset(priv->tx_ring, 0, ZX_NUM_TX_DESC * ZX_DESC_SIZE);
	memset(priv->rx_ring, 0, ZX_RX_QUEUES * ZX_RX_QUEUE_STRIDE);
	priv->tx_cur = 0;
	priv->tx_pending = 0;
	priv->rx_cur = 0;
	priv->bmu_free_slots = 0;
	zx_write(base, ZX_DMA_AREA50, priv->buf_pool_dma + ZX_AREA50_OFFSET);
	zx_write(base, ZX_DMA_TX_RING, priv->tx_ring_dma);
	zx_write(base, ZX_DMA_RING_CFG, 0x00400040);
	(void)zx_read(base, ZX_DMA_TX_DONE);

	/* 6. Switch forwarding + traps */
	zx_write(base, ZX_SW_FWD_CTRL, ZX_SW_FWD_CTRL_ON);
	for (i = 0; i < 8; i++) {
		int idx = port_to_sw_idx[i];

		if (idx >= 0)
			zx_write(base, ZX_SPA_PORT_EN(idx), 1);
	}
	zx_write(base, ZX_SPA_UP_REG_PKT_EN, 0xffffffff);
	zx_write(base, ZX_SPA_UP_REG_PKT_EN + 4, 0xffffffff);
	zx_write(base, ZX_SPA_DN_REG_PKT_EN, 0xffffffff);
	zx_write(base, ZX_SPA_DN_REG_PKT_EN + 4, 0xffffffff);
	zx_write(base, ZX_SPA_TRAP_ETH_TYPE, 0x0806 << 16 | 0x86dd);
	zx_write(base, ZX_SPA_TRAP_ETH_TYPE + 4, 0x0800 << 16 | 0x8100);
	zx_write(base, ZX_SPA_TRAP_PROTO, 0);
	for (i = 0; i < ZX_NUM_PORTS; i++) {
		val = zx_read(base, ZX_SW_PORT_FILTER(i));
		zx_write(base, ZX_SW_PORT_FILTER(i), val & ~ZX_SW_PORT_FILTER_BITS);
	}

	/* 7. MAC ports */
	for (i = 0; i < ZX_NUM_PORTS; i++) {
		void __iomem *pb = base + ZX_MAC_PORT(i);

		zx_write(pb, 0x000, 0x00bbe000);
		zx_write(pb, 0x008, 0x80000001);
		zx_write(pb, 0x004, 0x0000fffe);
		zx_write(pb, 0x0e0, 0x00011200);
		zx_write(pb, 0xd00, 50);
		zx_write(pb, 0xd30, 168);
		zx_write(pb, 0x070, 0x00300002);
		zx_write(pb, 0x0b4, 0x4000);
		zx_write(pb, 0xb00, 0x0010ff11);
		/* 1000 Mbps full duplex */
		val = zx_read(pb, ZX_MAC_CTRL);
		val &= ~(ZX_MAC_CTRL_MII | ZX_MAC_CTRL_100);
		val |= ZX_MAC_CTRL_FD;
		zx_write(pb, ZX_MAC_CTRL, val);
	}
	return 0;
}

static void zx_dma_enable(struct zx_gmac_priv *priv, bool enable)
{
	void __iomem *base = priv->base;
	u32 val = zx_read(base, ZX_DMA_CTRL);

	val &= ~ZX_DMA_CTRL_EN;
	val |= ZX_DMA_CTRL_BIT21 | (enable ? ZX_DMA_CTRL_EN : 0);
	zx_write(base, ZX_DMA_CTRL, val);
	(void)zx_read(base, ZX_DMA_CTRL);
}

static int zx_bmu_alloc(struct zx_gmac_priv *priv)
{
	void __iomem *base = priv->base;
	u32 val;
	int ret;

	/* Always request a fresh buffer from the BMU.  The free-slot counter
	 * only throttles the BUF_FREE path below; picking a fixed BP here
	 * (e.g. 0) would alias the buffer the hardware may be writing. */
	val = zx_read(base, ZX_BMU_BUF_ALLOC);
	zx_write(base, ZX_BMU_BUF_ALLOC, val | ZX_BMU_BUF_ALLOC_REQ);
	ret = readl_poll_timeout(base + ZX_BMU_BUF_ALLOC, val,
				 !(val & ZX_BMU_BUF_ALLOC_BUSY), 1000);
	if (!ret) {
		val = zx_read(base, ZX_BMU_BUF_ID);
		if (val & ZX_BMU_BUF_ID_VALID)
			return FIELD_GET(ZX_BMU_BUF_ID_BP, val);
		return -ENOSPC;
	}
	return -EBUSY;
}

static void zx_bmu_free(struct zx_gmac_priv *priv, u16 bp)
{
	void __iomem *base = priv->base;
	u32 val;

	if (!priv->bmu_free_slots) {
		if (!readl_poll_timeout(base + ZX_BMU_FREE_STATUS, val,
					val & ZX_BMU_FREE_SLOTS, 5000))
			priv->bmu_free_slots = FIELD_GET(ZX_BMU_FREE_SLOTS, val);
	}
	if (priv->bmu_free_slots) {
		priv->bmu_free_slots--;
		zx_write(base, ZX_BMU_BUF_FREE, bp);
	}
}

static void zx_rx_release(struct zx_gmac_priv *priv, int q, int class, u32 n)
{
	void __iomem *base = priv->base;
	u32 val;

	if (readl_poll_timeout(base + ZX_RX_REL_CTRL, val,
			       !(val & ZX_RX_REL_BUSY), 5000))
		return;
	zx_write(base, ZX_RX_REL_DATA,
		 FIELD_PREP(ZX_RX_REL_COUNT, n) |
		 FIELD_PREP(ZX_RX_REL_CLASS, class) |
		 FIELD_PREP(ZX_RX_REL_QUEUE, q));
	zx_write(base, ZX_RX_REL_CTRL, ZX_RX_REL_BUSY);
}

/* ---- eth_ops -------------------------------------------------------- */

/* Resolve the negotiated speed/duplex like the kernel's genphy: 1000M
 * from the 1000BASE-T status register (reg 10), 100/10 from the link
 * partner abilities (reg 5) intersected with our advertisement (reg 4).
 * The MAC must follow the result: it shares the GMII clock domain with
 * the PHY, and a fixed 1000M config drops every frame on a 100M link. */
static void zx_phy_resolve(void __iomem *mdio, int addr, int *speed, bool *full)
{
	int stat1000 = zx_mdio_read(mdio, addr, MII_STAT1000);
	int lpa, adv, common;

	if (stat1000 >= 0 && (stat1000 & LPA_1000FULL)) {
		*speed = 1000;
		*full = true;
		return;
	}

	lpa = zx_mdio_read(mdio, addr, MII_LPA);
	adv = zx_mdio_read(mdio, addr, MII_ADVERTISE);
	common = (lpa >= 0 ? lpa : 0) & (adv >= 0 ? adv : 0);

	if (common & LPA_100FULL) {
		*speed = 100;
		*full = true;
	} else if (common & LPA_100HALF) {
		*speed = 100;
		*full = false;
	} else if (common & LPA_10FULL) {
		*speed = 10;
		*full = true;
	} else {
		*speed = 10;
		*full = false;
	}
}

/* Kernel zx_port_set_speed(): program the MAC port for the PHY's speed. */
static void zx_port_set_speed(struct zx_gmac_priv *priv, int port, int speed,
			      bool full)
{
	void __iomem *pb = priv->base + ZX_MAC_PORT(port);
	u32 val = zx_read(pb, ZX_MAC_CTRL);

	if (speed == 1000) {
		val &= ~(ZX_MAC_CTRL_MII | ZX_MAC_CTRL_100);
		val |= ZX_MAC_CTRL_FD;
	} else {
		if (full) {
			val |= ZX_MAC_CTRL_MII | ZX_MAC_CTRL_FD;
		} else {
			val &= ~ZX_MAC_CTRL_FD;
			val |= ZX_MAC_CTRL_MII;
		}
		if (speed == 100)
			val |= ZX_MAC_CTRL_100;
		else
			val &= ~ZX_MAC_CTRL_100;
	}
	zx_write(pb, ZX_MAC_CTRL, val);
}

/* Bring up the private MDIO controller (idempotent, cheap). */
static void zx_mdio_bringup(struct zx_gmac_priv *priv)
{
	u32 val;

	val = zx_read(priv->mdio, ZX_MDIO_CMD);
	val &= ~(ZX_MDIO_CMD_START | BIT(15) | BIT(13));
	val |= ZX_MDIO_CMD_CLK_DIV;
	zx_write(priv->mdio, ZX_MDIO_CMD, val);
	zx_write(priv->mdio, ZX_MDIO_STATUS, 0);
	zx_write(priv->mdio, ZX_MDIO_CFG, 0);
}

/* Program the MAC-side registers of all four ports.
 *
 * This has to happen BEFORE the PHYs are waited on.  The ZX5201 only starts
 * reporting link once its GMAC port block has been written at least once:
 * arming ANEG while all four ports sat unprogrammed (zx_hw_init leaves them
 * with the ENABLE bits cleared) produced "no link (ANEG pending)" for tens of
 * seconds, and the link appeared right after the port programming that used
 * to be done after the wait. */
static void zx_port_mac_defaults(struct zx_gmac_priv *priv)
{
	int i;

	for (i = 0; i < ZX_NUM_PHY_PORTS; i++)
		zx_write(priv->base + ZX_MAC_PORT(zx_phy_port[i]), ZX_MAC_CTRL,
			 ZX_PORT_CTRL_DEFAULT | ZX_MAC_CTRL_EN);
}

/* Apply the vendor config_init() sequence + arm auto-negotiation on every PHY
 * that has no link yet.  Ports that are already up are left untouched. */
static void zx_phy_kick_aneg(struct zx_gmac_priv *priv)
{
	int i;

	for (i = 0; i < ZX_NUM_PHY_PORTS; i++) {
		int addr = zx_phy_addr[i];
		int bmsr = zx_mdio_read(priv->mdio, addr, ZX_MII_BMSR);

		if (bmsr >= 0 && (bmsr & ZX_BMSR_LINK_STATUS))
			continue;

		zx5201_config_init(priv->mdio, addr);
		zx_mdio_write(priv->mdio, addr, ZX_MII_BMCR,
			      ZX_BMCR_ANENABLE | ZX_BMCR_ANRESTART);
	}

	priv->phys_inited = true;
}

/* Last-resort recovery: hard-reset the dead PHYs, re-apply config_init() and
 * re-arm ANEG.  A PHY that was still finishing its power-on reset when the
 * first arm went out ignores that write and stays in ANEG-pending forever. */
static void zx_phy_hard_reset(struct zx_gmac_priv *priv)
{
	int i;

	for (i = 0; i < ZX_NUM_PHY_PORTS; i++) {
		int addr = zx_phy_addr[i];
		int bmsr = zx_mdio_read(priv->mdio, addr, ZX_MII_BMSR);

		if (bmsr >= 0 && (bmsr & ZX_BMSR_LINK_STATUS))
			continue;

		zx_mdio_write(priv->mdio, addr, ZX_MII_BMCR, ZX_BMCR_RESET);
	}

	/* A ZX5201 needs ~100 ms after BMCR.RESET before it accepts writes;
	 * a PHY that is still booting silently drops the config_init() writes
	 * that follow. */
	mdelay(100);
	zx_phy_kick_aneg(priv);
}

/* Poll the four PHYs until one of them has link AND has finished ANEG.
 * timeout_ms is a wall-clock budget measured with get_timer(), so callers do
 * not have to know the poll interval.  (The earlier version took a poll count
 * and everyone - including the comments - misread it as "50 ms per poll",
 * which turned a nominal 6 s budget into 1.2 s and made every cold start
 * fail.)  Returns 1 on success, 0 on timeout. */
static int zx_wait_link(struct zx_gmac_priv *priv, ulong timeout_ms)
{
	ulong start = get_timer(0);

	do {
		int have = 0, done = 0, p;

		for (p = 0; p < ZX_NUM_PHY_PORTS; p++) {
			int bmsr = zx_mdio_read(priv->mdio, zx_phy_addr[p],
						ZX_MII_BMSR);

			if (bmsr < 0 || !(bmsr & ZX_BMSR_LINK_STATUS))
				continue;
			have = 1;
			if (bmsr & ZX_BMSR_ANEGCOMPLETE)
				done = 1;
		}

		if (have && done)
			return 1;
		mdelay(10);
	} while (get_timer(start) < timeout_ms);

	return 0;
}

static int zx_gmac_start(struct udevice *dev)
{
	struct zx_gmac_priv *priv = dev_get_priv(dev);
	void __iomem *base = priv->base;
	int val, i, any_link = 0;

	/* A failed dhcp/bootp clears the runtime net_ip (BOOTP starts from
	 * 0.0.0.0) and nothing re-runs the env callback afterwards, so a
	 * subsequent ping fails with "`ipaddr' not set" even though the
	 * variable is right there in printenv.  Re-sync from the env. */
	if (net_ip.s_addr == 0) {
		const char *v = env_get("ipaddr");

		if (v)
			net_ip = string_to_ip(v);
	}

	zx_mdio_bringup(priv);

	/* The MAC side must be live while ANEG runs (see
	 * zx_port_mac_defaults()). */
	zx_port_mac_defaults(priv);

	/* ANEG is normally armed from probe() so that the PHYs negotiate in
	 * the background while the user watches the boot countdown; this only
	 * catches the (unlikely) case of start() without probe(). */
	if (!priv->phys_inited)
		zx_phy_kick_aneg(priv);

	/* Wait for a usable link.  Cold start - we just armed ANEG - gets a
	 * longer budget than a warm one, where the link is already up and the
	 * first poll returns immediately.  Only one egress port is ever
	 * needed, so stop as soon as some port has link AND has finished
	 * auto-negotiation (BMSR bit 5).
	 *
	 * 10 s on a cold start: 100BASE-TX auto-negotiation alone can take
	 * ~3 s, and this board only reports link once ANEG completed.  The
	 * original budget was 120 polls x mdelay(10) = 1.2 s, which never
	 * survived that; the failure path then issued BMCR.RESET, ANEG
	 * restarted from zero, and the recovery console gave up right before
	 * the link came up.  Budgets are milliseconds now - do not shrink
	 * without measuring on a real 100M link. */
	if (!zx_wait_link(priv, priv->aneg_retries ? 3000 : 10000) &&
	    priv->aneg_retries < 2) {
		/* Nothing came up: reset the PHYs and arm ANEG again, then give
		 * them a second full budget.  Done at most twice per boot so a
		 * board with no cable cannot spin here. */
		priv->aneg_retries++;
		printf("zx_gmac: no link yet, resetting PHY and re-arming ANEG (%d/2)\n",
		       priv->aneg_retries);
		zx_phy_hard_reset(priv);
		zx_wait_link(priv, 10000);
	}

	/* Egress port: the switch does NOT forward between ports; every
	 * TX descriptor is directed at one port's TM queue.  Sending
	 * towards a dead port means the frames vanish, so start with the
	 * first port that actually has link; recv() keeps tracking the
	 * last port that produced traffic. */
	for (i = 0; i < ZX_NUM_PHY_PORTS; i++) {
		int bmsr = zx_mdio_read(priv->mdio, zx_phy_addr[i],
					ZX_MII_BMSR);

		if (bmsr >= 0 && (bmsr & ZX_BMSR_LINK_STATUS)) {
			priv->active_port = zx_phy_port[i];
			break;
		}
	}

	/* Per-port link report + speed/duplex/enable.  The MAC follows the
	 * negotiated speed (kernel zx_mac_link_up behaviour): a fixed
	 * 1000M MAC config silently drops all frames on a 100M link. */
	for (i = 0; i < ZX_NUM_PHY_PORTS; i++) {
		void __iomem *pb = base + ZX_MAC_PORT(zx_phy_port[i]);
		int bmsr = zx_mdio_read(priv->mdio, zx_phy_addr[i], ZX_MII_BMSR);

		/* Keep the port enabled: dropping ENABLE here would take the
		 * MAC side of the link down again and upset ANEG on a port that
		 * has not finished yet. */
		zx_write(pb, ZX_MAC_CTRL, ZX_PORT_CTRL_DEFAULT | ZX_MAC_CTRL_EN);
		if (bmsr >= 0 && (bmsr & ZX_BMSR_LINK_STATUS)) {
			int speed;
			bool full;

			any_link = 1;
			zx_phy_resolve(priv->mdio, zx_phy_addr[i], &speed,
				       &full);
			zx_port_set_speed(priv, zx_phy_port[i], speed, full);
			val = zx_read(pb, ZX_MAC_CTRL) | ZX_MAC_CTRL_EN;
			zx_write(pb, ZX_MAC_CTRL, val);
			printf("zx_gmac: port%d (PHY%d) link up, %dM %s duplex (%s)\n",
			       zx_phy_port[i], zx_phy_addr[i], speed,
			       full ? "full" : "half",
			       (bmsr & ZX_BMSR_ANEGCOMPLETE) ? "ANEG done" :
							       "ANEG pending");
		} else {
			if (bmsr < 0)
				printf("zx_gmac: port%d (PHY%d) no link, MDIO read failed\n",
				       zx_phy_port[i], zx_phy_addr[i]);
			else
				printf("zx_gmac: port%d (PHY%d) no link (BMSR=0x%04x, ANEG %s)\n",
				       zx_phy_port[i], zx_phy_addr[i], bmsr,
				       (bmsr & ZX_BMSR_ANEGCOMPLETE) ? "done" :
								      "pending");
		}
	}

	/* No usable port after the wait: fail the init instead of pretending
	 * success.  The old code returned 0, so tftpboot/dhcp proceeded and
	 * left every frame on a dead port -- the command looked "stuck" for
	 * its full retry budget (tens of seconds) instead of erroring out at
	 * once.  Returning -ENETDOWN makes net_loop abort with a message the
	 * user can act on ("no link, check the cable") in well under a
	 * second, and the next command re-runs start() anyway. */
	if (!any_link) {
		printf("zx_gmac: no port has link; ANEG still running? cable? - aborting\n");
		return -ENETDOWN;
	}

	printf("zx_gmac: egress via port%d\n", priv->active_port);

	zx_write(base, ZX_TM_INT_MASK, ~ZX_TM_INT_RX);
	zx_dma_enable(priv, true);

	/* Flush the DMA arena so hardware sees initialized tables/rings */
	flush_dcache_range((unsigned long)priv->arena,
			   (unsigned long)priv->arena + ZX_DMA_ARENA_SIZE);
	return 0;
}

static int zx_gmac_send(struct udevice *dev, void *packet, int length)
{
	struct zx_gmac_priv *priv = dev_get_priv(dev);
	void __iomem *base = priv->base;
	u32 tx_idx, desc_dma;
	u8 *desc, *buf_ptr;
	int bp;

	if (length > 1536)
		return -EINVAL;

	bp = zx_bmu_alloc(priv);
	if (bp < 0 || bp >= ZX_NUM_BUFFERS)
		return -EAGAIN;

	buf_ptr = priv->buf_pool + bp * ZX_BUF_SIZE + 16;
	memcpy(buf_ptr, packet, length);
	/* Buffers carry a 16-byte TM header, so round both ends to the
	 * cache line instead of passing misaligned bounds (noisy, and
	 * wrong once caches are on). */
	flush_dcache_range(ALIGN_DOWN((unsigned long)buf_ptr, ARCH_DMA_MINALIGN),
			   ALIGN((unsigned long)buf_ptr + length,
				 ARCH_DMA_MINALIGN));

	tx_idx = priv->tx_cur % ZX_NUM_TX_DESC;
	desc = priv->tx_ring + tx_idx * ZX_DESC_SIZE;
	memset(desc, 0, ZX_DESC_SIZE);
	/* Descriptor: four little-endian 32-bit words.  Bytes 7 and 8 hold the
	 * BMU buffer pointer (bits 6:0 and 7+ of bp respectively), overlaying
	 * the high byte of word 1 and the low byte of word 2. */
	{
		u32 *dw = (u32 *)desc;

		/* Egress on the port that last had incoming traffic, so a link
		 * on any of the four ports gets replies out the same port. */
		dw[0] = 0x80 | (ZX_PORT_TX_QUEUE(priv->active_port) << 20);
		dw[3] = 0x3 | ((length & 0x3fff) << 2);
		dw[1] = 0x10000;
		dw[2] = 0x21000000 | ((length & 0x3fff) << 9);
	}
	desc[7] = (bp & 0x7f) << 1;
	desc[8] = bp >> 7;

	desc_dma = priv->tx_ring_dma + tx_idx * ZX_DESC_SIZE;
	flush_dcache_range(ALIGN_DOWN((unsigned long)desc, ARCH_DMA_MINALIGN),
			   ALIGN((unsigned long)desc + ZX_DESC_SIZE,
				 ARCH_DMA_MINALIGN));
	(void)desc_dma;

	zx_write(base, ZX_DMA_TX_START, 1);
	priv->tx_cur++;
	priv->tx_pending++;
	return 0;
}

static int zx_gmac_recv(struct udevice *dev, int flags, uchar **packetp)
{
	struct zx_gmac_priv *priv = dev_get_priv(dev);
	void __iomem *base = priv->base;
	u32 avail, idx, rel[2] = { 0, 0 };
	u8 *desc;
	u16 bp, len;
	int src_port;
	static u8 rxbuf[1536 + ARCH_DMA_MINALIGN];

	avail = zx_read(base, ZX_DMA_RX_QUEUE_CNT(0)) & 0xffff;
	if (!avail)
		return -EAGAIN;

	idx = priv->rx_cur % ZX_NUM_RX_DESC;
	desc = priv->rx_ring + idx * ZX_DESC_SIZE;
	invalidate_dcache_range(ALIGN_DOWN((unsigned long)desc, ARCH_DMA_MINALIGN),
				ALIGN((unsigned long)desc + ZX_DESC_SIZE,
				      ARCH_DMA_MINALIGN));

	bp = (desc[7] >> 1) | ((u16)desc[8] << 7);
	len = (le32_to_cpu(*(u32 *)(desc + 12)) >> 2) & 0x3fff;
	if (bp >= ZX_NUM_BUFFERS || len < ETH_HLEN || len > 1536) {
		/* consume the empty slot so our index tracks hardware */
		rel[desc[6] & 1]++;
		memset(desc, 0, ZX_DESC_SIZE);
		priv->rx_cur++;
		if (rel[0] || rel[1])
			zx_rx_release(priv, 0, rel[1] ? 1 : 0, rel[0] + rel[1]);
		return -EAGAIN;
	}

	{
		u8 *src = priv->buf_pool + bp * ZX_BUF_SIZE + 16;
		invalidate_dcache_range(ALIGN_DOWN((unsigned long)src,
						   ARCH_DMA_MINALIGN),
					ALIGN((unsigned long)src + len,
					      ARCH_DMA_MINALIGN));
		memcpy(rxbuf, src, len);
	}

	/* Ingress port lives in desc[6] bits 7:3 (0 => port0, n => port n-1).
	 * Follow it for egress so replies leave the same physical port. */
	src_port = ((desc[6] >> 3) & 0x1f);
	src_port = src_port ? src_port - 1 : 0;
	if (src_port >= 0 && src_port < ZX_NUM_PORTS)
		priv->active_port = src_port;

	rel[desc[6] & 1]++;
	memset(desc, 0, ZX_DESC_SIZE);
	flush_dcache_range(ALIGN_DOWN((unsigned long)desc, ARCH_DMA_MINALIGN),
			   ALIGN((unsigned long)desc + ZX_DESC_SIZE,
				 ARCH_DMA_MINALIGN));
	priv->rx_cur++;
	if (rel[0] || rel[1])
		zx_rx_release(priv, 0, rel[1] ? 1 : 0, rel[0] + rel[1]);
	zx_bmu_free(priv, bp);

	*packetp = rxbuf;
	return len;
}

static int zx_gmac_free_pkt(struct udevice *dev, uchar *packet, int length)
{
	/* Buffers are recycled in recv(); nothing to do here. */
	return 0;
}

static void zx_gmac_stop(struct udevice *dev)
{
	struct zx_gmac_priv *priv = dev_get_priv(dev);

	zx_dma_enable(priv, false);
}

static int zx_gmac_write_hwaddr(struct udevice *dev)
{
	struct zx_gmac_priv *priv = dev_get_priv(dev);
	struct eth_pdata *pdata = dev_get_plat(dev);
	void __iomem *base = priv->base;
	void __iomem *pb = base + ZX_MAC_PORT(ZX_UBOOT_PORT);
	u32 hi, lo;

	memcpy(priv->mac_addr, pdata->enetaddr, 6);
	lo = priv->mac_addr[2] << 24 | priv->mac_addr[3] << 16 |
	     priv->mac_addr[4] << 8 | priv->mac_addr[5];
	hi = priv->mac_addr[0] << 8 | priv->mac_addr[1];
	/* Route frames to our MAC (trap dmac entry 0) */
	zx_write(base, ZX_SPA_TRAP_DMAC, lo);
	zx_write(base, ZX_SPA_TRAP_DMAC + 4, hi);
	(void)pb;
	return 0;
}

static const struct eth_ops zx_gmac_ops = {
	.start		= zx_gmac_start,
	.send		= zx_gmac_send,
	.recv		= zx_gmac_recv,
	.free_pkt	= zx_gmac_free_pkt,
	.stop		= zx_gmac_stop,
	.write_hwaddr	= zx_gmac_write_hwaddr,
};

/* ---- probe / bind --------------------------------------------------- */
static int zx_gmac_probe(struct udevice *dev)
{
	struct eth_pdata *pdata = dev_get_plat(dev);
	struct zx_gmac_priv *priv = dev_get_priv(dev);
	void *arena;
	int ret;

	pdata->iobase = dev_read_addr(dev);
	priv->base = (void __iomem *)pdata->iobase;
	priv->mdio = (void __iomem *)MDIO_BASE;
	priv->phyaddr = ZX_UBOOT_PHYADDR;
	priv->active_port = ZX_UBOOT_PORT;

	/* 16 MiB DMA arena, 16 MiB aligned (fixed physical window).  Place it
	 * above the U-Boot stack (0x4f000000) and below the load area. */
	/* Use a fixed 16 MiB-aligned window above the stack and load area.
	 * 0x50000000 is inside 512 MiB DDR and clear of the U-Boot stack
	 * (0x4f000000) and the kernel load area (0x42000000..0x44000000). */
	arena = (void *)0x50000000;
	priv->arena = arena;
	priv->arena_dma = (u32)arena;

	priv->buf_pool = priv->arena;
	priv->buf_pool_dma = priv->arena_dma;
	priv->tab0 = (u16 *)(priv->arena + ZX_TAB0_OFFSET);
	priv->tab0_dma = priv->arena_dma + ZX_TAB0_OFFSET;
	priv->tab1 = (u16 *)(priv->arena + ZX_TAB1_OFFSET);
	priv->tab1_dma = priv->arena_dma + ZX_TAB1_OFFSET;
	priv->rx_ring = priv->arena + ZX_RX_OFFSET;
	priv->rx_ring_dma = priv->arena_dma + ZX_RX_OFFSET;
	priv->tx_ring = priv->arena + ZX_TX_OFFSET;
	priv->tx_ring_dma = priv->arena_dma + ZX_TX_OFFSET;

	ret = zx_hw_init(priv);
	if (ret) {
		printf("zx_gmac: hw_init failed (%d)\n", ret);
		return ret;
	}

	if (!priv->mii_bus) {
		struct mii_dev *bus = mdio_alloc();

		if (!bus)
			return -ENOMEM;

		bus->read = zx_mdio_bus_read;
		bus->write = zx_mdio_bus_write;
		bus->priv = priv;
		snprintf(bus->name, MDIO_NAME_LEN, "%s", dev->name);

		ret = mdio_register(bus);
		if (ret) {
			mdio_free(bus);
			return ret;
		}
		priv->mii_bus = bus;
	}

	/* Arm auto-negotiation here instead of on the first network command:
	 * probe runs at "Net:" init, i.e. before the boot countdown and before
	 * bootstd starts scanning bootdevs, so the PHYs get several seconds of
	 * background negotiation and the boot-time dhcp does not run into a
	 * port that is still in ANEG.  The MAC port registers must be
	 * programmed first (see zx_port_mac_defaults()). */
	zx_mdio_bringup(priv);
	zx_port_mac_defaults(priv);
	zx_phy_kick_aneg(priv);

	printf("zx_gmac: GM630 GMAC @0x%x, MDIO @0x%x, arena @0x%x\n",
	       (u32)priv->base, (u32)priv->mdio, priv->arena_dma);
	return 0;
}

static int zx_gmac_remove(struct udevice *dev)
{
	struct zx_gmac_priv *priv = dev_get_priv(dev);

	if (priv->mii_bus) {
		mdio_unregister(priv->mii_bus);
		mdio_free(priv->mii_bus);
		priv->mii_bus = NULL;
	}

	return 0;
}

static const struct udevice_id zx_gmac_ids[] = {
	{ .compatible = "zte,zx279128s-gmac" },
	{ }
};

U_BOOT_DRIVER(zx_gmac) = {
	.name		= "zx_gmac",
	.id		= UCLASS_ETH,
	.of_match	= zx_gmac_ids,
	.probe		= zx_gmac_probe,
	.remove		= zx_gmac_remove,
	.ops		= &zx_gmac_ops,
	.priv_auto	= sizeof(struct zx_gmac_priv),
	.plat_auto	= sizeof(struct eth_pdata),
};
