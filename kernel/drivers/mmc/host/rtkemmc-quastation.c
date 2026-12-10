// SPDX-License-Identifier: GPL-2.0-or-later
/*
 * KDDI Qua Station RTD1295 native eMMC host.
 *
 * The RTD1295 eMMC controller is a Synopsys DesignWare MSHC (2.70a, 64-bit
 * FIFO, 32-bit chained IDMAC) behind a Realtek wrapper at +0x400 and shared
 * CRT PLL registers at 0x980001f0..0x980001fc.
 *
 * This driver preserves the validated 512 KiB coherent DMA bounce buffer,
 * 4 KiB descriptor chaining, wrapper DMA_DONE read completion, RBUS guard,
 * and SB2 posted-write sync while adding native 1.8 V 8-bit 200 MHz HS200
 * support with PIO 128-byte CMD21 tuning and TX/RX PLL phase selection.
 */
#include <linux/bitfield.h>
#include <linux/clk.h>
#include <linux/debugfs.h>
#include <linux/delay.h>
#include <linux/dma-mapping.h>
#include <linux/iopoll.h>
#include <linux/mmc/card.h>
#include <linux/mmc/core.h>
#include <linux/mmc/host.h>
#include <linux/mmc/mmc.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/scatterlist.h>
#include <linux/seq_file.h>
#include <linux/sizes.h>
#include <linux/workqueue.h>

#include <asm/barrier.h>

#include <soc/realtek/rtd129x-rbus-guard.h>

#define QUA_BOUNCE_SIZE		SZ_512K
#define QUA_DESC_BYTES		4096
#define QUA_DESC_COUNT		(QUA_BOUNCE_SIZE / QUA_DESC_BYTES)
/* Extra non-OWN sentinel descriptor to stop the RTD1295 DMAC lookahead. */
#define QUA_DESC_ALLOC		(QUA_DESC_COUNT + 1)

/* Synopsys DesignWare MSHC core registers (base 0x98012000) */
#define QUA_CTRL		0x000
#define QUA_PWREN		0x004
#define QUA_CLKDIV		0x008
#define QUA_CLKSRC		0x00c
#define QUA_CLKENA		0x010
#define QUA_TMOUT		0x014
#define QUA_CTYPE		0x018
#define QUA_BLKSIZ		0x01c
#define QUA_BYTCNT		0x020
#define QUA_INTMASK		0x024
#define QUA_CMDARG		0x028
#define QUA_CMD			0x02c
#define QUA_RESP0		0x030
#define QUA_RESP1		0x034
#define QUA_RESP2		0x038
#define QUA_RESP3		0x03c
#define QUA_RINTSTS		0x044
#define QUA_STATUS		0x048
#define QUA_FIFOTH		0x04c
#define QUA_TCBCNT		0x05c
#define QUA_TBBCNT		0x060
#define QUA_VERID		0x06c
#define QUA_UHSREG		0x074
#define QUA_BMOD		0x080
#define QUA_DBADDR		0x088
#define QUA_IDSTS		0x08c
#define QUA_IDINTEN		0x090
#define QUA_CARD_THR_CTL	0x100
#define QUA_DDR_REG		0x10c
#define QUA_DATA		0x200

/* Realtek eMMC wrapper and pad registers (base 0x98012000) */
#define QUA_CP			0x41c
#define QUA_WRAPPER_ISR		0x424
#define QUA_DUMMY_SYS		0x42c
#define QUA_PAD_CTL		0x474
#define QUA_CKGEN_CTL		0x478
#define QUA_DQS_CTRL1		0x498
#define QUA_SWC_SEL		0x4d4
#define QUA_MUXPAD0		0x600
#define QUA_MUXPAD1		0x604
#define QUA_PFUNC_NF1		0x60c
#define QUA_PDRIVE_NF1		0x624
#define QUA_PDRIVE_NF2		0x628
#define QUA_PDRIVE_NF3		0x62c
#define QUA_PDRIVE_NF4		0x630

/* Realtek CRT registers (base 0x98000000, crt_sys_reg.h / reg_sys.h) */
#define QUA_CRT_SOFT_RESET2	0x004
#define  QUA_RSTN_EMMC		BIT(11)
#define QUA_CRT_GROUP1_CK_SEL	0x018
#define QUA_CRT_PLL_EMMC1	0x1f0
#define  QUA_PLL1_BIAS_EN	BIT(0)
#define  QUA_PLL1_PHRT0		BIT(1)
#define  QUA_PLL1_TX_PHASE	GENMASK(7, 3)
#define  QUA_PLL1_RX_PHASE	GENMASK(12, 8)
#define  QUA_PLL1_PHASE_BITS	GENMASK(12, 0)
#define QUA_CRT_PLL_EMMC2	0x1f4
#define QUA_CRT_PLL_EMMC3	0x1f8
#define  QUA_PLL3_SSC_DIV_N	GENMASK(25, 16)
#define QUA_CRT_PLL_EMMC4	0x1fc
#define  QUA_PLL4_SSC_RSTB	BIT(0)
#define  QUA_PLL4_SSC_PLL_RSTB	BIT(1)
#define  QUA_PLL4_SSC_PLL_POW	BIT(2)
#define QUA_CRT_SYS_DUMMY	0x450
#define  QUA_SYS_DUMMY_MAIN2	BIT(1)

/* SB2 registers (base 0x9801a000) */
#define QUA_SB2_SYNC		0x020
#define QUA_SB2_CHIP_REV_PHYS	0x9801a204
#define QUA_CHIP_REV_A01	0x00010000

/*
 * Realtek RTD1295 SYS_PLL_EMMC3[25:16] (ssc_div_n) validated codes from the
 * Qua Station 4.1.17 / RTD129x 4.9.119 BSPs:
 *   f_pll ~= 27 MHz * (ssc_div_n + 3) / 24
 *   0x46 -> ~82.125 MHz  (BSP nominal 80 MHz, legacy/ident)
 *   0x57 -> ~101.250 MHz (BSP nominal 100 MHz, High Speed SDR 25/50 MHz)
 *   0xa6 -> ~190.125 MHz (BSP nominal 200 MHz, HS200 production setting)
 */
#define QUA_PLL_CODE_80M	0x46
#define QUA_PLL_CODE_100M	0x57
#define QUA_PLL_CODE_200M	0xa6

#define QUA_PLL_NOM_80M		80000000U
#define QUA_PLL_NOM_100M	100000000U
#define QUA_PLL_NOM_200M	200000000U

#define QUA_NR_PHASES		32
#define QUA_TUNING_TIMEOUT_MS	50
#define QUA_NORMAL_TIMEOUT_MS	3000

/* DW-MSHC CTRL bits */
#define QUA_CTRL_RESET		BIT(0)
#define QUA_CTRL_FIFO_RESET	BIT(1)
#define QUA_CTRL_DMA_RESET	BIT(2)
#define QUA_CTRL_RESETS		(QUA_CTRL_RESET | QUA_CTRL_FIFO_RESET | \
				 QUA_CTRL_DMA_RESET)
#define QUA_CTRL_INT_ENABLE	BIT(4)
#define QUA_CTRL_USE_IDMAC	BIT(25)

/* DW-MSHC CLKENA / CTYPE / UHSREG / BMOD bits */
#define QUA_CLKENA_CCLK_EN	BIT(0)
#define QUA_CLKENA_CCLK_LP	BIT(16)
#define QUA_CTYPE_4BIT		BIT(0)
#define QUA_CTYPE_8BIT		BIT(16)
#define QUA_UHS_18V		BIT(0)
#define QUA_BMOD_SWR		BIT(0)
#define QUA_BMOD_DE		BIT(7)

/* DW-MSHC CMD bits */
#define QUA_CMD_START		BIT(31)
#define QUA_CMD_USE_HOLD	BIT(29)
#define QUA_CMD_UPDATE_CLK	BIT(21)
#define QUA_CMD_INIT		BIT(15)
#define QUA_CMD_STOP		BIT(14)
#define QUA_CMD_WAIT_PRV	BIT(13)
#define QUA_CMD_AUTO_STOP	BIT(12)
#define QUA_CMD_WRITE		BIT(10)
#define QUA_CMD_DATA_EXP	BIT(9)
#define QUA_CMD_RESP_CRC	BIT(8)
#define QUA_CMD_RESP_LONG	BIT(7)
#define QUA_CMD_RESP_EXP	BIT(6)

/* DW-MSHC RINTSTS bits */
#define QUA_INT_EBE		BIT(15)
#define QUA_INT_ACD		BIT(14)
#define QUA_INT_SBE		BIT(13)
#define QUA_INT_HLE		BIT(12)
#define QUA_INT_FRUN		BIT(11)
#define QUA_INT_HTO		BIT(10)
#define QUA_INT_DRTO		BIT(9)
#define QUA_INT_RTO		BIT(8)
#define QUA_INT_DCRC		BIT(7)
#define QUA_INT_RCRC		BIT(6)
#define QUA_INT_RXDR		BIT(5)
#define QUA_INT_TXDR		BIT(4)
#define QUA_INT_DTO		BIT(3)
#define QUA_INT_CMD_DONE	BIT(2)
#define QUA_INT_RE		BIT(1)
#define QUA_INT_CRC_ERRORS	(QUA_INT_RCRC | QUA_INT_DCRC | \
				 QUA_INT_SBE | QUA_INT_EBE)
#define QUA_INT_TIMEOUT_ERRORS	(QUA_INT_RTO | QUA_INT_DRTO | QUA_INT_HTO)
#define QUA_INT_ERRORS		(QUA_INT_CRC_ERRORS | QUA_INT_TIMEOUT_ERRORS | \
				 QUA_INT_HLE | QUA_INT_FRUN | QUA_INT_RE)

/* DW-MSHC STATUS bits */
#define QUA_STATUS_BUSY		BIT(9)
#define QUA_STATUS_FIFO_COUNT	GENMASK(29, 17)

/* Realtek wrapper bits (emmc_reg.h / reg_mmc.h) */
#define QUA_WRAPPER_DMA_DONE	BIT(1)
#define QUA_DUMMY_PLL_TOGGLE	BIT(30)
#define QUA_PAD_CTL_33V		BIT(0)
#define QUA_CKGEN_CLK_4MHZ	GENMASK(18, 16)
#define QUA_CKGEN_SAMPLE_SRC	GENMASK(13, 12)
#define QUA_CKGEN_PUSH_SRC	GENMASK(9, 8)
#define QUA_CKGEN_CRC_SRC	GENMASK(5, 4)
#define QUA_CKGEN_DIV		GENMASK(2, 0)
/* Wrapper div=1, push=VP0(1), sample=VP1(2), clock source=PLL */
#define QUA_CKGEN_NORMAL	0x00002100U

/* IDMAC DES0 bits */
#define QUA_DES0_DIC		BIT(1)
#define QUA_DES0_LD		BIT(2)
#define QUA_DES0_FD		BIT(3)
#define QUA_DES0_CH		BIT(4)
#define QUA_DES0_OWN		BIT(31)

/*
 * Runtime HS200 control:
 *   -1 (default): follow Device Tree (mmc-hs200-1_8v and max-frequency)
 *    0: force-disable HS200 (safe High Speed fallback even with HS200 DTB)
 *    1: force-enable 1.8V HS200 up to 200 MHz (experimental override on stock DTB)
 */
static int qua_hs200 = -1;
module_param_named(hs200, qua_hs200, int, 0444);
MODULE_PARM_DESC(hs200, "HS200 control: -1=follow DT (default), 0=force off, 1=force on");

static unsigned int qua_max_freq;
module_param_named(max_freq, qua_max_freq, uint, 0444);
MODULE_PARM_DESC(max_freq, "Optional max eMMC clock override in Hz (0=follow DT/hs200)");

struct qua_desc {
	__le32 des0;
	__le32 des1;
	__le32 des2;
	__le32 des3;
};

struct qua_pad_drive {
	bool enabled;
	u8 clk;
	u8 cmd;
	u8 data;
	u8 ds;
};

struct qua_rtkemmc {
	struct device *dev;
	struct mmc_host *mmc;
	void __iomem *regs;
	void __iomem *crt;
	void __iomem *sb2;
	void __iomem *misc;
	struct clk *biu_clk;
	struct clk *ciu_clk;
	struct workqueue_struct *wq;
	struct work_struct request_work;
	struct mmc_request *mrq;
	struct qua_desc *descs;
	dma_addr_t desc_dma;
	void *bounce;
	dma_addr_t bounce_dma;

	u32 chip_rev;
	bool is_a01_plus;

	/* Clock / PLL / IOS state */
	u32 pll_code;
	unsigned int pll_nom_hz;
	unsigned int pll_calc_hz;
	unsigned int req_clock;
	unsigned int clock;
	u32 clkdiv;
	unsigned char timing;
	unsigned char bus_width;
	unsigned char signal_voltage;
	u32 last_logged_ios_key;
	bool ios_logged;

	/* Pad driving from DT (pddrive_nf_s0 / pddrive_nf_s2) */
	struct qua_pad_drive drv_s0;
	struct qua_pad_drive drv_s2;
	struct qua_pad_drive drv_cur;
	bool drv_valid;
	u32 speed_step;
	bool dt_tx_tuning;
	bool dt_rx_tuning;

	/* Phase tuning state */
	u8 boot_tx_phase;
	u8 boot_rx_phase;
	u8 tx_phase;
	u8 rx_phase;
	u32 last_tx_win;
	u32 last_tx2_win;
	u32 last_rx_win;
	u8 last_tx_start;
	u8 last_tx_len;
	u8 last_rx_start;
	u8 last_rx_len;
	bool tuning;
	bool hs200_tuned;

	/* Error & diagnostic counters */
	unsigned long crc_errs;
	unsigned long timeout_errs;
	unsigned long dma_errs;
	unsigned long clk_fail_errs;
	unsigned long retune_count;
	unsigned long soft_resets;
	unsigned long crt_resets;

	struct dentry *debugfs_dir;
};

static const char *qua_timing_name(unsigned char timing)
{
	switch (timing) {
	case MMC_TIMING_LEGACY:
		return "legacy";
	case MMC_TIMING_MMC_HS:
		return "mmc-hs";
	case MMC_TIMING_MMC_DDR52:
		return "mmc-ddr52";
	case MMC_TIMING_MMC_HS200:
		return "mmc-hs200";
	case MMC_TIMING_MMC_HS400:
		return "mmc-hs400";
	default:
		return "other";
	}
}

static const char *qua_voltage_name(unsigned char voltage)
{
	switch (voltage) {
	case MMC_SIGNAL_VOLTAGE_330:
		return "3.3V";
	case MMC_SIGNAL_VOLTAGE_180:
		return "1.8V";
	case MMC_SIGNAL_VOLTAGE_120:
		return "1.2V";
	default:
		return "unknown";
	}
}

static unsigned int qua_bus_width_bits(unsigned char bus_width)
{
	switch (bus_width) {
	case MMC_BUS_WIDTH_8:
		return 8;
	case MMC_BUS_WIDTH_4:
		return 4;
	default:
		return 1;
	}
}

static unsigned int qua_pll_calc_rate(u32 pll_code)
{
	return (unsigned int)div_u64((u64)(pll_code + 3) * 27000000ULL, 24);
}

static unsigned int qua_pll_nom_rate(u32 pll_code)
{
	switch (pll_code) {
	case QUA_PLL_CODE_200M:
		return QUA_PLL_NOM_200M;
	case QUA_PLL_CODE_100M:
		return QUA_PLL_NOM_100M;
	case QUA_PLL_CODE_80M:
		return QUA_PLL_NOM_80M;
	default:
		return qua_pll_calc_rate(pll_code);
	}
}

static u32 qua_readl(struct qua_rtkemmc *host, u32 reg)
{
	unsigned long flags;
	u32 value;

	rtd129x_rbus_guard_lock(&flags);
	value = readl(host->regs + reg);
	rtd129x_rbus_guard_unlock(flags);
	return value;
}

static void qua_writel(struct qua_rtkemmc *host, u32 value, u32 reg)
{
	unsigned long flags;

	rtd129x_rbus_guard_lock(&flags);
	dmb(sy);
	writel_relaxed(0, host->sb2 + QUA_SB2_SYNC);
	dmb(sy);
	writel(value, host->regs + reg);
	rtd129x_rbus_guard_unlock(flags);
}

static u32 qua_crt_readl(struct qua_rtkemmc *host, u32 reg)
{
	unsigned long flags;
	u32 value;

	rtd129x_rbus_guard_lock(&flags);
	value = readl(host->crt + reg);
	rtd129x_rbus_guard_unlock(flags);
	return value;
}

static void qua_crt_writel(struct qua_rtkemmc *host, u32 value, u32 reg)
{
	unsigned long flags;

	rtd129x_rbus_guard_lock(&flags);
	dmb(sy);
	writel_relaxed(0, host->sb2 + QUA_SB2_SYNC);
	dmb(sy);
	writel(value, host->crt + reg);
	rtd129x_rbus_guard_unlock(flags);
}

static void qua_sb2_sync(struct qua_rtkemmc *host)
{
	unsigned long flags;

	rtd129x_rbus_guard_lock(&flags);
	dmb(sy);
	writel_relaxed(0, host->sb2 + QUA_SB2_SYNC);
	dmb(sy);
	rtd129x_rbus_guard_unlock(flags);
}

static int qua_wait_bits(struct qua_rtkemmc *host, u32 reg, u32 mask,
			 u32 value, unsigned int timeout_ms)
{
	unsigned long timeout = jiffies + msecs_to_jiffies(timeout_ms);

	do {
		if ((qua_readl(host, reg) & mask) == value)
			return 0;
		usleep_range(10, 30);
	} while (time_before(jiffies, timeout));

	return (qua_readl(host, reg) & mask) == value ? 0 : -ETIMEDOUT;
}

static int qua_update_clk_cmd(struct qua_rtkemmc *host, bool wait_prv)
{
	u32 cmd = QUA_CMD_START | QUA_CMD_USE_HOLD | QUA_CMD_UPDATE_CLK;
	u32 rint;
	int ret;

	if (wait_prv)
		cmd |= QUA_CMD_WAIT_PRV;

	qua_writel(host, QUA_INT_HLE, QUA_RINTSTS);
	qua_writel(host, cmd, QUA_CMD);
	ret = qua_wait_bits(host, QUA_CMD, QUA_CMD_START, 0, 500);
	rint = qua_readl(host, QUA_RINTSTS);
	if (ret || (rint & QUA_INT_HLE)) {
		host->clk_fail_errs++;
		dev_err(host->dev,
			"clock update failed: ret=%d RINTSTS=%#x CMD=%#x STATUS=%#x CLKDIV=%#x CLKENA=%#x\n",
			ret, rint, qua_readl(host, QUA_CMD),
			qua_readl(host, QUA_STATUS),
			qua_readl(host, QUA_CLKDIV),
			qua_readl(host, QUA_CLKENA));
		if (rint & QUA_INT_HLE)
			qua_writel(host, QUA_INT_HLE, QUA_RINTSTS);
		return ret ? ret : -EIO;
	}

	return 0;
}

static int qua_ctrl_reset(struct qua_rtkemmc *host, u32 bits)
{
	qua_writel(host, qua_readl(host, QUA_CTRL) | bits, QUA_CTRL);
	return qua_wait_bits(host, QUA_CTRL, bits, 0, 500);
}

static void qua_prepare_irq_state(struct qua_rtkemmc *host)
{
	/* BSP sequence: mask wrapper sources, W1C DMA/IP status, expose IP. */
	qua_writel(host, 0x1d, QUA_WRAPPER_ISR);
	qua_writel(host, QUA_WRAPPER_DMA_DONE, QUA_WRAPPER_ISR);
	qua_writel(host, 0xffffffff, QUA_RINTSTS);
	qua_writel(host, 0x10, QUA_WRAPPER_ISR);
}

static int qua_soft_reset(struct qua_rtkemmc *host)
{
	int ret;

	host->soft_resets++;
	ret = qua_ctrl_reset(host, QUA_CTRL_RESETS);
	qua_writel(host, QUA_BMOD_SWR, QUA_BMOD);
	qua_wait_bits(host, QUA_BMOD, QUA_BMOD_SWR, 0, 100);
	qua_writel(host, QUA_CTRL_USE_IDMAC | QUA_CTRL_INT_ENABLE, QUA_CTRL);
	qua_writel(host, QUA_BMOD_DE, QUA_BMOD);
	qua_writel(host, 0, QUA_INTMASK);
	qua_writel(host, 0, QUA_IDINTEN);
	qua_writel(host, 0xffffffff, QUA_IDSTS);
	qua_prepare_irq_state(host);
	if (!ret)
		ret = qua_update_clk_cmd(host, false);
	return ret;
}

static void qua_set_pad_driving(struct qua_rtkemmc *host,
				const struct qua_pad_drive *drv)
{
	u32 data_word, nf3;

	if (host->drv_valid &&
	    host->drv_cur.clk == drv->clk &&
	    host->drv_cur.cmd == drv->cmd &&
	    host->drv_cur.data == drv->data &&
	    host->drv_cur.ds == drv->ds)
		return;

	data_word = (u32)drv->data | ((u32)drv->data << 8) |
		    ((u32)drv->data << 16) | ((u32)drv->data << 24);
	qua_writel(host, data_word, QUA_PDRIVE_NF1);
	qua_writel(host, data_word, QUA_PDRIVE_NF2);
	nf3 = qua_readl(host, QUA_PDRIVE_NF3) & 0x00ff00ffU;
	nf3 |= ((u32)drv->clk << 8) | ((u32)drv->cmd << 24);
	qua_writel(host, nf3, QUA_PDRIVE_NF3);
	qua_writel(host, drv->ds, QUA_PDRIVE_NF4);
	qua_sb2_sync(host);

	host->drv_cur = *drv;
	host->drv_valid = true;
}

/*
 * Program RTD1295 SYS_PLL_EMMC1 TX (VP0, phsel0[7:3]) and RX (VP1, phsel1[12:8])
 * clock phases. Matches 4.1.17 BSP phase(): switch eMMC clock off PLL to 4 MHz
 * via EMMC_CKGEN_CTL[18:16], assert phrt0=0, write phsel0/1, release phrt0=1,
 * wait 200 us, and switch back to PLL.
 */
static void qua_set_phase(struct qua_rtkemmc *host, int tx, int rx)
{
	u32 ckgen, pll1, mask = 0, val = 0;

	if (tx < 0 && rx < 0)
		return;

	if (tx >= 0) {
		mask |= QUA_PLL1_TX_PHASE;
		val |= FIELD_PREP(QUA_PLL1_TX_PHASE, tx & 0x1f);
	}
	if (rx >= 0) {
		mask |= QUA_PLL1_RX_PHASE;
		val |= FIELD_PREP(QUA_PLL1_RX_PHASE, rx & 0x1f);
	}

	ckgen = qua_readl(host, QUA_CKGEN_CTL);
	qua_writel(host, ckgen | QUA_CKGEN_CLK_4MHZ, QUA_CKGEN_CTL);

	pll1 = qua_crt_readl(host, QUA_CRT_PLL_EMMC1);
	pll1 &= ~QUA_PLL1_PHRT0;
	qua_crt_writel(host, pll1, QUA_CRT_PLL_EMMC1);

	pll1 = (pll1 & ~mask) | val | QUA_PLL1_BIAS_EN;
	qua_crt_writel(host, pll1, QUA_CRT_PLL_EMMC1);

	pll1 |= QUA_PLL1_PHRT0;
	qua_crt_writel(host, pll1, QUA_CRT_PLL_EMMC1);
	udelay(200);

	qua_writel(host, ckgen & ~QUA_CKGEN_CLK_4MHZ, QUA_CKGEN_CTL);
	qua_sb2_sync(host);

	if (tx >= 0)
		host->tx_phase = tx & 0x1f;
	if (rx >= 0)
		host->rx_phase = rx & 0x1f;
}

/*
 * Program RTD1295 eMMC PLL (SYS_PLL_EMMC3[25:16]) using the validated
 * 4.1.17 / 4.9.119 BSP sequence, including the A01+ ECO toggle of
 * EMMC_DUMMY_SYS[30]. Must be called from process context (uses clk_*).
 */
static int qua_set_pll(struct qua_rtkemmc *host, u32 pll_code)
{
	u32 val;
	int ret;

	if (host->pll_code == pll_code)
		return 0;

	if (qua_wait_bits(host, QUA_STATUS, QUA_STATUS_BUSY, 0, 500))
		dev_warn(host->dev,
			 "card busy before PLL switch to code %#x (STATUS=%#x)\n",
			 pll_code, qua_readl(host, QUA_STATUS));

	clk_disable_unprepare(host->ciu_clk);

	/* Ensure PLL bias and phase reset are released, keeping upper LDO bits. */
	val = qua_crt_readl(host, QUA_CRT_PLL_EMMC1);
	val = (val & ~QUA_PLL1_PHASE_BITS) |
	      FIELD_PREP(QUA_PLL1_TX_PHASE, host->tx_phase) |
	      FIELD_PREP(QUA_PLL1_RX_PHASE, host->rx_phase) |
	      QUA_PLL1_PHRT0 | QUA_PLL1_BIAS_EN;
	qua_crt_writel(host, val, QUA_CRT_PLL_EMMC1);

	/* Hold SSC in reset while updating ssc_div_n. */
	val = qua_crt_readl(host, QUA_CRT_PLL_EMMC4) &
	      (QUA_PLL4_SSC_PLL_POW | QUA_PLL4_SSC_PLL_RSTB);
	if (!val)
		val = QUA_PLL4_SSC_PLL_POW | QUA_PLL4_SSC_PLL_RSTB;
	qua_crt_writel(host, val, QUA_CRT_PLL_EMMC4);

	if (!host->is_a01_plus)
		qua_crt_writel(host, 1, QUA_CRT_GROUP1_CK_SEL);

	val = qua_crt_readl(host, QUA_CRT_PLL_EMMC3);
	val = (val & 0xffffU) | (pll_code << 16);
	qua_crt_writel(host, val, QUA_CRT_PLL_EMMC3);

	val = qua_crt_readl(host, QUA_CRT_PLL_EMMC4) | QUA_PLL4_SSC_RSTB;
	qua_crt_writel(host, val, QUA_CRT_PLL_EMMC4);

	if (!host->is_a01_plus)
		qua_crt_writel(host, 0, QUA_CRT_GROUP1_CK_SEL);

	/* RTD1295 A01+ ECO: toggle EMMC_DUMMY_SYS[30] whenever N/F changes. */
	if (host->is_a01_plus) {
		val = qua_readl(host, QUA_DUMMY_SYS) ^ QUA_DUMMY_PLL_TOGGLE;
		qua_writel(host, val, QUA_DUMMY_SYS);
	}

	udelay(400);

	ret = clk_prepare_enable(host->ciu_clk);
	if (ret) {
		dev_err(host->dev, "failed to re-enable ciu_clk after PLL switch: %d\n",
			ret);
		return ret;
	}

	/* Keep wrapper clock source on PLL, div=1, push=VP0, sample=VP1. */
	qua_writel(host, QUA_CKGEN_NORMAL, QUA_CKGEN_CTL);
	qua_sb2_sync(host);

	host->pll_code = pll_code;
	host->pll_nom_hz = qua_pll_nom_rate(pll_code);
	host->pll_calc_hz = qua_pll_calc_rate(pll_code);
	host->clock = ~0U;
	return 0;
}

static void qua_read_response(struct qua_rtkemmc *host,
			      struct mmc_command *cmd)
{
	if (cmd->flags & MMC_RSP_136) {
		/* Native BSP ordering, matching the MMC core's response layout. */
		cmd->resp[3] = qua_readl(host, QUA_RESP0);
		cmd->resp[2] = qua_readl(host, QUA_RESP1);
		cmd->resp[1] = qua_readl(host, QUA_RESP2);
		cmd->resp[0] = qua_readl(host, QUA_RESP3);
	} else if (cmd->flags & MMC_RSP_PRESENT) {
		cmd->resp[0] = qua_readl(host, QUA_RESP0);
	}
}

static int qua_rint_error(u32 status)
{
	if (status & QUA_INT_TIMEOUT_ERRORS)
		return -ETIMEDOUT;
	if (status & QUA_INT_CRC_ERRORS)
		return -EILSEQ;
	return -EIO;
}

static u32 qua_command_flags(struct qua_rtkemmc *host,
			     struct mmc_command *cmd, bool is_stop)
{
	u32 flags = QUA_CMD_START | QUA_CMD_USE_HOLD | cmd->opcode;

	if (cmd->opcode == MMC_GO_IDLE_STATE)
		flags |= QUA_CMD_INIT;
	if (is_stop || cmd->opcode == MMC_STOP_TRANSMISSION)
		flags |= QUA_CMD_STOP;

	if (cmd->flags & MMC_RSP_PRESENT)
		flags |= QUA_CMD_RESP_EXP;
	if (cmd->flags & MMC_RSP_136)
		flags |= QUA_CMD_RESP_LONG;
	if (cmd->flags & MMC_RSP_CRC)
		flags |= QUA_CMD_RESP_CRC;

	if (!cmd->data)
		return flags;

	flags |= QUA_CMD_DATA_EXP;
	if (cmd->data->flags & MMC_DATA_WRITE)
		flags |= QUA_CMD_WRITE;

	/* Preserve the Qua BSP command words for its streaming commands. */
	switch (cmd->opcode) {
	case MMC_READ_SINGLE_BLOCK:
		flags |= QUA_CMD_WAIT_PRV;
		break;
	case MMC_READ_MULTIPLE_BLOCK:
		flags |= QUA_CMD_WAIT_PRV;
		if (cmd->data->stop && (!host->mrq || !host->mrq->sbc))
			flags |= QUA_CMD_AUTO_STOP;
		break;
	case MMC_WRITE_MULTIPLE_BLOCK:
		if (cmd->data->stop && (!host->mrq || !host->mrq->sbc))
			flags |= QUA_CMD_AUTO_STOP;
		break;
	default:
		break;
	}

	return flags;
}

static int qua_build_descriptors(struct qua_rtkemmc *host, size_t length)
{
	unsigned int count = DIV_ROUND_UP(length, QUA_DESC_BYTES);
	unsigned int i;
	size_t remaining = length;

	if (!count || count > QUA_DESC_COUNT)
		return -EINVAL;

	memset(host->descs, 0, QUA_DESC_ALLOC * sizeof(*host->descs));
	for (i = 0; i < count; i++) {
		size_t bytes = min_t(size_t, remaining, QUA_DESC_BYTES);
		u32 des0 = QUA_DES0_OWN | QUA_DES0_DIC | QUA_DES0_CH;

		if (!i)
			des0 |= QUA_DES0_FD;
		if (i == count - 1)
			des0 |= QUA_DES0_LD;

		host->descs[i].des0 = cpu_to_le32(des0);
		host->descs[i].des1 = cpu_to_le32(bytes);
		host->descs[i].des2 = cpu_to_le32(host->bounce_dma +
						  i * QUA_DESC_BYTES);
		host->descs[i].des3 = cpu_to_le32(host->desc_dma +
						  (i + 1) * sizeof(*host->descs));
		remaining -= bytes;
	}

	/* Non-OWN sentinel descriptor so RTD1295 IDMAC stops cleanly. */
	host->descs[count].des0 = 0;
	host->descs[count].des3 = cpu_to_le32(host->desc_dma +
					      count * sizeof(*host->descs));

	dma_wmb();
	qua_sb2_sync(host);
	return 0;
}

static void qua_restart_idmac(struct qua_rtkemmc *host)
{
	qua_ctrl_reset(host, QUA_CTRL_DMA_RESET);
	qua_writel(host, QUA_BMOD_SWR, QUA_BMOD);
	qua_wait_bits(host, QUA_BMOD, QUA_BMOD_SWR, 0, 100);
	qua_writel(host, host->desc_dma, QUA_DBADDR);
	qua_writel(host, QUA_BMOD_DE, QUA_BMOD);
}

/*
 * Read a short (< 512 byte, e.g. 128-byte HS200 CMD21 tuning block) transfer
 * directly from the DesignWare 64-bit FIFO using paired 32-bit RBUS reads
 * (low word at QUA_DATA, high word at QUA_DATA + 4).
 *
 * RTD1295 IDMAC does not support transfers shorter than 512 bytes and corrupts
 * its descriptor state if fed a 128-byte block.
 */
static int qua_read_fifo_pio(struct qua_rtkemmc *host, struct mmc_data *data,
			     size_t bytes)
{
	u32 buf[512 / 4];
	unsigned int entries = bytes / 8;
	unsigned int words = bytes / 4;
	unsigned int i;
	unsigned long timeout = jiffies + msecs_to_jiffies(10);
	u32 fifo_cnt;

	if (bytes > sizeof(buf) || (bytes % 8))
		return -EINVAL;

	do {
		fifo_cnt = FIELD_GET(QUA_STATUS_FIFO_COUNT,
				     qua_readl(host, QUA_STATUS));
		if (fifo_cnt >= entries)
			break;
		udelay(5);
	} while (time_before(jiffies, timeout));

	if (fifo_cnt < entries)
		return -EIO;

	for (i = 0; i < words; i += 2) {
		buf[i] = qua_readl(host, QUA_DATA);
		buf[i + 1] = qua_readl(host, QUA_DATA + 4);
	}

	if (sg_copy_from_buffer(data->sg, data->sg_len, buf, bytes) != bytes)
		return -EFAULT;

	return 0;
}

static int qua_wait_command(struct qua_rtkemmc *host, bool data,
			    bool auto_stop, bool read, bool pio,
			    size_t bytes, unsigned int timeout_ms,
			    u32 *out_rint)
{
	unsigned long timeout = jiffies + msecs_to_jiffies(timeout_ms);
	u32 rint = 0, wrapper = 0, tcb = 0, tbb = 0;
	bool dto = !data, acd = !auto_stop;
	bool dma_done = !data || pio || !read;
	bool complete = false;

	do {
		rint = qua_readl(host, QUA_RINTSTS);
		if (rint & QUA_INT_ERRORS) {
			if (out_rint)
				*out_rint = rint;
			return qua_rint_error(rint);
		}
		if (rint & QUA_INT_DTO)
			dto = true;
		if (rint & QUA_INT_ACD)
			acd = true;
		if (!data && (rint & QUA_INT_CMD_DONE)) {
			complete = true;
			break;
		}

		if (data) {
			if (pio) {
				if (dto) {
					complete = true;
					break;
				}
			} else {
				wrapper = qua_readl(host, QUA_WRAPPER_ISR);
				/* Wrapper DMA_DONE is a read-side completion only. */
				dma_done = !read || (wrapper & QUA_WRAPPER_DMA_DONE);
				tcb = qua_readl(host, QUA_TCBCNT);
				tbb = qua_readl(host, QUA_TBBCNT);
				if (dto && acd && dma_done &&
				    tcb == bytes && tbb == bytes) {
					complete = true;
					break;
				}
			}
		}
		usleep_range(10, 30);
	} while (time_before(jiffies, timeout));

	if (out_rint)
		*out_rint = rint;

	if (!complete)
		return -ETIMEDOUT;
	if (qua_wait_bits(host, QUA_CMD, QUA_CMD_START, 0,
			  host->tuning ? QUA_TUNING_TIMEOUT_MS : 1000))
		return -ETIMEDOUT;
	if (!host->tuning &&
	    qua_wait_bits(host, QUA_STATUS, QUA_STATUS_BUSY, 0,
			  QUA_NORMAL_TIMEOUT_MS))
		return -ETIMEDOUT;

	if (data && !pio &&
	    (!dto || !acd || !dma_done || tcb != bytes || tbb != bytes))
		return -EIO;

	return 0;
}

static int qua_issue_command(struct qua_rtkemmc *host,
			     struct mmc_command *cmd, bool is_stop)
{
	struct mmc_data *data = cmd->data;
	size_t bytes = data ? (size_t)data->blksz * data->blocks : 0;
	bool read = data && (data->flags & MMC_DATA_READ);
	bool pio = data && (data->blksz < 512 || bytes < 512);
	bool auto_stop = data && data->stop && (!host->mrq || !host->mrq->sbc) &&
			 (cmd->opcode == MMC_READ_MULTIPLE_BLOCK ||
			  cmd->opcode == MMC_WRITE_MULTIPLE_BLOCK);
	unsigned int timeout_ms = (host->tuning ||
				   cmd->opcode == MMC_SEND_TUNING_BLOCK_HS200) ?
				  QUA_TUNING_TIMEOUT_MS : QUA_NORMAL_TIMEOUT_MS;
	u32 rint = 0;
	int ret;

	cmd->error = 0;
	if (data) {
		data->error = 0;
		data->bytes_xfered = 0;
		if (!bytes || bytes > QUA_BOUNCE_SIZE)
			return data->error = -EINVAL;

		if (pio) {
			if (!read || (bytes % 8) || bytes > 512)
				return data->error = -EINVAL;
		} else {
			if (bytes % 512)
				return data->error = -EINVAL;
			if (!read) {
				if (sg_copy_to_buffer(data->sg, data->sg_len,
						      host->bounce, bytes) != bytes)
					return data->error = -EFAULT;
			}
			ret = qua_build_descriptors(host, bytes);
			if (ret)
				return data->error = ret;
		}
	}

	qua_prepare_irq_state(host);
	qua_writel(host, 0, QUA_SWC_SEL);
	qua_writel(host, 0, QUA_CP);

	if (data) {
		if (pio) {
			qua_ctrl_reset(host, QUA_CTRL_FIFO_RESET);
			qua_writel(host,
				   qua_readl(host, QUA_CTRL) & ~QUA_CTRL_USE_IDMAC,
				   QUA_CTRL);
			qua_writel(host, data->blksz, QUA_BLKSIZ);
			qua_writel(host, bytes, QUA_BYTCNT);
		} else {
			qua_writel(host, QUA_CTRL_USE_IDMAC | QUA_CTRL_INT_ENABLE,
				   QUA_CTRL);
			qua_restart_idmac(host);
			qua_writel(host, data->blksz, QUA_BLKSIZ);
			qua_writel(host, bytes, QUA_BYTCNT);
		}
	}

	qua_writel(host, cmd->arg, QUA_CMDARG);
	qua_writel(host, qua_command_flags(host, cmd, is_stop), QUA_CMD);

	ret = qua_wait_command(host, !!data, auto_stop, read, pio, bytes,
			       timeout_ms, &rint);
	if (ret) {
		if (pio)
			qua_writel(host, QUA_CTRL_USE_IDMAC | QUA_CTRL_INT_ENABLE,
				   QUA_CTRL);

		if (!host->tuning) {
			if (ret == -EILSEQ)
				host->crc_errs++;
			else if (ret == -ETIMEDOUT)
				host->timeout_errs++;
			else if (data)
				host->dma_errs++;

			dev_err(host->dev,
				"CMD%u arg=%#x bytes=%zu %s failed %d (timing=%s clk=%uHz tx=%u rx=%u): RINTSTS=%#x wrapperISR=%#x STATUS=%#x IDSTS=%#x TBBCNT=%#x TCBCNT=%#x BYTCNT=%#x\n",
				cmd->opcode, cmd->arg, bytes,
				pio ? "PIO" : (data ? "DMA" : "NODATA"), ret,
				qua_timing_name(host->timing), host->clock,
				host->tx_phase, host->rx_phase,
				rint ? rint : qua_readl(host, QUA_RINTSTS),
				qua_readl(host, QUA_WRAPPER_ISR),
				qua_readl(host, QUA_STATUS),
				qua_readl(host, QUA_IDSTS),
				qua_readl(host, QUA_TBBCNT),
				qua_readl(host, QUA_TCBCNT),
				qua_readl(host, QUA_BYTCNT));
		}

		/*
		 * Report command-side vs data-side errors cleanly so
		 * mmc_send_tuning(&cmd_err) can distinguish TX command failure
		 * from RX data/pattern failure or data-phase timeout.
		 */
		if (data && (rint & QUA_INT_CMD_DONE) &&
		    !(rint & (QUA_INT_RE | QUA_INT_RCRC | QUA_INT_RTO | QUA_INT_HLE))) {
			qua_read_response(host, cmd);
			data->error = ret;
		} else {
			cmd->error = ret;
			if (data)
				data->error = ret;
		}
		return ret;
	}

	qua_read_response(host, cmd);
	if (data) {
		if (pio) {
			ret = qua_read_fifo_pio(host, data, bytes);
			qua_writel(host, QUA_CTRL_USE_IDMAC | QUA_CTRL_INT_ENABLE,
				   QUA_CTRL);
			if (ret) {
				data->error = ret;
				return ret;
			}
		} else {
			dma_rmb();
			if (read) {
				if (sg_copy_from_buffer(data->sg, data->sg_len,
							host->bounce, bytes) != bytes) {
					host->dma_errs++;
					data->error = -EFAULT;
					return data->error;
				}
			}
			qua_writel(host, QUA_WRAPPER_DMA_DONE, QUA_WRAPPER_ISR);
		}
		data->bytes_xfered = bytes;
		if (auto_stop && data->stop)
			data->stop->resp[0] = qua_readl(host, QUA_RESP1);
	}
	qua_writel(host, qua_readl(host, QUA_RINTSTS), QUA_RINTSTS);
	return 0;
}

static void qua_hw_init(struct qua_rtkemmc *host)
{
	qua_writel(host, 0, QUA_DDR_REG);
	qua_writel(host, 0, QUA_DQS_CTRL1);
	qua_writel(host, QUA_CKGEN_NORMAL, QUA_CKGEN_CTL);
	qua_writel(host, 0, QUA_PAD_CTL); /* 1.8 V pad mode (tune3318 = 0) */
	qua_writel(host, QUA_BMOD_DE | QUA_BMOD_SWR, QUA_BMOD);
	qua_wait_bits(host, QUA_BMOD, QUA_BMOD_SWR, 0, 100);
	qua_writel(host, QUA_CTRL_USE_IDMAC, QUA_CTRL);
	qua_writel(host, 1, QUA_PWREN);
	/* Poll RINTSTS directly; no unregistered GIC IRQ may be raised. */
	qua_writel(host, 0, QUA_INTMASK);
	qua_writel(host, 0xffffffff, QUA_RINTSTS);
	qua_writel(host, 0, QUA_CLKSRC);
	qua_writel(host, 0xffffff40, QUA_TMOUT);
	qua_writel(host, 0, QUA_CTYPE);
	qua_writel(host, 0x0001007f, QUA_FIFOTH);
	qua_writel(host, QUA_CTRL_USE_IDMAC | QUA_CTRL_INT_ENABLE, QUA_CTRL);
	qua_writel(host, QUA_BMOD_DE, QUA_BMOD);
	qua_writel(host, 0, QUA_IDINTEN);
	qua_writel(host, 0xffffffff, QUA_IDSTS);
	qua_writel(host, QUA_UHS_18V, QUA_UHSREG);
	qua_writel(host, 0x02000001, QUA_CARD_THR_CTL);
	qua_prepare_irq_state(host);

	/* Force next set_ios to reprogram CLKDIV/CLKENA/CTYPE. */
	host->clock = ~0U;
}

/*
 * Full CRT soft-reset recovery modeled on 4.1.17 BSP host_card_stop():
 * saves eMMC pad/pinmux registers, toggles SYS_SOFT_RESET2[11] and clocks
 * (plus A01+ SYS_DUMMY[1] and EMMC_DUMMY_SYS[30] ECO), restores pad state,
 * and reinitializes the DW-MSHC core.
 */
static void qua_crt_reset(struct qua_rtkemmc *host)
{
	u32 muxpad0, pfunc_nf1, pdrive1, pdrive2, pdrive3, pdrive4, ckgen;
	u32 reg;

	host->crt_resets++;
	dev_warn(host->dev, "performing CRT eMMC controller reset (#%lu)\n",
		 host->crt_resets);

	muxpad0 = qua_readl(host, QUA_MUXPAD0);
	pfunc_nf1 = qua_readl(host, QUA_PFUNC_NF1);
	pdrive1 = qua_readl(host, QUA_PDRIVE_NF1);
	pdrive2 = qua_readl(host, QUA_PDRIVE_NF2);
	pdrive3 = qua_readl(host, QUA_PDRIVE_NF3);
	pdrive4 = qua_readl(host, QUA_PDRIVE_NF4);
	ckgen = qua_readl(host, QUA_CKGEN_CTL);

	reg = qua_crt_readl(host, QUA_CRT_SOFT_RESET2);
	qua_crt_writel(host, reg & ~QUA_RSTN_EMMC, QUA_CRT_SOFT_RESET2);

	clk_disable_unprepare(host->biu_clk);
	clk_disable_unprepare(host->ciu_clk);

	if (host->is_a01_plus) {
		reg = qua_crt_readl(host, QUA_CRT_SYS_DUMMY);
		qua_crt_writel(host, reg & ~QUA_SYS_DUMMY_MAIN2,
			       QUA_CRT_SYS_DUMMY);
	}

	udelay(50);

	reg = qua_crt_readl(host, QUA_CRT_SOFT_RESET2);
	qua_crt_writel(host, reg | QUA_RSTN_EMMC, QUA_CRT_SOFT_RESET2);

	if (clk_prepare_enable(host->biu_clk))
		dev_err(host->dev, "biu_clk enable failed during CRT reset\n");
	if (clk_prepare_enable(host->ciu_clk))
		dev_err(host->dev, "ciu_clk enable failed during CRT reset\n");

	if (host->is_a01_plus) {
		reg = qua_crt_readl(host, QUA_CRT_SYS_DUMMY);
		qua_crt_writel(host, reg | QUA_SYS_DUMMY_MAIN2,
			       QUA_CRT_SYS_DUMMY);

		reg = qua_readl(host, QUA_DUMMY_SYS) ^ QUA_DUMMY_PLL_TOGGLE;
		qua_writel(host, reg, QUA_DUMMY_SYS);
		udelay(200);
	}

	qua_writel(host, muxpad0, QUA_MUXPAD0);
	qua_writel(host, pfunc_nf1, QUA_PFUNC_NF1);
	qua_writel(host, pdrive1, QUA_PDRIVE_NF1);
	qua_writel(host, pdrive2, QUA_PDRIVE_NF2);
	qua_writel(host, pdrive3, QUA_PDRIVE_NF3);
	qua_writel(host, pdrive4, QUA_PDRIVE_NF4);
	qua_writel(host, ckgen, QUA_CKGEN_CTL);

	qua_hw_init(host);
	host->drv_valid = false;
}

static void qua_set_ios(struct mmc_host *mmc, struct mmc_ios *ios);

static void qua_request_work(struct work_struct *work)
{
	struct qua_rtkemmc *host = container_of(work, struct qua_rtkemmc,
						request_work);
	struct mmc_request *mrq = host->mrq;
	int ret = 0;

	if (mrq->sbc)
		ret = qua_issue_command(host, mrq->sbc, false);
	if (!ret)
		ret = qua_issue_command(host, mrq->cmd, false);

	if (mrq->stop) {
		bool auto_stopped = !mrq->sbc && mrq->data &&
				    (mrq->cmd->opcode == MMC_READ_MULTIPLE_BLOCK ||
				     mrq->cmd->opcode == MMC_WRITE_MULTIPLE_BLOCK);
		if (!ret && auto_stopped) {
			mrq->stop->error = 0;
		} else if (ret && !host->tuning) {
			/* Recover controller then issue explicit CMD12 stop. */
			if (qua_soft_reset(host))
				qua_crt_reset(host);
			qua_set_ios(host->mmc, &host->mmc->ios);
			if (host->hs200_tuned)
				qua_set_phase(host, host->tx_phase, host->rx_phase);
			qua_issue_command(host, mrq->stop, true);
		} else if (!auto_stopped) {
			qua_issue_command(host, mrq->stop, true);
		} else {
			mrq->stop->error = ret;
		}
	} else if (ret) {
		if (host->tuning) {
			/* Fast soft reset between bad tuning phases. */
			qua_soft_reset(host);
		} else {
			dev_err(host->dev,
				"request CMD%u failed (%d), resetting host\n",
				mrq->cmd->opcode, ret);
			if (qua_soft_reset(host) ||
			    (qua_readl(host, QUA_STATUS) & QUA_STATUS_BUSY)) {
				qua_crt_reset(host);
				qua_set_ios(host->mmc, &host->mmc->ios);
				if (host->hs200_tuned)
					qua_set_phase(host, host->tx_phase,
						      host->rx_phase);
			}
		}
	}

	host->mrq = NULL;
	mmc_request_done(host->mmc, mrq);
}

static void qua_request(struct mmc_host *mmc, struct mmc_request *mrq)
{
	struct qua_rtkemmc *host = mmc_priv(mmc);

	if (WARN_ON(host->mrq)) {
		mrq->cmd->error = -EBUSY;
		mmc_request_done(mmc, mrq);
		return;
	}
	host->mrq = mrq;
	queue_work(host->wq, &host->request_work);
}

static int qua_update_clock(struct qua_rtkemmc *host, unsigned int clock,
			    unsigned char timing)
{
	unsigned int div_base;
	u32 div, clkena, readback = ~0U;
	int attempt, ret;

	host->req_clock = clock;

	if (!clock) {
		qua_writel(host, 0, QUA_CLKENA);
		ret = qua_update_clk_cmd(host, false);
		host->clock = 0;
		host->clkdiv = 0;
		host->mmc->actual_clock = 0;
		return ret;
	}

	/*
	 * DW-MSHC clock divider:
	 *   CLKDIV == 0: pass-through (divide by 1) -> full PLL rate (HS200)
	 *   CLKDIV >= 1: divide by (2 * CLKDIV)
	 */
	if (timing == MMC_TIMING_MMC_HS200 && clock >= host->pll_calc_hz) {
		div = 0;
	} else {
		/*
		 * Use exact calculated PLL rate for identification (<= 400 kHz)
		 * so we never exceed 400 kHz, and nominal PLL rate above that
		 * so 25 MHz / 50 MHz High Speed hit the expected dividers
		 * (div=2 -> 25.3 MHz <= 26 MHz, div=1 -> 50.6 MHz <= 52 MHz).
		 */
		div_base = clock <= 400000 ? host->pll_calc_hz : host->pll_nom_hz;
		div = DIV_ROUND_UP(div_base, 2 * clock);
		div = clamp_t(u32, div, 1, 0xff);
	}

	/* Continuous clock in HS200; low-power idle gating in Legacy/HS. */
	clkena = (timing == MMC_TIMING_MMC_HS200) ?
		 QUA_CLKENA_CCLK_EN :
		 (QUA_CLKENA_CCLK_EN | QUA_CLKENA_CCLK_LP);

	for (attempt = 0; attempt < 2; attempt++) {
		int rb;

		qua_wait_bits(host, QUA_STATUS, QUA_STATUS_BUSY, 0, 500);

		qua_writel(host, 0, QUA_CLKENA);
		ret = qua_update_clk_cmd(host, true);
		if (ret)
			goto retry_reset;

		/* BSP workaround: verify EMMC_CLKDIV write took effect. */
		for (rb = 0; rb < 5; rb++) {
			qua_writel(host, div, QUA_CLKDIV);
			readback = qua_readl(host, QUA_CLKDIV);
			if (readback == div)
				break;
			udelay(10);
		}
		if (readback != div) {
			host->clk_fail_errs++;
			dev_err(host->dev,
				"EMMC_CLKDIV write mismatch: wrote %#x read %#x\n",
				div, readback);
			ret = -EIO;
			goto retry_reset;
		}

		ret = qua_update_clk_cmd(host, true);
		if (ret)
			goto retry_reset;

		qua_writel(host, clkena, QUA_CLKENA);
		ret = qua_update_clk_cmd(host, true);
		if (ret)
			goto retry_reset;

		host->clkdiv = div;
		host->clock = div ? (host->pll_calc_hz / (2 * div)) :
				    host->pll_calc_hz;
		host->mmc->actual_clock = host->clock;
		return 0;

retry_reset:
		if (attempt == 0) {
			dev_warn(host->dev,
				 "clock switch to %u Hz (div=%u) failed, soft-resetting\n",
				 clock, div);
			qua_soft_reset(host);
		}
	}

	return ret;
}

static void qua_log_ios(struct qua_rtkemmc *host, struct mmc_ios *ios)
{
	u32 key = ((u32)ios->timing << 24) |
		  ((u32)ios->bus_width << 20) |
		  ((u32)ios->signal_voltage << 16) |
		  ((u32)(host->pll_code & 0xff) << 8) |
		  (host->clkdiv & 0xff);

	if (host->ios_logged && key == host->last_logged_ios_key)
		return;

	host->last_logged_ios_key = key;
	host->ios_logged = true;

	dev_info(host->dev,
		 "ios: timing=%s width=%u-bit vccq=%s req=%uHz act=%uHz (pll=%#x nom=%uMHz calc=%uHz div=%u%s ckgen=%#x tx=%u rx=%u)\n",
		 qua_timing_name(ios->timing),
		 qua_bus_width_bits(ios->bus_width),
		 qua_voltage_name(ios->signal_voltage),
		 ios->clock, host->clock,
		 host->pll_code, host->pll_nom_hz / 1000000,
		 host->pll_calc_hz, host->clkdiv,
		 host->clkdiv == 0 ? " bypass" : "",
		 qua_readl(host, QUA_CKGEN_CTL),
		 host->tx_phase, host->rx_phase);
}

static void qua_set_ios(struct mmc_host *mmc, struct mmc_ios *ios)
{
	struct qua_rtkemmc *host = mmc_priv(mmc);
	static const struct qua_pad_drive drv_legacy = {
		.enabled = true, .clk = 0x33, .cmd = 0x33,
		.data = 0x33, .ds = 0x33,
	};
	const struct qua_pad_drive *target_drv;
	u32 target_pll;
	u32 ctype = 0;

	host->timing = ios->timing;
	host->bus_width = ios->bus_width;
	host->signal_voltage = ios->signal_voltage;

	if (ios->power_mode == MMC_POWER_OFF) {
		qua_update_clock(host, 0, MMC_TIMING_LEGACY);
		qua_writel(host, 0, QUA_PWREN);
		host->hs200_tuned = false;
		qua_set_phase(host, 0, 0);
		qua_set_pll(host, QUA_PLL_CODE_80M);
		qua_set_pad_driving(host, &drv_legacy);
		return;
	}

	qua_writel(host, 1, QUA_PWREN);
	qua_writel(host, 0, QUA_DDR_REG);
	qua_writel(host, 0, QUA_DQS_CTRL1);
	qua_writel(host, 0, QUA_PAD_CTL); /* Fixed 1.8 V pads */
	qua_writel(host, QUA_UHS_18V, QUA_UHSREG);

	if (ios->bus_width == MMC_BUS_WIDTH_8)
		ctype = QUA_CTYPE_8BIT;
	else if (ios->bus_width == MMC_BUS_WIDTH_4)
		ctype = QUA_CTYPE_4BIT;
	qua_writel(host, ctype, QUA_CTYPE);

	/*
	 * Select PLL and pad driving based on timing and requested frequency:
	 * - HS200 at > 52 MHz: 200 MHz PLL (0xa6), pddrive_nf_s2, div=0 bypass
	 * - Legacy at <= 400 kHz: 80 MHz PLL (0x46), 0x33 legacy pad driving
	 * - High Speed / HS200 52 MHz intermediate step: 100 MHz PLL (0x57),
	 *   pddrive_nf_s0
	 */
	if (ios->timing == MMC_TIMING_MMC_HS200 && ios->clock > 52000000) {
		target_pll = QUA_PLL_CODE_200M;
		target_drv = &host->drv_s2;
	} else if (ios->timing == MMC_TIMING_LEGACY && ios->clock <= 400000) {
		target_pll = QUA_PLL_CODE_80M;
		target_drv = &drv_legacy;
	} else {
		target_pll = QUA_PLL_CODE_100M;
		target_drv = host->drv_s0.enabled ? &host->drv_s0 : &drv_legacy;
	}

	if (target_pll != host->pll_code) {
		if (target_pll != QUA_PLL_CODE_200M) {
			host->hs200_tuned = false;
			if (host->tx_phase || host->rx_phase)
				qua_set_phase(host, 0, 0);
		}
		qua_set_pll(host, target_pll);
	}

	qua_set_pad_driving(host, target_drv);

	if (ios->clock != host->req_clock || host->clock == ~0U)
		qua_update_clock(host, ios->clock, ios->timing);

	if (ios->clock)
		qua_log_ios(host, ios);
}

/*
 * Qua Station eMMC VCCQ is fixed at 1.8 V on the PCB (verified in factory
 * QuaStation-AndroidExtract.dts and 4.1.17 BSP EMMC_PAD_CTL = 0).
 * Returning -EINVAL for 3.3V/1.2V instructs the MMC core to use 1.8 V from
 * initial power-up and for HS200.
 */
static int qua_start_signal_voltage_switch(struct mmc_host *mmc,
					   struct mmc_ios *ios)
{
	struct qua_rtkemmc *host = mmc_priv(mmc);
	int ret;

	if (ios->signal_voltage != MMC_SIGNAL_VOLTAGE_180)
		return -EINVAL;

	if (!IS_ERR(mmc->supply.vqmmc)) {
		ret = mmc_regulator_set_vqmmc(mmc, ios);
		if (ret < 0) {
			dev_err(host->dev,
				"vqmmc regulator rejected 1.8V switch: %d\n",
				ret);
			return ret;
		}
	}

	qua_writel(host, 0, QUA_PAD_CTL); /* tune3318 = 0 -> 1.8 V pads */
	qua_writel(host, QUA_UHS_18V, QUA_UHSREG);
	host->signal_voltage = MMC_SIGNAL_VOLTAGE_180;
	return 0;
}

/*
 * Find the center of the longest circular contiguous run of 1-bits in a
 * 32-phase window. Returns -1 if no phase passed.
 */
static int qua_find_best_phase(u32 window, u8 *out_start, u8 *out_len)
{
	int i, run = 0, best_run = 0, best_end = -1;

	if (!window) {
		if (out_start)
			*out_start = 0;
		if (out_len)
			*out_len = 0;
		return -1;
	}

	if (window == GENMASK(QUA_NR_PHASES - 1, 0)) {
		if (out_start)
			*out_start = 0;
		if (out_len)
			*out_len = QUA_NR_PHASES;
		return QUA_NR_PHASES / 2;
	}

	for (i = 0; i < 2 * QUA_NR_PHASES; i++) {
		if (window & BIT(i % QUA_NR_PHASES)) {
			if (run < QUA_NR_PHASES)
				run++;
			if (run > best_run) {
				best_run = run;
				best_end = i;
			}
		} else {
			run = 0;
		}
	}

	if (best_run <= 0)
		return -1;

	if (out_start)
		*out_start = (best_end - best_run + 1) & (QUA_NR_PHASES - 1);
	if (out_len)
		*out_len = best_run;

	return (best_end - (best_run - 1) / 2) & (QUA_NR_PHASES - 1);
}

/*
 * Standard HS200 tuning via CMD21 (MMC_SEND_TUNING_BLOCK_HS200) and the
 * JEDEC 128-byte (8-bit) / 64-byte (4-bit) tuning block pattern.
 *
 * Three-stage RTD1295 PLL phase sweep (VP0 TX, VP1 RX, 0..31 each):
 *   1. TX coarse sweep (VP0=0..31, VP1=0): pass if CMD21 response has no error.
 *   2. RX full sweep (VP0=best_tx, VP1=0..31): pass if CMD21 + 128B pattern match.
 *   3. TX refinement sweep over stage-1 passing phases with VP1=best_rx.
 *   4. Multi-shot verification at final (best_tx, best_rx).
 *
 * On initial bring-up failure, HS200 capability is dropped cleanly so the
 * MMC core falls back to High Speed on the retry pass from f_min.
 */
static int qua_execute_tuning(struct mmc_host *mmc, u32 opcode)
{
	struct qua_rtkemmc *host = mmc_priv(mmc);
	bool is_retune = !mmc->doing_init_tune;
	u8 prev_tx = host->tx_phase;
	u8 prev_rx = host->rx_phase;
	bool prev_valid = host->hs200_tuned;
	u32 tx_win = 0, rx_win = 0, tx2_win = 0;
	u8 tx_start = 0, tx_len = 0, rx_start = 0, rx_len = 0;
	u8 tx2_start = 0, tx2_len = 0;
	int best_tx, best_rx, best_tx2, final_tx;
	int i, cmd_err, err = 0;

	if (opcode != MMC_SEND_TUNING_BLOCK_HS200)
		return -EINVAL;

	if (is_retune)
		host->retune_count++;

	/* Ensure 200 MHz HS200 PLL, bypass divider, and HS200 pad drive. */
	qua_set_pll(host, QUA_PLL_CODE_200M);
	qua_set_pad_driving(host, &host->drv_s2);
	qua_update_clock(host, mmc->ios.clock ? mmc->ios.clock : QUA_PLL_NOM_200M,
			 MMC_TIMING_MMC_HS200);

	host->tuning = true;
	qua_set_phase(host, 0, 0);

	/* Stage 1: TX phase sweep (command/response CRC pass). */
	for (i = 0; i < QUA_NR_PHASES; i++) {
		qua_set_phase(host, i, -1);
		cmd_err = 0;
		mmc_send_tuning(mmc, opcode, &cmd_err);
		if (!cmd_err)
			tx_win |= BIT(i);
	}
	best_tx = qua_find_best_phase(tx_win, &tx_start, &tx_len);
	if (best_tx < 0)
		goto fail;

	/* Stage 2: RX phase sweep (full CMD21 128-byte pattern match). */
	qua_set_phase(host, best_tx, -1);
	for (i = 0; i < QUA_NR_PHASES; i++) {
		qua_set_phase(host, -1, i);
		if (!mmc_send_tuning(mmc, opcode, NULL))
			rx_win |= BIT(i);
	}
	best_rx = qua_find_best_phase(rx_win, &rx_start, &rx_len);
	if (best_rx < 0)
		goto fail;

	/* Stage 3: TX refinement sweep over stage-1 passing phases. */
	qua_set_phase(host, -1, best_rx);
	for (i = 0; i < QUA_NR_PHASES; i++) {
		if (!(tx_win & BIT(i)))
			continue;
		qua_set_phase(host, i, -1);
		if (!mmc_send_tuning(mmc, opcode, NULL))
			tx2_win |= BIT(i);
	}
	best_tx2 = qua_find_best_phase(tx2_win, &tx2_start, &tx2_len);
	if (best_tx2 >= 0) {
		final_tx = best_tx2;
		tx_start = tx2_start;
		tx_len = tx2_len;
	} else {
		final_tx = best_tx;
	}

	/* Stage 4: Apply final phases and verify 3 consecutive CMD21 reads. */
	qua_set_phase(host, final_tx, best_rx);
	for (i = 0; i < 3; i++) {
		err = mmc_send_tuning(mmc, opcode, NULL);
		if (err)
			goto fail;
	}

	host->tuning = false;
	host->hs200_tuned = true;
	host->last_tx_win = tx_win;
	host->last_tx2_win = tx2_win;
	host->last_rx_win = rx_win;
	host->last_tx_start = tx_start;
	host->last_tx_len = tx_len;
	host->last_rx_start = rx_start;
	host->last_rx_len = rx_len;

	dev_info(host->dev,
		 "HS200 %s OK: TX win=%#010x ref=%#010x (start=%u len=%u -> %d), RX win=%#010x (start=%u len=%u -> %d), PLL1=%#08x PLL3=%#08x CKGEN=%#08x CLKDIV=%#x\n",
		 is_retune ? "retune" : "tuning",
		 tx_win, tx2_win, tx_start, tx_len, final_tx,
		 rx_win, rx_start, rx_len, best_rx,
		 qua_crt_readl(host, QUA_CRT_PLL_EMMC1),
		 qua_crt_readl(host, QUA_CRT_PLL_EMMC3),
		 qua_readl(host, QUA_CKGEN_CTL),
		 qua_readl(host, QUA_CLKDIV));

	if (tx_len < 3 || rx_len < 3)
		dev_warn(host->dev,
			 "HS200 tuning narrow eye warning: tx_len=%u rx_len=%u\n",
			 tx_len, rx_len);
	return 0;

fail:
	host->tuning = false;
	dev_err(host->dev,
		"HS200 %s failed: TX win=%#010x ref=%#010x RX win=%#010x err=%d PLL1=%#08x PLL3=%#08x CKGEN=%#08x\n",
		is_retune ? "retune" : "tuning",
		tx_win, tx2_win, rx_win, err,
		qua_crt_readl(host, QUA_CRT_PLL_EMMC1),
		qua_crt_readl(host, QUA_CRT_PLL_EMMC3),
		qua_readl(host, QUA_CKGEN_CTL));

	if (is_retune && prev_valid) {
		dev_warn(host->dev,
			 "restoring previous HS200 phases TX=%u RX=%u after retune failure\n",
			 prev_tx, prev_rx);
		qua_soft_reset(host);
		qua_set_phase(host, prev_tx, prev_rx);
		return -EIO;
	}

	/*
	 * Safe fallback to High Speed on initial bring-up failure: drop HS200
	 * capability and cap f_max to 52 MHz so the MMC core's next probe pass
	 * from f_min (300 kHz) brings the card up cleanly in High Speed mode.
	 */
	dev_warn(host->dev,
		 "disabling HS200 capability and falling back to High Speed\n");
	mmc->caps2 &= ~MMC_CAP2_HS200;
	mmc->f_max = min(mmc->f_max, 52000000U);
	host->hs200_tuned = false;
	qua_set_phase(host, 0, 0);
	qua_set_pll(host, QUA_PLL_CODE_100M);
	qua_set_pad_driving(host, &host->drv_s0);
	qua_hw_init(host);
	return -EIO;
}

static int qua_get_cd(struct mmc_host *mmc)
{
	return 1;
}

static int qua_get_ro(struct mmc_host *mmc)
{
	return 0;
}

static int qua_card_busy(struct mmc_host *mmc)
{
	struct qua_rtkemmc *host = mmc_priv(mmc);

	return !!(qua_readl(host, QUA_STATUS) & QUA_STATUS_BUSY);
}

static const struct mmc_host_ops qua_mmc_ops = {
	.request = qua_request,
	.set_ios = qua_set_ios,
	.start_signal_voltage_switch = qua_start_signal_voltage_switch,
	.execute_tuning = qua_execute_tuning,
	.get_cd = qua_get_cd,
	.get_ro = qua_get_ro,
	.card_busy = qua_card_busy,
};

#ifdef CONFIG_DEBUG_FS
static int qua_debugfs_status_show(struct seq_file *s, void *unused)
{
	struct qua_rtkemmc *host = s->private;
	struct mmc_host *mmc = host->mmc;

	seq_printf(s, "chip_rev:        %#010x (A01+: %s)\n",
		   host->chip_rev, host->is_a01_plus ? "yes" : "no");
	seq_printf(s, "dw_verid:        %#010x\n", qua_readl(host, QUA_VERID));
	seq_printf(s, "caps:            %#010x\n", mmc->caps);
	seq_printf(s, "caps2:           %#010x (HS200_1_8V: %s)\n",
		   mmc->caps2,
		   (mmc->caps2 & MMC_CAP2_HS200_1_8V_SDR) ? "yes" : "no");
	seq_printf(s, "f_min/f_max:     %u / %u Hz\n", mmc->f_min, mmc->f_max);
	seq_printf(s, "timing:          %s\n", qua_timing_name(host->timing));
	seq_printf(s, "bus_width:       %u-bit\n",
		   qua_bus_width_bits(host->bus_width));
	seq_printf(s, "signal_voltage:  %s\n",
		   qua_voltage_name(host->signal_voltage));
	seq_printf(s, "req_clock:       %u Hz\n", host->req_clock);
	seq_printf(s, "actual_clock:    %u Hz\n", host->clock);
	seq_printf(s, "pll_code:        %#x (nom=%u Hz, calc=%u Hz)\n",
		   host->pll_code, host->pll_nom_hz, host->pll_calc_hz);
	seq_printf(s, "clkdiv:          %u (%s)\n",
		   host->clkdiv, host->clkdiv ? "divided" : "bypass");
	seq_printf(s, "PLL_EMMC1..4:    %#010x %#010x %#010x %#010x\n",
		   qua_crt_readl(host, QUA_CRT_PLL_EMMC1),
		   qua_crt_readl(host, QUA_CRT_PLL_EMMC2),
		   qua_crt_readl(host, QUA_CRT_PLL_EMMC3),
		   qua_crt_readl(host, QUA_CRT_PLL_EMMC4));
	seq_printf(s, "EMMC_CKGEN_CTL:  %#010x\n",
		   qua_readl(host, QUA_CKGEN_CTL));
	seq_printf(s, "EMMC_CLKENA:     %#010x\n", qua_readl(host, QUA_CLKENA));
	seq_printf(s, "EMMC_CLKDIV:     %#010x\n", qua_readl(host, QUA_CLKDIV));
	seq_printf(s, "EMMC_CTYPE:      %#010x\n", qua_readl(host, QUA_CTYPE));
	seq_printf(s, "EMMC_UHSREG:     %#010x\n", qua_readl(host, QUA_UHSREG));
	seq_printf(s, "EMMC_PAD_CTL:    %#010x\n", qua_readl(host, QUA_PAD_CTL));
	seq_printf(s, "EMMC_PDRIVE1..4: %#010x %#010x %#010x %#010x\n",
		   qua_readl(host, QUA_PDRIVE_NF1),
		   qua_readl(host, QUA_PDRIVE_NF2),
		   qua_readl(host, QUA_PDRIVE_NF3),
		   qua_readl(host, QUA_PDRIVE_NF4));
	seq_printf(s, "boot_phases:     TX=%u RX=%u\n",
		   host->boot_tx_phase, host->boot_rx_phase);
	seq_printf(s, "active_phases:   TX=%u RX=%u (hs200_tuned=%s)\n",
		   host->tx_phase, host->rx_phase,
		   host->hs200_tuned ? "yes" : "no");
	seq_printf(s, "tx_window:       %#010x (ref=%#010x start=%u len=%u)\n",
		   host->last_tx_win, host->last_tx2_win,
		   host->last_tx_start, host->last_tx_len);
	seq_printf(s, "rx_window:       %#010x (start=%u len=%u)\n",
		   host->last_rx_win, host->last_rx_start, host->last_rx_len);
	seq_printf(s, "errors:          crc=%lu timeout=%lu dma=%lu clk_fail=%lu\n",
		   host->crc_errs, host->timeout_errs,
		   host->dma_errs, host->clk_fail_errs);
	seq_printf(s, "recovery:        retunes=%lu soft_resets=%lu crt_resets=%lu\n",
		   host->retune_count, host->soft_resets, host->crt_resets);
	return 0;
}
DEFINE_SHOW_ATTRIBUTE(qua_debugfs_status);

static void qua_debugfs_init(struct qua_rtkemmc *host)
{
	host->debugfs_dir = debugfs_create_dir(dev_name(host->dev), NULL);
	if (IS_ERR_OR_NULL(host->debugfs_dir)) {
		host->debugfs_dir = NULL;
		return;
	}
	debugfs_create_file("status", 0444, host->debugfs_dir, host,
			    &qua_debugfs_status_fops);
}

static void qua_debugfs_remove(struct qua_rtkemmc *host)
{
	debugfs_remove_recursive(host->debugfs_dir);
	host->debugfs_dir = NULL;
}
#else
static inline void qua_debugfs_init(struct qua_rtkemmc *host) {}
static inline void qua_debugfs_remove(struct qua_rtkemmc *host) {}
#endif

static void qua_parse_pad_drive(struct device_node *np, const char *prop,
				struct qua_pad_drive *drv,
				u8 def_clk, u8 def_cmd, u8 def_data, u8 def_ds)
{
	u32 arr[5];

	drv->enabled = true;
	drv->clk = def_clk;
	drv->cmd = def_cmd;
	drv->data = def_data;
	drv->ds = def_ds;

	if (!of_property_read_u32_array(np, prop, arr, 5)) {
		drv->enabled = arr[0] != 0;
		if (drv->enabled) {
			drv->clk = arr[1] & 0xff;
			drv->cmd = arr[2] & 0xff;
			drv->data = arr[3] & 0xff;
			drv->ds = arr[4] & 0xff;
		}
	}
}

static u32 qua_read_chip_rev(struct qua_rtkemmc *host)
{
	void __iomem *rev_reg;
	unsigned long flags;
	u32 rev = QUA_CHIP_REV_A01;

	rev_reg = ioremap(QUA_SB2_CHIP_REV_PHYS, 4);
	if (!rev_reg)
		return rev;

	rtd129x_rbus_guard_lock(&flags);
	rev = readl(rev_reg);
	rtd129x_rbus_guard_unlock(flags);
	iounmap(rev_reg);
	return rev;
}

static int qua_rtkemmc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct qua_rtkemmc *host;
	struct mmc_host *mmc;
	struct resource *res;
	u32 phase_arr[2];
	u32 pll1;
	bool hs200_enabled;
	int ret;

	mmc = mmc_alloc_host(sizeof(*host), dev);
	if (!mmc)
		return -ENOMEM;
	host = mmc_priv(mmc);
	host->dev = dev;
	host->mmc = mmc;
	host->pll_code = ~0U;
	host->clock = ~0U;
	host->req_clock = ~0U;

	host->regs = devm_platform_ioremap_resource(pdev, 0);
	if (IS_ERR(host->regs)) {
		ret = PTR_ERR(host->regs);
		goto free_host;
	}
	/* CRT, SB2 and MISC are shared with clock/reset/GPIO providers. */
	res = platform_get_resource(pdev, IORESOURCE_MEM, 1);
	host->crt = res ? devm_ioremap(dev, res->start, resource_size(res)) : NULL;
	res = platform_get_resource(pdev, IORESOURCE_MEM, 2);
	host->sb2 = res ? devm_ioremap(dev, res->start, resource_size(res)) : NULL;
	res = platform_get_resource(pdev, IORESOURCE_MEM, 3);
	host->misc = res ? devm_ioremap(dev, res->start, resource_size(res)) : NULL;
	if (!host->crt || !host->sb2 || !host->misc) {
		ret = -ENOMEM;
		goto free_host;
	}

	host->biu_clk = devm_clk_get(dev, "biu");
	host->ciu_clk = devm_clk_get(dev, "ciu");
	if (IS_ERR(host->biu_clk)) {
		ret = PTR_ERR(host->biu_clk);
		goto free_host;
	}
	if (IS_ERR(host->ciu_clk)) {
		ret = PTR_ERR(host->ciu_clk);
		goto free_host;
	}
	ret = clk_prepare_enable(host->biu_clk);
	if (ret)
		goto free_host;
	ret = clk_prepare_enable(host->ciu_clk);
	if (ret)
		goto disable_biu;

	ret = dma_set_mask_and_coherent(dev, DMA_BIT_MASK(30));
	if (ret)
		goto disable_ciu;
	host->bounce = dma_alloc_coherent(dev, QUA_BOUNCE_SIZE,
					  &host->bounce_dma, GFP_KERNEL);
	host->descs = dma_alloc_coherent(dev,
					 QUA_DESC_ALLOC * sizeof(*host->descs),
					 &host->desc_dma, GFP_KERNEL);
	if (!host->bounce || !host->descs || upper_32_bits(host->bounce_dma) ||
	    upper_32_bits(host->desc_dma)) {
		ret = -ENOMEM;
		goto free_dma;
	}

	host->wq = alloc_ordered_workqueue("qua-rtkemmc", WQ_MEM_RECLAIM);
	if (!host->wq) {
		ret = -ENOMEM;
		goto free_dma;
	}
	INIT_WORK(&host->request_work, qua_request_work);

	host->chip_rev = qua_read_chip_rev(host);
	host->is_a01_plus = host->chip_rev >= QUA_CHIP_REV_A01;

	/* Parse Qua Station BSP DT properties. */
	qua_parse_pad_drive(np, "pddrive_nf_s0", &host->drv_s0,
			    0x77, 0x77, 0x77, 0x33);
	qua_parse_pad_drive(np, "pddrive_nf_s2", &host->drv_s2,
			    0xbb, 0xbb, 0xbb, 0x33);
	if (!of_property_read_u32_array(np, "phase_tuning", phase_arr, 2)) {
		host->dt_tx_tuning = phase_arr[0] != 0;
		host->dt_rx_tuning = phase_arr[1] != 0;
	}
	of_property_read_u32(np, "speed-step", &host->speed_step);

	mmc->ops = &qua_mmc_ops;
	mmc->f_min = 300000;
	mmc->f_max = 25000000;
	mmc->ocr_avail = MMC_VDD_30_31 | MMC_VDD_31_32 |
			 MMC_VDD_32_33 | MMC_VDD_33_34 | MMC_VDD_165_195;
	mmc->caps = MMC_CAP_NONREMOVABLE | MMC_CAP_4_BIT_DATA |
		    MMC_CAP_8_BIT_DATA | MMC_CAP_MMC_HIGHSPEED;
	mmc->max_segs = 128;
	mmc->max_blk_size = 512;
	mmc->max_blk_count = QUA_BOUNCE_SIZE / 512;
	mmc->max_seg_size = QUA_BOUNCE_SIZE;
	mmc->max_req_size = QUA_BOUNCE_SIZE;

	ret = mmc_regulator_get_supply(mmc);
	if (ret)
		goto destroy_wq;

	ret = mmc_of_parse(mmc);
	if (ret)
		goto destroy_wq;

	/* Never advertise HS400 in this driver. */
	mmc->caps2 &= ~(MMC_CAP2_HS400 | MMC_CAP2_HS400_ES |
			MMC_CAP2_HS200_1_2V_SDR);

	/* Apply runtime hs200 module parameter override if explicitly set. */
	if (qua_hs200 == 1) {
		mmc->caps2 |= MMC_CAP2_HS200_1_8V_SDR;
		if (mmc->f_max < QUA_PLL_NOM_200M)
			mmc->f_max = QUA_PLL_NOM_200M;
	} else if (qua_hs200 == 0) {
		mmc->caps2 &= ~MMC_CAP2_HS200;
	}

	if (qua_max_freq)
		mmc->f_max = qua_max_freq;

	hs200_enabled = !!(mmc->caps2 & MMC_CAP2_HS200_1_8V_SDR);
	if (hs200_enabled)
		mmc->f_max = min(mmc->f_max, QUA_PLL_NOM_200M);
	else
		mmc->f_max = min(mmc->f_max, 52000000U);

	/* Capture bootloader-configured PLL phases before resetting to 0. */
	pll1 = qua_crt_readl(host, QUA_CRT_PLL_EMMC1);
	host->boot_tx_phase = FIELD_GET(QUA_PLL1_TX_PHASE, pll1);
	host->boot_rx_phase = FIELD_GET(QUA_PLL1_RX_PHASE, pll1);

	/* Initialize PLL to 80 MHz with phase (0, 0) before card probe. */
	host->tx_phase = 0;
	host->rx_phase = 0;
	qua_set_pll(host, QUA_PLL_CODE_80M);
	qua_set_phase(host, 0, 0);
	qua_hw_init(host);

	platform_set_drvdata(pdev, mmc);
	ret = mmc_add_host(mmc);
	if (ret)
		goto destroy_wq;

	qua_debugfs_init(host);

	dev_info(dev,
		 "RTD1295 native eMMC (DW %04x, rev %#x): 512 KiB DMA bounce, hs200=%s (param=%d), f_max=%u Hz, boot phases TX=%u RX=%u, s0=%02x/%02x/%02x/%02x s2=%02x/%02x/%02x/%02x\n",
		 qua_readl(host, QUA_VERID) & 0xffff, host->chip_rev,
		 hs200_enabled ? "enabled" : "disabled", qua_hs200,
		 mmc->f_max, host->boot_tx_phase, host->boot_rx_phase,
		 host->drv_s0.clk, host->drv_s0.cmd,
		 host->drv_s0.data, host->drv_s0.ds,
		 host->drv_s2.clk, host->drv_s2.cmd,
		 host->drv_s2.data, host->drv_s2.ds);
	return 0;

destroy_wq:
	destroy_workqueue(host->wq);
free_dma:
	if (host->descs)
		dma_free_coherent(dev, QUA_DESC_ALLOC * sizeof(*host->descs),
				  host->descs, host->desc_dma);
	if (host->bounce)
		dma_free_coherent(dev, QUA_BOUNCE_SIZE, host->bounce,
				  host->bounce_dma);
disable_ciu:
	clk_disable_unprepare(host->ciu_clk);
disable_biu:
	clk_disable_unprepare(host->biu_clk);
free_host:
	mmc_free_host(mmc);
	return ret;
}

static void qua_rtkemmc_remove(struct platform_device *pdev)
{
	struct mmc_host *mmc = platform_get_drvdata(pdev);
	struct qua_rtkemmc *host = mmc_priv(mmc);

	qua_debugfs_remove(host);
	mmc_remove_host(mmc);
	destroy_workqueue(host->wq);
	dma_free_coherent(host->dev, QUA_DESC_ALLOC * sizeof(*host->descs),
			  host->descs, host->desc_dma);
	dma_free_coherent(host->dev, QUA_BOUNCE_SIZE, host->bounce,
			  host->bounce_dma);
	clk_disable_unprepare(host->ciu_clk);
	clk_disable_unprepare(host->biu_clk);
	mmc_free_host(mmc);
}

static const struct of_device_id qua_rtkemmc_of_match[] = {
	{ .compatible = "kddi,quastation-rtkemmc" },
	{ }
};
MODULE_DEVICE_TABLE(of, qua_rtkemmc_of_match);

#ifdef QUA_LIVE_DRIVER
#define QUA_DRIVER_NAME "qua-rtkemmc-live"
#else
#define QUA_DRIVER_NAME "qua-rtkemmc"
#endif

static struct platform_driver qua_rtkemmc_driver = {
	.probe = qua_rtkemmc_probe,
	.remove = qua_rtkemmc_remove,
	.driver = {
		.name = QUA_DRIVER_NAME,
		.of_match_table = qua_rtkemmc_of_match,
	},
};
module_platform_driver(qua_rtkemmc_driver);

MODULE_DESCRIPTION("KDDI Qua Station RTD1295 native eMMC host");
MODULE_LICENSE("GPL");
