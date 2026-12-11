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
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/reset.h>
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
#define QUA_HCON		0x070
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
#define QUA_CRT_GROUP1_CK_SEL	0x018
#define  QUA_GROUP1_SCLK_SEL	BIT(0) /* bit 1 is voclk_sel; never clobber */
#define QUA_CRT_PLL_EMMC1	0x1f0
#define  QUA_PLL1_BIAS_EN	BIT(0)
#define  QUA_PLL1_PHRT0		BIT(1)
#define  QUA_PLL1_TX_PHASE	GENMASK(7, 3)
#define  QUA_PLL1_RX_PHASE	GENMASK(12, 8)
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
#define QUA_SDR_SAFE_FREQ	25000000U

#define QUA_NR_PHASES		32
#define QUA_TUNING_TIMEOUT_MS	50
#define QUA_NORMAL_TIMEOUT_MS	3000
#define QUA_MAX_BUSY_TIMEOUT_MS	30000U

/* DW-MSHC CTRL bits */
#define QUA_CTRL_RESET		BIT(0)
#define QUA_CTRL_FIFO_RESET	BIT(1)
#define QUA_CTRL_DMA_RESET	BIT(2)
#define QUA_CTRL_RESETS		(QUA_CTRL_RESET | QUA_CTRL_FIFO_RESET | \
				 QUA_CTRL_DMA_RESET)
#define QUA_CTRL_INT_ENABLE	BIT(4)
#define QUA_CTRL_USE_IDMAC	BIT(25)

/* DW-MSHC CLKENA / CTYPE / UHSREG / BMOD / IDSTS / CARD_THR_CTL bits */
#define QUA_CLKENA_CCLK_EN	BIT(0)
#define QUA_CLKENA_CCLK_LP	BIT(16)
#define QUA_CTYPE_4BIT		BIT(0)
#define QUA_CTYPE_8BIT		BIT(16)
#define QUA_UHS_18V		BIT(0)
#define QUA_BMOD_SWR		BIT(0)
#define QUA_BMOD_DE		BIT(7)
/* Only FBE is fatal; DU (BIT(4)) is expected on our non-OWN sentinel. */
#define QUA_IDSTS_FBE		BIT(2)
#define QUA_CARD_RD_THR_EN	BIT(0)
#define QUA_CARD_THR_VAL(bytes)	(((u32)(bytes) << 16) | QUA_CARD_RD_THR_EN)
#define QUA_CARD_THR_512	QUA_CARD_THR_VAL(512)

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

/* Host fault isolation flags */
#define QUA_FAULT_DMA_STUCK	BIT(0) /* DMA/FIFO reset failed; bounce/descs unsafe */
#define QUA_FAULT_TUNING_LOST	BIT(1) /* Runtime retune + prev verify failed */
#define QUA_FAULT_CLK_FAILED	BIT(2) /* PLL/clock switch failed */
#define QUA_FAULT_CRT_FAILED	BIT(3) /* CRT reset failed to restore clocks/HW */

/*
 * Runtime HS200 control:
 *   -1 (default): follow Device Tree (mmc-hs200-1_8v and max-frequency)
 *    0: force-disable HS200 (safe 25 MHz SDR fallback even with HS200 DTB)
 *    1: force-enable 1.8V HS200 up to 200 MHz (experimental override on stock DTB)
 */
static int qua_hs200 = -1;
module_param_named(hs200, qua_hs200, int, 0444);
MODULE_PARM_DESC(hs200, "HS200 control: -1=follow DT (default), 0=force off (25MHz SDR), 1=force on");

static unsigned int qua_max_freq;
module_param_named(max_freq, qua_max_freq, uint, 0444);
MODULE_PARM_DESC(max_freq, "Optional max eMMC clock override in Hz (0=follow DT/hs200)");

static unsigned int qua_min_tuning_window = 1;
module_param_named(min_tuning_window, qua_min_tuning_window, uint, 0444);
MODULE_PARM_DESC(min_tuning_window, "Minimum passing TX/RX phase window taps required for HS200 (default 1, warns <3)");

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
	struct reset_control *rstc;
	struct mutex state_lock; /* serializes clk gating, CRT reset & debugfs */
	struct workqueue_struct *wq;
	struct work_struct request_work;
	struct mmc_request *mrq;
	struct qua_desc *descs;
	dma_addr_t desc_dma;
	void *bounce;
	dma_addr_t bounce_dma;

	u32 chip_rev;
	bool chip_rev_valid;
	bool is_a01_plus;
	bool biu_enabled;
	bool ciu_enabled;
	bool dma_needs_restart;
	u32 fault_flags;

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
	int speed_step;		/* -1: absent; 0 sdr50, 1 ddr50, 2 hs200, 3 hs400 */
	bool dt_tx_tuning;	/* phase_tuning arg0: sweep TX (else inherit) */
	bool dt_rx_tuning;	/* phase_tuning arg1: sweep RX (else inherit) */
	/*
	 * Native PLL / pad-drive / phase management. Only enabled when HS200
	 * is advertised; otherwise the driver keeps the pre-HS200 behaviour
	 * (ciu_clk divider only, bootloader PLL/phases/pads untouched).
	 */
	bool native_clk;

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
	u8 last_rx_win_tx;	/* TX phase at which last_rx_win was measured */
	bool last_tuning_inherited;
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
	unsigned long dma_restarts;
	unsigned long fault_rejects;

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

/* Atomic read-modify-write on a shared CRT register under a single RBUS guard. */
static void qua_crt_update_bits(struct qua_rtkemmc *host, u32 reg,
				u32 mask, u32 val)
{
	unsigned long flags;
	u32 cur;

	rtd129x_rbus_guard_lock(&flags);
	cur = readl(host->crt + reg);
	cur = (cur & ~mask) | (val & mask);
	dmb(sy);
	writel_relaxed(0, host->sb2 + QUA_SB2_SYNC);
	dmb(sy);
	writel(cur, host->crt + reg);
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
	int ret, bmod_ret;

	if (!host->biu_enabled || !host->ciu_enabled)
		return -EIO;

	host->soft_resets++;
	host->dma_needs_restart = true;

	/* Halt IDMAC before asserting controller/FIFO/DMA resets. */
	qua_writel(host, 0, QUA_BMOD);
	ret = qua_ctrl_reset(host, QUA_CTRL_RESETS);
	qua_writel(host, QUA_BMOD_SWR, QUA_BMOD);
	bmod_ret = qua_wait_bits(host, QUA_BMOD, QUA_BMOD_SWR, 0, 100);
	if (ret || bmod_ret) {
		host->dma_errs++;
		host->fault_flags |= QUA_FAULT_DMA_STUCK;
		dev_err(host->dev,
			"soft reset failed: ctrl_ret=%d bmod_ret=%d CTRL=%#x BMOD=%#x STATUS=%#x IDSTS=%#x\n",
			ret, bmod_ret, qua_readl(host, QUA_CTRL),
			qua_readl(host, QUA_BMOD), qua_readl(host, QUA_STATUS),
			qua_readl(host, QUA_IDSTS));
		/* Leave IDMAC disabled until CRT reset confirms DMA stopped. */
		qua_writel(host, 0, QUA_BMOD);
		return ret ? ret : bmod_ret;
	}

	qua_writel(host, QUA_CTRL_USE_IDMAC | QUA_CTRL_INT_ENABLE, QUA_CTRL);
	qua_writel(host, QUA_BMOD_DE, QUA_BMOD);
	qua_writel(host, 0, QUA_INTMASK);
	qua_writel(host, 0, QUA_IDINTEN);
	qua_writel(host, 0xffffffff, QUA_IDSTS);
	qua_writel(host, QUA_CARD_THR_512, QUA_CARD_THR_CTL);
	qua_prepare_irq_state(host);
	host->fault_flags &= ~QUA_FAULT_DMA_STUCK;
	return qua_update_clk_cmd(host, false);
}

static void qua_set_pad_driving(struct qua_rtkemmc *host,
				const struct qua_pad_drive *drv)
{
	u32 data_word, nf3;

	if (!host->biu_enabled)
		return;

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

	if ((tx < 0 && rx < 0) || !host->biu_enabled || !host->ciu_enabled)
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
 * Program RTD1295 eMMC PLL (SYS_PLL_EMMC3[25:16]). 1:1 port of 4.1.17 BSP
 * rtkemmc_set_freq(): wait !busy, gate clk_en_emmc_ip, PLL_EMMC4 &= 0x06
 * (drop SSC_RSTB, keep PLL_RSTB/POW as-is), [<A01: GROUP1_CK_SEL bit0=1],
 * PLL_EMMC3[31:16] = code, PLL_EMMC4 |= 0x01, [<A01: GROUP1_CK_SEL bit0=0],
 * [A01+: EMMC_DUMMY_SYS ^= BIT(30)], udelay(400), ungate.
 * PLL_EMMC1 (phases) and EMMC_CKGEN_CTL are intentionally not touched here.
 * Must be called from process context (uses mutex + clk_*).
 */
static int qua_set_pll(struct qua_rtkemmc *host, u32 pll_code)
{
	u32 val;
	int ret = 0;

	mutex_lock(&host->state_lock);

	if (!host->biu_enabled || !host->ciu_enabled) {
		host->clk_fail_errs++;
		host->fault_flags |= QUA_FAULT_CLK_FAILED;
		ret = -EIO;
		goto out_unlock;
	}

	if (host->pll_code == pll_code)
		goto out_unlock;

	if (qua_wait_bits(host, QUA_STATUS, QUA_STATUS_BUSY, 0, 500))
		dev_warn(host->dev,
			 "card busy before PLL switch to code %#x (STATUS=%#x)\n",
			 pll_code, qua_readl(host, QUA_STATUS));

	clk_disable_unprepare(host->ciu_clk);
	host->ciu_enabled = false;

	val = qua_crt_readl(host, QUA_CRT_PLL_EMMC4) &
	      (QUA_PLL4_SSC_PLL_POW | QUA_PLL4_SSC_PLL_RSTB);
	if (val != (QUA_PLL4_SSC_PLL_POW | QUA_PLL4_SSC_PLL_RSTB))
		dev_warn(host->dev,
			 "PLL_EMMC4 POW/PLL_RSTB not both set (%#x); BSP leaves them untouched\n",
			 val);
	qua_crt_writel(host, val, QUA_CRT_PLL_EMMC4);

	if (!host->is_a01_plus)
		qua_crt_update_bits(host, QUA_CRT_GROUP1_CK_SEL,
				    QUA_GROUP1_SCLK_SEL, QUA_GROUP1_SCLK_SEL);

	val = qua_crt_readl(host, QUA_CRT_PLL_EMMC3);
	val = (val & 0xffffU) | (pll_code << 16);
	qua_crt_writel(host, val, QUA_CRT_PLL_EMMC3);

	val = qua_crt_readl(host, QUA_CRT_PLL_EMMC4) | QUA_PLL4_SSC_RSTB;
	qua_crt_writel(host, val, QUA_CRT_PLL_EMMC4);

	if (!host->is_a01_plus)
		qua_crt_update_bits(host, QUA_CRT_GROUP1_CK_SEL,
				    QUA_GROUP1_SCLK_SEL, 0);

	/* RTD1295 A01+ ECO: toggle EMMC_DUMMY_SYS[30] whenever N/F changes. */
	if (host->is_a01_plus) {
		val = qua_readl(host, QUA_DUMMY_SYS) ^ QUA_DUMMY_PLL_TOGGLE;
		qua_writel(host, val, QUA_DUMMY_SYS);
	}

	udelay(400);

	ret = clk_prepare_enable(host->ciu_clk);
	if (ret) {
		host->clk_fail_errs++;
		host->pll_code = ~0U;
		host->clock = ~0U;
		host->req_clock = ~0U;
		host->mmc->actual_clock = 0;
		host->fault_flags |= QUA_FAULT_CLK_FAILED;
		dev_err(host->dev,
			"failed to re-enable ciu_clk after PLL switch: %d\n",
			ret);
		goto out_unlock;
	}
	host->ciu_enabled = true;
	qua_sb2_sync(host);

	host->pll_code = pll_code;
	host->pll_nom_hz = qua_pll_nom_rate(pll_code);
	host->pll_calc_hz = qua_pll_calc_rate(pll_code);
	host->clock = ~0U;
	host->req_clock = ~0U;

out_unlock:
	mutex_unlock(&host->state_lock);
	return ret;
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

	/* Zero only the active descriptor entries plus the sentinel (P2-4). */
	memset(host->descs, 0, (count + 1) * sizeof(*host->descs));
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

/*
 * Halt and reset the DW-MSHC IDMAC before overwriting bounce/descriptors.
 * Leaves BMOD_DE cleared; caller enables IDMAC only after descriptors are
 * published and DBADDR is written. On timeout, sets QUA_FAULT_DMA_STUCK so
 * subsequent DMA transfers cannot reuse memory while DMA may still be active.
 */
static int qua_halt_reset_idmac(struct qua_rtkemmc *host)
{
	int ret;

	qua_writel(host, 0, QUA_BMOD);
	ret = qua_ctrl_reset(host, QUA_CTRL_DMA_RESET);
	if (ret) {
		host->dma_errs++;
		host->fault_flags |= QUA_FAULT_DMA_STUCK;
		dev_err(host->dev,
			"IDMAC DMA_RESET timeout (CTRL=%#x BMOD=%#x IDSTS=%#x)\n",
			qua_readl(host, QUA_CTRL), qua_readl(host, QUA_BMOD),
			qua_readl(host, QUA_IDSTS));
		return ret;
	}

	qua_writel(host, QUA_BMOD_SWR, QUA_BMOD);
	ret = qua_wait_bits(host, QUA_BMOD, QUA_BMOD_SWR, 0, 100);
	if (ret) {
		host->dma_errs++;
		host->fault_flags |= QUA_FAULT_DMA_STUCK;
		qua_writel(host, 0, QUA_BMOD);
		dev_err(host->dev,
			"IDMAC BMOD_SWR timeout (CTRL=%#x BMOD=%#x IDSTS=%#x)\n",
			qua_readl(host, QUA_CTRL), qua_readl(host, QUA_BMOD),
			qua_readl(host, QUA_IDSTS));
		return ret;
	}

	qua_writel(host, 0xffffffff, QUA_IDSTS);
	host->dma_restarts++;
	return 0;
}

/*
 * Read a short (< 512 byte, e.g. 128-byte HS200 CMD21 tuning block) transfer
 * directly from the DesignWare 64-bit FIFO using paired 32-bit RBUS reads
 * (low word at QUA_DATA, high word at QUA_DATA + 4).
 *
 * RTD1295 IDMAC targets 512-byte blocks; short CMD21 transfers use PIO so
 * normal DMA descriptor chains stay strictly 512-byte aligned.
 */
static int qua_read_fifo_pio(struct qua_rtkemmc *host, struct mmc_data *data,
			     size_t bytes, u32 *out_fifo_cnt)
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

	if (out_fifo_cnt)
		*out_fifo_cnt = fifo_cnt;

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
			    size_t bytes, unsigned int xfer_timeout_ms,
			    unsigned int busy_timeout_ms, bool wait_busy,
			    u32 *out_rint, u32 *out_idsts)
{
	unsigned long timeout = jiffies + msecs_to_jiffies(xfer_timeout_ms);
	u32 rint = 0, idsts = 0, wrapper = 0, tcb = 0, tbb = 0;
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
				/*
				 * Check IDMAC Fatal Bus Error immediately;
				 * ignore DU (BIT(4)) because our non-OWN
				 * sentinel descriptor stops IDMAC with DU.
				 */
				idsts = qua_readl(host, QUA_IDSTS);
				if (idsts & QUA_IDSTS_FBE) {
					if (out_rint)
						*out_rint = rint;
					if (out_idsts)
						*out_idsts = idsts;
					host->dma_needs_restart = true;
					return -EIO;
				}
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
	if (out_idsts)
		*out_idsts = idsts;

	if (!complete)
		return -ETIMEDOUT;
	if (qua_wait_bits(host, QUA_CMD, QUA_CMD_START, 0,
			  host->tuning ? QUA_TUNING_TIMEOUT_MS : 1000))
		return -ETIMEDOUT;
	if (!host->tuning && wait_busy &&
	    qua_wait_bits(host, QUA_STATUS, QUA_STATUS_BUSY, 0,
			  busy_timeout_ms))
		return -ETIMEDOUT;

	if (data && !pio &&
	    (!dto || !acd || !dma_done || tcb != bytes || tbb != bytes))
		return -EIO;

	return 0;
}

static unsigned int qua_data_timeout_ms(const struct mmc_data *data,
					bool is_tuning)
{
	unsigned int ms;

	if (is_tuning) {
		ms = data && data->timeout_ns ?
		     (unsigned int)div_u64(data->timeout_ns, NSEC_PER_MSEC) :
		     QUA_TUNING_TIMEOUT_MS;
		return clamp_t(unsigned int, ms, QUA_TUNING_TIMEOUT_MS, 200);
	}

	if (!data || !data->timeout_ns)
		return QUA_NORMAL_TIMEOUT_MS;

	ms = (unsigned int)div_u64(data->timeout_ns, NSEC_PER_MSEC) + 1000;
	return clamp_t(unsigned int, ms, QUA_NORMAL_TIMEOUT_MS,
		       QUA_MAX_BUSY_TIMEOUT_MS);
}

static unsigned int qua_busy_timeout_ms(const struct mmc_command *cmd,
					const struct mmc_data *data)
{
	unsigned int ms;

	if (cmd->busy_timeout)
		return clamp_t(unsigned int, cmd->busy_timeout, 1000,
			       QUA_MAX_BUSY_TIMEOUT_MS);

	if (data && (data->flags & MMC_DATA_WRITE) && data->timeout_ns) {
		ms = (unsigned int)div_u64(data->timeout_ns, NSEC_PER_MSEC) + 1000;
		return clamp_t(unsigned int, ms, QUA_NORMAL_TIMEOUT_MS,
			       QUA_MAX_BUSY_TIMEOUT_MS);
	}

	return QUA_NORMAL_TIMEOUT_MS;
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
	bool is_tuning_cmd = host->tuning ||
			     cmd->opcode == MMC_SEND_TUNING_BLOCK_HS200;
	bool wait_busy = !is_tuning_cmd &&
			 ((cmd->flags & MMC_RSP_BUSY) ||
			  (data && (data->flags & MMC_DATA_WRITE)) ||
			  auto_stop || is_stop ||
			  cmd->opcode == MMC_STOP_TRANSMISSION);
	unsigned int xfer_timeout_ms = qua_data_timeout_ms(data, is_tuning_cmd);
	unsigned int busy_timeout_ms = qua_busy_timeout_ms(cmd, data);
	u32 rint = 0, idsts = 0, fifo_cnt = 0;
	int ret;

	cmd->error = 0;
	if (data) {
		data->error = 0;
		data->bytes_xfered = 0;
	}

	if (!host->biu_enabled || !host->ciu_enabled) {
		host->fault_rejects++;
		cmd->error = -EIO;
		if (data)
			data->error = -EIO;
		return -EIO;
	}

	if (data) {
		if (!bytes || bytes > QUA_BOUNCE_SIZE)
			return cmd->error = data->error = -EINVAL;

		if (pio) {
			if (!read || (bytes % 8) || bytes > 512)
				return cmd->error = data->error = -EINVAL;
		} else {
			if (bytes % 512)
				return cmd->error = data->error = -EINVAL;
			if (host->fault_flags & QUA_FAULT_DMA_STUCK) {
				host->fault_rejects++;
				return cmd->error = data->error = -EIO;
			}
			/*
			 * Halt/reset IDMAC BEFORE overwriting bounce/descs so
			 * a stuck prior DMA can never collide with new buffers.
			 */
			if (host->dma_needs_restart) {
				ret = qua_halt_reset_idmac(host);
				if (ret)
					return cmd->error = data->error = ret;
			}
			if (!read) {
				if (sg_copy_to_buffer(data->sg, data->sg_len,
						      host->bounce, bytes) != bytes)
					return cmd->error = data->error = -EFAULT;
			}
			ret = qua_build_descriptors(host, bytes);
			if (ret)
				return cmd->error = data->error = ret;
		}
	}

	qua_prepare_irq_state(host);
	qua_writel(host, 0, QUA_SWC_SEL);
	qua_writel(host, 0, QUA_CP);

	if (data) {
		if (pio) {
			host->dma_needs_restart = true;
			ret = qua_ctrl_reset(host, QUA_CTRL_FIFO_RESET);
			if (ret) {
				host->dma_errs++;
				dev_err(host->dev,
					"PIO FIFO reset timeout before CMD%u (CTRL=%#x STATUS=%#x)\n",
					cmd->opcode, qua_readl(host, QUA_CTRL),
					qua_readl(host, QUA_STATUS));
				return cmd->error = data->error = ret;
			}
			qua_writel(host,
				   qua_readl(host, QUA_CTRL) & ~QUA_CTRL_USE_IDMAC,
				   QUA_CTRL);
			/*
			 * Match DW-MSHC HS200 read threshold to actual short
			 * block size (128 B for 8-bit CMD21, 64 B for 4-bit).
			 */
			qua_writel(host, QUA_CARD_THR_VAL(data->blksz),
				   QUA_CARD_THR_CTL);
			qua_writel(host, data->blksz, QUA_BLKSIZ);
			qua_writel(host, bytes, QUA_BYTCNT);
		} else {
			qua_writel(host, QUA_CTRL_USE_IDMAC | QUA_CTRL_INT_ENABLE,
				   QUA_CTRL);
			qua_writel(host, 0xffffffff, QUA_IDSTS);
			qua_writel(host, host->desc_dma, QUA_DBADDR);
			qua_writel(host, QUA_BMOD_DE, QUA_BMOD);
			qua_writel(host, data->blksz, QUA_BLKSIZ);
			qua_writel(host, bytes, QUA_BYTCNT);
		}
	}

	qua_writel(host, cmd->arg, QUA_CMDARG);
	qua_writel(host, qua_command_flags(host, cmd, is_stop), QUA_CMD);

	ret = qua_wait_command(host, !!data, auto_stop, read, pio, bytes,
			       xfer_timeout_ms, busy_timeout_ms, wait_busy,
			       &rint, &idsts);
	if (ret) {
		if (pio) {
			qua_writel(host, QUA_CARD_THR_512, QUA_CARD_THR_CTL);
			qua_writel(host, QUA_CTRL_USE_IDMAC | QUA_CTRL_INT_ENABLE,
				   QUA_CTRL);
		} else if (data) {
			host->dma_needs_restart = true;
		}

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
				idsts ? idsts : qua_readl(host, QUA_IDSTS),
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
			ret = qua_read_fifo_pio(host, data, bytes, &fifo_cnt);
			qua_writel(host, QUA_CARD_THR_512, QUA_CARD_THR_CTL);
			qua_writel(host, QUA_CTRL_USE_IDMAC | QUA_CTRL_INT_ENABLE,
				   QUA_CTRL);
			dev_dbg(host->dev,
				"CMD%u PIO %s: bytes=%zu blksz=%u RINTSTS=%#x fifo_cnt=%u tx=%u rx=%u ret=%d\n",
				cmd->opcode, ret ? "err" : "ok", bytes,
				data->blksz, rint, fifo_cnt,
				host->tx_phase, host->rx_phase, ret);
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
					host->dma_needs_restart = true;
					data->error = -EFAULT;
					return data->error;
				}
			}
			qua_writel(host, QUA_WRAPPER_DMA_DONE, QUA_WRAPPER_ISR);
			host->dma_needs_restart = false;
		}
		data->bytes_xfered = bytes;
		if (auto_stop && data->stop)
			data->stop->resp[0] = qua_readl(host, QUA_RESP1);
	}
	qua_writel(host, qua_readl(host, QUA_RINTSTS), QUA_RINTSTS);
	return 0;
}

static int qua_hw_init(struct qua_rtkemmc *host)
{
	int ret;

	if (!host->biu_enabled || !host->ciu_enabled)
		return -EIO;

	host->dma_needs_restart = true;
	qua_writel(host, 0, QUA_DDR_REG);
	qua_writel(host, 0, QUA_DQS_CTRL1);
	if (host->native_clk) {
		qua_writel(host, QUA_CKGEN_NORMAL, QUA_CKGEN_CTL);
		qua_writel(host, 0, QUA_PAD_CTL); /* 1.8 V pad mode (tune3318 = 0) */
	}
	qua_writel(host, 0, QUA_BMOD);
	ret = qua_ctrl_reset(host, QUA_CTRL_RESETS);
	if (ret) {
		host->dma_errs++;
		host->fault_flags |= QUA_FAULT_DMA_STUCK;
		dev_err(host->dev, "hw_init CTRL reset timeout (CTRL=%#x)\n",
			qua_readl(host, QUA_CTRL));
		return ret;
	}
	qua_writel(host, QUA_BMOD_DE | QUA_BMOD_SWR, QUA_BMOD);
	ret = qua_wait_bits(host, QUA_BMOD, QUA_BMOD_SWR, 0, 100);
	if (ret) {
		host->dma_errs++;
		host->fault_flags |= QUA_FAULT_DMA_STUCK;
		qua_writel(host, 0, QUA_BMOD);
		dev_err(host->dev, "hw_init BMOD_SWR timeout (BMOD=%#x)\n",
			qua_readl(host, QUA_BMOD));
		return ret;
	}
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
	qua_writel(host, QUA_CARD_THR_512, QUA_CARD_THR_CTL);
	qua_prepare_irq_state(host);

	host->fault_flags &= ~QUA_FAULT_DMA_STUCK;
	/* Force next set_ios to reprogram CLKDIV/CLKENA/CTYPE. */
	host->clock = ~0U;
	host->req_clock = ~0U;
	return 0;
}

/*
 * Full CRT soft-reset recovery modeled on 4.1.17 BSP host_card_stop():
 * saves only eMMC-owned pad/pinmux registers (leaving SD-owned MUXPAD1 /
 * PFUNC_CR untouched), toggles RTD1295_RSTN_EMMC through the shared &reset2
 * provider (never raw SYS_SOFT_RESET2 RMW, which would race with PCIe/USB),
 * gates/ungates clocks (plus A01+ SYS_DUMMY[1] and EMMC_DUMMY_SYS[30] ECO),
 * restores eMMC pad state, and reinitializes the DW-MSHC core.
 */
static int qua_crt_reset(struct qua_rtkemmc *host)
{
	u32 muxpad0 = 0, pfunc_nf1 = 0, pdrive1 = 0, pdrive2 = 0;
	u32 pdrive3 = 0, pdrive4 = 0, ckgen = 0;
	bool regs_saved = false;
	u32 reg;
	int ret, biu_ret, ciu_ret;

	mutex_lock(&host->state_lock);

	host->crt_resets++;
	host->dma_needs_restart = true;
	dev_warn(host->dev, "performing CRT eMMC controller reset (#%lu)\n",
		 host->crt_resets);

	if (!host->rstc) {
		dev_warn(host->dev,
			 "no shared reset_control bound; skipping CRT toggle to avoid SYS_SOFT_RESET2 race\n");
		ret = qua_hw_init(host);
		if (ret)
			host->fault_flags |= QUA_FAULT_CRT_FAILED;
		else
			host->fault_flags &= ~QUA_FAULT_CRT_FAILED;
		goto out_unlock;
	}

	if (host->biu_enabled) {
		muxpad0 = qua_readl(host, QUA_MUXPAD0);
		pfunc_nf1 = qua_readl(host, QUA_PFUNC_NF1);
		pdrive1 = qua_readl(host, QUA_PDRIVE_NF1);
		pdrive2 = qua_readl(host, QUA_PDRIVE_NF2);
		pdrive3 = qua_readl(host, QUA_PDRIVE_NF3);
		pdrive4 = qua_readl(host, QUA_PDRIVE_NF4);
		ckgen = qua_readl(host, QUA_CKGEN_CTL);
		regs_saved = true;
	}

	qua_sb2_sync(host);
	ret = reset_control_assert(host->rstc);
	if (ret) {
		host->fault_flags |= QUA_FAULT_CRT_FAILED;
		dev_err(host->dev, "reset_control_assert failed: %d\n", ret);
		goto out_unlock;
	}
	qua_sb2_sync(host);

	if (host->biu_enabled) {
		clk_disable_unprepare(host->biu_clk);
		host->biu_enabled = false;
	}
	if (host->ciu_enabled) {
		clk_disable_unprepare(host->ciu_clk);
		host->ciu_enabled = false;
	}

	if (host->is_a01_plus)
		qua_crt_update_bits(host, QUA_CRT_SYS_DUMMY,
				    QUA_SYS_DUMMY_MAIN2, 0);

	udelay(50);

	ret = reset_control_deassert(host->rstc);
	qua_sb2_sync(host);

	biu_ret = clk_prepare_enable(host->biu_clk);
	if (!biu_ret)
		host->biu_enabled = true;
	else
		dev_err(host->dev,
			"biu_clk enable failed during CRT reset: %d\n", biu_ret);

	ciu_ret = clk_prepare_enable(host->ciu_clk);
	if (!ciu_ret)
		host->ciu_enabled = true;
	else
		dev_err(host->dev,
			"ciu_clk enable failed during CRT reset: %d\n", ciu_ret);

	if (ret || biu_ret || ciu_ret) {
		host->clk_fail_errs++;
		host->clock = ~0U;
		host->req_clock = ~0U;
		host->mmc->actual_clock = 0;
		host->fault_flags |= QUA_FAULT_CRT_FAILED | QUA_FAULT_CLK_FAILED;
		if (!ret)
			ret = biu_ret ? biu_ret : ciu_ret;
		goto out_unlock;
	}

	if (host->is_a01_plus) {
		qua_crt_update_bits(host, QUA_CRT_SYS_DUMMY,
				    QUA_SYS_DUMMY_MAIN2, QUA_SYS_DUMMY_MAIN2);

		reg = qua_readl(host, QUA_DUMMY_SYS) ^ QUA_DUMMY_PLL_TOGGLE;
		qua_writel(host, reg, QUA_DUMMY_SYS);
		udelay(200);
	}

	if (regs_saved) {
		qua_writel(host, muxpad0, QUA_MUXPAD0);
		qua_writel(host, pfunc_nf1, QUA_PFUNC_NF1);
		qua_writel(host, pdrive1, QUA_PDRIVE_NF1);
		qua_writel(host, pdrive2, QUA_PDRIVE_NF2);
		qua_writel(host, pdrive3, QUA_PDRIVE_NF3);
		qua_writel(host, pdrive4, QUA_PDRIVE_NF4);
		qua_writel(host, ckgen, QUA_CKGEN_CTL);
	}

	ret = qua_hw_init(host);
	host->drv_valid = false;
	if (ret)
		host->fault_flags |= QUA_FAULT_CRT_FAILED;
	else
		host->fault_flags &= ~(QUA_FAULT_CRT_FAILED | QUA_FAULT_DMA_STUCK);

out_unlock:
	mutex_unlock(&host->state_lock);
	return ret;
}

static void qua_set_ios(struct mmc_host *mmc, struct mmc_ios *ios);

/*
 * Fault isolation gate (P0-1, P0-2, P1-1): refuse normal data/write I/O when
 * clocks are faulted, DMA reset failed, or runtime HS200 retuning failed with
 * unverified phases, while permitting recovery/reset/tuning commands.
 */
static bool qua_request_allowed_in_fault(struct qua_rtkemmc *host,
					 struct mmc_request *mrq)
{
	u32 opcode = mrq->cmd->opcode;

	if (!host->fault_flags)
		return true;

	if (!host->biu_enabled || !host->ciu_enabled ||
	    (host->fault_flags & (QUA_FAULT_CRT_FAILED | QUA_FAULT_CLK_FAILED)))
		return false;

	if ((host->fault_flags & QUA_FAULT_DMA_STUCK) && mrq->data)
		return false;

	if (host->fault_flags & QUA_FAULT_TUNING_LOST) {
		if (host->tuning &&
		    (opcode == MMC_SEND_TUNING_BLOCK_HS200 ||
		     opcode == MMC_STOP_TRANSMISSION))
			return true;
		if (!mrq->data && !mrq->sbc &&
		    (opcode == MMC_GO_IDLE_STATE ||
		     opcode == MMC_STOP_TRANSMISSION ||
		     opcode == MMC_SEND_STATUS))
			return true;
		return false;
	}

	return true;
}

static void qua_request_work(struct work_struct *work)
{
	struct qua_rtkemmc *host = container_of(work, struct qua_rtkemmc,
						request_work);
	struct mmc_request *mrq = host->mrq;
	int ret = 0;

	if (!qua_request_allowed_in_fault(host, mrq)) {
		host->fault_rejects++;
		dev_err_ratelimited(host->dev,
				    "rejecting CMD%u (data=%d) due to host fault_flags=%#x\n",
				    mrq->cmd->opcode, !!mrq->data,
				    host->fault_flags);
		if (mrq->sbc)
			mrq->sbc->error = -EIO;
		mrq->cmd->error = -EIO;
		if (mrq->data)
			mrq->data->error = -EIO;
		if (mrq->stop)
			mrq->stop->error = -EIO;
		goto done;
	}

	if (mrq->sbc)
		ret = qua_issue_command(host, mrq->sbc, false);
	if (!ret)
		ret = qua_issue_command(host, mrq->cmd, false);

	if (mrq->stop) {
		bool bounded_sbc = !!mrq->sbc;
		bool auto_stopped = !bounded_sbc && mrq->data &&
				    (mrq->cmd->opcode == MMC_READ_MULTIPLE_BLOCK ||
				     mrq->cmd->opcode == MMC_WRITE_MULTIPLE_BLOCK);
		/*
		 * Successful CMD23-bounded transfers (mrq->sbc) must not send
		 * an extra CMD12; stop is only sent on error (Linux block.c).
		 */
		if (!ret && (auto_stopped || bounded_sbc)) {
			mrq->stop->error = 0;
		} else if (ret && !host->tuning) {
			int rret = qua_soft_reset(host);

			if (rret)
				rret = qua_crt_reset(host);
			if (!rret) {
				qua_set_ios(host->mmc, &host->mmc->ios);
				if (host->hs200_tuned &&
				    !(host->fault_flags & QUA_FAULT_CLK_FAILED))
					qua_set_phase(host, host->tx_phase,
						      host->rx_phase);
				if (!(host->fault_flags &
				      (QUA_FAULT_CLK_FAILED | QUA_FAULT_CRT_FAILED)))
					qua_issue_command(host, mrq->stop, true);
				else
					mrq->stop->error = -EIO;
			} else {
				mrq->stop->error = rret;
			}
		} else if (!auto_stopped && !bounded_sbc) {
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
			    (host->biu_enabled &&
			     (qua_readl(host, QUA_STATUS) & QUA_STATUS_BUSY))) {
				if (!qua_crt_reset(host)) {
					qua_set_ios(host->mmc, &host->mmc->ios);
					if (host->hs200_tuned &&
					    !(host->fault_flags & QUA_FAULT_CLK_FAILED))
						qua_set_phase(host, host->tx_phase,
							      host->rx_phase);
				}
			}
		}
	}

done:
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
	unsigned long base_hz;
	unsigned int div_base;
	u32 div, clkena, readback = ~0U;
	int attempt, ret;

	if (!host->biu_enabled || !host->ciu_enabled) {
		host->clk_fail_errs++;
		host->clock = ~0U;
		host->req_clock = ~0U;
		host->mmc->actual_clock = 0;
		host->fault_flags |= QUA_FAULT_CLK_FAILED;
		return -EIO;
	}

	if (!clock) {
		qua_writel(host, 0, QUA_CLKENA);
		ret = qua_update_clk_cmd(host, false);
		if (ret) {
			host->clock = ~0U;
			host->req_clock = ~0U;
			host->mmc->actual_clock = 0;
			host->fault_flags |= QUA_FAULT_CLK_FAILED;
			return ret;
		}
		host->req_clock = 0;
		host->clock = 0;
		host->clkdiv = 0;
		host->mmc->actual_clock = 0;
		host->fault_flags &= ~QUA_FAULT_CLK_FAILED;
		return 0;
	}

	/*
	 * DW-MSHC clock divider:
	 *   CLKDIV == 0: pass-through (divide by 1) -> full PLL rate (HS200)
	 *   CLKDIV >= 1: divide by (2 * CLKDIV)
	 */
	if (!host->native_clk) {
		/* Pre-HS200 behaviour: divide whatever ciu_clk reports. */
		base_hz = clk_get_rate(host->ciu_clk);
		if (!base_hz) {
			qua_writel(host, 0, QUA_CLKENA);
			host->clock = ~0U;
			host->req_clock = ~0U;
			host->mmc->actual_clock = 0;
			host->fault_flags |= QUA_FAULT_CLK_FAILED;
			return -EINVAL;
		}
		div = DIV_ROUND_UP(base_hz, 2 * clock);
		div = clamp_t(u32, div, 1, 0xff);
	} else if (timing == MMC_TIMING_MMC_HS200 && clock >= host->pll_calc_hz) {
		base_hz = host->pll_calc_hz;
		div = 0;
	} else {
		/*
		 * Use exact calculated PLL rate for identification (<= 400 kHz)
		 * so we never exceed 400 kHz, and nominal PLL rate above that
		 * so 25 MHz / 50 MHz High Speed hit the expected dividers
		 * (div=2 -> 25.3 MHz <= 26 MHz, div=1 -> 50.6 MHz <= 52 MHz).
		 */
		base_hz = host->pll_calc_hz;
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

		/* Publish updated clock state only after hardware succeeded. */
		host->req_clock = clock;
		host->clkdiv = div;
		host->clock = div ? (unsigned int)(base_hz / (2 * div)) :
				    (unsigned int)base_hz;
		host->mmc->actual_clock = host->clock;
		host->fault_flags &= ~QUA_FAULT_CLK_FAILED;
		return 0;

retry_reset:
		if (attempt == 0) {
			dev_warn(host->dev,
				 "clock switch to %u Hz (div=%u) failed, soft-resetting\n",
				 clock, div);
			if (qua_soft_reset(host))
				break;
		}
	}

	host->clock = ~0U;
	host->req_clock = ~0U;
	host->mmc->actual_clock = 0;
	host->fault_flags |= QUA_FAULT_CLK_FAILED;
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

/*
 * 4.1.17 BSP pad-drive selection: pddrive_nf_sX[0] is an enable flag.
 * mmc_Tuning_SDR50/HS (s0) falls back to 0x33 x4 and mmc_Tuning_HS200 (s2)
 * falls back to 0xbb x4 when the flag is 0 or the property is missing.
 */
static const struct qua_pad_drive qua_drv_legacy = {
	.enabled = true, .clk = 0x33, .cmd = 0x33, .data = 0x33, .ds = 0x33,
};
static const struct qua_pad_drive qua_drv_s2_default = {
	.enabled = true, .clk = 0xbb, .cmd = 0xbb, .data = 0xbb, .ds = 0xbb,
};

static const struct qua_pad_drive *qua_drv_s0(struct qua_rtkemmc *host)
{
	return host->drv_s0.enabled ? &host->drv_s0 : &qua_drv_legacy;
}

static const struct qua_pad_drive *qua_drv_s2(struct qua_rtkemmc *host)
{
	return host->drv_s2.enabled ? &host->drv_s2 : &qua_drv_s2_default;
}

static void qua_set_bus_width(struct qua_rtkemmc *host, unsigned char width)
{
	u32 ctype = 0;

	if (width == MMC_BUS_WIDTH_8)
		ctype = QUA_CTYPE_8BIT;
	else if (width == MMC_BUS_WIDTH_4)
		ctype = QUA_CTYPE_4BIT;
	qua_writel(host, ctype, QUA_CTYPE);
}

static void qua_set_ios(struct mmc_host *mmc, struct mmc_ios *ios)
{
	struct qua_rtkemmc *host = mmc_priv(mmc);
	const struct qua_pad_drive *target_drv;
	u32 target_pll;
	int ret = 0;

	host->timing = ios->timing;
	host->bus_width = ios->bus_width;
	host->signal_voltage = ios->signal_voltage;

	/*
	 * Leaving HS200 (power-off or transition back to Legacy/High Speed)
	 * exits any failed HS200 operating point so low-speed re-init can run.
	 */
	if (ios->power_mode == MMC_POWER_OFF ||
	    ios->timing != MMC_TIMING_MMC_HS200)
		host->fault_flags &= ~QUA_FAULT_TUNING_LOST;

	if (!host->biu_enabled || !host->ciu_enabled) {
		host->clock = ~0U;
		host->req_clock = ~0U;
		mmc->actual_clock = 0;
		host->fault_flags |= QUA_FAULT_CLK_FAILED;
		return;
	}

	if (!host->native_clk) {
		/*
		 * Pre-HS200 path (default DTB / hs200=0): identical register
		 * footprint to the previously validated driver -- PWREN, CTYPE
		 * and the DW-MSHC divider only. PLL, phases and pads stay as
		 * the bootloader left them.
		 */
		qua_writel(host, ios->power_mode == MMC_POWER_OFF ? 0 : 1,
			   QUA_PWREN);
		qua_set_bus_width(host, ios->bus_width);
		if (ios->power_mode == MMC_POWER_OFF) {
			qua_update_clock(host, 0, MMC_TIMING_LEGACY);
			return;
		}
		if (ios->clock != host->req_clock || host->clock == ~0U)
			ret = qua_update_clock(host, ios->clock, ios->timing);
		if (!ret && ios->clock)
			qua_log_ios(host, ios);
		return;
	}

	if (ios->power_mode == MMC_POWER_OFF) {
		qua_update_clock(host, 0, MMC_TIMING_LEGACY);
		qua_writel(host, 0, QUA_PWREN);
		host->hs200_tuned = false;
		qua_set_phase(host, 0, 0);
		qua_set_pll(host, QUA_PLL_CODE_80M);
		qua_set_pad_driving(host, &qua_drv_legacy);
		return;
	}

	qua_writel(host, 1, QUA_PWREN);
	qua_writel(host, 0, QUA_DDR_REG);
	qua_writel(host, 0, QUA_DQS_CTRL1);
	qua_writel(host, 0, QUA_PAD_CTL); /* Fixed 1.8 V pads */
	qua_writel(host, QUA_UHS_18V, QUA_UHSREG);
	qua_set_bus_width(host, ios->bus_width);

	/*
	 * Select PLL and pad driving based on timing and requested frequency
	 * (4.1.17 BSP mmc_Tuning_HS200 / mmc_Tuning_HS / card init):
	 * - HS200 at > 52 MHz: 200 MHz PLL (0xa6), pddrive_nf_s2, div=0 bypass
	 * - Legacy at <= 400 kHz: 80 MHz PLL (0x46), 0x33 legacy pad driving
	 * - High Speed / HS200 52 MHz intermediate step: 100 MHz PLL (0x57),
	 *   pddrive_nf_s0
	 */
	if (ios->timing == MMC_TIMING_MMC_HS200 && ios->clock > 52000000) {
		target_pll = QUA_PLL_CODE_200M;
		target_drv = qua_drv_s2(host);
	} else if (ios->timing == MMC_TIMING_LEGACY && ios->clock <= 400000) {
		target_pll = QUA_PLL_CODE_80M;
		target_drv = &qua_drv_legacy;
	} else {
		target_pll = QUA_PLL_CODE_100M;
		target_drv = qua_drv_s0(host);
	}

	if (target_pll != host->pll_code) {
		if (target_pll != QUA_PLL_CODE_200M) {
			host->hs200_tuned = false;
			if (host->tx_phase || host->rx_phase)
				qua_set_phase(host, 0, 0);
		}
		ret = qua_set_pll(host, target_pll);
		if (ret) {
			dev_err(host->dev,
				"set_ios: PLL switch to %#x failed (%d); isolating I/O\n",
				target_pll, ret);
			return;
		}
	}

	qua_set_pad_driving(host, target_drv);

	if (ios->clock != host->req_clock || host->clock == ~0U) {
		ret = qua_update_clock(host, ios->clock, ios->timing);
		if (ret) {
			dev_err(host->dev,
				"set_ios: clock update to %u Hz failed (%d); isolating I/O\n",
				ios->clock, ret);
			return;
		}
	}

	if (ios->clock)
		qua_log_ios(host, ios);
}

/*
 * Qua Station eMMC VCCQ is fixed at 1.8 V on the PCB (verified in factory
 * QuaStation-AndroidExtract.dts and 4.1.17 BSP EMMC_PAD_CTL = 0).
 *
 * Native (HS200) mode: returning -EINVAL for 3.3V/1.2V makes the MMC core
 * settle on 1.8 V from power-up, which mmc_select_hs200() requires.
 * Legacy mode: behave like the previous driver (which had no callback) and
 * accept any request without touching hardware.
 */
static int qua_start_signal_voltage_switch(struct mmc_host *mmc,
					   struct mmc_ios *ios)
{
	struct qua_rtkemmc *host = mmc_priv(mmc);
	int ret;

	if (!host->native_clk)
		return 0;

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

	if (!host->biu_enabled)
		return -EIO;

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
 * Sweep TX (VP0) over all 32 phases with RX (VP1) fixed at @rx.
 * cmd_only: pass if the CMD21 command/response phase is clean (the BSP uses
 * CMD13 for this stage); otherwise require the full 128-byte pattern match.
 * If @only is non-zero, phases outside that mask are skipped.
 *
 * Uses an unexecuted sentinel (-ENODATA) for cmd_err so early Core failures
 * (e.g. -ENOMEM / -EINVAL before mmc_send_tuning writes *cmd_error) are
 * propagated as errors instead of falsely marking taps as passing (P3-1).
 */
static int qua_sweep_tx(struct mmc_host *mmc, u32 opcode, int rx,
			bool cmd_only, u32 only, u32 *out_win)
{
	struct qua_rtkemmc *host = mmc_priv(mmc);
	u32 win = 0;
	int i, err, cmd_err;

	qua_set_phase(host, -1, rx);
	for (i = 0; i < QUA_NR_PHASES; i++) {
		if (only && !(only & BIT(i)))
			continue;
		qua_set_phase(host, i, -1);
		cmd_err = -ENODATA;
		err = mmc_send_tuning(mmc, opcode, &cmd_err);
		if (err == -ENOMEM || err == -EINVAL ||
		    (err && cmd_err == -ENODATA)) {
			*out_win = win;
			return err;
		}
		if (cmd_only ? (cmd_err == 0) : !err)
			win |= BIT(i);
	}
	*out_win = win;
	return 0;
}

/* Sweep RX (VP1) over all 32 phases with TX fixed; full pattern match. */
static int qua_sweep_rx(struct mmc_host *mmc, u32 opcode, int tx, u32 *out_win)
{
	struct qua_rtkemmc *host = mmc_priv(mmc);
	u32 win = 0;
	int i, err;

	qua_set_phase(host, tx, -1);
	for (i = 0; i < QUA_NR_PHASES; i++) {
		qua_set_phase(host, -1, i);
		err = mmc_send_tuning(mmc, opcode, NULL);
		if (err == -ENOMEM || err == -EINVAL) {
			*out_win = win;
			return err;
		}
		if (!err)
			win |= BIT(i);
	}
	*out_win = win;
	return 0;
}

static int qua_verify_phases(struct mmc_host *mmc, u32 opcode, int tx, int rx,
			     int shots)
{
	struct qua_rtkemmc *host = mmc_priv(mmc);
	int i, err;

	qua_set_phase(host, tx, rx);
	for (i = 0; i < shots; i++) {
		err = mmc_send_tuning(mmc, opcode, NULL);
		if (err)
			return err;
	}
	return 0;
}

/*
 * One complete HS200 phase search. Follows 4.1.17 BSP rtkemmc_phase_tuning()
 * semantics for the DT "phase_tuning = <tx rx>" switches:
 *   - a switch of 0 inherits the bootloader phase (PHASE_INHERITED,
 *     VP0_saved/VP1_saved captured from SYS_PLL_EMMC1 before init);
 *   - a switch of 1 sweeps that phase over 0..31;
 *   - the TX sweep keeps the current (inherited) RX phase, as the BSP does.
 * Extensions over the BSP (all using standard CMD21 instead of CMD13/CMD18):
 *   - <0 0> is verified with 3x CMD21 and falls back to a full sweep on failure;
 *   - if the TX sweep finds nothing at the inherited RX, a coarse 2-D search
 *     (RX step 4) picks a usable RX first;
 *   - TX is refined with the full pattern at the chosen RX; if TX moves, RX
 *     is re-swept at the final TX so reported rx_win matches final TX (P2-2);
 *   - the final pair must pass 3 consecutive CMD21 reads.
 */
static int qua_tuning_search(struct mmc_host *mmc, u32 opcode, int start_tx,
			     int start_rx, bool force_sweep)
{
	struct qua_rtkemmc *host = mmc_priv(mmc);
	bool tx_tune = force_sweep || host->dt_tx_tuning;
	bool rx_tune = force_sweep || host->dt_rx_tuning;
	unsigned int min_win = clamp_t(unsigned int, qua_min_tuning_window,
				       1, QUA_NR_PHASES);
	u32 tx_win = 0, rx_win = 0, tx2_win = 0;
	u8 tx_start = 0, tx_len = 0, rx_start = 0, rx_len = 0;
	u8 st, len, best_len = 0;
	int best_tx = start_tx, best_rx = start_rx, best, prev_tx;
	int rx, err = -EIO;

	if (!tx_tune && !rx_tune) {
		err = qua_verify_phases(mmc, opcode, start_tx, start_rx, 3);
		if (!err) {
			host->last_tx_win = 0;
			host->last_tx2_win = 0;
			host->last_rx_win = 0;
			host->last_tx_start = start_tx;
			host->last_tx_len = 0;
			host->last_rx_start = start_rx;
			host->last_rx_len = 0;
			host->last_rx_win_tx = start_tx;
			host->last_tuning_inherited = true;
			dev_info(host->dev,
				 "HS200 inherited phases TX=%d RX=%d verified (phase_tuning=<0 0>)\n",
				 start_tx, start_rx);
			return 0;
		}
		dev_warn(host->dev,
			 "HS200 inherited phases TX=%d RX=%d failed (%d), running full sweep\n",
			 start_tx, start_rx, err);
		tx_tune = true;
		rx_tune = true;
	}

	/* Stage 1: TX sweep at the inherited/current RX phase. */
	if (tx_tune) {
		err = qua_sweep_tx(mmc, opcode, start_rx, true, 0, &tx_win);
		if (err)
			goto fail;
		if (!tx_win && rx_tune) {
			/* Coarse 2-D fallback: find an RX that lets CMD through. */
			for (rx = 0; rx < QUA_NR_PHASES; rx += 4) {
				u32 w = 0;

				err = qua_sweep_tx(mmc, opcode, rx, true, 0, &w);
				if (err)
					goto fail;
				if (qua_find_best_phase(w, &st, &len) >= 0 &&
				    len > best_len) {
					best_len = len;
					tx_win = w;
					start_rx = rx;
				}
			}
			if (tx_win)
				dev_info(host->dev,
					 "HS200 TX sweep empty at inherited RX, using RX=%d (TX win=%#010x)\n",
					 start_rx, tx_win);
		}
		best_tx = qua_find_best_phase(tx_win, &tx_start, &tx_len);
		if (best_tx < 0) {
			err = -EIO;
			goto fail;
		}
	}

	/* Stage 2: RX sweep (full CMD21 128-byte pattern match). */
	if (rx_tune) {
		err = qua_sweep_rx(mmc, opcode, best_tx, &rx_win);
		if (err)
			goto fail;
		best_rx = qua_find_best_phase(rx_win, &rx_start, &rx_len);
		if (best_rx < 0) {
			err = -EIO;
			goto fail;
		}
	} else {
		best_rx = start_rx;
	}

	/*
	 * Stage 3: TX refinement over stage-1 passes with the chosen RX.
	 * Reject empty tx2_win; if final TX changes, re-sweep RX at final TX
	 * so the chosen RX and reported rx_win match the final TX (P2-2).
	 */
	if (tx_tune) {
		prev_tx = best_tx;
		err = qua_sweep_tx(mmc, opcode, best_rx, false, tx_win, &tx2_win);
		if (err)
			goto fail;
		best = qua_find_best_phase(tx2_win, &st, &len);
		if (best < 0) {
			err = -EIO;
			goto fail;
		}
		best_tx = best;
		tx_start = st;
		tx_len = len;

		if (rx_tune && best_tx != prev_tx) {
			err = qua_sweep_rx(mmc, opcode, best_tx, &rx_win);
			if (err)
				goto fail;
			best_rx = qua_find_best_phase(rx_win, &rx_start, &rx_len);
			if (best_rx < 0) {
				err = -EIO;
				goto fail;
			}
		}
	}

	if ((tx_tune && tx_len < min_win) || (rx_tune && rx_len < min_win)) {
		dev_err(host->dev,
			"HS200 tuning window below min_tuning_window=%u: tx_len=%u rx_len=%u\n",
			min_win, tx_len, rx_len);
		err = -EIO;
		goto fail;
	}

	/* Stage 4: final verification at (best_tx, best_rx). */
	err = qua_verify_phases(mmc, opcode, best_tx, best_rx, 3);
	if (err)
		goto fail;

	host->last_tx_win = tx_win;
	host->last_tx2_win = tx2_win;
	host->last_rx_win = rx_win;
	host->last_tx_start = tx_start;
	host->last_tx_len = tx_len;
	host->last_rx_start = rx_start;
	host->last_rx_len = rx_len;
	host->last_rx_win_tx = best_tx;
	host->last_tuning_inherited = false;

	dev_info(host->dev,
		 "HS200 tuning OK: TX %s win=%#010x ref=%#010x (start=%u len=%u -> %d), RX %s@TX=%d win=%#010x (start=%u len=%u -> %d), PLL1=%#08x PLL3=%#08x CKGEN=%#08x CLKDIV=%#x\n",
		 tx_tune ? "swept" : "inherited", tx_win, tx2_win,
		 tx_start, tx_len, best_tx,
		 rx_tune ? "swept" : "inherited", best_tx, rx_win,
		 rx_start, rx_len, best_rx,
		 qua_crt_readl(host, QUA_CRT_PLL_EMMC1),
		 qua_crt_readl(host, QUA_CRT_PLL_EMMC3),
		 qua_readl(host, QUA_CKGEN_CTL),
		 qua_readl(host, QUA_CLKDIV));
	if ((tx_tune && tx_len < 3) || (rx_tune && rx_len < 3))
		dev_warn(host->dev,
			 "HS200 tuning narrow eye warning: tx_len=%u rx_len=%u\n",
			 tx_len, rx_len);
	return 0;

fail:
	host->last_tx_win = tx_win;
	host->last_tx2_win = tx2_win;
	host->last_rx_win = rx_win;
	host->last_tx_start = tx_start;
	host->last_tx_len = tx_len;
	host->last_rx_start = rx_start;
	host->last_rx_len = rx_len;
	host->last_rx_win_tx = best_tx >= 0 ? best_tx : 0;
	host->last_tuning_inherited = false;
	dev_err(host->dev,
		"HS200 tuning failed (err=%d): TX win=%#010x ref=%#010x RX win=%#010x PLL1=%#08x PLL3=%#08x CKGEN=%#08x\n",
		err, tx_win, tx2_win, rx_win,
		qua_crt_readl(host, QUA_CRT_PLL_EMMC1),
		qua_crt_readl(host, QUA_CRT_PLL_EMMC3),
		qua_readl(host, QUA_CKGEN_CTL));
	return err ? err : -EIO;
}

/* Program 200 MHz PLL, HS200 pad drive and bypass divider. */
static int qua_enter_hs200_clock(struct qua_rtkemmc *host)
{
	struct mmc_host *mmc = host->mmc;
	unsigned int target_clk = mmc->ios.clock ? mmc->ios.clock :
				  min(mmc->f_max, QUA_PLL_NOM_200M);
	int ret;

	ret = qua_set_pll(host, QUA_PLL_CODE_200M);
	if (ret)
		return ret;
	qua_set_pad_driving(host, qua_drv_s2(host));
	return qua_update_clock(host, target_clk, MMC_TIMING_MMC_HS200);
}

/*
 * Standard HS200 tuning via CMD21 (MMC_SEND_TUNING_BLOCK_HS200) and the
 * JEDEC 128-byte (8-bit) / 64-byte (4-bit) tuning block pattern; see
 * qua_tuning_search() for the phase search itself.
 *
 * Recovery:
 *   - clock/PLL failure aborts immediately before issuing CMD21 (P1-1);
 *   - after any failed search, CMD12 is sent via mmc_send_abort_tuning();
 *   - re-tune failure: previous phases are restored and kept ONLY if they
 *     still pass 3x CMD21 verification; otherwise QUA_FAULT_TUNING_LOST
 *     isolates normal I/O, HS200 is disabled (25 MHz SDR fallback), and
 *     mmc_retune_needed() is re-armed (P0-2, P1-2);
 *   - re-initialisation (mmc_hw_reset/resume, card already bound): one more
 *     search after a full CRT controller reset;
 *   - initial bring-up failure: HS200 is dropped and f_max capped to 25 MHz
 *     so the MMC core's retry pass brings the card up in proven SDR mode.
 */
static int qua_execute_tuning(struct mmc_host *mmc, u32 opcode)
{
	struct qua_rtkemmc *host = mmc_priv(mmc);
	bool is_retune = !mmc->doing_init_tune;
	bool prev_valid = host->hs200_tuned;
	u8 prev_tx = host->tx_phase;
	u8 prev_rx = host->rx_phase;
	int start_tx, start_rx, err;

	if (opcode != MMC_SEND_TUNING_BLOCK_HS200 || !host->native_clk)
		return -EINVAL;

	if (is_retune)
		host->retune_count++;

	if (is_retune && prev_valid) {
		start_tx = prev_tx;
		start_rx = prev_rx;
	} else {
		start_tx = host->boot_tx_phase;
		start_rx = host->boot_rx_phase;
	}

	err = qua_enter_hs200_clock(host);
	if (err) {
		dev_err(host->dev,
			"HS200 clock setup failed (%d); aborting tuning\n",
			err);
		goto fail_after_search;
	}

	host->tuning = true;
	host->hs200_tuned = false;
	err = qua_tuning_search(mmc, opcode, start_tx, start_rx, is_retune);
	if (err) {
		if (!qua_soft_reset(host))
			mmc_send_abort_tuning(mmc, opcode);

		if (!is_retune && mmc->card) {
			dev_warn(host->dev,
				 "HS200 re-init tuning failed, retrying after CRT reset\n");
			if (!qua_crt_reset(host)) {
				qua_set_ios(mmc, &mmc->ios);
				err = qua_enter_hs200_clock(host);
				if (!err)
					err = qua_tuning_search(mmc, opcode,
								host->boot_tx_phase,
								host->boot_rx_phase,
								true);
				if (err && !qua_soft_reset(host))
					mmc_send_abort_tuning(mmc, opcode);
			}
		}
	}
	host->tuning = false;

	if (!err) {
		host->hs200_tuned = true;
		host->fault_flags &= ~QUA_FAULT_TUNING_LOST;
		return 0;
	}

fail_after_search:
	if (is_retune && prev_valid &&
	    !(host->fault_flags & (QUA_FAULT_CLK_FAILED | QUA_FAULT_CRT_FAILED))) {
		if (!qua_soft_reset(host)) {
			host->tuning = true;
			err = qua_verify_phases(mmc, opcode, prev_tx, prev_rx, 3);
			host->tuning = false;
			if (!err) {
				dev_warn(host->dev,
					 "HS200 retune failed; previous phases TX=%u RX=%u still verify, keeping them\n",
					 prev_tx, prev_rx);
				host->hs200_tuned = true;
				host->fault_flags &= ~QUA_FAULT_TUNING_LOST;
				return 0;
			}
		}
		/*
		 * Both retune and previous-phase verification failed: isolate
		 * normal I/O immediately (P0-2), re-arm retune, and drop HS200
		 * so mmc_hw_reset() recovers cleanly at 25 MHz SDR (P1-2).
		 */
		dev_err(host->dev,
			"HS200 retune and previous phases TX=%u RX=%u both failed; isolating normal I/O until recovery\n",
			prev_tx, prev_rx);
		host->hs200_tuned = false;
		host->fault_flags |= QUA_FAULT_TUNING_LOST;
		mmc->caps2 &= ~MMC_CAP2_HS200;
		mmc->f_max = min(mmc->f_max, QUA_SDR_SAFE_FREQ);
		mmc_retune_needed(mmc);
		qua_soft_reset(host);
		return -EIO;
	}

	/*
	 * Safe fallback to proven 25 MHz SDR: drop HS200 capability and cap
	 * f_max to 25 MHz so the MMC core's next init pass brings the card up
	 * cleanly in High Speed SDR mode (first scan: mmc_rescan retries from
	 * f_min; re-init: next mmc_hw_reset attempt).
	 */
	dev_warn(host->dev,
		 "disabling HS200 capability and falling back to 25 MHz SDR\n");
	mmc->caps2 &= ~MMC_CAP2_HS200;
	mmc->f_max = min(mmc->f_max, QUA_SDR_SAFE_FREQ);
	host->hs200_tuned = false;
	if (is_retune)
		host->fault_flags |= QUA_FAULT_TUNING_LOST;
	if (host->biu_enabled && host->ciu_enabled) {
		qua_set_phase(host, 0, 0);
		if (!qua_set_pll(host, QUA_PLL_CODE_100M)) {
			qua_set_pad_driving(host, qua_drv_s0(host));
			qua_hw_init(host);
		}
	}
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

	if (!host->biu_enabled)
		return 0;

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

	mutex_lock(&host->state_lock);

	seq_printf(s, "chip_rev:        %#010x (valid=%s A01+: %s)\n",
		   host->chip_rev, host->chip_rev_valid ? "yes" : "no",
		   host->is_a01_plus ? "yes" : "no");
	seq_printf(s, "clocks_enabled:  biu=%s ciu=%s rstc=%s\n",
		   host->biu_enabled ? "on" : "off",
		   host->ciu_enabled ? "on" : "off",
		   host->rstc ? "bound" : "none");
	seq_printf(s, "fault_flags:     %#x (rejects=%lu)\n",
		   host->fault_flags, host->fault_rejects);
	seq_printf(s, "caps:            %#010x\n", mmc->caps);
	seq_printf(s, "caps2:           %#010x (HS200_1_8V: %s)\n",
		   mmc->caps2,
		   (mmc->caps2 & MMC_CAP2_HS200_1_8V_SDR) ? "yes" : "no");
	seq_printf(s, "f_min/f_max:     %u / %u Hz\n", mmc->f_min, mmc->f_max);
	seq_printf(s, "clock_mode:      %s (speed-step=%d phase_tuning=<%d %d>)\n",
		   host->native_clk ? "native-pll" : "legacy-ciu",
		   host->speed_step, host->dt_tx_tuning, host->dt_rx_tuning);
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

	if (host->biu_enabled && host->ciu_enabled) {
		seq_printf(s, "dw_verid/hcon:   %#010x / %#010x\n",
			   qua_readl(host, QUA_VERID),
			   qua_readl(host, QUA_HCON));
		seq_printf(s, "EMMC_CKGEN_CTL:  %#010x\n",
			   qua_readl(host, QUA_CKGEN_CTL));
		seq_printf(s, "EMMC_CLKENA:     %#010x\n",
			   qua_readl(host, QUA_CLKENA));
		seq_printf(s, "EMMC_CLKDIV:     %#010x\n",
			   qua_readl(host, QUA_CLKDIV));
		seq_printf(s, "EMMC_CTYPE:      %#010x\n",
			   qua_readl(host, QUA_CTYPE));
		seq_printf(s, "EMMC_UHSREG:     %#010x\n",
			   qua_readl(host, QUA_UHSREG));
		seq_printf(s, "EMMC_PAD_CTL:    %#010x\n",
			   qua_readl(host, QUA_PAD_CTL));
		seq_printf(s, "EMMC_CARD_THR:   %#010x\n",
			   qua_readl(host, QUA_CARD_THR_CTL));
		seq_printf(s, "EMMC_PDRIVE1..4: %#010x %#010x %#010x %#010x\n",
			   qua_readl(host, QUA_PDRIVE_NF1),
			   qua_readl(host, QUA_PDRIVE_NF2),
			   qua_readl(host, QUA_PDRIVE_NF3),
			   qua_readl(host, QUA_PDRIVE_NF4));
	} else {
		seq_puts(s, "emmc_mmio:       <skipped: clocks gated>\n");
	}

	seq_printf(s, "boot_phases:     TX=%u RX=%u\n",
		   host->boot_tx_phase, host->boot_rx_phase);
	seq_printf(s, "active_phases:   TX=%u RX=%u (hs200_tuned=%s mode=%s)\n",
		   host->tx_phase, host->rx_phase,
		   host->hs200_tuned ? "yes" : "no",
		   host->last_tuning_inherited ? "inherited" : "swept");
	seq_printf(s, "tx_window:       %#010x (ref=%#010x start=%u len=%u)\n",
		   host->last_tx_win, host->last_tx2_win,
		   host->last_tx_start, host->last_tx_len);
	seq_printf(s, "rx_window:       %#010x (at_tx=%u start=%u len=%u)\n",
		   host->last_rx_win, host->last_rx_win_tx,
		   host->last_rx_start, host->last_rx_len);
	seq_printf(s, "errors:          crc=%lu timeout=%lu dma=%lu clk_fail=%lu\n",
		   host->crc_errs, host->timeout_errs,
		   host->dma_errs, host->clk_fail_errs);
	seq_printf(s, "recovery:        retunes=%lu soft_resets=%lu crt_resets=%lu dma_restarts=%lu\n",
		   host->retune_count, host->soft_resets, host->crt_resets,
		   host->dma_restarts);

	mutex_unlock(&host->state_lock);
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
				struct qua_pad_drive *drv)
{
	u32 arr[5];

	/* Missing property == BSP "no driving nf_sX" -> enabled = 0. */
	memset(drv, 0, sizeof(*drv));
	if (!of_property_read_u32_array(np, prop, arr, 5)) {
		drv->enabled = arr[0] != 0;
		drv->clk = arr[1] & 0xff;
		drv->cmd = arr[2] & 0xff;
		drv->data = arr[3] & 0xff;
		drv->ds = arr[4] & 0xff;
	}
}

static int qua_read_chip_rev(struct qua_rtkemmc *host, u32 *out_rev)
{
	void __iomem *rev_reg;
	unsigned long flags;
	u32 rev;

	rev_reg = ioremap(QUA_SB2_CHIP_REV_PHYS, 4);
	if (!rev_reg)
		return -ENOMEM;

	rtd129x_rbus_guard_lock(&flags);
	rev = readl(rev_reg);
	rtd129x_rbus_guard_unlock(flags);
	iounmap(rev_reg);
	*out_rev = rev;
	return 0;
}

static int qua_rtkemmc_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct device_node *np = dev->of_node;
	struct qua_rtkemmc *host;
	struct mmc_host *mmc;
	struct resource *res;
	u32 phase_arr[2];
	u32 speed_step;
	u32 pll1;
	bool dt_declared_hs200;
	bool hs200_enabled;
	int ret;

	mmc = mmc_alloc_host(sizeof(*host), dev);
	if (!mmc)
		return -ENOMEM;
	host = mmc_priv(mmc);
	host->dev = dev;
	host->mmc = mmc;
	mutex_init(&host->state_lock);
	host->pll_code = ~0U;
	host->clock = ~0U;
	host->req_clock = ~0U;
	host->dma_needs_restart = true;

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

	host->rstc = devm_reset_control_get_optional_exclusive(dev, NULL);
	if (IS_ERR(host->rstc)) {
		ret = PTR_ERR(host->rstc);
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
	host->biu_enabled = true;
	ret = clk_prepare_enable(host->ciu_clk);
	if (ret)
		goto disable_biu;
	host->ciu_enabled = true;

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

	if (!qua_read_chip_rev(host, &host->chip_rev)) {
		host->chip_rev_valid = true;
		host->is_a01_plus = host->chip_rev >= QUA_CHIP_REV_A01;
	} else {
		host->chip_rev_valid = false;
		host->is_a01_plus = false;
		dev_err(dev,
			"failed to read SB2 chip revision; refusing native PLL/HS200 switching\n");
	}

	/* Parse Qua Station BSP DT properties. */
	qua_parse_pad_drive(np, "pddrive_nf_s0", &host->drv_s0);
	qua_parse_pad_drive(np, "pddrive_nf_s2", &host->drv_s2);
	/*
	 * phase_tuning = <tx rx>: 1 = sweep, 0 = inherit bootloader phase
	 * (4.1.17 PHASE_INHERITED). Absent: sweep both (4.9.119 default).
	 */
	host->dt_tx_tuning = true;
	host->dt_rx_tuning = true;
	if (!of_property_read_u32_array(np, "phase_tuning", phase_arr, 2)) {
		host->dt_tx_tuning = phase_arr[0] != 0;
		host->dt_rx_tuning = phase_arr[1] != 0;
	}
	host->speed_step = -1;
	if (!of_property_read_u32(np, "speed-step", &speed_step))
		host->speed_step = speed_step;

	mmc->ops = &qua_mmc_ops;
	mmc->f_min = 300000;
	mmc->f_max = QUA_SDR_SAFE_FREQ;
	mmc->max_busy_timeout = QUA_MAX_BUSY_TIMEOUT_MS;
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

	dt_declared_hs200 = !!(mmc->caps2 & MMC_CAP2_HS200_1_8V_SDR);

	/*
	 * speed-step (4.1.17 BSP probe): 0 = SDR50 (no DDR, no HS200),
	 * 1 = DDR50 (no HS200), 2 = HS200, 3 = HS400 -> HS200 here.
	 */
	switch (host->speed_step) {
	case 0:
		mmc->caps &= ~(MMC_CAP_UHS_DDR50 | MMC_CAP_1_8V_DDR);
		fallthrough;
	case 1:
		mmc->caps2 &= ~MMC_CAP2_HS200;
		break;
	case 2:
	case 3:
		mmc->caps2 |= MMC_CAP2_HS200_1_8V_SDR;
		break;
	default:
		break;
	}

	/* Never advertise HS400 in this driver. */
	mmc->caps2 &= ~(MMC_CAP2_HS400 | MMC_CAP2_HS400_ES |
			MMC_CAP2_HS200_1_2V_SDR);

	/* Apply runtime hs200 module parameter override if explicitly set. */
	if (qua_hs200 == 1)
		mmc->caps2 |= MMC_CAP2_HS200_1_8V_SDR;
	else if (qua_hs200 == 0)
		mmc->caps2 &= ~MMC_CAP2_HS200;

	/* Refuse native PLL/HS200 switching if silicon revision is unknown. */
	if (!host->chip_rev_valid)
		mmc->caps2 &= ~MMC_CAP2_HS200;

	hs200_enabled = !!(mmc->caps2 & MMC_CAP2_HS200_1_8V_SDR);
	host->native_clk = hs200_enabled;

	/*
	 * Frequency limit policy (P1-2):
	 * - If the DT itself declared mmc-hs200-1_8v, respect its max-frequency
	 *   (capped at 200 MHz) instead of overwriting an intentional DT cap.
	 * - Only lift a <= 52 MHz cap to 200 MHz when HS200 was enabled by
	 *   qua_hs200=1 or speed-step>=2 on a baseline DTB without mmc-hs200-1_8v.
	 * - Whenever HS200 is disabled (default DTB or hs200=0 emergency
	 *   fallback), cap strictly to the proven 25 MHz SDR baseline unless
	 *   qua_max_freq explicitly overrides it.
	 */
	if (hs200_enabled && !dt_declared_hs200 && mmc->f_max <= 52000000U)
		mmc->f_max = QUA_PLL_NOM_200M;

	if (qua_max_freq) {
		mmc->f_max = qua_max_freq;
		if (hs200_enabled)
			mmc->f_max = min(mmc->f_max, QUA_PLL_NOM_200M);
		else
			mmc->f_max = min(mmc->f_max, 52000000U);
	} else if (hs200_enabled) {
		mmc->f_max = min(mmc->f_max, QUA_PLL_NOM_200M);
	} else {
		mmc->f_max = min(mmc->f_max, QUA_SDR_SAFE_FREQ);
	}

	if (!hs200_enabled) {
		unsigned long ciu_rate = clk_get_rate(host->ciu_clk);

		if (ciu_rate)
			mmc->f_max = min_t(unsigned long, mmc->f_max,
					   ciu_rate / 2);
	}

	/*
	 * Capture bootloader-configured PLL phases (4.1.17 PHASE_INHERITED:
	 * VP0_saved = PLL_EMMC1[7:3], VP1_saved = PLL_EMMC1[12:8]).
	 */
	pll1 = qua_crt_readl(host, QUA_CRT_PLL_EMMC1);
	host->boot_tx_phase = FIELD_GET(QUA_PLL1_TX_PHASE, pll1);
	host->boot_rx_phase = FIELD_GET(QUA_PLL1_RX_PHASE, pll1);
	host->tx_phase = host->boot_tx_phase;
	host->rx_phase = host->boot_rx_phase;
	host->pll_code = FIELD_GET(QUA_PLL3_SSC_DIV_N,
				   qua_crt_readl(host, QUA_CRT_PLL_EMMC3));
	host->pll_nom_hz = qua_pll_nom_rate(host->pll_code);
	host->pll_calc_hz = qua_pll_calc_rate(host->pll_code);

	if (host->native_clk) {
		/*
		 * BSP card init: PLL_EMMC1 phases -> 0 (rtkemmc_chk_card_insert
		 * writes 3 = BIAS_EN|PHRT0), 80 MHz PLL for identification.
		 */
		host->pll_code = ~0U;
		ret = qua_set_pll(host, QUA_PLL_CODE_80M);
		if (ret)
			goto destroy_wq;
		qua_set_phase(host, 0, 0);
	}
	ret = qua_hw_init(host);
	if (ret)
		goto destroy_wq;

	platform_set_drvdata(pdev, mmc);
	ret = mmc_add_host(mmc);
	if (ret)
		goto destroy_wq;

	qua_debugfs_init(host);

	dev_info(dev,
		 "RTD1295 native eMMC (DW %04x, rev %#x): 512 KiB DMA bounce, hs200=%s (param=%d speed-step=%d), clk=%s, rstc=%s, f_max=%u Hz, boot phases TX=%u RX=%u, phase_tuning=<%d %d>, s0=%s%02x/%02x/%02x/%02x s2=%s%02x/%02x/%02x/%02x\n",
		 qua_readl(host, QUA_VERID) & 0xffff, host->chip_rev,
		 hs200_enabled ? "enabled" : "disabled", qua_hs200,
		 host->speed_step,
		 host->native_clk ? "native-pll" : "legacy-ciu",
		 host->rstc ? "reset2" : "none",
		 mmc->f_max, host->boot_tx_phase, host->boot_rx_phase,
		 host->dt_tx_tuning, host->dt_rx_tuning,
		 host->drv_s0.enabled ? "" : "off:",
		 qua_drv_s0(host)->clk, qua_drv_s0(host)->cmd,
		 qua_drv_s0(host)->data, qua_drv_s0(host)->ds,
		 host->drv_s2.enabled ? "" : "off:",
		 qua_drv_s2(host)->clk, qua_drv_s2(host)->cmd,
		 qua_drv_s2(host)->data, qua_drv_s2(host)->ds);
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
	if (host->ciu_enabled)
		clk_disable_unprepare(host->ciu_clk);
disable_biu:
	if (host->biu_enabled)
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
	if (host->ciu_enabled)
		clk_disable_unprepare(host->ciu_clk);
	if (host->biu_enabled)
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
