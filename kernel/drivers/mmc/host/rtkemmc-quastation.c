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

/* DW-MSHC HCON bits (matches upstream dw_mmc.h SDMMC_GET_HDATA_WIDTH) */
#define QUA_HCON_HDATA_WIDTH(x)	(((x) >> 7) & 0x7)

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
#define QUA_FAULT_DMA_STUCK		BIT(0) /* DMA/FIFO reset failed; bounce/descs unsafe */
#define QUA_FAULT_TUNING_LOST		BIT(1) /* HS200 tuning failed; waiting for verified SDR re-init */
#define QUA_FAULT_CLK_FAILED		BIT(2) /* PLL/clock switch failed */
#define QUA_FAULT_CRT_FAILED		BIT(3) /* CRT reset failed to restore clocks/HW */
#define QUA_FAULT_REINIT_REQUIRED	BIT(4) /* Fail-closed latch after runtime HS200 dual failure */
#define QUA_FAULT_HCON_UNSUPPORTED	BIT(5) /* HCON reports unsupported FIFO width for CMD21 PIO */

/* Verified low-speed card re-enumeration milestones (initial-bringup fallback) */
#define QUA_REINIT_CMD0		BIT(0)
#define QUA_REINIT_CMD1_READY	BIT(1)
#define QUA_REINIT_CMD2		BIT(2)
#define QUA_REINIT_CMD3		BIT(3)
#define QUA_REINIT_CMD7		BIT(4)
#define QUA_REINIT_ALL_MASK	(QUA_REINIT_CMD0 | QUA_REINIT_CMD1_READY | \
				 QUA_REINIT_CMD2 | QUA_REINIT_CMD3 | \
				 QUA_REINIT_CMD7)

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

/*
 * Complete controller operating point shared between qua_set_ios() and
 * qua_execute_tuning(). Any change to a phase-affecting field invalidates
 * prior HS200 tuning and blocks ordinary data I/O until re-verified.
 */
struct qua_op_point {
	bool valid;
	bool native_clk;
	unsigned char power_mode;
	unsigned char timing;
	unsigned char bus_width;
	unsigned char signal_voltage;
	unsigned int req_clock;
	unsigned int actual_clock;
	u32 pll_code;
	u32 clkdiv;
	u32 clkena;
	struct qua_pad_drive drv;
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
	u32 dw_verid;		/* Cached before mmc_add_host() */
	u32 dw_hcon;		/* Cached before mmc_add_host() */
	u8 fifo_width;		/* Bytes per FIFO entry from HCON: 8, 4, or 0 */
	bool biu_enabled;
	bool ciu_enabled;
	bool in_reset;
	bool mmio_ready;	/* True iff biu_enabled && ciu_enabled && !in_reset */
	bool dma_needs_restart;
	bool dma_freed;
	u32 fault_flags;

	/* Clock / PLL / IOS unified operating-point state */
	u32 pll_code;
	unsigned int pll_nom_hz;
	unsigned int pll_calc_hz;
	unsigned int req_clock;
	unsigned int clock;
	u32 clkdiv;
	unsigned char timing;
	unsigned char bus_width;
	unsigned char signal_voltage;
	struct qua_op_point cur_op;
	struct qua_op_point tuned_op;
	bool reinit_saw_power_off;
	u32 reinit_cmd_mask;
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
	u8 last_tx_win_rx;	/* RX phase at which last_tx2_win / last_tx_len was measured */
	u8 last_rx_start;
	u8 last_rx_len;
	u8 last_rx_win_tx;	/* TX phase at which last_rx_win / last_rx_len was measured */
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

static inline void qua_update_mmio_ready(struct qua_rtkemmc *host)
{
	host->mmio_ready = host->biu_enabled && host->ciu_enabled &&
			   !host->in_reset;
}

static int qua_soft_reset(struct qua_rtkemmc *host)
{
	int ret, bmod_ret;

	if (!host->mmio_ready)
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

static int qua_set_pad_driving(struct qua_rtkemmc *host,
			       const struct qua_pad_drive *drv)
{
	u32 data_word, nf3;

	if (!host->mmio_ready)
		return -EIO;

	if (host->drv_valid &&
	    host->drv_cur.clk == drv->clk &&
	    host->drv_cur.cmd == drv->cmd &&
	    host->drv_cur.data == drv->data &&
	    host->drv_cur.ds == drv->ds)
		return 0;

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
	return 0;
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

	if ((tx < 0 && rx < 0) || !host->mmio_ready)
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
 * rtkemmc_set_freq(): wait !busy, verify PLL_EMMC4 POW|PLL_RSTB, gate
 * clk_en_emmc_ip, PLL_EMMC4 &= 0x06 (drop SSC_RSTB, keep PLL_RSTB/POW as-is),
 * [<A01: GROUP1_CK_SEL bit0=1], PLL_EMMC3[31:16] = code, PLL_EMMC4 |= 0x01,
 * [<A01: GROUP1_CK_SEL bit0=0], [A01+: EMMC_DUMMY_SYS ^= BIT(30)],
 * udelay(400), ungate.
 * PLL_EMMC1 (phases) and EMMC_CKGEN_CTL are intentionally not touched here.
 * Must be called from process context (uses mutex + clk_*).
 */
static int qua_set_pll(struct qua_rtkemmc *host, u32 pll_code)
{
	u32 val, pll4_keep;
	int ret = 0;

	mutex_lock(&host->state_lock);

	if (!host->mmio_ready) {
		host->clk_fail_errs++;
		host->cur_op.valid = false;
		host->fault_flags |= QUA_FAULT_CLK_FAILED;
		ret = -EIO;
		goto out_unlock;
	}

	if (host->pll_code == pll_code)
		goto out_unlock;

	/* Never gate CIU or retune PLL while card/controller remains busy. */
	ret = qua_wait_bits(host, QUA_STATUS, QUA_STATUS_BUSY, 0, 500);
	if (ret) {
		host->clk_fail_errs++;
		host->cur_op.valid = false;
		host->clock = ~0U;
		host->req_clock = ~0U;
		host->mmc->actual_clock = 0;
		host->fault_flags |= QUA_FAULT_CLK_FAILED;
		dev_err(host->dev,
			"busy timeout before PLL switch to %#x (STATUS=%#x); aborting\n",
			pll_code, qua_readl(host, QUA_STATUS));
		ret = -EBUSY;
		goto out_unlock;
	}

	/*
	 * Verify bootloader-initialized PLL power/reset bits before gating
	 * clocks. Refuse to switch rather than writing unverified PLL bits.
	 */
	pll4_keep = qua_crt_readl(host, QUA_CRT_PLL_EMMC4) &
		    (QUA_PLL4_SSC_PLL_POW | QUA_PLL4_SSC_PLL_RSTB);
	if (pll4_keep != (QUA_PLL4_SSC_PLL_POW | QUA_PLL4_SSC_PLL_RSTB)) {
		host->clk_fail_errs++;
		host->cur_op.valid = false;
		host->clock = ~0U;
		host->req_clock = ~0U;
		host->mmc->actual_clock = 0;
		host->fault_flags |= QUA_FAULT_CLK_FAILED;
		dev_err(host->dev,
			"abnormal PLL_EMMC4 state %#x (expected POW|PLL_RSTB); refusing PLL switch\n",
			pll4_keep);
		ret = -EIO;
		goto out_unlock;
	}

	clk_disable_unprepare(host->ciu_clk);
	host->ciu_enabled = false;
	qua_update_mmio_ready(host);

	qua_crt_writel(host, pll4_keep, QUA_CRT_PLL_EMMC4);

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
		host->cur_op.valid = false;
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
	qua_update_mmio_ready(host);
	qua_sb2_sync(host);

	host->pll_code = pll_code;
	host->pll_nom_hz = qua_pll_nom_rate(pll_code);
	host->pll_calc_hz = qua_pll_calc_rate(pll_code);
	host->cur_op.valid = false;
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
 * directly from the DesignWare FIFO using the width decoded from QUA_HCON
 * (SDMMC_GET_HDATA_WIDTH):
 *   - 64-bit FIFO (fifo_width == 8): entries = bytes / 8, paired 32-bit RBUS
 *     reads from QUA_DATA (+0x200) and QUA_DATA + 4 (+0x204), matching
 *     upstream DW_MMC_QUIRK_FIFO64_32.
 *   - 32-bit FIFO (fifo_width == 4): entries = bytes / 4, 32-bit reads from
 *     QUA_DATA (+0x200), matching upstream dw_mci_pull_data32.
 *   - Other HCON widths are refused with -EOPNOTSUPP.
 *
 * RTD1295 IDMAC targets 512-byte blocks; short CMD21 transfers use PIO so
 * normal DMA descriptor chains stay strictly 512-byte aligned.
 */
static int qua_read_fifo_pio(struct qua_rtkemmc *host, struct mmc_data *data,
			     size_t bytes, u32 *out_fifo_cnt)
{
	u32 buf[512 / 4];
	unsigned int entries, words, i;
	unsigned long timeout = jiffies + msecs_to_jiffies(10);
	u32 fifo_cnt;

	if (host->fifo_width != 8 && host->fifo_width != 4)
		return -EOPNOTSUPP;

	if (bytes > sizeof(buf) || (bytes % host->fifo_width))
		return -EINVAL;

	entries = bytes / host->fifo_width;
	words = bytes / 4;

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

	if (host->fifo_width == 8) {
		for (i = 0; i < words; i += 2) {
			buf[i] = qua_readl(host, QUA_DATA);
			buf[i + 1] = qua_readl(host, QUA_DATA + 4);
		}
	} else {
		for (i = 0; i < words; i++)
			buf[i] = qua_readl(host, QUA_DATA);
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

static void qua_note_reinit_cmd_ok(struct qua_rtkemmc *host,
				   const struct mmc_command *cmd)
{
	/*
	 * Track verified card-side re-enumeration after an initial-bringup
	 * HS200 failure. Runtime dual-retune failures latch
	 * QUA_FAULT_REINIT_REQUIRED (strict fail-closed) and are never cleared
	 * automatically here.
	 */
	if (!(host->fault_flags & QUA_FAULT_TUNING_LOST) ||
	    (host->fault_flags & QUA_FAULT_REINIT_REQUIRED))
		return;

	if (!host->reinit_saw_power_off ||
	    host->timing == MMC_TIMING_MMC_HS200 ||
	    (host->cur_op.valid && host->cur_op.timing == MMC_TIMING_MMC_HS200))
		return;

	switch (cmd->opcode) {
	case MMC_GO_IDLE_STATE:
		host->reinit_cmd_mask = QUA_REINIT_CMD0;
		break;
	case MMC_SEND_OP_COND:
		if ((host->reinit_cmd_mask & QUA_REINIT_CMD0) &&
		    (cmd->resp[0] & BIT(31)))
			host->reinit_cmd_mask |= QUA_REINIT_CMD1_READY;
		break;
	case MMC_ALL_SEND_CID:
		if (host->reinit_cmd_mask & QUA_REINIT_CMD1_READY)
			host->reinit_cmd_mask |= QUA_REINIT_CMD2;
		break;
	case MMC_SET_RELATIVE_ADDR:
		if (host->reinit_cmd_mask & QUA_REINIT_CMD2)
			host->reinit_cmd_mask |= QUA_REINIT_CMD3;
		break;
	case MMC_SELECT_CARD:
		if (host->reinit_cmd_mask & QUA_REINIT_CMD3)
			host->reinit_cmd_mask |= QUA_REINIT_CMD7;
		break;
	default:
		break;
	}

	if ((host->reinit_cmd_mask & QUA_REINIT_ALL_MASK) == QUA_REINIT_ALL_MASK &&
	    host->cur_op.valid &&
	    host->cur_op.actual_clock <= QUA_SDR_SAFE_FREQ) {
		host->fault_flags &= ~QUA_FAULT_TUNING_LOST;
		host->reinit_saw_power_off = false;
		host->reinit_cmd_mask = 0;
		dev_info(host->dev,
			 "verified low-speed card re-enumeration complete (timing=%s clk=%uHz); clearing TUNING_LOST\n",
			 qua_timing_name(host->cur_op.timing),
			 host->cur_op.actual_clock);
	}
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

	if (!host->mmio_ready) {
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
			if (host->fifo_width != 8 && host->fifo_width != 4)
				return cmd->error = data->error = -EOPNOTSUPP;
			if (!read || (bytes % host->fifo_width) || bytes > 512)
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
				"CMD%u PIO %s: bytes=%zu blksz=%u RINTSTS=%#x fifo_cnt=%u fifo_w=%u tx=%u rx=%u ret=%d\n",
				cmd->opcode, ret ? "err" : "ok", bytes,
				data->blksz, rint, fifo_cnt, host->fifo_width,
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
	if (!is_stop)
		qua_note_reinit_cmd_ok(host, cmd);
	return 0;
}

static int qua_hw_init(struct qua_rtkemmc *host)
{
	int ret;

	if (!host->mmio_ready)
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
	/* Force next set_ios / op-point apply to reprogram CLKDIV/CLKENA/CTYPE. */
	host->cur_op.valid = false;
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
	host->cur_op.valid = false;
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

	if (host->mmio_ready) {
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
	host->in_reset = true;
	qua_update_mmio_ready(host);
	qua_sb2_sync(host);

	if (host->biu_enabled) {
		clk_disable_unprepare(host->biu_clk);
		host->biu_enabled = false;
	}
	if (host->ciu_enabled) {
		clk_disable_unprepare(host->ciu_clk);
		host->ciu_enabled = false;
	}
	qua_update_mmio_ready(host);

	if (host->is_a01_plus)
		qua_crt_update_bits(host, QUA_CRT_SYS_DUMMY,
				    QUA_SYS_DUMMY_MAIN2, 0);

	udelay(50);

	ret = reset_control_deassert(host->rstc);
	if (!ret)
		host->in_reset = false;
	else
		dev_err(host->dev, "reset_control_deassert failed: %d\n", ret);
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

	qua_update_mmio_ready(host);

	if (ret || biu_ret || ciu_ret || !host->mmio_ready) {
		host->clk_fail_errs++;
		host->cur_op.valid = false;
		host->clock = ~0U;
		host->req_clock = ~0U;
		host->mmc->actual_clock = 0;
		host->fault_flags |= QUA_FAULT_CRT_FAILED | QUA_FAULT_CLK_FAILED;
		if (!ret)
			ret = biu_ret ? biu_ret : (ciu_ret ? ciu_ret : -EIO);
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

/*
 * Dedicated host clock/reset recovery entry reachable on power-up even after a
 * transient CIU/BIU enable or reset_deassert failure. Leaves
 * QUA_FAULT_CLK_FAILED set until the caller's operating-point programming
 * succeeds, and never clears QUA_FAULT_REINIT_REQUIRED.
 */
static int qua_recover_host_clocks(struct qua_rtkemmc *host)
{
	int ret = 0;

	mutex_lock(&host->state_lock);

	if (host->in_reset && host->rstc) {
		ret = reset_control_deassert(host->rstc);
		if (ret) {
			dev_err(host->dev,
				"host recovery: reset_control_deassert failed: %d\n",
				ret);
			goto out_fail;
		}
		host->in_reset = false;
		qua_sb2_sync(host);
	}

	if (!host->biu_enabled) {
		ret = clk_prepare_enable(host->biu_clk);
		if (ret) {
			dev_err(host->dev,
				"host recovery: biu_clk enable failed: %d\n",
				ret);
			goto out_fail;
		}
		host->biu_enabled = true;
	}

	if (!host->ciu_enabled) {
		ret = clk_prepare_enable(host->ciu_clk);
		if (ret) {
			dev_err(host->dev,
				"host recovery: ciu_clk enable failed: %d\n",
				ret);
			goto out_fail;
		}
		host->ciu_enabled = true;
	}

	qua_update_mmio_ready(host);
	if (!host->mmio_ready) {
		ret = -EIO;
		goto out_fail;
	}

	qua_sb2_sync(host);
	if (host->native_clk) {
		host->pll_code = ~0U;
		host->drv_valid = false;
	}
	ret = qua_hw_init(host);
	if (ret) {
		host->fault_flags |= QUA_FAULT_CRT_FAILED;
		goto out_unlock;
	}

	host->fault_flags &= ~QUA_FAULT_CRT_FAILED;
	goto out_unlock;

out_fail:
	qua_update_mmio_ready(host);
	host->clk_fail_errs++;
	host->cur_op.valid = false;
	host->clock = ~0U;
	host->req_clock = ~0U;
	host->mmc->actual_clock = 0;
	host->fault_flags |= QUA_FAULT_CLK_FAILED;
out_unlock:
	mutex_unlock(&host->state_lock);
	return ret;
}

static void qua_set_ios(struct mmc_host *mmc, struct mmc_ios *ios);

static bool qua_pad_drive_equal(const struct qua_pad_drive *a,
				const struct qua_pad_drive *b)
{
	return a->clk == b->clk && a->cmd == b->cmd &&
	       a->data == b->data && a->ds == b->ds;
}

static bool qua_op_point_equal(const struct qua_op_point *a,
			       const struct qua_op_point *b)
{
	if (a->native_clk != b->native_clk ||
	    a->power_mode != b->power_mode ||
	    a->timing != b->timing ||
	    a->bus_width != b->bus_width ||
	    a->signal_voltage != b->signal_voltage ||
	    a->clkdiv != b->clkdiv ||
	    a->clkena != b->clkena ||
	    a->actual_clock != b->actual_clock)
		return false;

	if (a->native_clk &&
	    (a->pll_code != b->pll_code || !qua_pad_drive_equal(&a->drv, &b->drv)))
		return false;

	return true;
}

/*
 * Check whether two HS200 operating points are electrically identical for the
 * purpose of keeping a previously verified TX/RX phase pair.
 */
static bool qua_op_point_tuning_matches(const struct qua_op_point *a,
					const struct qua_op_point *b)
{
	return a->valid && b->valid &&
	       a->native_clk && b->native_clk &&
	       a->power_mode != MMC_POWER_OFF &&
	       b->power_mode != MMC_POWER_OFF &&
	       a->timing == MMC_TIMING_MMC_HS200 &&
	       b->timing == MMC_TIMING_MMC_HS200 &&
	       a->pll_code == b->pll_code &&
	       a->clkdiv == b->clkdiv &&
	       a->clkena == b->clkena &&
	       a->bus_width == b->bus_width &&
	       a->signal_voltage == b->signal_voltage &&
	       qua_pad_drive_equal(&a->drv, &b->drv);
}

static bool qua_hs200_op_verified(const struct qua_rtkemmc *host)
{
	return host->hs200_tuned &&
	       !(host->fault_flags & (QUA_FAULT_TUNING_LOST |
				      QUA_FAULT_REINIT_REQUIRED |
				      QUA_FAULT_CLK_FAILED |
				      QUA_FAULT_CRT_FAILED)) &&
	       qua_op_point_tuning_matches(&host->cur_op, &host->tuned_op);
}

/*
 * Fault & operating-point isolation gate:
 * 1. Refuse all requests if MMIO is unavailable or clocks/CRT are faulted.
 * 2. Refuse any data request when DMA is stuck.
 * 3. When QUA_FAULT_REINIT_REQUIRED is latched (runtime HS200 dual retune
 *    failure), stay strictly fail-closed: permit only non-data status/stop/idle
 *    commands, never block I/O or HS200 retuning.
 * 4. When QUA_FAULT_TUNING_LOST is set (initial-bringup HS200 fallback), allow
 *    only low-speed card re-enumeration commands until CMD0/1/2/3/7 succeed at
 *    <= 25 MHz SDR; reject ordinary block reads/writes.
 * 5. In HS200 timing whenever the current operating point has not been
 *    verified by tuning (e.g. after any clock/PLL/width/pad change), forbid
 *    ordinary data I/O while permitting init/status/CMD6/CMD13/CMD21/abort.
 */
static bool qua_request_allowed_in_fault(struct qua_rtkemmc *host,
					 struct mmc_request *mrq)
{
	u32 opcode = mrq->cmd->opcode;
	bool in_hs200 = host->timing == MMC_TIMING_MMC_HS200 ||
			(host->cur_op.valid &&
			 host->cur_op.timing == MMC_TIMING_MMC_HS200);

	if (!host->mmio_ready ||
	    (host->fault_flags & (QUA_FAULT_CRT_FAILED | QUA_FAULT_CLK_FAILED)))
		return false;

	if ((host->fault_flags & QUA_FAULT_DMA_STUCK) && mrq->data)
		return false;

	if (host->fault_flags & QUA_FAULT_REINIT_REQUIRED) {
		if (!mrq->data && !mrq->sbc &&
		    (opcode == MMC_GO_IDLE_STATE ||
		     opcode == MMC_STOP_TRANSMISSION ||
		     opcode == MMC_SEND_STATUS))
			return true;
		return false;
	}

	if (host->fault_flags & QUA_FAULT_TUNING_LOST) {
		if (in_hs200) {
			if (!mrq->data && !mrq->sbc &&
			    (opcode == MMC_GO_IDLE_STATE ||
			     opcode == MMC_STOP_TRANSMISSION ||
			     opcode == MMC_SEND_STATUS))
				return true;
			return false;
		}
		if (!mrq->data && !mrq->sbc) {
			switch (opcode) {
			case MMC_GO_IDLE_STATE:
			case MMC_SEND_OP_COND:
			case MMC_ALL_SEND_CID:
			case MMC_SET_RELATIVE_ADDR:
			case MMC_SWITCH:
			case MMC_SELECT_CARD:
			case MMC_SEND_CSD:
			case MMC_STOP_TRANSMISSION:
			case MMC_SEND_STATUS:
				return true;
			default:
				return false;
			}
		}
		if (mrq->data && !mrq->sbc &&
		    opcode == MMC_SEND_EXT_CSD &&
		    (mrq->data->flags & MMC_DATA_READ))
			return true;
		return false;
	}

	if (in_hs200 && !qua_hs200_op_verified(host)) {
		if (host->tuning &&
		    (opcode == MMC_SEND_TUNING_BLOCK_HS200 ||
		     opcode == MMC_STOP_TRANSMISSION))
			return true;
		if (!mrq->data && !mrq->sbc &&
		    (opcode == MMC_GO_IDLE_STATE ||
		     opcode == MMC_SWITCH ||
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
				    "rejecting CMD%u (data=%d) due to host fault_flags=%#x timing=%s tuned=%d\n",
				    mrq->cmd->opcode, !!mrq->data,
				    host->fault_flags,
				    qua_timing_name(host->timing),
				    qua_hs200_op_verified(host));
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
				if (qua_hs200_op_verified(host))
					qua_set_phase(host, host->tx_phase,
						      host->rx_phase);
				if (host->mmio_ready &&
				    !(host->fault_flags &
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
			    (host->mmio_ready &&
			     (qua_readl(host, QUA_STATUS) & QUA_STATUS_BUSY))) {
				if (!qua_crt_reset(host)) {
					qua_set_ios(host->mmc, &host->mmc->ios);
					if (qua_hs200_op_verified(host))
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

/*
 * Program DW-MSHC CLKDIV/CLKENA for a precomputed operating point.
 * Rejects busy timeouts cleanly instead of switching clocks while busy.
 */
static int qua_update_clock(struct qua_rtkemmc *host, u32 div, u32 clkena,
			    unsigned int req_clock, unsigned int actual_clock)
{
	u32 readback = ~0U;
	int attempt, ret;

	if (!host->mmio_ready) {
		host->clk_fail_errs++;
		host->cur_op.valid = false;
		host->clock = ~0U;
		host->req_clock = ~0U;
		host->mmc->actual_clock = 0;
		host->fault_flags |= QUA_FAULT_CLK_FAILED;
		return -EIO;
	}

	if (!req_clock || !clkena) {
		qua_writel(host, 0, QUA_CLKENA);
		ret = qua_update_clk_cmd(host, false);
		if (ret) {
			host->cur_op.valid = false;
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

	for (attempt = 0; attempt < 2; attempt++) {
		int rb;

		ret = qua_wait_bits(host, QUA_STATUS, QUA_STATUS_BUSY, 0, 500);
		if (ret) {
			host->clk_fail_errs++;
			dev_err(host->dev,
				"busy timeout before clock update to %u Hz (STATUS=%#x)\n",
				req_clock, qua_readl(host, QUA_STATUS));
			goto retry_reset;
		}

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
		host->req_clock = req_clock;
		host->clkdiv = div;
		host->clock = actual_clock;
		host->mmc->actual_clock = actual_clock;
		host->fault_flags &= ~QUA_FAULT_CLK_FAILED;
		return 0;

retry_reset:
		if (attempt == 0) {
			dev_warn(host->dev,
				 "clock switch to %u Hz (div=%u) failed, soft-resetting\n",
				 req_clock, div);
			if (qua_soft_reset(host))
				break;
		}
	}

	host->cur_op.valid = false;
	host->clock = ~0U;
	host->req_clock = ~0U;
	host->mmc->actual_clock = 0;
	host->fault_flags |= QUA_FAULT_CLK_FAILED;
	return ret;
}

static void qua_log_ios(struct qua_rtkemmc *host, const struct qua_op_point *op)
{
	u32 key = ((u32)op->timing << 24) |
		  ((u32)op->bus_width << 20) |
		  ((u32)op->signal_voltage << 16) |
		  ((u32)(host->pll_code & 0xff) << 8) |
		  (host->clkdiv & 0xff);

	if (host->ios_logged && key == host->last_logged_ios_key)
		return;

	host->last_logged_ios_key = key;
	host->ios_logged = true;

	dev_info(host->dev,
		 "ios: timing=%s width=%u-bit vccq=%s req=%uHz act=%uHz (pll=%#x nom=%uMHz calc=%uHz div=%u%s ckgen=%#x tx=%u rx=%u)\n",
		 qua_timing_name(op->timing),
		 qua_bus_width_bits(op->bus_width),
		 qua_voltage_name(op->signal_voltage),
		 op->req_clock, host->clock,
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

/*
 * Single source of truth for computing controller operating points across
 * qua_set_ios() and qua_execute_tuning().
 *
 * Uses exact calculated PLL frequency (qua_pll_calc_rate) for divider math so
 * software-calculated clock output never exceeds an explicit frequency cap.
 * HS200 always uses PLL 0xa6 and S2 pad drive regardless of frequency cap so
 * set_ios() and execute_tuning() can never disagree on the operating point.
 */
static int qua_compute_op_point(struct qua_rtkemmc *host,
				const struct mmc_ios *ios,
				struct qua_op_point *op)
{
	unsigned long base_hz;

	memset(op, 0, sizeof(*op));
	op->native_clk = host->native_clk;
	op->power_mode = ios->power_mode;
	op->timing = ios->timing;
	op->bus_width = ios->bus_width;
	op->signal_voltage = ios->signal_voltage;
	op->req_clock = ios->clock;

	if (ios->power_mode == MMC_POWER_OFF) {
		op->pll_code = QUA_PLL_CODE_80M;
		op->drv = qua_drv_legacy;
		op->clkdiv = 0;
		op->clkena = 0;
		op->actual_clock = 0;
		op->valid = true;
		return 0;
	}

	if (!host->native_clk) {
		/* Pre-HS200 legacy-ciu mode: divide ciu_clk only. */
		op->pll_code = host->pll_code;
		if (!ios->clock) {
			op->clkdiv = 0;
			op->clkena = 0;
			op->actual_clock = 0;
			op->valid = true;
			return 0;
		}
		base_hz = clk_get_rate(host->ciu_clk);
		if (!base_hz)
			return -EINVAL;
		op->clkdiv = clamp_t(u32, DIV_ROUND_UP(base_hz, 2 * ios->clock),
				     1, 0xff);
		op->clkena = QUA_CLKENA_CCLK_EN | QUA_CLKENA_CCLK_LP;
		op->actual_clock = (unsigned int)(base_hz / (2 * op->clkdiv));
		op->valid = true;
		return 0;
	}

	if (ios->timing == MMC_TIMING_MMC_HS200) {
		op->pll_code = QUA_PLL_CODE_200M;
		op->drv = *qua_drv_s2(host);
		op->clkena = ios->clock ? QUA_CLKENA_CCLK_EN : 0;
	} else if (ios->timing == MMC_TIMING_LEGACY && ios->clock <= 400000) {
		op->pll_code = QUA_PLL_CODE_80M;
		op->drv = qua_drv_legacy;
		op->clkena = ios->clock ?
			     (QUA_CLKENA_CCLK_EN | QUA_CLKENA_CCLK_LP) : 0;
	} else {
		op->pll_code = QUA_PLL_CODE_100M;
		op->drv = *qua_drv_s0(host);
		op->clkena = ios->clock ?
			     (QUA_CLKENA_CCLK_EN | QUA_CLKENA_CCLK_LP) : 0;
	}

	if (!ios->clock) {
		op->clkdiv = 0;
		op->actual_clock = 0;
		op->valid = true;
		return 0;
	}

	base_hz = qua_pll_calc_rate(op->pll_code);
	if (ios->timing == MMC_TIMING_MMC_HS200 && ios->clock >= base_hz) {
		op->clkdiv = 0;
		op->actual_clock = (unsigned int)base_hz;
	} else {
		op->clkdiv = clamp_t(u32, DIV_ROUND_UP(base_hz, 2 * ios->clock),
				     1, 0xff);
		op->actual_clock = (unsigned int)(base_hz / (2 * op->clkdiv));
	}

	op->valid = true;
	return 0;
}

static int qua_apply_op_point(struct qua_rtkemmc *host,
			      const struct qua_op_point *target)
{
	int ret;

	/* Idempotency: identical active operating point is a clean no-op. */
	if (host->mmio_ready && host->cur_op.valid &&
	    qua_op_point_equal(&host->cur_op, target) &&
	    !(host->fault_flags & (QUA_FAULT_CLK_FAILED | QUA_FAULT_CRT_FAILED)))
		return 0;

	if (!host->mmio_ready) {
		host->cur_op.valid = false;
		host->clock = ~0U;
		host->req_clock = ~0U;
		host->mmc->actual_clock = 0;
		host->fault_flags |= QUA_FAULT_CLK_FAILED;
		return -EIO;
	}

	/*
	 * Any change that does not match the tuned HS200 operating point
	 * immediately invalidates hs200_tuned so unverified I/O is blocked.
	 */
	if (host->hs200_tuned &&
	    !qua_op_point_tuning_matches(target, &host->tuned_op)) {
		host->hs200_tuned = false;
		host->tuned_op.valid = false;
	}

	if (!target->native_clk) {
		/*
		 * Pre-HS200 path (default DTB / hs200=0): identical register
		 * footprint to the validated baseline -- PWREN, CTYPE and
		 * DW-MSHC divider only. PLL, phases and pads stay untouched.
		 */
		qua_writel(host, target->power_mode == MMC_POWER_OFF ? 0 : 1,
			   QUA_PWREN);
		qua_set_bus_width(host, target->bus_width);
		ret = qua_update_clock(host, target->clkdiv, target->clkena,
				       target->req_clock, target->actual_clock);
		if (ret)
			return ret;
		host->cur_op = *target;
		host->cur_op.valid = true;
		if (target->req_clock)
			qua_log_ios(host, target);
		return 0;
	}

	if (target->power_mode == MMC_POWER_OFF) {
		host->hs200_tuned = false;
		host->tuned_op.valid = false;
		ret = qua_update_clock(host, 0, 0, 0, 0);
		if (ret || !host->mmio_ready)
			return ret ? ret : -EIO;
		qua_writel(host, 0, QUA_PWREN);
		qua_set_phase(host, 0, 0);
		ret = qua_set_pll(host, target->pll_code);
		if (ret || !host->mmio_ready) {
			/* Stop immediately: never perform MMIO after PLL/CIU failure. */
			dev_err(host->dev,
				"power-off PLL switch to %#x failed (%d); stopping further MMIO\n",
				target->pll_code, ret);
			return ret ? ret : -EIO;
		}
		ret = qua_set_pad_driving(host, &target->drv);
		if (ret)
			return ret;
		host->cur_op = *target;
		host->cur_op.valid = true;
		return 0;
	}

	qua_writel(host, 1, QUA_PWREN);
	qua_writel(host, 0, QUA_DDR_REG);
	qua_writel(host, 0, QUA_DQS_CTRL1);
	qua_writel(host, 0, QUA_PAD_CTL); /* Fixed 1.8 V pads */
	qua_writel(host, QUA_UHS_18V, QUA_UHSREG);
	qua_set_bus_width(host, target->bus_width);

	if (target->pll_code != host->pll_code) {
		if (target->timing != MMC_TIMING_MMC_HS200 &&
		    (host->tx_phase || host->rx_phase))
			qua_set_phase(host, 0, 0);
		ret = qua_set_pll(host, target->pll_code);
		if (ret || !host->mmio_ready) {
			dev_err(host->dev,
				"op-point PLL switch to %#x failed (%d); isolating I/O\n",
				target->pll_code, ret);
			return ret ? ret : -EIO;
		}
	} else if (target->timing != MMC_TIMING_MMC_HS200 &&
		   (host->tx_phase || host->rx_phase)) {
		qua_set_phase(host, 0, 0);
	}

	ret = qua_set_pad_driving(host, &target->drv);
	if (ret)
		return ret;

	ret = qua_update_clock(host, target->clkdiv, target->clkena,
			       target->req_clock, target->actual_clock);
	if (ret) {
		dev_err(host->dev,
			"op-point clock update to %u Hz failed (%d); isolating I/O\n",
			target->req_clock, ret);
		return ret;
	}

	host->cur_op = *target;
	host->cur_op.valid = true;
	if (target->req_clock)
		qua_log_ios(host, target);
	return 0;
}

static void qua_set_ios(struct mmc_host *mmc, struct mmc_ios *ios)
{
	struct qua_rtkemmc *host = mmc_priv(mmc);
	struct qua_op_point target;
	int ret;

	host->timing = ios->timing;
	host->bus_width = ios->bus_width;
	host->signal_voltage = ios->signal_voltage;

	/*
	 * POWER_OFF alone NEVER clears QUA_FAULT_TUNING_LOST or
	 * QUA_FAULT_REINIT_REQUIRED. For initial-bringup fallback
	 * (TUNING_LOST without REINIT_REQUIRED), record that a power-off cycle
	 * started and reset the verified card-command milestones.
	 */
	if (ios->power_mode == MMC_POWER_OFF &&
	    (host->fault_flags & QUA_FAULT_TUNING_LOST) &&
	    !(host->fault_flags & QUA_FAULT_REINIT_REQUIRED)) {
		host->reinit_saw_power_off = true;
		host->reinit_cmd_mask = 0;
	}

	/*
	 * Dedicated host clock/reset recovery entry on power-up after a
	 * transient CIU/BIU or CRT failure.
	 */
	if (ios->power_mode != MMC_POWER_OFF &&
	    (!host->mmio_ready ||
	     (host->fault_flags & (QUA_FAULT_CLK_FAILED | QUA_FAULT_CRT_FAILED)))) {
		ret = qua_recover_host_clocks(host);
		if (ret)
			return;
	}

	if (!host->mmio_ready) {
		host->cur_op.valid = false;
		host->clock = ~0U;
		host->req_clock = ~0U;
		mmc->actual_clock = 0;
		host->fault_flags |= QUA_FAULT_CLK_FAILED;
		return;
	}

	ret = qua_compute_op_point(host, ios, &target);
	if (ret) {
		host->cur_op.valid = false;
		host->clock = ~0U;
		host->req_clock = ~0U;
		mmc->actual_clock = 0;
		host->fault_flags |= QUA_FAULT_CLK_FAILED;
		return;
	}

	qua_apply_op_point(host, &target);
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

	if (!host->mmio_ready)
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
 * Measure the contiguous circular run of passing taps that actually contains
 * @phase. Guarantees reported window width is measured at the exact chosen
 * coordinate rather than a different cross-section.
 */
static void qua_phase_run_at(u32 window, u8 phase, u8 *out_start, u8 *out_len)
{
	u8 p = phase & (QUA_NR_PHASES - 1);
	u8 start = p, len = 0;

	if (!(window & BIT(p))) {
		if (out_start)
			*out_start = p;
		if (out_len)
			*out_len = 0;
		return;
	}

	if (window == GENMASK(QUA_NR_PHASES - 1, 0)) {
		if (out_start)
			*out_start = 0;
		if (out_len)
			*out_len = QUA_NR_PHASES;
		return;
	}

	while (window & BIT((start - 1) & (QUA_NR_PHASES - 1)))
		start = (start - 1) & (QUA_NR_PHASES - 1);

	while (len < QUA_NR_PHASES &&
	       (window & BIT((start + len) & (QUA_NR_PHASES - 1))))
		len++;

	if (out_start)
		*out_start = start;
	if (out_len)
		*out_len = len;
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
 * semantics for the DT "phase_tuning = <tx rx>" switches while verifying BOTH
 * TX and RX contiguous margins at the exact final (best_tx, best_rx) point:
 *   - if RX changes after TX refinement, TX is re-swept at the final RX so
 *     tx_len is NEVER carried over from an earlier RX cross-section;
 *   - inherited <0 0> phases cannot bypass min_tuning_window > 1 without
 *     measuring both cross-sections;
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
	u8 tx_win_rx = start_rx, rx_win_tx = start_tx;
	u8 st, len, best_len = 0;
	int best_tx = start_tx, best_rx = start_rx, best, prev_tx;
	int rx, err = -EIO;

	if (!tx_tune && !rx_tune) {
		err = qua_verify_phases(mmc, opcode, start_tx, start_rx, 3);
		if (!err && min_win > 1) {
			/* Never accept unmeasured inherited phases when min_win > 1. */
			err = qua_sweep_tx(mmc, opcode, start_rx, false, 0,
					   &tx2_win);
			if (!err)
				err = qua_sweep_rx(mmc, opcode, start_tx,
						   &rx_win);
			if (!err) {
				qua_phase_run_at(tx2_win, start_tx,
						 &tx_start, &tx_len);
				qua_phase_run_at(rx_win, start_rx,
						 &rx_start, &rx_len);
				tx_win_rx = start_rx;
				rx_win_tx = start_tx;
				if (tx_len < min_win || rx_len < min_win)
					err = -EIO;
			}
		}
		if (!err) {
			host->last_tx_win = tx2_win;
			host->last_tx2_win = tx2_win;
			host->last_rx_win = rx_win;
			host->last_tx_start = min_win > 1 ? tx_start : start_tx;
			host->last_tx_len = tx_len;
			host->last_tx_win_rx = start_rx;
			host->last_rx_start = min_win > 1 ? rx_start : start_rx;
			host->last_rx_len = rx_len;
			host->last_rx_win_tx = start_tx;
			host->last_tuning_inherited = true;
			dev_info(host->dev,
				 "HS200 inherited phases TX=%d RX=%d verified (phase_tuning=<0 0>, tx_len=%u rx_len=%u)\n",
				 start_tx, start_rx, tx_len, rx_len);
			return 0;
		}
		dev_warn(host->dev,
			 "HS200 inherited phases TX=%d RX=%d failed (%d, tx_len=%u rx_len=%u min=%u), running full sweep\n",
			 start_tx, start_rx, err, tx_len, rx_len, min_win);
		tx_tune = true;
		rx_tune = true;
		tx2_win = 0;
		rx_win = 0;
		tx_len = 0;
		rx_len = 0;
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
		rx_win_tx = best_tx;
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
	 * If final TX changes, re-sweep RX at final TX AND then re-measure TX
	 * at the exact final RX so both axes' reported windows and margins are
	 * measured at the final (best_tx, best_rx) operating point.
	 */
	if (tx_tune) {
		prev_tx = best_tx;
		err = qua_sweep_tx(mmc, opcode, best_rx, false, tx_win, &tx2_win);
		if (err)
			goto fail;
		tx_win_rx = best_rx;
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
			rx_win_tx = best_tx;
			best_rx = qua_find_best_phase(rx_win, &rx_start, &rx_len);
			if (best_rx < 0) {
				err = -EIO;
				goto fail;
			}
		}

		/*
		 * Always measure the true TX cross-section at the exact final
		 * best_rx if RX changed after TX refinement (or if only a
		 * subset mask was scanned).
		 */
		if (tx_win_rx != best_rx || tx_win != GENMASK(QUA_NR_PHASES - 1, 0)) {
			err = qua_sweep_tx(mmc, opcode, best_rx, false, 0, &tx2_win);
			if (err)
				goto fail;
			tx_win_rx = best_rx;
		}
		qua_phase_run_at(tx2_win, best_tx, &tx_start, &tx_len);
	} else if (min_win > 1) {
		err = qua_sweep_tx(mmc, opcode, best_rx, false, 0, &tx2_win);
		if (err)
			goto fail;
		tx_win_rx = best_rx;
		qua_phase_run_at(tx2_win, best_tx, &tx_start, &tx_len);
	}

	if (rx_tune) {
		qua_phase_run_at(rx_win, best_rx, &rx_start, &rx_len);
	} else if (min_win > 1) {
		err = qua_sweep_rx(mmc, opcode, best_tx, &rx_win);
		if (err)
			goto fail;
		rx_win_tx = best_tx;
		qua_phase_run_at(rx_win, best_rx, &rx_start, &rx_len);
	}

	if (((tx_tune || min_win > 1) && tx_len < min_win) ||
	    ((rx_tune || min_win > 1) && rx_len < min_win)) {
		dev_err(host->dev,
			"HS200 tuning window at final (TX=%d,RX=%d) below min_tuning_window=%u: tx_len=%u@RX=%u rx_len=%u@TX=%u\n",
			best_tx, best_rx, min_win,
			tx_len, tx_win_rx, rx_len, rx_win_tx);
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
	host->last_tx_win_rx = tx_win_rx;
	host->last_rx_start = rx_start;
	host->last_rx_len = rx_len;
	host->last_rx_win_tx = rx_win_tx;
	host->last_tuning_inherited = false;

	dev_info(host->dev,
		 "HS200 tuning OK: TX %s@RX=%u win=%#010x final=%#010x (start=%u len=%u -> %d), RX %s@TX=%u win=%#010x (start=%u len=%u -> %d), PLL1=%#08x PLL3=%#08x CKGEN=%#08x CLKDIV=%#x\n",
		 tx_tune ? "swept" : "inherited", tx_win_rx, tx_win, tx2_win,
		 tx_start, tx_len, best_tx,
		 rx_tune ? "swept" : "inherited", rx_win_tx, rx_win,
		 rx_start, rx_len, best_rx,
		 qua_crt_readl(host, QUA_CRT_PLL_EMMC1),
		 qua_crt_readl(host, QUA_CRT_PLL_EMMC3),
		 qua_readl(host, QUA_CKGEN_CTL),
		 qua_readl(host, QUA_CLKDIV));
	if ((tx_tune && tx_len < 3) || (rx_tune && rx_len < 3))
		dev_warn(host->dev,
			 "HS200 tuning narrow eye warning at (TX=%d,RX=%d): tx_len=%u@RX=%u rx_len=%u@TX=%u\n",
			 best_tx, best_rx, tx_len, tx_win_rx, rx_len, rx_win_tx);
	return 0;

fail:
	host->last_tx_win = tx_win;
	host->last_tx2_win = tx2_win;
	host->last_rx_win = rx_win;
	host->last_tx_start = tx_start;
	host->last_tx_len = tx_len;
	host->last_tx_win_rx = tx_win_rx;
	host->last_rx_start = rx_start;
	host->last_rx_len = rx_len;
	host->last_rx_win_tx = best_tx >= 0 ? best_tx : 0;
	host->last_tuning_inherited = false;
	dev_err(host->dev,
		"HS200 tuning failed (err=%d): TX@RX=%u win=%#010x final=%#010x (len=%u) RX@TX=%u win=%#010x (len=%u) PLL1=%#08x PLL3=%#08x CKGEN=%#08x\n",
		err, tx_win_rx, tx_win, tx2_win, tx_len,
		host->last_rx_win_tx, rx_win, rx_len,
		qua_crt_readl(host, QUA_CRT_PLL_EMMC1),
		qua_crt_readl(host, QUA_CRT_PLL_EMMC3),
		qua_readl(host, QUA_CKGEN_CTL));
	return err ? err : -EIO;
}

/*
 * Program the HS200 operating point using the EXACT SAME unified operating
 * point resolver as qua_set_ios() so set_ios() and execute_tuning() can never
 * disagree on PLL, divider, pad drive, or frequency caps.
 */
static int qua_enter_hs200_clock(struct qua_rtkemmc *host)
{
	struct mmc_host *mmc = host->mmc;
	struct mmc_ios ios = mmc->ios;
	struct qua_op_point op;
	int ret;

	ios.power_mode = MMC_POWER_ON;
	ios.timing = MMC_TIMING_MMC_HS200;
	ios.signal_voltage = MMC_SIGNAL_VOLTAGE_180;
	if (!ios.bus_width)
		ios.bus_width = host->bus_width ? host->bus_width : MMC_BUS_WIDTH_8;
	if (!ios.clock)
		ios.clock = min(mmc->f_max, QUA_PLL_NOM_200M);
	else if (mmc->f_max)
		ios.clock = min(ios.clock, mmc->f_max);

	host->timing = ios.timing;
	host->bus_width = ios.bus_width;
	host->signal_voltage = ios.signal_voltage;

	ret = qua_compute_op_point(host, &ios, &op);
	if (ret)
		return ret;

	return qua_apply_op_point(host, &op);
}

/*
 * Standard HS200 tuning via CMD21 (MMC_SEND_TUNING_BLOCK_HS200) and the
 * JEDEC 128-byte (8-bit) / 64-byte (4-bit) tuning block pattern.
 *
 * Fail-closed state machine:
 *   - Mutually exclusive with QUA_FAULT_REINIT_REQUIRED and cleared HS200 caps:
 *     once runtime retuning fails both sweep and previous-phase verification,
 *     a second retune attempt is immediately rejected (-EIO) and cannot bypass
 *     the 25 MHz downgrade.
 *   - Runtime retune dual failure latches QUA_FAULT_REINIT_REQUIRED (fail-closed
 *     until controlled reboot, because Qua Station lacks hardware eMMC power-cut
 *     or RST_n control) and does NOT call mmc_retune_needed().
 *   - Initial bring-up failure drops HS200 caps, caps f_max = 25 MHz, and sets
 *     QUA_FAULT_TUNING_LOST until Core completes verified low-speed card
 *     re-enumeration (POWER_OFF + CMD0/1/2/3/7 at <= 25 MHz SDR).
 */
static int qua_execute_tuning(struct mmc_host *mmc, u32 opcode)
{
	struct qua_rtkemmc *host = mmc_priv(mmc);
	bool is_retune = !mmc->doing_init_tune;
	bool prev_valid = qua_hs200_op_verified(host);
	struct qua_op_point prev_op = host->tuned_op;
	u8 prev_tx = host->tx_phase;
	u8 prev_rx = host->rx_phase;
	int start_tx, start_rx, err;

	if (opcode != MMC_SEND_TUNING_BLOCK_HS200 || !host->native_clk)
		return -EINVAL;

	if ((host->fault_flags & QUA_FAULT_REINIT_REQUIRED) ||
	    !(mmc->caps2 & MMC_CAP2_HS200_1_8V_SDR)) {
		host->fault_rejects++;
		dev_err(host->dev,
			"refusing HS200 tuning: caps2=%#x fault_flags=%#x (reinit/reboot required)\n",
			mmc->caps2, host->fault_flags);
		return -EIO;
	}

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

	/* Previous phases only apply if the HS200 operating point did not change. */
	if (prev_valid && !qua_op_point_tuning_matches(&host->cur_op, &prev_op))
		prev_valid = false;

	host->tuning = true;
	host->hs200_tuned = false;
	host->tuned_op.valid = false;
	err = qua_tuning_search(mmc, opcode, start_tx, start_rx, is_retune);
	if (err) {
		if (!qua_soft_reset(host))
			mmc_send_abort_tuning(mmc, opcode);

		if (!is_retune && mmc->card) {
			dev_warn(host->dev,
				 "HS200 re-init tuning failed, retrying after CRT reset\n");
			if (!qua_crt_reset(host)) {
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

	if (!err && host->cur_op.valid &&
	    !(host->fault_flags & (QUA_FAULT_CLK_FAILED | QUA_FAULT_CRT_FAILED))) {
		host->hs200_tuned = true;
		host->tuned_op = host->cur_op;
		host->fault_flags &= ~QUA_FAULT_TUNING_LOST;
		return 0;
	}

fail_after_search:
	if (is_retune) {
		if (prev_valid && host->cur_op.valid &&
		    qua_op_point_tuning_matches(&host->cur_op, &prev_op) &&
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
					host->tuned_op = host->cur_op;
					host->fault_flags &= ~QUA_FAULT_TUNING_LOST;
					return 0;
				}
			}
		}

		/*
		 * Fail-closed runtime HS200 fault isolation:
		 * Qua Station has no controllable eMMC vmmc power-cut or RST_n
		 * GPIO, so reliable in-place card-side HS200->SDR downgrade
		 * cannot be guaranteed after dual retune failure. Latch
		 * QUA_FAULT_REINIT_REQUIRED, drop HS200 caps, cap f_max to
		 * 25 MHz, do NOT call mmc_retune_needed(), and keep all block
		 * I/O isolated until a controlled reboot.
		 */
		dev_err(host->dev,
			"HS200 runtime retune failed (prev TX=%u RX=%u valid=%d); latching fail-closed isolation until controlled reboot\n",
			prev_tx, prev_rx, prev_valid);
		host->hs200_tuned = false;
		host->tuned_op.valid = false;
		host->fault_flags |= QUA_FAULT_TUNING_LOST | QUA_FAULT_REINIT_REQUIRED;
		mmc->caps2 &= ~MMC_CAP2_HS200;
		mmc->f_max = min(mmc->f_max, QUA_SDR_SAFE_FREQ);
		qua_soft_reset(host);
		return -EIO;
	}

	/*
	 * Initial bring-up failure (before block device registration): drop
	 * HS200 capability, cap f_max to 25 MHz, and keep QUA_FAULT_TUNING_LOST
	 * asserted until Core completes verified low-speed card re-enumeration
	 * (POWER_OFF + CMD0/1/2/3/7 at <= 25 MHz SDR).
	 */
	dev_warn(host->dev,
		 "initial HS200 tuning failed; disabling HS200 capability and requiring verified 25 MHz SDR re-enumeration\n");
	mmc->caps2 &= ~MMC_CAP2_HS200;
	mmc->f_max = min(mmc->f_max, QUA_SDR_SAFE_FREQ);
	host->hs200_tuned = false;
	host->tuned_op.valid = false;
	host->fault_flags |= QUA_FAULT_TUNING_LOST;
	host->reinit_saw_power_off = false;
	host->reinit_cmd_mask = 0;
	if (host->mmio_ready) {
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

	if (!host->mmio_ready)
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
	seq_printf(s, "clocks_enabled:  biu=%s ciu=%s in_reset=%s mmio_ready=%s rstc=%s\n",
		   host->biu_enabled ? "on" : "off",
		   host->ciu_enabled ? "on" : "off",
		   host->in_reset ? "yes" : "no",
		   host->mmio_ready ? "yes" : "no",
		   host->rstc ? "bound" : "none");
	seq_printf(s, "dw_cached:       verid=%#010x hcon=%#010x hdata_width=%u fifo_width=%uB\n",
		   host->dw_verid, host->dw_hcon,
		   QUA_HCON_HDATA_WIDTH(host->dw_hcon), host->fifo_width);
	seq_printf(s, "fault_flags:     %#x (rejects=%lu reinit_mask=%#x)\n",
		   host->fault_flags, host->fault_rejects,
		   host->reinit_cmd_mask);
	seq_printf(s, "caps:            %#010x\n", mmc->caps);
	seq_printf(s, "caps2:           %#010x (HS200_1_8V: %s)\n",
		   mmc->caps2,
		   (mmc->caps2 & MMC_CAP2_HS200_1_8V_SDR) ? "yes" : "no");
	seq_printf(s, "f_min/f_max:     %u / %u Hz\n", mmc->f_min, mmc->f_max);
	seq_printf(s, "clock_mode:      %s (speed-step=%d phase_tuning=<%d %d>)\n",
		   host->native_clk ? "native-pll" : "legacy-ciu",
		   host->speed_step, host->dt_tx_tuning, host->dt_rx_tuning);
	seq_printf(s, "timing:          %s (op_valid=%s hs200_verified=%s)\n",
		   qua_timing_name(host->timing),
		   host->cur_op.valid ? "yes" : "no",
		   qua_hs200_op_verified(host) ? "yes" : "no");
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

	if (host->mmio_ready) {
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
		seq_puts(s, "emmc_mmio:       <skipped: clocks gated or in reset>\n");
	}

	seq_printf(s, "boot_phases:     TX=%u RX=%u\n",
		   host->boot_tx_phase, host->boot_rx_phase);
	seq_printf(s, "active_phases:   TX=%u RX=%u (hs200_tuned=%s mode=%s)\n",
		   host->tx_phase, host->rx_phase,
		   host->hs200_tuned ? "yes" : "no",
		   host->last_tuning_inherited ? "inherited" : "swept");
	seq_printf(s, "tx_window:       %#010x (final=%#010x at_rx=%u start=%u len=%u)\n",
		   host->last_tx_win, host->last_tx2_win,
		   host->last_tx_win_rx, host->last_tx_start,
		   host->last_tx_len);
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
	u32 pll1, hdata_width;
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
	host->in_reset = false;
	qua_update_mmio_ready(host);

	/*
	 * Cache VERID and HCON before mmc_add_host() so probe logging never
	 * races with async MMC core clock gating, and decode FIFO data width
	 * consistently with upstream dw_mmc (SDMMC_GET_HDATA_WIDTH).
	 */
	host->dw_verid = qua_readl(host, QUA_VERID);
	host->dw_hcon = qua_readl(host, QUA_HCON);
	hdata_width = QUA_HCON_HDATA_WIDTH(host->dw_hcon);
	if (hdata_width == 2) {
		host->fifo_width = 8;
	} else if (hdata_width == 1) {
		host->fifo_width = 4;
	} else {
		host->fifo_width = 0;
		host->fault_flags |= QUA_FAULT_HCON_UNSUPPORTED;
		dev_err(dev,
			"unsupported DW-MSHC HCON=%#010x HDATA_WIDTH=%u; refusing HS200 PIO tuning\n",
			host->dw_hcon, hdata_width);
	}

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

	/*
	 * Refuse native PLL/HS200 switching if silicon revision is unknown or
	 * HCON reports an unsupported FIFO width for CMD21 PIO.
	 */
	if (!host->chip_rev_valid || !host->fifo_width)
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
		 "RTD1295 native eMMC (DW %04x, HCON %#x fifo=%uB, rev %#x): 512 KiB DMA bounce, hs200=%s (param=%d speed-step=%d), clk=%s, rstc=%s, f_max=%u Hz, boot phases TX=%u RX=%u, phase_tuning=<%d %d>, s0=%s%02x/%02x/%02x/%02x s2=%s%02x/%02x/%02x/%02x\n",
		 host->dw_verid & 0xffff, host->dw_hcon, host->fifo_width,
		 host->chip_rev, hs200_enabled ? "enabled" : "disabled",
		 qua_hs200, host->speed_step,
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
	if (host->ciu_enabled) {
		clk_disable_unprepare(host->ciu_clk);
		host->ciu_enabled = false;
	}
disable_biu:
	if (host->biu_enabled) {
		clk_disable_unprepare(host->biu_clk);
		host->biu_enabled = false;
	}
	qua_update_mmio_ready(host);
free_host:
	mmc_free_host(mmc);
	return ret;
}

/*
 * Confirm the hardware DMA master has stopped before releasing coherent DMA
 * memory during driver unbind/remove.
 *
 * Order of operations (after mmc_remove_host() and destroy_workqueue()):
 *   1. If MMIO is ready, halt/reset IDMAC (BMOD=0, DMA_RESET, BMOD_SWR) and
 *      clear DBADDR=0.
 *   2. If IDMAC reset fails (or DMA was already stuck), assert the hardware
 *      master reset via shared &reset2 (RTD1295_RSTN_EMMC).
 *   3. Disable CIU and BIU clocks before returning.
 *   4. Return true ONLY if IDMAC reset or hardware master reset succeeded (or
 *      DMA was never stuck while clocks were cleanly stopped). If device-side
 *      quiesce cannot be confirmed, caller must NOT call dma_free_coherent().
 */
static bool qua_quiesce_dma_for_remove(struct qua_rtkemmc *host)
{
	bool dma_stopped = false;

	mutex_lock(&host->state_lock);

	if (host->mmio_ready) {
		if (!qua_halt_reset_idmac(host)) {
			qua_writel(host, 0, QUA_DBADDR);
			qua_sb2_sync(host);
			dma_stopped = true;
		} else if (host->rstc && !reset_control_assert(host->rstc)) {
			host->in_reset = true;
			qua_update_mmio_ready(host);
			qua_sb2_sync(host);
			dma_stopped = true;
			dev_warn(host->dev,
				 "remove: IDMAC halt failed; asserted hardware eMMC reset to quiesce DMA\n");
		}
	} else if (host->in_reset) {
		dma_stopped = true;
	} else if (host->fault_flags & QUA_FAULT_DMA_STUCK) {
		if (host->rstc && !reset_control_assert(host->rstc)) {
			host->in_reset = true;
			qua_sb2_sync(host);
			dma_stopped = true;
			dev_warn(host->dev,
				 "remove: asserted hardware eMMC reset while DMA stuck\n");
		}
	} else {
		dma_stopped = true;
	}

	if (host->ciu_enabled) {
		clk_disable_unprepare(host->ciu_clk);
		host->ciu_enabled = false;
	}
	if (host->biu_enabled) {
		clk_disable_unprepare(host->biu_clk);
		host->biu_enabled = false;
	}
	qua_update_mmio_ready(host);

	mutex_unlock(&host->state_lock);
	return dma_stopped;
}

static void qua_rtkemmc_remove(struct platform_device *pdev)
{
	struct mmc_host *mmc = platform_get_drvdata(pdev);
	struct qua_rtkemmc *host = mmc_priv(mmc);
	bool dma_stopped;

	qua_debugfs_remove(host);
	mmc_remove_host(mmc);
	destroy_workqueue(host->wq);

	dma_stopped = qua_quiesce_dma_for_remove(host);
	if (dma_stopped) {
		dma_free_coherent(host->dev,
				  QUA_DESC_ALLOC * sizeof(*host->descs),
				  host->descs, host->desc_dma);
		dma_free_coherent(host->dev, QUA_BOUNCE_SIZE,
				  host->bounce, host->bounce_dma);
		host->dma_freed = true;
	} else {
		host->dma_freed = false;
		dev_err(host->dev,
			"remove: unable to confirm eMMC DMA master stopped; retaining %u KiB coherent DMA buffers to avoid DMA use-after-free\n",
			(unsigned int)((QUA_BOUNCE_SIZE +
					QUA_DESC_ALLOC * sizeof(*host->descs)) / 1024));
	}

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
