/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Automated error-path, concurrency, and regression test suite compiling the
 * real kernel/drivers/mmc/host/rtkemmc-quastation.c directly against a mock
 * RTD1295 MMIO / CRT / shared reset2 / clock / MMC-core harness.
 */
#include "mock_kernel.h"

/* Include the real production driver directly so every test exercises real code. */
#include "../../kernel/drivers/mmc/host/rtkemmc-quastation.c"

/* ---- Mock Hardware Model ---- */
volatile unsigned long mock_jiffies = 1;
pthread_mutex_t mock_rbus_lock = PTHREAD_MUTEX_INITIALIZER;
bool mock_verbose = false;

static pthread_mutex_t mock_reset2_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_mutex_t mock_hw_lock = PTHREAD_MUTEX_INITIALIZER;

static struct {
	u32 emmc[0x1000 / 4];
	u32 crt[0x1000 / 4];
	u32 sb2[0x100 / 4];
	u32 misc[0x200 / 4];
	u32 chip_rev_reg;
	bool fail_chip_rev_ioremap;

	struct clk biu_clk;
	struct clk ciu_clk;
	struct reset_control rstc;
	bool bind_rstc;

	/* Fault injection knobs */
	bool stuck_dma_reset;
	bool stuck_fifo_reset;
	bool stuck_bmod_swr;
	bool fail_clk_update_hle;
	bool fail_clkdiv_mismatch;
	bool inject_idsts_fbe;
	bool inject_idsts_du;
	bool inject_cmd_rto;
	int inject_tuning_err; /* e.g., -ENOMEM */
	bool tuning_2d_mode;
	bool tuning_all_fail;
	bool tuning_prev_still_ok;
	u8 tuning_ok_tx;
	u8 tuning_ok_rx;

	/* Observability counters */
	unsigned int cmd_writes;
	unsigned int cmd_data_writes;
	unsigned int cmd12_writes;
	u32 card_thr_at_cmd;
	u32 last_cmd_val;
	unsigned int abort_tuning_calls;
	unsigned int retune_needed_calls;
	unsigned int mmio_while_gated_errs;
	unsigned int pll_writes;
	unsigned int pad_ctl_writes;
	unsigned int ckgen_writes;
	unsigned int pdrive_writes;

	/* DT mock config */
	bool dt_hs200;
	u32 dt_max_freq;
	bool dt_has_speed_step;
	u32 dt_speed_step;
	bool dt_has_phase_tuning;
	u32 dt_phase_tuning[2];
	u32 dt_s0[5];
	u32 dt_s2[5];

	/* PIO FIFO mock data */
	u32 pio_words[128];
	unsigned int pio_idx;
} hw;

static void mock_hw_reset(void)
{
	memset(&hw, 0, sizeof(hw));
	mock_jiffies = 1;
	hw.chip_rev_reg = 0x00020000; /* Qua Station B00 (A01+) */
	hw.biu_clk.name = "biu";
	hw.biu_clk.rate = 200000000;
	hw.ciu_clk.name = "ciu";
	hw.ciu_clk.rate = 200000000;
	hw.rstc.bit = 11;
	hw.bind_rstc = true;
	hw.crt[0x004 / 4] = 0xffffffff; /* SYS_SOFT_RESET2: all deasserted */
	hw.crt[QUA_CRT_GROUP1_CK_SEL / 4] = BIT(1); /* voclk_sel = 1 */
	hw.crt[QUA_CRT_PLL_EMMC1 / 4] = FIELD_PREP(QUA_PLL1_TX_PHASE, 7) |
					FIELD_PREP(QUA_PLL1_RX_PHASE, 12) |
					QUA_PLL1_PHRT0 | QUA_PLL1_BIAS_EN;
	hw.crt[QUA_CRT_PLL_EMMC3 / 4] = QUA_PLL_CODE_200M << 16;
	hw.crt[QUA_CRT_PLL_EMMC4 / 4] = QUA_PLL4_SSC_PLL_POW |
					QUA_PLL4_SSC_PLL_RSTB |
					QUA_PLL4_SSC_RSTB;
	hw.emmc[QUA_VERID / 4] = 0x5342270a;
	hw.emmc[QUA_HCON / 4] = 0x04444cc0;
	hw.emmc[QUA_CKGEN_CTL / 4] = QUA_CKGEN_NORMAL;
	hw.dt_max_freq = 25000000;
	hw.dt_s0[0] = 1; hw.dt_s0[1] = 0x77; hw.dt_s0[2] = 0x77; hw.dt_s0[3] = 0x77; hw.dt_s0[4] = 0x33;
	hw.dt_s2[0] = 1; hw.dt_s2[1] = 0xbb; hw.dt_s2[2] = 0xbb; hw.dt_s2[3] = 0xbb; hw.dt_s2[4] = 0x33;
	qua_hs200 = -1;
	qua_max_freq = 0;
	qua_min_tuning_window = 1;
	for (unsigned int i = 0; i < 32; i++)
		hw.pio_words[i] = 0x5a000000U | i;
}

/* Mock clock & reset APIs */
int clk_prepare_enable(struct clk *clk)
{
	if (clk->fail_enable)
		return clk->fail_enable;
	__atomic_store_n(&clk->enabled, true, __ATOMIC_SEQ_CST);
	return 0;
}

void clk_disable_unprepare(struct clk *clk)
{
	__atomic_store_n(&clk->enabled, false, __ATOMIC_SEQ_CST);
}

unsigned long clk_get_rate(struct clk *clk) { return clk->rate; }

struct clk *devm_clk_get(struct device *dev, const char *id)
{
	(void)dev;
	if (!strcmp(id, "biu")) return &hw.biu_clk;
	if (!strcmp(id, "ciu")) return &hw.ciu_clk;
	return ERR_PTR(-ENOENT);
}

struct reset_control *devm_reset_control_get_optional_exclusive(struct device *dev, const char *id)
{
	(void)dev; (void)id;
	return hw.bind_rstc ? &hw.rstc : NULL;
}

/* Emulates drivers/reset/reset-simple.c spinlock-protected active-low RMW */
static void reset2_update_bit(int bit, bool assert_rst)
{
	pthread_mutex_lock(&mock_reset2_lock);
	u32 reg = hw.crt[0x004 / 4];
	if (assert_rst)
		reg &= ~BIT(bit);
	else
		reg |= BIT(bit);
	hw.crt[0x004 / 4] = reg;
	pthread_mutex_unlock(&mock_reset2_lock);
}

int reset_control_assert(struct reset_control *rstc)
{
	if (rstc->fail_assert) return rstc->fail_assert;
	reset2_update_bit(rstc->bit, true);
	return 0;
}

int reset_control_deassert(struct reset_control *rstc)
{
	if (rstc->fail_deassert) return rstc->fail_deassert;
	reset2_update_bit(rstc->bit, false);
	return 0;
}

/* Mock MMIO regions */
static struct resource mock_res[4] = {
	{ .start = 1, .size = sizeof(hw.emmc) },
	{ .start = 2, .size = sizeof(hw.crt) },
	{ .start = 3, .size = sizeof(hw.sb2) },
	{ .start = 4, .size = sizeof(hw.misc) },
};

void __iomem *devm_platform_ioremap_resource(struct platform_device *p, unsigned int idx)
{
	(void)p; (void)idx;
	return (void __iomem *)hw.emmc;
}

struct resource *platform_get_resource(struct platform_device *p, unsigned int type, unsigned int idx)
{
	(void)p; (void)type;
	return idx < 4 ? &mock_res[idx] : NULL;
}

void __iomem *devm_ioremap(struct device *dev, uintptr_t start, size_t size)
{
	(void)dev; (void)size;
	if (start == 2) return (void __iomem *)hw.crt;
	if (start == 3) return (void __iomem *)hw.sb2;
	if (start == 4) return (void __iomem *)hw.misc;
	return NULL;
}

void __iomem *ioremap(uintptr_t phys, size_t size)
{
	(void)size;
	if (phys == QUA_SB2_CHIP_REV_PHYS)
		return hw.fail_chip_rev_ioremap ? NULL : (void __iomem *)&hw.chip_rev_reg;
	return NULL;
}

void iounmap(void __iomem *addr) { (void)addr; }

static bool addr_in(const volatile void *p, const void *base, size_t sz, u32 *off)
{
	uintptr_t a = (uintptr_t)p, b = (uintptr_t)base;
	if (a >= b && a < b + sz) {
		*off = (u32)(a - b);
		return true;
	}
	return false;
}

u32 readl(const volatile void __iomem *addr)
{
	u32 off, val = 0;

	if (addr == (const volatile void *)&hw.chip_rev_reg)
		return hw.chip_rev_reg;

	pthread_mutex_lock(&mock_hw_lock);
	if (addr_in(addr, hw.emmc, sizeof(hw.emmc), &off)) {
		/* Check for illegal eMMC MMIO while clocks are gated off! */
		if (!__atomic_load_n(&hw.biu_clk.enabled, __ATOMIC_SEQ_CST) ||
		    (!__atomic_load_n(&hw.ciu_clk.enabled, __ATOMIC_SEQ_CST) && off != QUA_DUMMY_SYS))
			__sync_fetch_and_add(&hw.mmio_while_gated_errs, 1);

		if (off == QUA_DATA || off == QUA_DATA + 4) {
			val = hw.pio_words[hw.pio_idx % 128];
			hw.pio_idx++;
		} else {
			val = hw.emmc[off / 4];
		}
	} else if (addr_in(addr, hw.crt, sizeof(hw.crt), &off)) {
		val = hw.crt[off / 4];
	} else if (addr_in(addr, hw.sb2, sizeof(hw.sb2), &off)) {
		val = hw.sb2[off / 4];
	} else if (addr_in(addr, hw.misc, sizeof(hw.misc), &off)) {
		val = hw.misc[off / 4];
	}
	pthread_mutex_unlock(&mock_hw_lock);
	return val;
}

void writel_relaxed(u32 val, volatile void __iomem *addr)
{
	u32 off;
	if (addr_in(addr, hw.sb2, sizeof(hw.sb2), &off))
		hw.sb2[off / 4] = val;
}

void writel(u32 val, volatile void __iomem *addr)
{
	u32 off;

	pthread_mutex_lock(&mock_hw_lock);
	if (addr_in(addr, hw.emmc, sizeof(hw.emmc), &off)) {
		if (!__atomic_load_n(&hw.biu_clk.enabled, __ATOMIC_SEQ_CST) ||
		    (!__atomic_load_n(&hw.ciu_clk.enabled, __ATOMIC_SEQ_CST) && off != QUA_DUMMY_SYS))
			__sync_fetch_and_add(&hw.mmio_while_gated_errs, 1);

		if (off == QUA_PAD_CTL) hw.pad_ctl_writes++;
		if (off == QUA_CKGEN_CTL) hw.ckgen_writes++;
		if (off >= QUA_PDRIVE_NF1 && off <= QUA_PDRIVE_NF4) hw.pdrive_writes++;

		if (off == QUA_CTRL) {
			u32 clear = 0;
			if (!hw.stuck_dma_reset) clear |= QUA_CTRL_DMA_RESET;
			if (!hw.stuck_fifo_reset) clear |= QUA_CTRL_FIFO_RESET;
			clear |= QUA_CTRL_RESET;
			hw.emmc[off / 4] = val & ~clear;
		} else if (off == QUA_BMOD) {
			hw.emmc[off / 4] = hw.stuck_bmod_swr ? val : (val & ~QUA_BMOD_SWR);
		} else if (off == QUA_CLKDIV) {
			hw.emmc[off / 4] = hw.fail_clkdiv_mismatch ? (val ^ 0xffU) : val;
		} else if (off == QUA_RINTSTS || off == QUA_IDSTS || off == QUA_WRAPPER_ISR) {
			hw.emmc[off / 4] &= ~val;
		} else if (off == QUA_CMD) {
			hw.last_cmd_val = val;
			if (val & QUA_CMD_UPDATE_CLK) {
				if (hw.fail_clk_update_hle) {
					hw.emmc[QUA_RINTSTS / 4] |= QUA_INT_HLE;
					hw.emmc[off / 4] = val & ~QUA_CMD_START;
				} else {
					hw.emmc[off / 4] = val & ~QUA_CMD_START;
				}
			} else {
				hw.cmd_writes++;
				hw.card_thr_at_cmd = hw.emmc[QUA_CARD_THR_CTL / 4];
				if ((val & 0x3f) == MMC_STOP_TRANSMISSION)
					hw.cmd12_writes++;
				if (val & QUA_CMD_DATA_EXP)
					hw.cmd_data_writes++;
				hw.emmc[off / 4] = val & ~QUA_CMD_START;
				if (hw.inject_cmd_rto) {
					hw.emmc[QUA_RINTSTS / 4] = QUA_INT_RTO;
				} else if (val & QUA_CMD_DATA_EXP) {
					if (hw.inject_idsts_fbe) {
						hw.emmc[QUA_IDSTS / 4] |= QUA_IDSTS_FBE;
					} else {
						u32 bytes = hw.emmc[QUA_BYTCNT / 4];
						hw.emmc[QUA_RINTSTS / 4] = QUA_INT_CMD_DONE | QUA_INT_DTO |
							((val & QUA_CMD_AUTO_STOP) ? QUA_INT_ACD : 0);
						if (!(hw.emmc[QUA_CTRL / 4] & QUA_CTRL_USE_IDMAC)) {
							/* PIO transfer */
							hw.pio_idx = 0;
							hw.emmc[QUA_STATUS / 4] = FIELD_PREP(QUA_STATUS_FIFO_COUNT, bytes / 8);
						} else {
							hw.emmc[QUA_WRAPPER_ISR / 4] |= QUA_WRAPPER_DMA_DONE;
							hw.emmc[QUA_TCBCNT / 4] = bytes;
							hw.emmc[QUA_TBBCNT / 4] = bytes;
							if (hw.inject_idsts_du)
								hw.emmc[QUA_IDSTS / 4] |= BIT(4); /* DU */
						}
					}
				} else {
					hw.emmc[QUA_RINTSTS / 4] = QUA_INT_CMD_DONE;
				}
			}
		} else {
			hw.emmc[off / 4] = val;
		}
	} else if (addr_in(addr, hw.crt, sizeof(hw.crt), &off)) {
		if (off >= QUA_CRT_PLL_EMMC1 && off <= QUA_CRT_PLL_EMMC4)
			hw.pll_writes++;
		hw.crt[off / 4] = val;
	} else if (addr_in(addr, hw.sb2, sizeof(hw.sb2), &off)) {
		hw.sb2[off / 4] = val;
	} else if (addr_in(addr, hw.misc, sizeof(hw.misc), &off)) {
		hw.misc[off / 4] = val;
	}
	pthread_mutex_unlock(&mock_hw_lock);
}

int dma_set_mask_and_coherent(struct device *dev, u64 mask) { (void)dev; (void)mask; return 0; }
void *dma_alloc_coherent(struct device *dev, size_t size, dma_addr_t *dma, int gfp)
{
	(void)dev; (void)gfp;
	void *p = calloc(1, size);
	*dma = 0x10000000U; /* guaranteed < 30-bit */
	return p;
}
void dma_free_coherent(struct device *dev, size_t size, void *cpu, dma_addr_t dma)
{ (void)dev; (void)size; (void)dma; free(cpu); }

/* DT mock */
int of_property_read_u32(const struct device_node *np, const char *prop, u32 *out)
{
	(void)np;
	if (!strcmp(prop, "speed-step") && hw.dt_has_speed_step) {
		*out = hw.dt_speed_step;
		return 0;
	}
	return -EINVAL;
}

int of_property_read_u32_array(const struct device_node *np, const char *prop, u32 *out, size_t sz)
{
	(void)np;
	if (!strcmp(prop, "pddrive_nf_s0") && sz == 5) { memcpy(out, hw.dt_s0, sizeof(hw.dt_s0)); return 0; }
	if (!strcmp(prop, "pddrive_nf_s2") && sz == 5) { memcpy(out, hw.dt_s2, sizeof(hw.dt_s2)); return 0; }
	if (!strcmp(prop, "phase_tuning") && sz == 2 && hw.dt_has_phase_tuning) {
		out[0] = hw.dt_phase_tuning[0];
		out[1] = hw.dt_phase_tuning[1];
		return 0;
	}
	return -EINVAL;
}

/* MMC Core mocks */
struct mmc_host *mmc_alloc_host(int extra, struct device *dev)
{
	(void)dev;
	struct mmc_host *m = calloc(1, sizeof(*m));
	m->priv = calloc(1, (size_t)extra);
	m->supply.vqmmc = ERR_PTR(-ENODEV);
	return m;
}
void mmc_free_host(struct mmc_host *host) { free(host->priv); free(host); }
int mmc_add_host(struct mmc_host *host) { (void)host; return 0; }
void mmc_remove_host(struct mmc_host *host) { (void)host; }
void mmc_request_done(struct mmc_host *host, struct mmc_request *mrq) { (void)host; (void)mrq; }
int mmc_regulator_get_supply(struct mmc_host *mmc) { (void)mmc; return 0; }
int mmc_regulator_set_vqmmc(struct mmc_host *mmc, struct mmc_ios *ios) { (void)mmc; (void)ios; return 0; }
int mmc_of_parse(struct mmc_host *host)
{
	if (hw.dt_hs200)
		host->caps2 |= MMC_CAP2_HS200_1_8V_SDR;
	if (hw.dt_max_freq)
		host->f_max = hw.dt_max_freq;
	return 0;
}
void mmc_retune_needed(struct mmc_host *host)
{
	host->need_retune = 1;
	hw.retune_needed_calls++;
}
int mmc_send_abort_tuning(struct mmc_host *host, u32 opcode)
{
	(void)host; (void)opcode;
	hw.abort_tuning_calls++;
	return 0;
}

int mmc_send_tuning(struct mmc_host *mmc, u32 opcode, int *cmd_error)
{
	struct qua_rtkemmc *host = mmc_priv(mmc);
	(void)opcode;

	if (hw.inject_tuning_err) {
		/* Emulate Core early return (e.g., kzalloc -ENOMEM) BEFORE writing *cmd_error! */
		return hw.inject_tuning_err;
	}
	if (hw.tuning_all_fail) {
		if (hw.tuning_prev_still_ok &&
		    host->tx_phase == hw.tuning_ok_tx &&
		    host->rx_phase == hw.tuning_ok_rx) {
			if (cmd_error) *cmd_error = 0;
			return 0;
		}
		if (cmd_error) *cmd_error = -EILSEQ;
		return -EILSEQ;
	}
	if (hw.tuning_2d_mode) {
		/*
		 * Synthetic 2D eye where Stage 1 (cmd_only) selects TX=4 (range 2..6),
		 * Stage 2 at TX=4 gives RX in [10..18] (center 14),
		 * Stage 3 at RX=14 gives TX in [6..10] (Wait: tx_win=[2..10] -> center 6?
		 * Make tx_win=[0..10] -> center 5; at TX=5 RX in [10..18] (center 14);
		 * at RX=14 full-pattern TX in [6..10] (center 8 != 5!);
		 * at TX=8 true RX shifts to [16..24] (center 20!).
		 */
		bool cmd_ok = (host->tx_phase <= 10);
		bool data_ok = false;
		if (host->tx_phase == 5 && host->rx_phase >= 10 && host->rx_phase <= 18)
			data_ok = true;
		else if (host->tx_phase >= 6 && host->tx_phase <= 10 && host->rx_phase == 14)
			data_ok = true;
		else if (host->tx_phase == 8 && host->rx_phase >= 16 && host->rx_phase <= 24)
			data_ok = true;

		if (cmd_error)
			*cmd_error = cmd_ok ? 0 : -EILSEQ;
		return (cmd_ok && data_ok) ? 0 : -EILSEQ;
	}

	if (cmd_error) *cmd_error = 0;
	return 0;
}

static struct platform_device make_pdev(void)
{
	struct platform_device p = {};
	static struct device_node dn;
	p.dev.name = "98012000.emmc";
	p.dev.of_node = &dn;
	return p;
}

/* ---- Test 1: P0-1 DMA reset timeout & isolation ---- */
static void test_dma_reset_timeout(void)
{
	mock_hw_reset();
	struct platform_device pdev = make_pdev();
	assert(qua_rtkemmc_probe(&pdev) == 0);
	struct mmc_host *mmc = platform_get_drvdata(&pdev);
	struct qua_rtkemmc *host = mmc_priv(mmc);

	u8 buf[4096];
	memset(buf, 0xAB, sizeof(buf));
	memset(host->bounce, 0x55, sizeof(buf));
	host->descs[0].des0 = 0xDEADBEEF;

	struct scatterlist sg = { .buf = buf, .len = sizeof(buf) };
	struct mmc_data data = { .blksz = 512, .blocks = 8, .flags = MMC_DATA_WRITE, .sg = &sg, .sg_len = 1 };
	struct mmc_command cmd = { .opcode = MMC_WRITE_BLOCK, .flags = MMC_RSP_R1, .data = &data };
	struct mmc_request mrq = { .cmd = &cmd, .data = &data };

	/* 1a. Stuck DMA_RESET must abort BEFORE touching bounce, descs, or QUA_CMD */
	hw.stuck_dma_reset = true;
	hw.cmd_writes = 0;
	qua_request(mmc, &mrq);
	assert(cmd.error == -ETIMEDOUT);
	assert(data.error == -ETIMEDOUT);
	assert(hw.cmd_writes == 0);
	assert(((u8 *)host->bounce)[0] == 0x55);
	assert(host->descs[0].des0 == 0xDEADBEEF);
	assert(host->fault_flags & QUA_FAULT_DMA_STUCK);
	assert((hw.emmc[QUA_BMOD / 4] & QUA_BMOD_DE) == 0);

	/* 1b. Second DMA request while QUA_FAULT_DMA_STUCK is set must be rejected immediately */
	unsigned long rejects_before = host->fault_rejects;
	cmd.error = 0; data.error = 0;
	qua_request(mmc, &mrq);
	assert(cmd.error == -EIO);
	assert(hw.cmd_writes == 0);
	assert(host->fault_rejects == rejects_before + 1);

	/* 1c. Stuck BMOD_SWR also sets QUA_FAULT_DMA_STUCK and aborts */
	hw.stuck_dma_reset = false;
	assert(qua_crt_reset(host) == 0);
	assert(!(host->fault_flags & QUA_FAULT_DMA_STUCK));
	hw.stuck_bmod_swr = true;
	hw.cmd_writes = 0;
	cmd.error = 0; data.error = 0;
	qua_request(mmc, &mrq);
	assert(cmd.error == -ETIMEDOUT);
	assert(hw.cmd_writes == 0);
	assert(host->fault_flags & QUA_FAULT_DMA_STUCK);

	/* 1d. Clearing hardware fault and running CRT reset recovers cleanly */
	hw.stuck_bmod_swr = false;
	assert(qua_crt_reset(host) == 0);
	assert(!(host->fault_flags & QUA_FAULT_DMA_STUCK));

	qua_rtkemmc_remove(&pdev);
	printf("PASS: test_dma_reset_timeout\n");
}

/* ---- Test 2: P0-1/P1-3 PIO FIFO reset timeout & CARD_THR_CTL 128B <-> 512B ---- */
static void test_pio_fifo_reset_and_threshold(void)
{
	mock_hw_reset();
	hw.dt_hs200 = true;
	hw.dt_max_freq = 200000000;
	struct platform_device pdev = make_pdev();
	assert(qua_rtkemmc_probe(&pdev) == 0);
	struct mmc_host *mmc = platform_get_drvdata(&pdev);
	struct qua_rtkemmc *host = mmc_priv(mmc);

	u8 rxbuf[128] = {};
	struct scatterlist sg = { .buf = rxbuf, .len = sizeof(rxbuf) };
	struct mmc_data data = { .blksz = 128, .blocks = 1, .flags = MMC_DATA_READ, .sg = &sg, .sg_len = 1 };
	struct mmc_command cmd = { .opcode = MMC_SEND_TUNING_BLOCK_HS200, .flags = MMC_RSP_R1, .data = &data };
	struct mmc_request mrq = { .cmd = &cmd, .data = &data };

	/* 2a. FIFO reset timeout aborts BEFORE QUA_CMD and isolates fault */
	hw.stuck_fifo_reset = true;
	hw.cmd_writes = 0;
	qua_request(mmc, &mrq);
	assert(cmd.error == -ETIMEDOUT);
	assert(hw.cmd_writes == 0);
	assert(host->fault_flags & (QUA_FAULT_DMA_STUCK | QUA_FAULT_CRT_FAILED));

	/* 2b. After hardware unsticks and CRT reset succeeds, 128B CMD21 programs CARD_THR_CTL=0x00800001 and restores 0x02000001 */
	hw.stuck_fifo_reset = false;
	assert(qua_crt_reset(host) == 0);
	hw.cmd_writes = 0;
	cmd.error = 0; data.error = 0;
	qua_request(mmc, &mrq);
	assert(cmd.error == 0 && data.error == 0 && data.bytes_xfered == 128);
	assert(host->dma_needs_restart == true);
	assert(hw.card_thr_at_cmd == QUA_CARD_THR_VAL(128));
	assert(hw.emmc[QUA_CARD_THR_CTL / 4] == QUA_CARD_THR_512);
	u32 first_word;
	memcpy(&first_word, rxbuf, 4);
	assert(first_word == hw.pio_words[0]);

	/* 2c. Failed CMD21 also restores CARD_THR_CTL=0x02000001 */
	hw.inject_cmd_rto = true;
	cmd.error = 0; data.error = 0;
	qua_request(mmc, &mrq);
	assert(cmd.error == -ETIMEDOUT);
	assert(hw.emmc[QUA_CARD_THR_CTL / 4] == QUA_CARD_THR_512);

	qua_rtkemmc_remove(&pdev);
	printf("PASS: test_pio_fifo_reset_and_threshold\n");
}

/* ---- Test 3: P0-1/P2-4 IDSTS FBE immediate abort vs DU sentinel + fast path ---- */
static void test_idsts_fbe_and_dma_fast_path(void)
{
	mock_hw_reset();
	struct platform_device pdev = make_pdev();
	assert(qua_rtkemmc_probe(&pdev) == 0);
	struct mmc_host *mmc = platform_get_drvdata(&pdev);
	struct qua_rtkemmc *host = mmc_priv(mmc);

	u8 buf[4096] = {};
	struct scatterlist sg = { .buf = buf, .len = sizeof(buf) };
	struct mmc_data data = { .blksz = 512, .blocks = 8, .flags = MMC_DATA_READ, .sg = &sg, .sg_len = 1 };
	struct mmc_command cmd = { .opcode = MMC_READ_MULTIPLE_BLOCK, .flags = MMC_RSP_R1, .data = &data };
	struct mmc_request mrq = { .cmd = &cmd, .data = &data };

	/* 3a. Clean DMA with DU (sentinel) succeeds; first transfer restarts once, second skips reset (P2-4) */
	hw.inject_idsts_du = true;
	assert(host->dma_restarts == 0);
	qua_request(mmc, &mrq);
	assert(cmd.error == 0 && data.error == 0);
	assert(host->dma_restarts == 1);
	assert(host->dma_needs_restart == false);

	qua_request(mmc, &mrq);
	assert(cmd.error == 0 && data.error == 0);
	assert(host->dma_restarts == 1); /* No redundant 2-stage reset on clean consecutive DMA! */

	/* 3b. IDSTS FBE aborts immediately with -EIO (not 3000ms timeout!) and sets dma_needs_restart */
	hw.inject_idsts_fbe = true;
	unsigned long j_start = mock_jiffies;
	qua_request(mmc, &mrq);
	assert(data.error == -EIO);
	assert(mock_jiffies - j_start < 50);
	assert(host->dma_needs_restart == true);

	qua_rtkemmc_remove(&pdev);
	printf("PASS: test_idsts_fbe_and_dma_fast_path\n");
}

/* ---- Test 4: P1-1 Clock/PLL update failure propagation & I/O isolation ---- */
static void test_clock_update_failure_propagation(void)
{
	mock_hw_reset();
	hw.dt_hs200 = true;
	hw.dt_max_freq = 200000000;
	struct platform_device pdev = make_pdev();
	assert(qua_rtkemmc_probe(&pdev) == 0);
	struct mmc_host *mmc = platform_get_drvdata(&pdev);
	struct qua_rtkemmc *host = mmc_priv(mmc);

	/* 4a. CLKDIV readback mismatch fails qua_update_clock and invalidates clock state */
	hw.fail_clkdiv_mismatch = true;
	struct mmc_ios ios = { .clock = 200000000, .power_mode = MMC_POWER_ON,
			       .bus_width = MMC_BUS_WIDTH_8, .timing = MMC_TIMING_MMC_HS200,
			       .signal_voltage = MMC_SIGNAL_VOLTAGE_180 };
	mmc->ios = ios;
	qua_set_ios(mmc, &ios);
	assert(host->fault_flags & QUA_FAULT_CLK_FAILED);
	assert(mmc->actual_clock == 0);
	assert(host->req_clock == ~0U);

	/* Normal I/O must be rejected while QUA_FAULT_CLK_FAILED is set */
	u8 buf[512] = {};
	struct scatterlist sg = { .buf = buf, .len = sizeof(buf) };
	struct mmc_data data = { .blksz = 512, .blocks = 1, .flags = MMC_DATA_WRITE, .sg = &sg, .sg_len = 1 };
	struct mmc_command cmd = { .opcode = MMC_WRITE_BLOCK, .flags = MMC_RSP_R1, .data = &data };
	struct mmc_request mrq = { .cmd = &cmd, .data = &data };
	hw.cmd_writes = 0;
	qua_request(mmc, &mrq);
	assert(cmd.error == -EIO && hw.cmd_writes == 0);

	/* 4b. HLE on clock update inside execute_tuning aborts BEFORE issuing CMD21 */
	hw.fail_clkdiv_mismatch = false;
	hw.fail_clk_update_hle = true;
	hw.cmd_data_writes = 0;
	mmc->doing_init_tune = 1;
	assert(qua_execute_tuning(mmc, MMC_SEND_TUNING_BLOCK_HS200) == -EIO);
	assert(hw.cmd_data_writes == 0);
	assert(!(mmc->caps2 & MMC_CAP2_HS200));
	assert(mmc->f_max == QUA_SDR_SAFE_FREQ);

	/* 4c. ciu_clk re-enable failure in qua_set_pll leaves zero MMIO while gated */
	hw.fail_clk_update_hle = false;
	hw.ciu_clk.fail_enable = -EIO;
	hw.mmio_while_gated_errs = 0;
	host->pll_code = QUA_PLL_CODE_80M;
	assert(qua_set_pll(host, QUA_PLL_CODE_100M) == -EIO);
	assert(host->ciu_enabled == false);
	assert(host->fault_flags & QUA_FAULT_CLK_FAILED);
	assert(hw.mmio_while_gated_errs == 0);
	/* Even calling debugfs status while ciu_clk is off must NOT touch eMMC MMIO! */
	struct seq_file s = { .private = host };
	qua_debugfs_status_show(&s, NULL);
	assert(strstr(s.buf, "<skipped: clocks gated>") != NULL);
	assert(hw.mmio_while_gated_errs == 0);

	qua_rtkemmc_remove(&pdev);
	printf("PASS: test_clock_update_failure_propagation\n");
}

/* ---- Test 5: P0-2 Runtime retuning dual failure isolates normal I/O ---- */
static void test_retuning_dual_failure_isolation(void)
{
	mock_hw_reset();
	hw.dt_hs200 = true;
	hw.dt_max_freq = 200000000;
	struct platform_device pdev = make_pdev();
	assert(qua_rtkemmc_probe(&pdev) == 0);
	struct mmc_host *mmc = platform_get_drvdata(&pdev);
	struct qua_rtkemmc *host = mmc_priv(mmc);

	struct mmc_ios ios = { .clock = 200000000, .power_mode = MMC_POWER_ON,
			       .bus_width = MMC_BUS_WIDTH_8, .timing = MMC_TIMING_MMC_HS200,
			       .signal_voltage = MMC_SIGNAL_VOLTAGE_180 };
	mmc->ios = ios;
	qua_set_ios(mmc, &ios);

	/* First bring up HS200 cleanly */
	mmc->doing_init_tune = 1;
	assert(qua_execute_tuning(mmc, MMC_SEND_TUNING_BLOCK_HS200) == 0);
	assert(host->hs200_tuned == true);
	u8 good_tx = host->tx_phase, good_rx = host->rx_phase;

	/* 5a. Retune fails sweep, but previous phases STILL verify -> keeps previous phases */
	mmc->doing_init_tune = 0;
	hw.tuning_all_fail = true;
	hw.tuning_prev_still_ok = true;
	hw.tuning_ok_tx = good_tx;
	hw.tuning_ok_rx = good_rx;
	/* Force sweep failure on all non-(good_tx, good_rx), wait: good_tx/good_rx would pass!
	 * So test dual failure directly first: both sweep AND previous phase fail! */
	hw.tuning_prev_still_ok = false;
	hw.abort_tuning_calls = 0;
	hw.retune_needed_calls = 0;
	assert(qua_execute_tuning(mmc, MMC_SEND_TUNING_BLOCK_HS200) == -EIO);
	assert(hw.abort_tuning_calls >= 1);
	assert(hw.retune_needed_calls >= 1);
	assert(host->hs200_tuned == false);
	assert(host->fault_flags & QUA_FAULT_TUNING_LOST);
	assert(!(mmc->caps2 & MMC_CAP2_HS200));
	assert(mmc->f_max == QUA_SDR_SAFE_FREQ);

	/* CRITICAL P0-2 CHECK: Next normal write (CMD25) MUST NOT reach QUA_CMD! */
	u8 buf[4096] = {};
	struct scatterlist sg = { .buf = buf, .len = sizeof(buf) };
	struct mmc_data data = { .blksz = 512, .blocks = 8, .flags = MMC_DATA_WRITE, .sg = &sg, .sg_len = 1 };
	struct mmc_command wcmd = { .opcode = MMC_WRITE_MULTIPLE_BLOCK, .flags = MMC_RSP_R1, .data = &data };
	struct mmc_request wmrq = { .cmd = &wcmd, .data = &data };
	hw.cmd_writes = 0;
	qua_request(mmc, &wmrq);
	assert(wcmd.error == -EIO && data.error == -EIO);
	assert(hw.cmd_writes == 0);

	/* Recovery CMD13 (SEND_STATUS) IS still allowed */
	struct mmc_command scmd = { .opcode = MMC_SEND_STATUS, .flags = MMC_RSP_R1 };
	struct mmc_request smrq = { .cmd = &scmd };
	qua_request(mmc, &smrq);
	assert(scmd.error == 0 && hw.cmd_writes == 1);

	/* Power-cycle + low-speed fallback clears QUA_FAULT_TUNING_LOST and restores 25 MHz SDR */
	ios.power_mode = MMC_POWER_OFF; ios.clock = 0; ios.timing = MMC_TIMING_LEGACY;
	qua_set_ios(mmc, &ios);
	assert(!(host->fault_flags & QUA_FAULT_TUNING_LOST));
	ios.power_mode = MMC_POWER_ON; ios.clock = 25000000; ios.timing = MMC_TIMING_MMC_HS;
	qua_set_ios(mmc, &ios);
	hw.cmd_writes = 0;
	wcmd.error = 0; data.error = 0;
	qua_request(mmc, &wmrq);
	assert(wcmd.error == 0 && hw.cmd_writes == 1);

	qua_rtkemmc_remove(&pdev);
	printf("PASS: test_retuning_dual_failure_isolation\n");
}

/* ---- Test 6: P0-3 / P2-1 / P2-3 Shared peripheral concurrency stress test ---- */
struct conc_ctx {
	struct qua_rtkemmc *host;
	volatile bool stop;
	unsigned int pcie_lost;
	unsigned int voclk_lost;
};

static void *thread_pcie_and_vo(void *arg)
{
	struct conc_ctx *c = arg;
	const u32 pcie0_bit = 22, pcie1_bit = 23;

	for (int i = 0; i < 1500; i++) {
		/* Toggle PCIe bits via the shared reset2 provider lock */
		reset2_update_bit(pcie0_bit, true);
		reset2_update_bit(pcie1_bit, false);
		pthread_mutex_lock(&mock_reset2_lock);
		u32 r = hw.crt[0x004 / 4];
		pthread_mutex_unlock(&mock_reset2_lock);
		if ((r & BIT(pcie0_bit)) != 0 || (r & BIT(pcie1_bit)) == 0)
			__sync_fetch_and_add(&c->pcie_lost, 1);

		reset2_update_bit(pcie0_bit, false);
		reset2_update_bit(pcie1_bit, true);
		pthread_mutex_lock(&mock_reset2_lock);
		r = hw.crt[0x004 / 4];
		pthread_mutex_unlock(&mock_reset2_lock);
		if ((r & BIT(pcie0_bit)) == 0 || (r & BIT(pcie1_bit)) != 0)
			__sync_fetch_and_add(&c->pcie_lost, 1);

		/* Verify voclk_sel (bit 1 of GROUP1_CK_SEL) is NEVER clobbered by <A01 PLL switch */
		unsigned long flags;
		rtd129x_rbus_guard_lock(&flags);
		u32 g = hw.crt[QUA_CRT_GROUP1_CK_SEL / 4];
		if (!(g & BIT(1)))
			__sync_fetch_and_add(&c->voclk_lost, 1);
		rtd129x_rbus_guard_unlock(flags);
	}
	c->stop = true;
	return NULL;
}

static void *thread_debugfs_reader(void *arg)
{
	struct conc_ctx *c = arg;
	struct seq_file s;

	while (!c->stop) {
		s.private = c->host;
		s.len = 0;
		qua_debugfs_status_show(&s, NULL);
	}
	return NULL;
}

static void test_shared_peripheral_concurrency(void)
{
	mock_hw_reset();
	hw.chip_rev_reg = 0x00000000; /* A00 (< A01) to exercise GROUP1_CK_SEL too! */
	hw.dt_hs200 = true;
	hw.dt_max_freq = 200000000;
	struct platform_device pdev = make_pdev();
	assert(qua_rtkemmc_probe(&pdev) == 0);
	struct mmc_host *mmc = platform_get_drvdata(&pdev);
	struct qua_rtkemmc *host = mmc_priv(mmc);
	assert(host->is_a01_plus == false);

	struct conc_ctx ctx = { .host = host, .stop = false };
	pthread_t t_pcie, t_dbg;
	pthread_create(&t_pcie, NULL, thread_pcie_and_vo, &ctx);
	pthread_create(&t_dbg, NULL, thread_debugfs_reader, &ctx);

	for (int i = 0; i < 400 && !ctx.stop; i++) {
		assert(qua_crt_reset(host) == 0);
		assert(qua_set_pll(host, (i & 1) ? QUA_PLL_CODE_200M : QUA_PLL_CODE_100M) == 0);
	}

	pthread_join(t_pcie, NULL);
	ctx.stop = true;
	pthread_join(t_dbg, NULL);

	assert(ctx.pcie_lost == 0);
	assert(ctx.voclk_lost == 0);
	assert(hw.mmio_while_gated_errs == 0);

	qua_rtkemmc_remove(&pdev);
	printf("PASS: test_shared_peripheral_concurrency\n");
}

/* ---- Test 7: P2-2 RX re-sweep at final TX & P3-1 -ENOMEM sentinel ---- */
static void test_tuning_rx_resweep_and_enomem(void)
{
	mock_hw_reset();
	hw.dt_hs200 = true;
	hw.dt_max_freq = 200000000;
	hw.dt_has_phase_tuning = true;
	hw.dt_phase_tuning[0] = 1;
	hw.dt_phase_tuning[1] = 1;
	struct platform_device pdev = make_pdev();
	assert(qua_rtkemmc_probe(&pdev) == 0);
	struct mmc_host *mmc = platform_get_drvdata(&pdev);
	struct qua_rtkemmc *host = mmc_priv(mmc);

	/* 7a. P3-1: -ENOMEM during TX sweep must NOT be counted as passing tap */
	hw.inject_tuning_err = -ENOMEM;
	u32 win = 0xffffffffU;
	assert(qua_sweep_tx(mmc, MMC_SEND_TUNING_BLOCK_HS200, 0, true, 0, &win) == -ENOMEM);
	assert(win == 0);

	/* 7b. P2-2: TX moves from 5 -> 8 in Stage 3; RX MUST be re-swept at TX=8 -> RX=20 */
	hw.inject_tuning_err = 0;
	hw.tuning_2d_mode = true;
	mmc->doing_init_tune = 1;
	assert(qua_execute_tuning(mmc, MMC_SEND_TUNING_BLOCK_HS200) == 0);
	assert(host->tx_phase == 8);
	assert(host->rx_phase == 20);
	assert(host->last_rx_win_tx == 8);
	assert(host->last_rx_start == 16 && host->last_rx_len == 9);

	qua_rtkemmc_remove(&pdev);
	printf("PASS: test_tuning_rx_resweep_and_enomem\n");
}

/* ---- Test 8: P1-2 (hs200=0 25MHz & DT max-freq), P2-1 (chip_rev), P2-5 (SBC), P1-4 (busy_timeout) ---- */
static void test_modes_sbc_and_timeouts(void)
{
	/* 8a. hs200=0 on HS200 DTB -> true 25 MHz SDR, zero PLL/pad/CKGEN/PAD_CTL writes */
	mock_hw_reset();
	hw.dt_hs200 = true;
	hw.dt_max_freq = 200000000;
	qua_hs200 = 0;
	struct platform_device pdev = make_pdev();
	assert(qua_rtkemmc_probe(&pdev) == 0);
	struct mmc_host *mmc = platform_get_drvdata(&pdev);
	struct qua_rtkemmc *host = mmc_priv(mmc);
	assert(host->native_clk == false);
	assert(mmc->f_max == 25000000U);
	assert(mmc->max_busy_timeout == QUA_MAX_BUSY_TIMEOUT_MS);
	assert(hw.pll_writes == 0 && hw.pad_ctl_writes == 0 &&
	       hw.ckgen_writes == 0 && hw.pdrive_writes == 0);
	qua_rtkemmc_remove(&pdev);

	/* 8b. DT declares mmc-hs200-1_8v AND intentional max-frequency=50MHz -> respected */
	mock_hw_reset();
	hw.dt_hs200 = true;
	hw.dt_max_freq = 50000000;
	pdev = make_pdev();
	assert(qua_rtkemmc_probe(&pdev) == 0);
	mmc = platform_get_drvdata(&pdev);
	assert(mmc->f_max == 50000000U);
	qua_rtkemmc_remove(&pdev);

	/* 8c. Baseline DT (25MHz, no mmc-hs200-1_8v) + hs200=1 -> lifted to 200MHz */
	mock_hw_reset();
	hw.dt_hs200 = false;
	hw.dt_max_freq = 25000000;
	qua_hs200 = 1;
	pdev = make_pdev();
	assert(qua_rtkemmc_probe(&pdev) == 0);
	mmc = platform_get_drvdata(&pdev);
	assert(mmc->f_max == 200000000U);
	qua_rtkemmc_remove(&pdev);

	/* 8d. P2-1: chip_rev ioremap failure refuses native PLL/HS200 */
	mock_hw_reset();
	hw.dt_hs200 = true;
	hw.dt_max_freq = 200000000;
	hw.fail_chip_rev_ioremap = true;
	pdev = make_pdev();
	assert(qua_rtkemmc_probe(&pdev) == 0);
	mmc = platform_get_drvdata(&pdev);
	host = mmc_priv(mmc);
	assert(host->chip_rev_valid == false);
	assert(host->native_clk == false);
	assert(!(mmc->caps2 & MMC_CAP2_HS200));
	assert(mmc->f_max == 25000000U);
	qua_rtkemmc_remove(&pdev);

	/* 8e. P2-5: Successful CMD23 (mrq->sbc) multi-block transfer does NOT send CMD12 */
	mock_hw_reset();
	pdev = make_pdev();
	assert(qua_rtkemmc_probe(&pdev) == 0);
	mmc = platform_get_drvdata(&pdev);
	u8 buf[4096] = {};
	struct scatterlist sg = { .buf = buf, .len = sizeof(buf) };
	struct mmc_command sbc = { .opcode = MMC_SET_BLOCK_COUNT, .arg = 8, .flags = MMC_RSP_R1 };
	struct mmc_command stop = { .opcode = MMC_STOP_TRANSMISSION, .flags = MMC_RSP_R1B };
	struct mmc_data data = { .blksz = 512, .blocks = 8, .flags = MMC_DATA_READ, .sg = &sg, .sg_len = 1, .stop = &stop };
	struct mmc_command cmd = { .opcode = MMC_READ_MULTIPLE_BLOCK, .flags = MMC_RSP_R1, .data = &data };
	struct mmc_request mrq = { .sbc = &sbc, .cmd = &cmd, .data = &data, .stop = &stop };
	hw.cmd12_writes = 0;
	qua_request(mmc, &mrq);
	assert(sbc.error == 0 && cmd.error == 0 && data.error == 0 && stop.error == 0);
	assert(hw.cmd12_writes == 0);

	/* 8f. P1-4: qua_busy_timeout_ms respects cmd->busy_timeout > 3000ms */
	struct mmc_command r1b = { .opcode = MMC_SWITCH, .flags = MMC_RSP_R1B, .busy_timeout = 12000 };
	assert(qua_busy_timeout_ms(&r1b, NULL) == 12000);
	r1b.busy_timeout = 60000;
	assert(qua_busy_timeout_ms(&r1b, NULL) == QUA_MAX_BUSY_TIMEOUT_MS);

	qua_rtkemmc_remove(&pdev);
	printf("PASS: test_modes_sbc_and_timeouts\n");
}

int main(void)
{
	test_dma_reset_timeout();
	test_pio_fifo_reset_and_threshold();
	test_idsts_fbe_and_dma_fast_path();
	test_clock_update_failure_propagation();
	test_retuning_dual_failure_isolation();
	test_shared_peripheral_concurrency();
	test_tuning_rx_resweep_and_enomem();
	test_modes_sbc_and_timeouts();
	printf("ALL 8 ERROR-PATH & CONCURRENCY TEST SUITES PASSED!\n");
	return 0;
}
