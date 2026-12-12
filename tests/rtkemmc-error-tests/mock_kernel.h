/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * Minimal userspace mock environment for compiling and unit-testing the real
 * kernel/drivers/mmc/host/rtkemmc-quastation.c error paths and concurrency
 * invariants with GCC ASan/UBSan and pthreads.
 */
#ifndef QUA_TEST_SHIM_H
#define QUA_TEST_SHIM_H

#define _GNU_SOURCE
#include <assert.h>
#include <errno.h>
#include <pthread.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef uint64_t u64;
typedef uint32_t __le32;
typedef uint64_t dma_addr_t;

#define __iomem
#define __user
#define fallthrough __attribute__((__fallthrough__))
#define BIT(n) (1U << (n))
#define GENMASK(h, l) (((~0U) - (1U << (l)) + 1) & (~0U >> (31 - (h))))
#define SZ_512K (512U * 1024U)
#define NSEC_PER_MSEC 1000000ULL
#define GFP_KERNEL 0
#define WQ_MEM_RECLAIM 0
#define IORESOURCE_MEM 0x00000200
#define DMA_BIT_MASK(n) (((n) == 64) ? ~0ULL : ((1ULL << (n)) - 1))

#define cpu_to_le32(x) ((__le32)(x))
#define upper_32_bits(n) ((u32)(((n) >> 16) >> 16))
#define DIV_ROUND_UP(n, d) (((n) + (d) - 1) / (d))
#define min(a, b) ((a) < (b) ? (a) : (b))
#define max(a, b) ((a) > (b) ? (a) : (b))
#define min_t(type, a, b) ((type)(a) < (type)(b) ? (type)(a) : (type)(b))
#define max_t(type, a, b) ((type)(a) > (type)(b) ? (type)(a) : (type)(b))
#define clamp_t(type, val, lo, hi) min_t(type, max_t(type, val, lo), hi)
#define container_of(ptr, type, member) \
	((type *)((char *)(ptr) - offsetof(type, member)))

static inline u32 __bf_shf(u32 mask) { return (u32)__builtin_ctz(mask); }
#define FIELD_PREP(mask, val) (((u32)(val) << __bf_shf(mask)) & (mask))
#define FIELD_GET(mask, reg)  (((u32)(reg) & (mask)) >> __bf_shf(mask))

static inline u64 div_u64(u64 dividend, u32 divisor) { return dividend / divisor; }

#define dmb(opt) __sync_synchronize()
#define dma_wmb() __sync_synchronize()
#define dma_rmb() __sync_synchronize()

#define IS_ERR(p) ((uintptr_t)(p) >= (uintptr_t)-4095)
#define IS_ERR_OR_NULL(p) (!(p) || IS_ERR(p))
#define ERR_PTR(e) ((void *)(intptr_t)(e))
#define PTR_ERR(p) ((long)(intptr_t)(p))

#define WARN_ON(x) (!!(x))
#define MODULE_DEVICE_TABLE(a, b)
#define MODULE_DESCRIPTION(s)
#define MODULE_LICENSE(s)
#define MODULE_PARM_DESC(n, s)
#define module_param_named(name, var, type, perm)
#define module_platform_driver(drv) \
	static const void * const __used_##drv __attribute__((unused)) = &(drv)
#define CONFIG_DEBUG_FS 1

/* Time / jiffies (fast mock clock in ms so timeout tests run in milliseconds) */
extern volatile unsigned long mock_jiffies;
#define jiffies (mock_jiffies)
static inline unsigned long msecs_to_jiffies(unsigned int m) { return m ? m : 1; }
#define time_before(a, b) ((long)((a) - (b)) < 0)
static inline void usleep_range(unsigned long a, unsigned long b)
{
	(void)a; (void)b;
	__sync_fetch_and_add(&mock_jiffies, 1);
}
static inline void udelay(unsigned long us) { (void)us; }

/* Mutex */
struct mutex { pthread_mutex_t m; };
static inline void mutex_init(struct mutex *l) { pthread_mutex_init(&l->m, NULL); }
static inline void mutex_lock(struct mutex *l) { pthread_mutex_lock(&l->m); }
static inline void mutex_unlock(struct mutex *l) { pthread_mutex_unlock(&l->m); }

/* RBUS guard mock */
extern pthread_mutex_t mock_rbus_lock;
static inline void rtd129x_rbus_guard_lock(unsigned long *flags)
{
	*flags = 0;
	pthread_mutex_lock(&mock_rbus_lock);
}
static inline void rtd129x_rbus_guard_unlock(unsigned long flags)
{
	(void)flags;
	pthread_mutex_unlock(&mock_rbus_lock);
}

/* Logging (quiet unless verbose) */
struct device_node { int dummy; };
struct device {
	const char *name;
	struct device_node *of_node;
};
static inline const char *dev_name(const struct device *dev) { return dev->name ? dev->name : "mock-emmc"; }
extern bool mock_verbose;
#define dev_info(dev, fmt, ...) do { if (mock_verbose) printf("[INFO] " fmt, ##__VA_ARGS__); } while (0)
#define dev_warn(dev, fmt, ...) do { if (mock_verbose) printf("[WARN] " fmt, ##__VA_ARGS__); } while (0)
#define dev_err(dev, fmt, ...)  do { if (mock_verbose) printf("[ERR ] " fmt, ##__VA_ARGS__); } while (0)
#define dev_dbg(dev, fmt, ...)  do { if (mock_verbose) printf("[DBG ] " fmt, ##__VA_ARGS__); } while (0)
#define dev_err_ratelimited(dev, fmt, ...) dev_err(dev, fmt, ##__VA_ARGS__)

/* seq_file / debugfs */
struct seq_file {
	void *private;
	char buf[8192];
	size_t len;
};
struct dentry { int dummy; };
struct file_operations { int dummy; };
#define DEFINE_SHOW_ATTRIBUTE(name) static const struct file_operations name##_fops = { 0 }
static inline void seq_printf(struct seq_file *s, const char *fmt, ...)
{
	va_list ap;
	va_start(ap, fmt);
	if (s->len < sizeof(s->buf))
		s->len += (size_t)vsnprintf(s->buf + s->len, sizeof(s->buf) - s->len, fmt, ap);
	va_end(ap);
}
static inline void seq_puts(struct seq_file *s, const char *str) { seq_printf(s, "%s", str); }
static inline struct dentry *debugfs_create_dir(const char *n, struct dentry *p) { (void)n; (void)p; return NULL; }
static inline void debugfs_create_file(const char *n, int m, struct dentry *p, void *d, const struct file_operations *f)
{ (void)n; (void)m; (void)p; (void)d; (void)f; }
static inline void debugfs_remove_recursive(struct dentry *d) { (void)d; }

/* Workqueue */
struct work_struct;
typedef void (*work_func_t)(struct work_struct *work);
struct work_struct { work_func_t func; };
struct workqueue_struct { int dummy; };
#define INIT_WORK(w, f) do { (w)->func = (f); } while (0)
static inline struct workqueue_struct *alloc_ordered_workqueue(const char *n, unsigned int f)
{ (void)n; (void)f; return calloc(1, sizeof(struct workqueue_struct)); }
static inline void destroy_workqueue(struct workqueue_struct *wq) { free(wq); }
static inline bool queue_work(struct workqueue_struct *wq, struct work_struct *w)
{ (void)wq; w->func(w); return true; }

/* Scatterlist */
struct scatterlist { void *buf; size_t len; };
static inline size_t sg_copy_from_buffer(struct scatterlist *sg, unsigned int nents, const void *buf, size_t buflen)
{
	(void)nents;
	if (!sg || !sg->buf || buflen > sg->len) return 0;
	memcpy(sg->buf, buf, buflen);
	return buflen;
}
static inline size_t sg_copy_to_buffer(struct scatterlist *sg, unsigned int nents, void *buf, size_t buflen)
{
	(void)nents;
	if (!sg || !sg->buf || buflen > sg->len) return 0;
	memcpy(buf, sg->buf, buflen);
	return buflen;
}

/* Clocks & Reset */
struct clk { const char *name; unsigned long rate; int fail_enable; bool enabled; };
struct reset_control { int bit; int fail_assert; int fail_deassert; };
int clk_prepare_enable(struct clk *clk);
void clk_disable_unprepare(struct clk *clk);
unsigned long clk_get_rate(struct clk *clk);
struct clk *devm_clk_get(struct device *dev, const char *id);
struct reset_control *devm_reset_control_get_optional_exclusive(struct device *dev, const char *id);
int reset_control_assert(struct reset_control *rstc);
int reset_control_deassert(struct reset_control *rstc);

/* Platform / Resources / MMIO / DMA */
struct resource { uintptr_t start; size_t size; };
static inline size_t resource_size(const struct resource *r) { return r->size; }
struct platform_device {
	struct device dev;
	void *drvdata;
};
struct of_device_id { const char *compatible; };
struct device_driver { const char *name; const struct of_device_id *of_match_table; };
struct platform_driver {
	int (*probe)(struct platform_device *);
	void (*remove)(struct platform_device *);
	struct device_driver driver;
};
static inline void platform_set_drvdata(struct platform_device *p, void *d) { p->drvdata = d; }
static inline void *platform_get_drvdata(struct platform_device *p) { return p->drvdata; }
void __iomem *devm_platform_ioremap_resource(struct platform_device *p, unsigned int idx);
struct resource *platform_get_resource(struct platform_device *p, unsigned int type, unsigned int idx);
void __iomem *devm_ioremap(struct device *dev, uintptr_t start, size_t size);
void __iomem *ioremap(uintptr_t phys, size_t size);
void iounmap(void __iomem *addr);
u32 readl(const volatile void __iomem *addr);
void writel(u32 val, volatile void __iomem *addr);
void writel_relaxed(u32 val, volatile void __iomem *addr);
int dma_set_mask_and_coherent(struct device *dev, u64 mask);
void *dma_alloc_coherent(struct device *dev, size_t size, dma_addr_t *dma, int gfp);
void dma_free_coherent(struct device *dev, size_t size, void *cpu, dma_addr_t dma);

/* DT helpers */
int of_property_read_u32(const struct device_node *np, const char *prop, u32 *out);
int of_property_read_u32_array(const struct device_node *np, const char *prop, u32 *out, size_t sz);

/* MMC definitions */
#define MMC_GO_IDLE_STATE		0
#define MMC_SEND_OP_COND		1
#define MMC_ALL_SEND_CID		2
#define MMC_SET_RELATIVE_ADDR		3
#define MMC_SWITCH			6
#define MMC_SELECT_CARD			7
#define MMC_SEND_EXT_CSD		8
#define MMC_SEND_CSD			9
#define MMC_STOP_TRANSMISSION		12
#define MMC_SEND_STATUS			13
#define MMC_READ_SINGLE_BLOCK		17
#define MMC_READ_MULTIPLE_BLOCK		18
#define MMC_SEND_TUNING_BLOCK_HS200	21
#define MMC_SET_BLOCK_COUNT		23
#define MMC_WRITE_BLOCK			24
#define MMC_WRITE_MULTIPLE_BLOCK	25

#define MMC_RSP_PRESENT		BIT(0)
#define MMC_RSP_136		BIT(1)
#define MMC_RSP_CRC		BIT(2)
#define MMC_RSP_BUSY		BIT(3)
#define MMC_RSP_R1		(MMC_RSP_PRESENT | MMC_RSP_CRC)
#define MMC_RSP_R1B		(MMC_RSP_PRESENT | MMC_RSP_CRC | MMC_RSP_BUSY)

#define MMC_DATA_WRITE		BIT(8)
#define MMC_DATA_READ		BIT(9)

#define MMC_POWER_OFF		0
#define MMC_POWER_UP		1
#define MMC_POWER_ON		2

#define MMC_BUS_WIDTH_1		0
#define MMC_BUS_WIDTH_4		2
#define MMC_BUS_WIDTH_8		3

#define MMC_TIMING_LEGACY	0
#define MMC_TIMING_MMC_HS	1
#define MMC_TIMING_MMC_DDR52	8
#define MMC_TIMING_MMC_HS200	9
#define MMC_TIMING_MMC_HS400	10

#define MMC_SIGNAL_VOLTAGE_330	0
#define MMC_SIGNAL_VOLTAGE_180	1
#define MMC_SIGNAL_VOLTAGE_120	2

#define MMC_VDD_165_195		0x00000080
#define MMC_VDD_30_31		0x00040000
#define MMC_VDD_31_32		0x00080000
#define MMC_VDD_32_33		0x00100000
#define MMC_VDD_33_34		0x00200000

#define MMC_CAP_4_BIT_DATA	BIT(0)
#define MMC_CAP_MMC_HIGHSPEED	BIT(1)
#define MMC_CAP_8_BIT_DATA	BIT(6)
#define MMC_CAP_NONREMOVABLE	BIT(8)
#define MMC_CAP_UHS_DDR50	BIT(19)
#define MMC_CAP_1_8V_DDR	BIT(28)

#define MMC_CAP2_HS200_1_8V_SDR	BIT(5)
#define MMC_CAP2_HS200_1_2V_SDR	BIT(6)
#define MMC_CAP2_HS200		(MMC_CAP2_HS200_1_8V_SDR | MMC_CAP2_HS200_1_2V_SDR)
#define MMC_CAP2_HS400_1_8V	BIT(15)
#define MMC_CAP2_HS400_1_2V	BIT(16)
#define MMC_CAP2_HS400		(MMC_CAP2_HS400_1_8V | MMC_CAP2_HS400_1_2V)
#define MMC_CAP2_HS400_ES	BIT(20)

struct mmc_ios {
	unsigned int clock;
	unsigned char power_mode;
	unsigned char bus_width;
	unsigned char timing;
	unsigned char signal_voltage;
};

struct mmc_data {
	unsigned int blksz;
	unsigned int blocks;
	unsigned int flags;
	unsigned int timeout_ns;
	int error;
	unsigned int bytes_xfered;
	struct mmc_command *stop;
	struct scatterlist *sg;
	unsigned int sg_len;
};

struct mmc_command {
	u32 opcode;
	u32 arg;
	u32 resp[4];
	unsigned int flags;
	unsigned int busy_timeout;
	int error;
	struct mmc_data *data;
};

struct mmc_request {
	struct mmc_command *sbc;
	struct mmc_command *cmd;
	struct mmc_data *data;
	struct mmc_command *stop;
	void (*done)(struct mmc_request *);
};

struct mmc_card { int dummy; };
struct regulator { int dummy; };
struct mmc_supply { struct regulator *vqmmc; };
struct mmc_host;

struct mmc_host_ops {
	void (*request)(struct mmc_host *, struct mmc_request *);
	void (*set_ios)(struct mmc_host *, struct mmc_ios *);
	int (*start_signal_voltage_switch)(struct mmc_host *, struct mmc_ios *);
	int (*execute_tuning)(struct mmc_host *, u32);
	int (*get_cd)(struct mmc_host *);
	int (*get_ro)(struct mmc_host *);
	int (*card_busy)(struct mmc_host *);
};

struct mmc_host {
	const struct mmc_host_ops *ops;
	struct mmc_ios ios;
	struct mmc_supply supply;
	struct mmc_card *card;
	unsigned int f_min;
	unsigned int f_max;
	unsigned int actual_clock;
	unsigned int max_busy_timeout;
	u32 ocr_avail;
	u32 caps;
	u32 caps2;
	unsigned int max_segs;
	unsigned int max_blk_size;
	unsigned int max_blk_count;
	unsigned int max_seg_size;
	unsigned int max_req_size;
	unsigned int doing_init_tune;
	unsigned int need_retune;
	void *priv;
};

static inline void *mmc_priv(struct mmc_host *host) { return host->priv; }
struct mmc_host *mmc_alloc_host(int extra, struct device *dev);
void mmc_free_host(struct mmc_host *host);
int mmc_add_host(struct mmc_host *host);
void mmc_remove_host(struct mmc_host *host);
void mmc_request_done(struct mmc_host *host, struct mmc_request *mrq);
int mmc_regulator_get_supply(struct mmc_host *mmc);
int mmc_regulator_set_vqmmc(struct mmc_host *mmc, struct mmc_ios *ios);
int mmc_of_parse(struct mmc_host *host);
int mmc_send_tuning(struct mmc_host *host, u32 opcode, int *cmd_error);
int mmc_send_abort_tuning(struct mmc_host *host, u32 opcode);
void mmc_retune_needed(struct mmc_host *host);

#endif /* QUA_TEST_SHIM_H */
