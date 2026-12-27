// SPDX-License-Identifier: GPL-2.0
/*
 * MT6895 GPUEB power handshake for mainline panthor.
 *
 * This is the minimal client needed by the Mali CSF driver: tell the GPUEB
 * firmware where the shared status/debug memory is, then ask it to release
 * the GPU for MCU boot.
 */

#include <linux/debugfs.h>
#include <linux/fs.h>
#include <linux/io.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/printk.h>
#include <linux/seq_file.h>
#include <linux/soc/mediatek/mt6895_gpueb.h>
#include <linux/soc/mediatek/mtk_tinysys_ipi.h>

#include "gpueb_ipi.h"
#include "gpueb_reserved_mem.h"
#include "gpufreq_ipi.h"

static DEFINE_MUTEX(gpueb_power_lock);

/*
 * MT6897 firmware: the message starts with a magic word the EB leaves in
 * GPR 13, the payload sits at 0x10, COMMIT moved to 8, and the status block
 * is the whole 16 KiB MEM_ID_GPUFREQ (stock mtk_gpufreq_wrapper.ko).
 */
struct gpufreq_ipi_data_mt6897 {
	u32 magic;
	u32 cmd_id;
	u32 target;
	u32 pad;
	union {
		s32 return_value;
		u32 power_state;
		s32 oppidx;
		struct {
			u64 base;
			u32 size;
		} addr;
	} u;
};
static_assert(sizeof(struct gpufreq_ipi_data_mt6897) == 32);

#define MT6897_CMD_COMMIT		8
/* The caller polls with interrupts off, so do not wait IPI_TIMEOUT_MS (10 s) */
#define MT6897_COMMIT_TIMEOUT_MS	500
#define MT6897_GPR_MAGIC		13
#define MT6897_STATUS_SZ		0x4000
#define MT6897_ST_POWER_COUNT		(0x1c / 4)
#define MT6897_ST_BUCK			(0x20 / 4)
#define MT6897_ST_MTCMOS		(0x24 / 4)
#define MT6897_ST_CG			(0x28 / 4)
#define MT6897_ST_ACTIVE		(0x2c / 4)
#define MT6897_ST_POWER_CTRL_EN		(0xc4 / 4)
#define MT6897_ST_SHADER_PRESENT	(0xd0 / 4)

static union {
	struct gpufreq_ipi_data v1;
	struct gpufreq_ipi_data_mt6897 v2;
} gpueb_power_recv;
#define gpueb_power_recv_msg gpueb_power_recv.v1
static bool gpueb_mt6897;
static u32 gpueb_ipi_magic;
static void __iomem *gpueb_mt6897_oppidx;
static int gpueb_power_channel = -1;
static bool gpueb_power_registered;

/*
 * Debug view straight into the EB's shared status page: whatever the
 * firmware believes the current OPP indexes, frequencies, voltages and
 * limiters are. Field order mirrors downstream's struct
 * gpufreq_shared_status.
 */
static int gpueb_gpufreq_status_show(struct seq_file *s, void *unused)
{
	static const char * const names[] = {
		"cur_oppidx_gpu", "cur_oppidx_stack", "opp_num_gpu",
		"opp_num_stack", "cur_fgpu", "cur_fstack", "cur_vgpu",
		"cur_vstack", "cur_vsram_gpu", "cur_vsram_stack",
		"cur_power_gpu", "cur_power_stack", "max_power_gpu",
		"max_power_stack", "min_power_gpu", "min_power_stack",
		"cur_ceiling_gpu", "cur_floor_gpu", "cur_ceiling_stack",
		"cur_floor_stack", "cur_c_limiter_gpu", "cur_f_limiter_gpu",
		"cur_c_limiter_stack", "cur_f_limiter_stack", "power_control",
		"dvfs_state", "shader_present", "power_count", "aging_enable",
		"avs_enable", "sb_version", "ptp_version",
	};
	phys_addr_t va = gpueb_get_reserve_mem_virt_by_name("MEM_ID_GPUFREQ");
	u32 *p = (u32 *)(uintptr_t)va;
	unsigned int i;

	if (!va || IS_ERR_VALUE(va)) {
		seq_puts(s, "MEM_ID_GPUFREQ not available\n");
		return 0;
	}

	BUILD_BUG_ON(ARRAY_SIZE(names) != 32);
	for (i = 0; i < ARRAY_SIZE(names); i++)
		seq_printf(s, "%-20s %11d (0x%08x)\n", names[i],
			   (int)p[i], p[i]);

	seq_puts(s, "-- raw --\n");
	for (i = 0; i < 64; i++)
		seq_printf(s, "%08x%c", p[i], (i % 8 == 7) ? '\n' : ' ');

	return 0;
}
DEFINE_SHOW_ATTRIBUTE(gpueb_gpufreq_status);

static u32 *gpueb_mt6897_status(void)
{
	phys_addr_t va = gpueb_get_reserve_mem_virt_by_name("MEM_ID_GPUFREQ");

	if (!va || IS_ERR_VALUE(va))
		return NULL;
	return (u32 *)(uintptr_t)va;
}

static int gpueb_mt6897_send(struct gpufreq_ipi_data_mt6897 *msg,
			     unsigned int timeout_ms)
{
	int ret;

	msg->magic = gpueb_ipi_magic;
	ret = mtk_ipi_send_compl(&gpueb_ipidev, gpueb_power_channel,
				 IPI_SEND_POLLING, msg,
				 sizeof(*msg) / sizeof(u32), timeout_ms);
	if (ret != IPI_ACTION_DONE)
		return -EIO;
	return gpueb_power_recv.v2.u.return_value < 0 ?
	       gpueb_power_recv.v2.u.return_value : 0;
}

static void __iomem *gpueb_mt6897_iomap(const char *name)
{
	struct device_node *np;
	void __iomem *base;
	int idx;

	np = of_find_compatible_node(NULL, NULL, "mediatek,gpueb");
	if (!np)
		return NULL;
	idx = of_property_match_string(np, "reg-names", name);
	base = idx < 0 ? NULL : of_iomap(np, idx);
	of_node_put(np);
	return base;
}

/* The EB leaves a magic in GPR 13; stock reads it once and clears it. */
static int gpueb_mt6897_read_magic(void)
{
	void __iomem *gpr;

	if (gpueb_ipi_magic)
		return 0;

	gpr = gpueb_mt6897_iomap("gpueb_gpr_base");
	if (!gpr)
		return -ENODEV;

	gpueb_ipi_magic = readl(gpr + 4 * MT6897_GPR_MAGIC);
	if (gpueb_ipi_magic)
		writel(0, gpr + 4 * MT6897_GPR_MAGIC);
	iounmap(gpr);

	if (!gpueb_ipi_magic) {
		pr_err("GPUEB: no IPI magic in GPR %d\n", MT6897_GPR_MAGIC);
		return -EINVAL;
	}
	return 0;
}

static int gpueb_mt6897_init_shared(void)
{
	struct gpufreq_ipi_data_mt6897 msg = {};
	phys_addr_t pa = gpueb_get_reserve_mem_phys_by_name("MEM_ID_GPUFREQ");
	u32 *st = gpueb_mt6897_status();
	int ret;

	if (!pa || !st)
		return -ENOMEM;

	ret = gpueb_mt6897_read_magic();
	if (ret)
		return ret;

	memset(st, 0, MT6897_STATUS_SZ);
	msg.cmd_id = CMD_INIT_SHARED_MEM;
	msg.u.addr.base = pa;
	msg.u.addr.size = MT6897_STATUS_SZ;
	ret = gpueb_mt6897_send(&msg, IPI_TIMEOUT_MS);
	pr_info("GPUEB: INIT_SHARED_MEM ret=%d power_ctrl=%u shader=0x%x\n", ret,
		st[MT6897_ST_POWER_CTRL_EN], st[MT6897_ST_SHADER_PRESENT]);
	return ret;
}

/*
 * Power is confirmed only when the EB reports the MTCMOS and the BG3D clock
 * as on. Panthor must not touch the GPU otherwise: reading a powered-down
 * MFG block is a DEVAPC violation that resets the phone.
 */
static int gpueb_mt6897_power(bool on)
{
	struct gpufreq_ipi_data_mt6897 msg = {};
	u32 *st = gpueb_mt6897_status();
	int ret = 0;

	if (!st)
		return -ENOMEM;

	if (st[MT6897_ST_POWER_CTRL_EN]) {
		msg.cmd_id = CMD_POWER_CONTROL;
		msg.u.power_state = on ? POWER_ON : POWER_OFF;
		ret = gpueb_mt6897_send(&msg, IPI_TIMEOUT_MS);
	}

	pr_info("GPUEB: power(%d) ret=%d ctrl=%u count=%u buck=%u mtcmos=%u cg=%u active=%u\n",
		on, ret, st[MT6897_ST_POWER_CTRL_EN], st[MT6897_ST_POWER_COUNT],
		st[MT6897_ST_BUCK], st[MT6897_ST_MTCMOS], st[MT6897_ST_CG],
		st[MT6897_ST_ACTIVE]);

	if (!ret && on && (!st[MT6897_ST_MTCMOS] || !st[MT6897_ST_CG]))
		ret = -EIO;
	return ret;
}

/*
 * The EB drops a COMMIT that arrives while the GPU is idle, but answers 0.
 * Each time the GPU wakes up it commits the index it finds in this SRAM word,
 * so the word has to be right first (stock ged.ko does the same).
 */
static int gpueb_mt6897_commit(int target, int oppidx)
{
	struct gpufreq_ipi_data_mt6897 msg = {
		.cmd_id = MT6897_CMD_COMMIT,
		.target = target,
		.u.oppidx = oppidx,
	};
	u32 old;
	int ret;

	if (!gpueb_mt6897_oppidx)
		gpueb_mt6897_oppidx = gpueb_mt6897_iomap("sysram_oppidx");
	if (!gpueb_mt6897_oppidx)
		return -ENODEV;

	old = readl(gpueb_mt6897_oppidx);
	writel(oppidx, gpueb_mt6897_oppidx);
	readl(gpueb_mt6897_oppidx);	/* in the SRAM before the IPI goes out */

	ret = gpueb_mt6897_send(&msg, MT6897_COMMIT_TIMEOUT_MS);
	if (ret)
		writel(old, gpueb_mt6897_oppidx);
	return ret;
}

static int gpueb_power_init_locked(void)
{
	struct gpufreq_ipi_data msg = {};
	phys_addr_t shared_mem_pa;
	phys_addr_t shared_mem_size;
	int ret;

	if (gpueb_power_registered)
		return 0;

	mt6895_gpueb_available();	/* picks the MT6897 protocol */

	if (!gpueb_ipidev.ipi_inited)
		return -EPROBE_DEFER;

	gpueb_power_channel = gpueb_get_send_PIN_ID_by_name("IPI_ID_GPUFREQ");
	if (gpueb_power_channel < 0)
		return -ENODEV;

	ret = mtk_ipi_register(&gpueb_ipidev, gpueb_power_channel, NULL, NULL,
			       &gpueb_power_recv_msg);
	if (ret != IPI_ACTION_DONE && ret != IPI_DUPLEX)
		return -EIO;

	if (gpueb_mt6897) {
		ret = gpueb_mt6897_init_shared();
		if (ret)
			return ret;
		gpueb_power_registered = true;
		debugfs_create_file("gpueb_gpufreq_status", 0444, NULL, NULL,
				    &gpueb_gpufreq_status_fops);
		return 0;
	}

	shared_mem_pa = gpueb_get_reserve_mem_phys_by_name("MEM_ID_GPUFREQ");
	shared_mem_size = gpueb_get_reserve_mem_size_by_name("MEM_ID_GPUFREQ");
	if (!shared_mem_pa || !shared_mem_size)
		return -ENOMEM;

	msg.cmd_id = CMD_INIT_SHARED_MEM;
	msg.u.addr.status_base = shared_mem_pa;
	msg.u.addr.status_size = GPUFREQ_STATUS_MEM_SZ;
	msg.u.addr.debug_base = shared_mem_pa + GPUFREQ_STATUS_MEM_SZ;
	msg.u.addr.debug_size = shared_mem_size - GPUFREQ_STATUS_MEM_SZ;

	ret = mtk_ipi_send_compl(&gpueb_ipidev, gpueb_power_channel,
				 IPI_SEND_POLLING, &msg,
				 GPUFREQ_IPI_DATA_LEN, IPI_TIMEOUT_MS);
	if (ret != IPI_ACTION_DONE)
		return -EIO;

	gpueb_power_registered = true;
	debugfs_create_file("gpueb_gpufreq_status", 0444, NULL, NULL,
			    &gpueb_gpufreq_status_fops);
	pr_info("XAGA-GPUEB: CMD_INIT_SHARED_MEM done\n");
	return 0;
}



static int gpueb_power_commit_locked(int target, int oppidx)
{
	struct gpufreq_ipi_data msg = {};
	static unsigned int commit_count;
	int ret;

	if (gpueb_mt6897) {
		ret = gpueb_mt6897_commit(target, oppidx);
		if (commit_count++ < 16)
			pr_info("GPUEB: COMMIT target=%d idx=%d ret=%d\n",
				target, oppidx, ret);
		return ret;
	}

	msg.cmd_id = CMD_COMMIT;
	msg.target = target;
	msg.u.oppidx = oppidx;

	ret = mtk_ipi_send_compl(&gpueb_ipidev, gpueb_power_channel,
				 IPI_SEND_POLLING, &msg,
				 GPUFREQ_IPI_DATA_LEN, IPI_TIMEOUT_MS);
	if (ret != IPI_ACTION_DONE)
		return -EIO;

	if (commit_count++ < 64)
		pr_info("XAGA-GPUEB: COMMIT target=%u idx=%d transport=%d ack=%d\n",
			target, oppidx, ret, gpueb_power_recv_msg.u.return_value);

	if (gpueb_power_recv_msg.u.return_value < 0)
		return gpueb_power_recv_msg.u.return_value;

	return 0;
}


bool mt6895_gpueb_available(void)
{
	struct device_node *np;
	bool available;

	np = of_find_compatible_node(NULL, NULL, "mediatek,gpueb");
	available = np != NULL;
	if (np)
		gpueb_mt6897 = of_device_is_compatible(np, "mediatek,mt6897-gpueb");
	of_node_put(np);

	return available;
}
EXPORT_SYMBOL_GPL(mt6895_gpueb_available);

int mt6895_gpueb_power_control(unsigned int power_on)
{
	struct gpufreq_ipi_data msg = {};
	int ret;

	mutex_lock(&gpueb_power_lock);

	ret = gpueb_power_init_locked();
	if (ret)
		goto out;

	if (gpueb_mt6897) {
		ret = gpueb_mt6897_power(power_on);
		goto out;
	}

	msg.cmd_id = CMD_POWER_CONTROL;
	msg.u.power_state = power_on ? POWER_ON : POWER_OFF;

	ret = mtk_ipi_send_compl(&gpueb_ipidev, gpueb_power_channel,
				 IPI_SEND_POLLING, &msg,
				 GPUFREQ_IPI_DATA_LEN, IPI_TIMEOUT_MS);
	if (ret != IPI_ACTION_DONE) {
		ret = -EIO;
		goto out;
	}

	if (gpueb_power_recv_msg.u.return_value < 0)
		ret = gpueb_power_recv_msg.u.return_value;
	else
		ret = 0;

	/* Downstream gpufreq_v2 sends ONLY CMD_POWER_CONTROL here when the EB
	 * owns DVFS; the firmware restores its own boot OPP internally. Never
	 * commit OPP indexes from this path -- they are working-table indexes
	 * and belong to the DVFS client via mt6895_gpueb_commit().
	 */
	pr_info("XAGA-GPUEB: power_control(%u) ret=%d\n", power_on, ret);

out:
	mutex_unlock(&gpueb_power_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(mt6895_gpueb_power_control);

int mt6895_gpueb_power_on(void)
{
	return mt6895_gpueb_power_control(true);
}
EXPORT_SYMBOL_GPL(mt6895_gpueb_power_on);

int mt6895_gpueb_commit(unsigned int target, unsigned int oppidx)
{
	int ret;

	mutex_lock(&gpueb_power_lock);

	ret = gpueb_power_init_locked();
	if (!ret)
		ret = gpueb_power_commit_locked(target, oppidx);

	mutex_unlock(&gpueb_power_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(mt6895_gpueb_commit);
