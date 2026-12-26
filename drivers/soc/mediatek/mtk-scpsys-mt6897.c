// SPDX-License-Identifier: GPL-2.0
/*
 * MT6897 (Dimensity 8300 / Lenovo TB375FC) SPM power domains.
 *
 *   compatible = "mediatek,mt6897-scpsys"   (vendor DT: power-controller@1c001000)
 *
 * ============================================================================
 * Derived from (all offline and reproducible; see reports/20260918-wifi-bt-bringup-status.md §8):
 * ============================================================================
 *   build/modules/ko/mtk-scpsys-mt6897.ko          data-only module (.text is only 248 B)
 *   build/vendor-modules-.../mtk-scpsys.ko          core (init_scp / registration)
 *   tools/vendor-forensics/dump_scpsys_domains.py   parser
 *   ref/mt6897-scpsys-domains.json                  full data of the 33 + 12 domains
 *
 * Key conclusions (do not re-derive them):
 *
 *  1) Vendor domain entry stride = **712 B** (mainline struct scp_domain_data is only ~296 B),
 *     so the vendor table cannot be read with the mainline layout. Field offsets:
 *         +0x000 name  +0x010 sta_mask  +0x014 ctl_offs
 *         +0x038 sram_pdn_bits  +0x03C sram_pdn_ack_bits
 *         +0x0B0 caps  +0x0B4 bp_table[] (stride 0x20)
 *     conn = entry **1** of the SPM table (33 domains); in the vendor DT
 *     `consys { power-domains = <&scpsys 1>; }` matches this exactly.
 *
 *  2) The bp `type` field is **not** the mainline enum regmap_type, but
 *     the **index** into `bus_list[]`, the 5th argument of `init_scp()` (6 entries, index 0 reserved):
 *         [0] NULL     [1] gpu-eb-rpc(0x13f91000)  [2] ifr-bus(0x1002c000)
 *         [3] vlpcfg   [4] nemi-bus                [5] semi-bus
 *     Mapping back to the mainline struct bus_prot type:
 *         1 -> MFGRPC_TYPE   2 -> IFR_TYPE   3 -> VLP_TYPE
 *         4 -> NEMI_TYPE     5 -> SEMI_TYPE
 *     (Evidence: in `mt6897_scpsys_probe` of mtk-scpsys-mt6897.ko there is
 *       `mov w5,#0x6` + `adrp x4, bus_list`; the 6 pointer relocations of bus_list can be read directly;
 *       in the core's scpsys_bus_protect_disable, `regmap = scp->regmaps[bp.type]`,
 *       and the table is filled from index 1 => type=0 means "leave bus protection alone".)
 *
 *  3) All 4 bp entries of conn are **type=2** => all in the **ifr-bus (0x1002c000)**
 *     => mainline IFR_TYPE (with `infracfg = <&ifr_bus>`).
 *     Note: this looks like MT6895's CONN but differs (MT6895 offsets are 0xC44/0xC54/0xC94).
 *
 *  4) conn: sta_mask = 0, ctl_offs = 0xE04, no SRAM bits, no clocks, no subdomains,
 *     caps = BYPASS_INIT_ON | IS_PWR_CON_ON (= 0x180, same as vendor).
 *     sta_mask must be 0: the IS_PWR_CON_ON branch of scpsys_power_on() checks
 *     `(readl(ctl) & sta_mask) == sta_mask`, which is always true for 0 -- same as vendor
 *     (the gpueb case wrote GENMASK(31,30) here and the poll never succeeded).
 *
 *  5) SPM descriptor: base 0x1C001000, pwr_sta_offs = 0xFB0, pwr_sta2nd_offs = 0xFB4.
 *     (Measured vendor `struct scp_desc`: +0x08 num_domains, +0x18 num_subdomains,
 *       +0x1C pwr_sta_offs, +0x20 pwr_sta2nd_offs.)
 *
 * NOTE: this driver registers **only conn** (the only domain with a consumer). The data of the
 *    other 32 domains is in ref/mt6897-scpsys-domains.json; add them the same way when needed.
 */

#include <linux/init.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of_device.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/slab.h>

#include <dt-bindings/power/mediatek,mt6897-power.h>

#include "scpsys.h"
#include "mtk-scpsys.h"

#define MT6897_POWER_DOMAIN_NR	(MT6897_POWER_DOMAIN_AUDIO + 1)

/*
 * The display domains are switched through the hardware voter (hwv) and
 * carry no software bus protection. LK leaves them on for its splash, so they
 * register as off (BYPASS_INIT_ON): nothing is voted at probe, and the unused
 * domain pass never touches them. A consumer powers them on through genpd.
 */
#define MT6897_HWV_DOMAIN(_name, _shift, _clk) {		\
		.name = _name,					\
		.hwv_set_ofs = 0x0198,				\
		.hwv_clr_ofs = 0x019C,				\
		.hwv_done_ofs = 0x141C,				\
		.hwv_en_ofs = 0x1410,				\
		.hwv_set_sta_ofs = 0x146C,			\
		.hwv_clr_sta_ofs = 0x1470,			\
		.hwv_shift = _shift,				\
		.basic_clk_name = {_clk},			\
		.caps = MTK_SCPD_HWV_OPS | MTK_SCPD_BYPASS_INIT_ON, \
	}

/* Aligned with vendor caps = 0x180 */
#define MT6897_CONN_CAPS	(MTK_SCPD_BYPASS_INIT_ON | MTK_SCPD_IS_PWR_CON_ON)

/*
 * Bus protection table of conn -- all 4 bp entries in the vendor data are type=2 => ifr-bus.
 * Order matches the vendor table and must not be rearranged: clear walks in reverse, so order affects timing.
 * Vendor fields {type,set,clr,en,sta,mask,mask_ack,ignore}; mask_ack == mask,
 * merged into mainline struct bus_prot{type,set,clr,en,sta,mask,ignore_clr_ack}.
 * ignore_clr_ack = 1 (all 4 vendor entries are 1) -- false makes clear poll the sta bit,
 * causing a timeout or even a hang (the lesson from gpusys).
 */
#define MT6897_CONN_BP_TABLE {						\
		BUS_PROT_IGN(IFR_TYPE, 0x0004, 0x0008, 0x0000, 0x000C,	\
			     0x02000000),					\
		BUS_PROT_IGN(IFR_TYPE, 0x01C4, 0x01C8, 0x01C0, 0x01CC,	\
			     0x00000002),					\
		BUS_PROT_IGN(IFR_TYPE, 0x0004, 0x0008, 0x0000, 0x000C,	\
			     0x04000000),					\
		BUS_PROT_IGN(IFR_TYPE, 0x01C4, 0x01C8, 0x01C0, 0x01CC,	\
			     0x00000001),					\
	}

/*
 * Modem: values of the "md" entry in the stock mtk-scpsys-mt6897 table
 * (ctl 0xE00, extb iso 0xFA0[1:0], caps 0x20188, four ifr-bus steps, all
 * with ignore_clr_ack). LK leaves the modem MTCMOS on.
 */
#define MT6897_MD_BP_TABLE {						\
		BUS_PROT_IGN(IFR_TYPE, 0x0024, 0x0028, 0x0020, 0x002C,	\
			     0x00001000),					\
		BUS_PROT_IGN(IFR_TYPE, 0x0004, 0x0008, 0x0000, 0x000C,	\
			     0x00000800),					\
		BUS_PROT_IGN(IFR_TYPE, 0x0124, 0x0128, 0x0120, 0x012C,	\
			     0x00060000),					\
		BUS_PROT_IGN(IFR_TYPE, 0x0104, 0x0108, 0x0100, 0x010C,	\
			     0x00060000),					\
	}

static const struct scp_domain_data scp_domain_data_mt6897[] = {
	[MT6897_POWER_DOMAIN_CONN] = {
		.name = "conn",
		.sta_mask = 0,
		.ctl_offs = 0xE04,
		.sram_pdn_bits = 0,
		.sram_pdn_ack_bits = 0,
		.caps = MT6897_CONN_CAPS,
		.bp_table = MT6897_CONN_BP_TABLE,
	},
	/* The AFE registers fault and reset the phone while this domain is off. */
	[MT6897_POWER_DOMAIN_AUDIO] = {
		.name = "audio",
		.sta_mask = GENMASK(31, 30),
		.ctl_offs = 0xE2C,
		.sram_pdn_bits = BIT(8),
		.sram_pdn_ack_bits = BIT(12),
		.basic_clk_name = {"audio"},
		.subsys_clk_prefix = "audio",
		.caps = MTK_SCPD_BYPASS_INIT_ON | MTK_SCPD_IS_PWR_CON_ON,
		.bp_table = {
			BUS_PROT_IGN(IFR_TYPE, 0x00E4, 0x00E8, 0x00E0, 0x00EC,
				     BIT(6)),
		},
	},
	[MT6897_POWER_DOMAIN_MM_INFRA] =
		MT6897_HWV_DOMAIN("mm_infra", 0, "mm_infra"),
	[MT6897_POWER_DOMAIN_DIS0_SHUTDOWN] =
		MT6897_HWV_DOMAIN("dis0_shutdown", 3, "disp"),
	[MT6897_POWER_DOMAIN_DIS1_SHUTDOWN] =
		MT6897_HWV_DOMAIN("dis1_shutdown", 4, "disp1"),
	[MT6897_POWER_DOMAIN_OVL0_SHUTDOWN] =
		MT6897_HWV_DOMAIN("ovl0_shutdown", 5, "ovl"),
	[MT6897_POWER_DOMAIN_OVL1_SHUTDOWN] =
		MT6897_HWV_DOMAIN("ovl1_shutdown", 6, "ovl1"),
	[MT6897_POWER_DOMAIN_MD] = {
		.name = "md",
		.sta_mask = 0,
		.ctl_offs = 0xE00,
		.extb_iso_offs = 0xFA0,
		.extb_iso_bits = 0x3,
		.caps = MTK_SCPD_MD_OPS | MTK_SCPD_BYPASS_INIT_ON |
			MTK_SCPD_IS_PWR_CON_ON,
		.bp_table = MT6897_MD_BP_TABLE,
	},
};

/* conn is a root domain; the display chain hangs off mm_infra. */
static const struct scp_subdomain scp_subdomain_mt6897[] = {
	{MT6897_POWER_DOMAIN_MM_INFRA, MT6897_POWER_DOMAIN_DIS0_SHUTDOWN},
	{MT6897_POWER_DOMAIN_MM_INFRA, MT6897_POWER_DOMAIN_DIS1_SHUTDOWN},
	{MT6897_POWER_DOMAIN_DIS0_SHUTDOWN, MT6897_POWER_DOMAIN_OVL0_SHUTDOWN},
	{MT6897_POWER_DOMAIN_DIS1_SHUTDOWN, MT6897_POWER_DOMAIN_OVL1_SHUTDOWN},
};

static const struct scp_soc_data mt6897_data = {
	.domains = scp_domain_data_mt6897,
	.num_domains = MT6897_POWER_DOMAIN_NR,
	.subdomains = scp_subdomain_mt6897,
	.num_subdomains = ARRAY_SIZE(scp_subdomain_mt6897),
	.regs = {
		.pwr_sta_offs = 0xFB0,
		.pwr_sta2nd_offs = 0xFB4,
	},
};

static const struct of_device_id of_scpsys_match_tbl[] = {
	{
		.compatible = "mediatek,mt6897-scpsys",
		/* .data is mandatory! Otherwise of_device_get_match_data() returns NULL
		 * and soc->domains crashes in probe (hit in gpusys; showed as a hang at the boot logo). */
		.data = &mt6897_data,
	}, {
		/* sentinel */
	}
};

static int mt6897_scpsys_probe(struct platform_device *pdev)
{
	const struct scp_soc_data *soc;
	const struct scp_subdomain *sd;
	struct scp *scp;
	int i, ret;

	soc = of_device_get_match_data(&pdev->dev);
	if (!soc) {
		dev_err(&pdev->dev, "no match data\n");
		return -EINVAL;
	}

	dev_info(&pdev->dev,
		 "MT6897-SCPSYS: probe enter (num_domains=%d)\n",
		 soc->num_domains);

	scp = init_scp(pdev, soc->domains, soc->num_domains, &soc->regs);
	if (IS_ERR(scp))
		return PTR_ERR(scp);

	ret = mtk_register_power_domains(pdev, scp, soc->num_domains);
	if (ret)
		return ret;

	for (i = 0, sd = soc->subdomains; i < soc->num_subdomains; i++, sd++) {
		ret = pm_genpd_add_subdomain(scp->pd_data.domains[sd->origin],
					     scp->pd_data.domains[sd->subdomain]);
		if (ret)
			dev_err(&pdev->dev, "failed to add subdomain %d -> %d: %d\n",
				sd->origin, sd->subdomain, ret);
	}

	dev_info(&pdev->dev, "MT6897-SCPSYS: registered %d power domains\n",
		 soc->num_domains);

	return 0;
}

static struct platform_driver mt6897_scpsys_drv = {
	.probe = mt6897_scpsys_probe,
	.driver = {
		.name = "mtk-scpsys-mt6897",
		.suppress_bind_attrs = true,
		.owner = THIS_MODULE,
		.of_match_table = of_match_ptr(of_scpsys_match_tbl),
	},
};

/*
 * arch_initcall -- must not be late_initcall (lesson measured 2026-09-18)
 *
 * late_initcall was first used to avoid the gpusys pitfall ("arch_initcall is too early"). That lesson
 * only applies when the domain brings its own clocks/regulators; conn's domain data has no clk / supply,
 * so the two loops in init_scp are skipped and arch_initcall is completely safe.
 *
 * late_initcall, however, has fatal consequences: it runs **after device_initcall**, so
 *    1) by the time scpsys registers the conn genpd, device_initcalls such as consys/wifi have long run;
 *    2) consys probe returns -EPROBE_DEFER because the power domain is unavailable;
 *    3) **but the wifi driver (axi_probe of wlan_drv_gen4m) probes as usual and immediately accesses
 *       the WLAN CSR at 0x18000000** -- while the CONN MTCMOS is still unpowered
 *       => AXI bus stalls => hang at the boot logo (8 penguins), no USB/COM/ping.
 * This matches the measured symptom exactly: "hangs when connectivity is on, fine when off".
 *
 * The mt6895 port used as reference uses arch_initcall(mt6895_scpsys_init); aligned with it here.
 */
static int __init mt6897_scpsys_init(void)
{
	int ret;

	pr_info("MT6897-SCPSYS: driver init enter\n");
	ret = platform_driver_register(&mt6897_scpsys_drv);
	pr_info("MT6897-SCPSYS: driver init ret=%d\n", ret);
	return ret;
}

static void __exit mt6897_scpsys_exit(void)
{
	platform_driver_unregister(&mt6897_scpsys_drv);
}

arch_initcall(mt6897_scpsys_init);
module_exit(mt6897_scpsys_exit);
MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("MediaTek MT6897 SPM power domains (conn)");
