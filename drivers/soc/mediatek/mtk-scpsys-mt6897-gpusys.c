// SPDX-License-Identifier: GPL-2.0
//
// MT6897 gpusys (gpu_eb_rpc) power domains — Mali GPU MFG1..MFG14.
//
// Reverse-engineered from the vendor mtk-scpsys-mt6897.ko (no source available).
// See reports/fixes/20260917-gpu-panthor-bringup-status.md.
//
// NOTE: two pitfalls (both fixed):
//   * of_device_id must carry .data = &mt6897_gpusys_data, otherwise
//     of_device_get_match_data() returns NULL and soc->domains crashes in probe,
//     showing up as a hang at the boot logo (late_initcall crash).
//   * Use late_initcall (arch_initcall is too early: devm_clk_get/devm_regulator_get_optional
//     in init_scp would fail before the subsystems are ready).
//
// Data:
//   base 0x13f91000, pwr_sta 0xFC0 / pwr_sta2nd 0xFC4, 12 domains MFG1..MFG14,
//   ctl_offs 0x70/0xA0/0xA4/0xA8/0xB0/0xB4/0xBC/0xC0/0xC4/0xC8/0xCC/0xD0,
//   caps=BYPASS_INIT_ON|IS_PWR_CON_ON, sram_pdn=0x100/ack=0x1000,
//   subdomain chain mfg1->mfg2->...->mfg14.
//   NOTE: bp_table is empty for now (bus protection type mapping not settled), so **power-domains cannot be attached to the GPU yet**.

#include <linux/clk.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/module.h>
#include <linux/mfd/syscon.h>
#include <linux/of_device.h>
#include <linux/platform_device.h>
#include <linux/pm_domain.h>
#include <linux/pm_opp.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>

#include "scpsys.h"
#include "mtk-scpsys.h"

#ifndef MTK_SCPD_BYPASS_INIT_ON
#define MTK_SCPD_BYPASS_INIT_ON	BIT(7)
#endif
#ifndef MTK_SCPD_IS_PWR_CON_ON
#define MTK_SCPD_IS_PWR_CON_ON	BIT(8)
#endif

#define MFG_CAPS	(MTK_SCPD_BYPASS_INIT_ON | MTK_SCPD_IS_PWR_CON_ON)

/*
 * Bus protection table (identical for every mfg domain), derived from vendor mtk-scpsys-mt6897.ko:
 * vendor bp entry stride=0x20, fields {type, set, clr, en, sta, mask, mask_ack, ignore};
 * we use mainline struct bus_prot {type,set,clr,en,sta,mask,ignore_clr_ack}
 * (vendor mask_ack == mask, can be merged). The type enum matches mainline: IFR=1 / SMI=2.
 *   type=IFR  -> scp->infracfg (DT points to ifr_bus 0x1002c000)
 *   type=SMI  -> scp->smi_common (DT points to gpu_eb_rpc 0x13f91000)
 *
 * NOTE: two points that were previously wrong:
 *   1) Order: the vendor order is [SMI 0x1A4, IFR 0x40, SMI 0x124, SMI 0x104],
 *      we originally put IFR first. clear walks in reverse, so order affects timing.
 *   2) ignore_clr_ack: all 4 vendor entries are 1 (BUS_PROT_IGN semantics). We defaulted to
 *      false, so clear_bus_protection() polled the sta bit, causing a timeout or even a hang.
 */
#define MFG_BP_TABLE {						\
		{ SMI_TYPE, 0x1A4, 0x1A8, 0x1A0, 0x1AC, 0xF,      true }, \
		{ IFR_TYPE, 0x40,  0x44,  0x40,  0x48,  0xF0000,  true }, \
		{ SMI_TYPE, 0x124, 0x128, 0x120, 0x12C, 0x180000, true }, \
		{ SMI_TYPE, 0x104, 0x108, 0x100, 0x10C, 0x180000, true }, \
	}

/*
 * NOTE: sta_mask must be 0; do not copy GENMASK(31,30) from mt6895.
 *   In the vendor mtk-scpsys-mt6897.ko the gpu_eb_rpc domain data has this field = 0, caps=0x180
 *   (=BYPASS_INIT_ON|IS_PWR_CON_ON). And in the
 *   IS_PWR_CON_ON branch scpsys_power_on() decides with scpsys_pwr_con_is_on():
 *        status = readl(ctl_addr) & sta_mask;  return status == sta_mask;
 *   gpusys ctl(0x13f91070) reads back 0x3312; & GENMASK(31,30) is always 0
 *   => the poll never succeeds => "Failed to power on mtcmos mfg1(-110)".
 *   With sta_mask=0, 0==0 is always true, same as vendor behavior.
 */
#define MFG_DOMAIN(_name, _ctl) {			\
		.name = _name,				\
		.sta_mask = 0,				\
		.ctl_offs = _ctl,			\
		.sram_pdn_bits = GENMASK(8, 8),		\
		.sram_pdn_ack_bits = GENMASK(12, 12),	\
		.caps = MFG_CAPS,			\
		.bp_table = MFG_BP_TABLE,		\
	}

static const struct scp_domain_data scp_domain_data_mt6897_gpusys[] = {
	[0]  = MFG_DOMAIN("mfg1",  0x70),
	[1]  = MFG_DOMAIN("mfg2",  0xA0),
	[2]  = MFG_DOMAIN("mfg3",  0xA4),
	[3]  = MFG_DOMAIN("mfg4",  0xA8),
	[4]  = MFG_DOMAIN("mfg6",  0xB0),
	[5]  = MFG_DOMAIN("mfg7",  0xB4),
	[6]  = MFG_DOMAIN("mfg9",  0xBC),
	[7]  = MFG_DOMAIN("mfg10", 0xC0),
	[8]  = MFG_DOMAIN("mfg11", 0xC4),
	[9]  = MFG_DOMAIN("mfg12", 0xC8),
	[10] = MFG_DOMAIN("mfg13", 0xCC),
	[11] = MFG_DOMAIN("mfg14", 0xD0),
};

static const struct scp_subdomain scp_subdomain_mt6897_gpusys[] = {
	{0, 1}, {1, 2}, {2, 3}, {3, 4}, {4, 5}, {5, 6},
	{6, 7}, {7, 8}, {8, 9}, {9, 10}, {10, 11},
};

static const struct scp_soc_data mt6897_gpusys_data = {
	.domains = scp_domain_data_mt6897_gpusys,
	.num_domains = ARRAY_SIZE(scp_domain_data_mt6897_gpusys),
	.subdomains = scp_subdomain_mt6897_gpusys,
	.num_subdomains = ARRAY_SIZE(scp_subdomain_mt6897_gpusys),
	.regs = {
		.pwr_sta_offs = 0xFC0,
		.pwr_sta2nd_offs = 0xFC4,
	}
};

static int mt6897_gpusys_probe(struct platform_device *pdev)
{
	const struct scp_subdomain *sd;
	const struct scp_soc_data *soc;
	struct scp *scp;
	struct genpd_onecell_data *pd_data;
	int i, ret;

	soc = of_device_get_match_data(&pdev->dev);
	if (!soc) {
		dev_err(&pdev->dev, "MT6897 gpusys: no match data!\n");
		return -ENODEV;
	}

	dev_info(&pdev->dev, "MT6897 gpusys: probe start (num_domains=%d)\n",
		 soc->num_domains);

	scp = init_scp(pdev, soc->domains, soc->num_domains, &soc->regs);
	if (IS_ERR(scp)) {
		dev_err(&pdev->dev, "MT6897 gpusys: init_scp failed %ld\n",
			PTR_ERR(scp));
		return PTR_ERR(scp);
	}

	ret = mtk_register_power_domains(pdev, scp, soc->num_domains);
	if (ret) {
		dev_err(&pdev->dev, "MT6897 gpusys: register failed %d\n", ret);
		return ret;
	}

	pd_data = &scp->pd_data;
	for (i = 0, sd = soc->subdomains; i < soc->num_subdomains; i++, sd++) {
		ret = pm_genpd_add_subdomain(pd_data->domains[sd->origin],
					     pd_data->domains[sd->subdomain]);
		if (ret && IS_ENABLED(CONFIG_PM))
			dev_err(&pdev->dev, "Failed to add subdomain: %d\n", ret);
	}

	dev_info(&pdev->dev, "MT6897 gpusys: registered %d MFG power domains\n",
		 soc->num_domains);
	return 0;
}

static const struct of_device_id of_scpsys_mt6897_gpusys_match[] = {
	{ .compatible = "mediatek,mt6897-gpusys",
	  .data = &mt6897_gpusys_data },
	{ /* sentinel */ }
};

static struct platform_driver mt6897_gpusys_drv = {
	.probe = mt6897_gpusys_probe,
	.driver = {
		.name = "mtk-scpsys-mt6897-gpusys",
		.suppress_bind_attrs = true,
		.of_match_table = of_scpsys_mt6897_gpusys_match,
	},
};

static int __init mt6897_gpusys_init(void)
{
	return platform_driver_register(&mt6897_gpusys_drv);
}
late_initcall(mt6897_gpusys_init);

/*
 * Probe: at the very start of boot read GPUEB(0x13c00000) and shared memory (0x7fe70000)
 * to tell whether the bootloader already ran the GPUEB firmware (before genpd turns domains off).
 */
static int __init gpueb_early_probe(void)
{
	void __iomem *b, *s;
	b = ioremap(0x13c00000, 0x1000);
	if (b) {
		pr_emerg("GPUEB-EARLY: 13c00000: +0=%08X +4=%08X +8=%08X +C=%08X +80=%08X +90=%08X\n",
			 readl(b + 0x0), readl(b + 0x4), readl(b + 0x8),
			 readl(b + 0xC), readl(b + 0x80), readl(b + 0x90));
		iounmap(b);
	}
	s = ioremap(0x7fe70000, 0x1000);
	if (s) {
		pr_emerg("GPUEB-EARLY: shmem: +0=%08X +4=%08X +8=%08X +C=%08X +10=%08X\n",
			 readl(s + 0x0), readl(s + 0x4), readl(s + 0x8),
			 readl(s + 0xC), readl(s + 0x10));
		iounmap(s);
	}
	return 0;
}
early_initcall(gpueb_early_probe);

MODULE_LICENSE("GPL");
MODULE_DESCRIPTION("MT6897 gpusys (gpu_eb_rpc) MFG power domains");
