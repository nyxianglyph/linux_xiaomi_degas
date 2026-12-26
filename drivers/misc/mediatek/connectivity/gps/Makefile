# SPDX-License-Identifier: GPL-2.0
#
# MediaTek GNSS data link, v051 platform (MT6897).

CONNINFRA_SRC := $(srctree)/drivers/misc/mediatek/connectivity/conninfra

ccflags-y += -DMTK_GENERIC_HAL
ccflags-y += -DGPS_DL_HAS_CONNINFRA_DRV=1
ccflags-y += -DMTK_SIP_KERNEL_GPS_CONTROL=0xc2000537

# the platform headers take precedence over the common ones
ccflags-y += -I$(src)/plat/v051
ccflags-y += -I$(src)/plat/v051/inc
ccflags-y += -I$(src)/plat/v051/hw/inc
ccflags-y += -I$(src)/inc
ccflags-y += -I$(src)/linux/inc
ccflags-y += -I$(src)/link/inc
ccflags-y += -I$(src)/lib/inc
ccflags-y += -I$(src)/hal/inc
ccflags-y += -I$(src)/hw/inc

ccflags-y += -I$(CONNINFRA_SRC)/include
ccflags-y += -I$(CONNINFRA_SRC)/debug_utility
ccflags-y += -I$(CONNINFRA_SRC)/debug_utility/include
ccflags-y += -I$(CONNINFRA_SRC)/debug_utility/connsyslog
ccflags-y += -I$(CONNINFRA_SRC)/debug_utility/coredump
ccflags-y += -I$(CONNINFRA_SRC)/debug_utility/metlog

obj-$(CONFIG_MTK_COMBO_GPS) += gps_drv_dl_v051.o

gps_drv_dl_v051-y := \
	gps_dl_context.o \
	gps_dl_module.o \
	gps_each_link.o \
	lib/gps_dl_dma_buf.o \
	lib/gps_dl_dma_buf_lock.o \
	lib/gps_dl_lib_misc.o \
	lib/gps_dl_hist_rec.o \
	lib/gps_dl_hist_rec2.o \
	lib/gps_dl_time_tick.o \
	lib/gps_dl_name_list.o \
	hw/gps_dl_hw_atf_conn_infra.o \
	hw/gps_dl_hw_semaphore.o \
	hw/gps_dl_hw_bgf.o \
	hw/gps_dl_hw_atf_gps.o \
	hw/gps_dl_hw_atf_power_ctrl.o \
	hw/gps_dl_hw_atf_usrt_apb.o \
	hw/gps_dl_hw_util.o \
	hw/gps_dl_hw_atf_mvcd.o \
	hal/gps_dl_hal.o \
	hal/gps_dl_hal_util.o \
	hal/gps_dsp_fsm.o \
	hal/gps_dl_power_ctrl.o \
	hal/gps_dl_isr.o \
	hal/gps_dl_dma.o \
	hal/gps_dl_mcub.o \
	hal/gps_dl_zbus.o \
	hal/gps_dl_conn_infra.o \
	hal/gps_dl_hal_met2_0.o \
	link/gps_dl_link_event_proc.o \
	link/gps_dl_link_hal_ctrl.o \
	link/gps_dl_link_irq_ctrl.o \
	link/gps_dl_link_state.o \
	link/gps_dl_link_sync.o \
	link/gps_dl_link_util.o \
	link/gps_dl_subsys_reset.o \
	linux/gps_data_link_devices.o \
	linux/gps_each_device.o \
	linux/gps_dl_linux.o \
	linux/gps_dl_linux_plat_drv.o \
	linux/gps_dl_linux_reserved_mem.o \
	linux/gps_dl_linux_reserved_mem_v2.o \
	linux/gps_dl_iomem_dump.o \
	linux/gps_dl_emi.o \
	linux/gps_dl_ctrld.o \
	linux/gps_dl_procfs.o \
	linux/gps_dl_osal.o \
	linux/gps_dl_linux_clock_mng.o \
	plat/v051/gps_dl_hw_dep_bgf.o \
	plat/v051/gps_dl_hw_dep_gps.o \
	plat/v051/gps_dl_hw_dep_dma.o \
	plat/v051/gps_dl_hw_dep_debug.o \
	plat/v051/gps_dl_hw_dep_met2_0.o
