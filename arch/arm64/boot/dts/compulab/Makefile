DTC_FLAGS := -@

# DT preprocessing does not include the kernel's generated configuration.
# Keep this switch local to the CompuLab device trees.
ifeq ($(CONFIG_COMPULAB_IMX8MP_DEVFREQ),y)
$(obj)/%.dtb $(obj)/%.dtbo: private dtc_cpp_flags += -DCONFIG_COMPULAB_IMX8MP_DEVFREQ=1
endif

# Common i.MX8MP overlays
dtb-$(CONFIG_ARCH_MXC) += compulab-imx8mp-lowmem.dtbo

# include $(srctree)/arch/arm64/boot/dts/compulab/Makefile.imx8mm
include $(srctree)/arch/arm64/boot/dts/compulab/Makefile.ucm-imx8mp
include $(srctree)/arch/arm64/boot/dts/compulab/Makefile.iot-imx8mp
include $(srctree)/arch/arm64/boot/dts/compulab/Makefile.som-imx8mp
include $(srctree)/arch/arm64/boot/dts/compulab/Makefile.mcm-imx8pv2
include $(srctree)/arch/arm64/boot/dts/compulab/Makefile.mcm-imx8mp
include $(srctree)/arch/arm64/boot/dts/compulab/Makefile.ucm-imx93
include $(srctree)/arch/arm64/boot/dts/compulab/Makefile.mcm-imx93
include $(srctree)/arch/arm64/boot/dts/compulab/Makefile.ucm-imx95
include $(srctree)/arch/arm64/boot/dts/compulab/Makefile.ucm-imx952
#include $(srctree)/arch/arm64/boot/dts/compulab/Makefile.mcm-imx95
