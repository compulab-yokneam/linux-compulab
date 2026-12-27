.. SPDX-License-Identifier: GPL-2.0+

CompuLab i.MX8MP bus and DDR devfreq
===================================

Configuration
-------------

The feature is disabled by default. With
``CONFIG_COMPULAB_IMX8MP_DEVFREQ=n``, CompuLab device trees retain the
legacy NXP ``/busfreq`` node and omit the devfreq additions. The new NoC
operating-point filtering is also inactive.

To enable the feature, select ``CompuLab i.MX8MP bus and DDR devfreq
integration`` under ``Device Drivers -> SOC (System On Chip) specific
Drivers -> i.MX SoC drivers``, or set::

    CONFIG_COMPULAB_IMX8MP_DEVFREQ=y

This option selects ``CONFIG_PM_DEVFREQ``, ``CONFIG_ARM_IMX_BUS_DEVFREQ``
and ``CONFIG_ARM_IMX8M_DDRC_DEVFREQ``. Both drivers select the userspace
governor. Enabling only the generic driver options does not activate the
CompuLab device-tree integration.

When enabled, the CompuLab DT build passes
``CONFIG_COMPULAB_IMX8MP_DEVFREQ=1`` to the device-tree preprocessor. The
shared i.MX8MP description then includes
``compulab-imx8mp-devfreq.dtsi``. This supplies the NoC clock and operating
points, registers the DDR controller and disables the legacy ``/busfreq``
node. No additional overlay is required. The legacy
``CONFIG_IMX8M_BUSFREQ`` driver remains available to other platforms using
the same kernel configuration, but cannot bind to the replaced i.MX8MP
node. Do not re-enable that node while using devfreq.

The firmware-based DDR devfreq node is separate from the existing EDAC
memory controller under ``/soc@0``. The EDAC node and its register access
remain unchanged; the DDR devfreq driver uses SMC calls and does not map
the controller registers.

Build and deploy both the kernel and the matching device tree. For Yocto,
``bitbake linux-compulab`` uses ``compulab_v8_defconfig`` for the CompuLab
i.MX8MP machines. Persist the option in the kernel defconfig or in a
configuration fragment included by the kernel recipe. With a devtool
workspace, these source changes must also be exported to the kernel
recipe or committed to its selected source revision before building
outside the workspace.

Firmware and available rates
----------------------------

DDR frequency transitions run in TF-A, using the timing data prepared by
U-Boot SPL. TF-A must support the DDR DVFS frequency-count and frequency-info
SMC calls (``0xc2000004``, operations ``0x10`` and ``0x11``). The BSP's NXP
TF-A 2.14 source implements this interface. Older or different bootloader
firmware must be checked separately. A failure to query this interface
prevents the DDR devfreq driver from probing.

The DDR operating points cover the CompuLab SPL timing profiles: 100, 400,
3000, 3200, 3600 and 4000 MT/s. The sysfs interface reports DRAM core-clock
frequencies in Hz, which are one quarter of these data rates: for example,
3200 MT/s is 800000000 Hz. The DDR driver disables operating points absent
from the firmware's selected timing profile. A memory profile with only
one frequency point will expose only that point.

The NoC table covers 160, 200, 400, 500, 800 and 1000 MHz. The bus driver
filters out rates the clock cannot produce with its current parent and
SoC speed-grade constraints. In particular, the 1 GHz entry is not usable
when the clock provider limits the NoC to 800 MHz.

Userspace control
-----------------

Both drivers use the ``userspace`` governor by default. This exposes
frequency controls; it does not reproduce the legacy driver's automatic
bus-frequency request policy. Legacy ``request_bus_freq()`` clients do not
set devfreq constraints. Avoid selecting low frequencies under active
camera, display, storage or network loads without workload validation.
The ``simple_ondemand`` governor is not supported by these drivers because
they do not provide load counters.

Inspect the registered devices and firmware-filtered rates::

    for dev in /sys/class/devfreq/*; do
        [ -e "$dev/name" ] || continue
        echo "$dev: $(cat "$dev/name")"
        cat "$dev/governor"
        cat "$dev/available_frequencies"
        cat "$dev/cur_freq"
    done

The NoC device is normally named ``32700000.interconnect`` and the DDR
controller ``3d400000.ddr-devfreq``. Confirm these names on the
running system before using the following commands.

For a firmware profile advertising the corresponding rates, select
400 MHz NoC and a 3200 MT/s DDR data rate with::

    echo userspace > /sys/class/devfreq/32700000.interconnect/governor
    echo 400000000 > /sys/class/devfreq/32700000.interconnect/userspace/set_freq
    echo userspace > /sys/class/devfreq/3d400000.ddr-devfreq/governor
    echo 800000000 > /sys/class/devfreq/3d400000.ddr-devfreq/userspace/set_freq

Choose values from each device's ``available_frequencies``; devfreq may
round a request or clamp it to active QoS limits. Read ``cur_freq`` to
verify the resulting rate. To select each device's highest available rate,
use the ``performance`` governor instead::

    echo performance > /sys/class/devfreq/32700000.interconnect/governor
    echo performance > /sys/class/devfreq/3d400000.ddr-devfreq/governor

Check ``dmesg`` for ``imx-bus-devfreq``, ``imx8m-ddrc-devfreq``, clock or
firmware errors. The legacy
``/sys/bus/platform/drivers/imx_busfreq/busfreq/enable`` file should be
absent when the feature is enabled in the deployed device tree. Validate DDR transitions, suspend and
resume, and the intended workloads on each memory variant before release.
