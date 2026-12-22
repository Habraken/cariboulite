#! /bin/bash

# Boot-time vermagic check for the CaribouLite smi_stream_dev kernel module.
# Runs from smi_stream_vermagic_check.service after systemd-modules-load.
#
# Exit status is 0 when the driver is not installed or its vermagic matches
# the running kernel. On a missing or mismatched module it prints a warning
# to the journal and console and exits 1; boot continues either way.

set -u

# The service and a user shell have different PATHs; append the sbin directories
# so modinfo is found either way without shadowing a caller's PATH.
export PATH="${PATH:-}:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin"

KERNEL_RELEASE=$(uname -r)
MODULES_LOAD_CONF=${SMI_STREAM_MODULES_LOAD_CONF:-/etc/modules-load.d/smi_stream_mod.conf}
MODULES_DIR=${SMI_STREAM_MODULES_DIR:-/lib/modules}

# Only check systems where the driver installer enabled boot loading.
if [ ! -f "$MODULES_LOAD_CONF" ]; then
    exit 0
fi

if ! command -v modinfo >/dev/null 2>&1; then
    printf 'WARNING: modinfo (kmod package) is not available; cannot check the smi_stream_dev vermagic for kernel %s.\n' \
        "$KERNEL_RELEASE" >&2
    exit 1
fi

warn_rebuild() {
    printf 'Rebuild and reinstall from the repository root with:\n' >&2
    printf '  ./driver/install.sh install <mtu_mult> <dir_offs> <ch_offs>\n' >&2
    printf 'Use the values from /etc/modprobe.d/smi_stream_mod_cariboulite.conf.\n' >&2
    printf 'See driver/README.md, "Missing /dev/smi after a kernel update".\n' >&2
}

vermagic=$(modinfo -k "$KERNEL_RELEASE" -F vermagic smi_stream_dev 2>/dev/null || true)
if [ -n "$vermagic" ]; then
    if [ "${vermagic%% *}" = "$KERNEL_RELEASE" ]; then
        exit 0
    fi
    printf 'WARNING: smi_stream_dev vermagic "%s" does not match the running kernel %s; the radio will not work.\n' \
        "$vermagic" "$KERNEL_RELEASE" >&2
    warn_rebuild
    exit 1
fi

# No module for the running kernel; check whether one was installed for another.
other_dir=$(find "$MODULES_DIR" -type f -name 'smi_stream_dev.ko*' -printf '%h\n' 2>/dev/null | head -n 1)
if [ -n "$other_dir" ]; then
    printf 'WARNING: smi_stream_dev is installed under %s but not for the running kernel %s; the radio will not work after this kernel update.\n' \
        "$other_dir" "$KERNEL_RELEASE" >&2
else
    printf 'WARNING: smi_stream_dev is enabled at boot but no module is installed for the running kernel %s; the radio will not work.\n' \
        "$KERNEL_RELEASE" >&2
fi
warn_rebuild
exit 1
