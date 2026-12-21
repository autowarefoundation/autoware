#!/bin/bash
set -e

# Remap aw user to match host UID/GID (avoids permission issues with mounted volumes)
if [ -n "${HOST_UID}" ] && [ -n "${HOST_GID}" ]; then
    usermod -u "${HOST_UID}" "${USERNAME}" >/dev/null 2>&1 || true
    groupmod -g "${HOST_GID}" "${USERNAME}" >/dev/null 2>&1 || true
fi

try_set() {
    "$@" >/dev/null 2>&1 ||
        echo "[entrypoint] WARN: failed: $* (need --privileged or --cap-add=NET_ADMIN)" >&2
}

# procps sysctl -w exits 0 when the key is read-only, so check the value instead
try_sysctl() {
    sysctl -w "$1" >/dev/null 2>&1 || true
    if [ "$(sysctl -n "${1%%=*}" 2>/dev/null)" != "${1#*=}" ]; then
        local hint
        if [ "${1%%=*}" = "net.core.rmem_max" ]; then
            hint="need --privileged with --net host"
        else
            hint="on a bridge network, use --sysctl $1"
        fi
        echo "[entrypoint] WARN: failed: sysctl -w $1 ($hint)" >&2
    fi
}

# Enable multicast on loopback so DDS discovery works when pinned to lo
try_set ip link set lo multicast on

# Apply system-wide network tuning for DDS (needs --privileged or --cap-add=NET_ADMIN)
# https://autowarefoundation.github.io/autoware-documentation/main/installation/additional-settings-for-developers/network-configuration/dds-settings/#tune-system-wide-network-settings
try_sysctl net.core.rmem_max=2147483647
try_sysctl net.ipv4.ipfrag_time=3
try_sysctl net.ipv4.ipfrag_high_thresh=134217728

# shellcheck source=/dev/null
source "/opt/ros/${ROS_DISTRO}/setup.bash"

if [ "${AUTOWARE_RUNTIME}" = "1" ] && [ -f /opt/autoware/setup.bash ]; then
    # shellcheck source=/dev/null
    source /opt/autoware/setup.bash
fi

exec gosu "${USERNAME}" "$@"
