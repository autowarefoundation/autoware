#!/bin/bash
set -e

# Give the unprivileged user access to GPU render nodes (/dev/dri/*).
# The base entrypoint drops to ${USERNAME} with gosu, which only reads /etc/group,
# so --group-add from "docker run" has no effect. Mirror the device groups here.
for dev in /dev/dri/*; do
    [ -c "$dev" ] || continue
    gid=$(stat -c '%g' "$dev")
    if [ "$gid" = "0" ]; then
        # Some hosts' NVIDIA runtime creates the nodes as root:root 0600 in the container: there is no group to
        # join, so open the node itself. With --privileged it is the container's own node, the host's is unchanged.
        chmod a+rw "$dev" 2>/dev/null || true
        continue
    fi
    grp=$(getent group "$gid" | cut -d: -f1)
    if [ -z "$grp" ]; then
        grp="hostgpu${gid}"
        groupadd -g "$gid" "$grp" 2>/dev/null || true
    fi
    usermod -aG "$grp" "${USERNAME:-aw}" 2>/dev/null || true
done

exec /docker-entrypoint.sh "$@"
