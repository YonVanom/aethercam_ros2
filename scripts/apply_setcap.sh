#!/usr/bin/env bash
# Grants CAP_NET_RAW to the installed aether_cam_driver_node binary so it can open a raw
# capture socket (and SO_BINDTODEVICE for the DHCP-lite responder) without running the whole
# node as root. See README.md "setcap" section for the full rationale.
#
# Must be re-run after every rebuild: with `colcon build --symlink-install` the path under
# install/ is a symlink into build/, and setcap needs to act on the real (target) file, not the
# symlink -- but even without --symlink-install, a rebuild produces a new inode, so the
# capability never survives a build either way.
#
# Usage:
#   scripts/apply_setcap.sh [ros2_ws_dir]
#
# ros2_ws_dir is optional. If omitted, it is auto-detected from this script's own location
# (resolved through symlinks via readlink -f), i.e. "two directories up from
# src/aether_cam_driver/scripts/" -- so this script works correctly whether you invoke it as
# ./scripts/apply_setcap.sh from the ros2_ws root, as an absolute/relative path from anywhere
# else, or via a symlink to it. Pass an explicit path as $1 to override auto-detection (e.g. if
# you copied this script out of the source tree).

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
# scripts/ -> src/aether_cam_driver -> src -> ros2_ws
AUTO_WS_DIR="$(cd "${SCRIPT_DIR}/../../.." && pwd)"

WS_DIR="${1:-${AUTO_WS_DIR}}"

INSTALLED_BIN="${WS_DIR}/install/aether_cam_driver/lib/aether_cam_driver/aether_cam_driver_node"

if [[ ! -e "${INSTALLED_BIN}" ]]; then
  echo "error: not found: ${INSTALLED_BIN}" >&2
  echo "  (build first: colcon build --packages-select aether_cam_driver --symlink-install)" >&2
  echo "  (or pass the ros2_ws directory explicitly: $0 /path/to/ros2_ws)" >&2
  exit 1
fi

# Resolve through the --symlink-install symlink (or any other symlink) to the real file --
# setcap sets an extended attribute on the actual inode, which is meaningless on a symlink.
REAL_BIN="$(readlink -f "${INSTALLED_BIN}")"

echo "Installed path: ${INSTALLED_BIN}"
echo "Real file:      ${REAL_BIN}"
echo

echo "Applying cap_net_raw+ep (requires root)..."
sudo setcap cap_net_raw+ep "${REAL_BIN}"

echo
echo "Verifying:"
getcap "${REAL_BIN}"
