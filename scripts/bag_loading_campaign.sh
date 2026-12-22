#!/usr/bin/env bash
# Loading test campaign for ROS1 bags and MCAP files in lidar_odometry_step_1: downloads public recordings, writes them
# in every container and compression, and times step 1's loading of each. See bag_loading_campaign.py --help.
#
# Runs with uv in bash on Linux, macOS and MSYS2 on Windows. Use the native Windows build of uv in MSYS2.
#
#   scripts/bag_loading_campaign.sh                       # download, prepare and run, data in ~/hdmapping_bag_campaign
#   scripts/bag_loading_campaign.sh --data /d/campaign run --variants ros1_bz2 mcap_zstd
#   scripts/bag_loading_campaign.sh --list
set -euo pipefail

if ! command -v uv >/dev/null; then
    echo "Install uv from https://docs.astral.sh/uv/getting-started/installation/ before running the bag campaign." >&2
    exit 1
fi

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
exec uv run --isolated --project "$here/.." --locked --only-group bags python "$here/bag_loading_campaign.py" "$@"
