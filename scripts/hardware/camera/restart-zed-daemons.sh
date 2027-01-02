#!/usr/bin/env bash
# GMSL2 recovery on physical vehicles. Stop all camera clients before restarting services.
# https://support.stereolabs.com/articles/6047814290-how-can-i-recover-my-camera-without-unplugging-it
set -e
here=$(cd "$(dirname "$0")" && pwd)
source "$here/../../camera_display.sh"
camera_display
exec python3 "$here/zed_recovery.py" "$@"
