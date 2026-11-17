#!/usr/bin/env bash
set -e

SCRIPT_DIR="$(dirname "$(readlink -f "$0")")"
# Everything below is the selected Autoware version's entry in versions.yaml
# (scripts/version/autoware-version.sh): AUTOSDV_AUTOWARE_VERSION=2.1.0 installs
# 2.1.0 beside the default.
GET="${SCRIPT_DIR}/../../scripts/version/get-version.sh"
AW_VERSION="$("$GET" autoware.version)"
REPO_URL_BASE="$("$GET" autoware.localrepo_url_base)"

echo "→ Installing Autoware Localrepo $("$GET" autoware.package_version)..."

DEB_FILE=""
SHA256SUM=""

ARCH=$(uname -m)

if [[ "$ARCH" == "x86_64" ]]; then
    echo "  Detected architecture: amd64 (x86_64)"
    DEB_FILE="$("$GET" autoware.deb_amd64)"
    SHA256SUM="$("$GET" autoware.sha256_amd64)"
elif [[ "$ARCH" == "aarch64" ]]; then
    echo "  Detected architecture: arm64 (aarch64) - JetPack 6.x target (Jetson)"
    DEB_FILE="$("$GET" autoware.deb_jetpack62)"
    SHA256SUM="$("$GET" autoware.sha256_jetpack62)"
else
    echo "Error: Unsupported architecture: $ARCH"
    exit 1
fi

DATA_DIR="${DATA_DIR:-${SCRIPT_DIR}/../../data}"
DEB_DOWNLOAD_DIR="${DATA_DIR}/autoware-debian"
mkdir -p "${DEB_DOWNLOAD_DIR}"

DOWNLOAD_URL="${REPO_URL_BASE}/${DEB_FILE}"
TEMP_DEB="${DEB_DOWNLOAD_DIR}/${DEB_FILE}"

# Download helper: aria2c is the intended path, with wget then curl as
# fallbacks that still work but are MUCH slower.
#
# This is not a marginal optimisation. The release host throttles PER
# CONNECTION, so aria2c's ten connections beat a single stream by roughly an
# order of magnitude on a ~2 GB file. Measured on an AGX Orin against this
# exact URL: wget 383 KB/s, aria2c 2905 KB/s -- 7.6x, which is four hours
# against ten minutes. Every fallback therefore warns rather than proceeding
# quietly; the desktop container spent an hour crawling at 182 KB/s before
# anyone noticed it had silently taken the slow path.
download_deb() {
    local url="$1" dir="$2" out="$3" sha="$4"
    local dest="${dir}/${out}"

    if command -v aria2c &> /dev/null; then
        echo "  Downloading with aria2c (parallel, 10 connections)..."
        local args=(--dir="$dir" --out="$out" -x 10 -s 10 -k 1M)
        [[ -n "$sha" ]] && args+=(--checksum=sha-256="$sha")
        if aria2c "$url" "${args[@]}"; then
            return 0  # aria2c verified the checksum inline
        fi
        echo "  WARNING: aria2c failed; falling back to a SINGLE-STREAM download." >&2
        echo "           Expect roughly 8x longer -- hours rather than minutes." >&2
        rm -f "$dest"
    else
        echo "  WARNING: aria2c is not installed; falling back to a SINGLE-STREAM" >&2
        echo "           download. This host throttles per connection, so expect" >&2
        echo "           roughly 8x longer -- hours rather than minutes for ~2 GB." >&2
        echo "           Install it and re-run to take the fast path:" >&2
        echo "               sudo apt-get install -y aria2" >&2
    fi

    if command -v wget &> /dev/null; then
        echo "  Downloading with wget (single stream)..."
        wget -O "$dest" "$url" || { echo "  wget failed."; rm -f "$dest"; return 1; }
    elif command -v curl &> /dev/null; then
        echo "  Downloading with curl (single stream)..."
        curl --progress-bar -fL -o "$dest" "$url" || { echo "  curl failed."; rm -f "$dest"; return 1; }
    else
        echo "Error: need aria2c, wget, or curl to download ${out}, none found."
        return 1
    fi

    # aria2c checks the hash during transfer; the wget/curl path verifies after.
    if [[ -n "$sha" ]]; then
        echo "  Verifying checksum..."
        local actual
        actual=$(sha256sum "$dest" | awk '{print $1}')
        if [[ "$actual" != "$sha" ]]; then
            echo "  ERROR: checksum mismatch for ${dest}"
            echo "  Expected: ${sha}"
            echo "  Actual:   ${actual}"
            rm -f "$dest"
            return 1
        fi
        echo "  Checksum matches."
    fi
}

echo "  Downloading ${DOWNLOAD_URL} to ${DEB_DOWNLOAD_DIR}..."

DOWNLOAD_REQUIRED=false
if [[ -f "$TEMP_DEB" ]]; then
    echo "  File ${DEB_FILE} already exists. Verifying checksum..."
    if [[ -n "$SHA256SUM" ]]; then
        ACTUAL_SHA256SUM=$(sha256sum "$TEMP_DEB" | awk '{print $1}')
        if [[ "$ACTUAL_SHA256SUM" == "$SHA256SUM" ]]; then
            echo "  Checksum matches. Skipping download."
        else
            echo "--------------------------------------------------------------------------------"
            echo "  ERROR: Checksum mismatch for existing file: ${TEMP_DEB}"
            echo "  Expected SHA256: ${SHA256SUM}"
            echo "  Actual SHA256:   ${ACTUAL_SHA256SUM}"
            echo "  This likely means the downloaded file is corrupted or has been modified."
            echo "  Please manually remove or rename the file, or update the script with the"
            echo "  correct checksum if you are using a custom build."
            echo "  Exiting to prevent accidental deletion of a potentially custom file."
            echo "--------------------------------------------------------------------------------"
            exit 1 # Exit with an error
        fi
    else
        echo "  No checksum provided for verification. Skipping download assuming integrity."
    fi
else
    echo "  File ${DEB_FILE} not found. Downloading..."
    DOWNLOAD_REQUIRED=true
fi

if [[ "$DOWNLOAD_REQUIRED" == "true" ]]; then
    # Get aria2c before downloading anything. A clean machine has none, and
    # without it download_deb's preferred path is one nobody ever takes -- see
    # the measurements on that function. The desktop container image installs
    # aria2 itself, so this is for bare machines: a user laptop, a fresh
    # workstation, CI.
    #
    # Best-effort on purpose. An apt failure here must not fail the step; the
    # fallback still works, and now says loudly that it is the slow path.
    if ! command -v aria2c &> /dev/null; then
        echo "  aria2c not found; installing it for a parallel download..."
        sudo apt-get update -qq || true
        sudo apt-get install -y --no-install-recommends aria2 || true
    fi
    download_deb "${DOWNLOAD_URL}" "${DEB_DOWNLOAD_DIR}" "${DEB_FILE}" "${SHA256SUM}"
else
    echo "  Using existing file: ${TEMP_DEB}"
fi

echo "  Installing Autoware localrepo..."
sudo apt update
sudo apt install -y "$TEMP_DEB"

# Run setup-prerequisites.sh
#
# Left to itself this script asks its own questions partway through ours, which
# is a second interactive session arriving after the user thought they had
# answered everything. What it will and will not accept as flags decides how
# much of that can be avoided, and the answer is narrower than it looks:
#
#   --no-ros / --install-ros    answer the ROS question. Fine.
#   --all-nvidia / --no-nvidia  answer the NVIDIA question AND set
#                               NVIDIA_PROMPTED, so the menu does not open.
#   --cuda --cudnn --tensorrt   set the variables but NOT NVIDIA_PROMPTED, so
#                               the four-item menu opens anyway.
#   --no-spconv                 DOES NOT EXIST. Passing it is a hard error:
#                               "[ERROR] Unknown option: --no-spconv", and the
#                               step dies there. This script used to pass it.
#
# So there is no flag that installs CUDA, cuDNN and TensorRT while declining
# SpConv. The choice is between everything and nothing, and it is made here from
# what the machine already has rather than from a menu answer:
#
#   NVIDIA stack already present -> --no-nvidia. Nothing to install, no menu,
#                                   and no SpConv tarball built for CUDA 12.8
#                                   landing on a box running something else.
#   not present                  -> --all-nvidia, which is the nested script's
#                                   own default selection. SpConv comes with it;
#                                   it is dead weight for this stack (BEVFusion
#                                   and friends), not a hazard.
#
# Override either way with AUTOWARE_PREREQ_NVIDIA=y|n.
#
# The final "Proceed with installation?" prompt is unconditional -- even -y does
# not skip it -- so it is answered on stdin. That is the one question this
# wrapper cannot remove with a flag.
if [ -f /usr/share/autoware/setup-prerequisites.sh ]; then
    PREREQ_ARGS=()

    # ROS 2: the ros2 step installs it before this one. Letting the nested
    # script install it again is at best redundant and at worst a different
    # configuration.
    if [ "${AUTOWARE_PREREQ_ROS:-n}" = "y" ]; then
        PREREQ_ARGS+=(--install-ros)
    else
        # --no-ros is a promise that ROS is already there. Break that promise
        # and the failure surfaces later as a wall of unmet apt dependencies
        # from autoware-full-1-5-0, naming ros-humble packages rather than the
        # step that installs them. (Guard borrowed from the golf cart, which
        # hit exactly that.)
        if [ ! -f /opt/ros/humble/setup.bash ]; then
            echo "ROS 2 Humble is not installed, and this step is configured not to" >&2
            echo "install it (AUTOWARE_PREREQ_ROS is not 'y')." >&2
            echo "Run the ros2 step first:  ./setup.sh --only ros2" >&2
            echo "Or set AUTOWARE_PREREQ_ROS=y to let Autoware's own prerequisite" >&2
            echo "script install it." >&2
            exit 1
        fi
        PREREQ_ARGS+=(--no-ros)
    fi

    if [ -n "${AUTOWARE_PREREQ_NVIDIA:-}" ]; then
        nvidia_wanted="$AUTOWARE_PREREQ_NVIDIA"
    elif command -v nvcc >/dev/null 2>&1 && \
         ls /usr/lib/*-linux-gnu/libnvinfer.so* >/dev/null 2>&1; then
        echo "  CUDA and TensorRT are already installed; skipping the NVIDIA step."
        nvidia_wanted=n
    else
        echo "  CUDA or TensorRT missing; installing the full NVIDIA set."
        nvidia_wanted=y
    fi

    if [ "$nvidia_wanted" = "y" ]; then
        PREREQ_ARGS+=(--all-nvidia)
    else
        PREREQ_ARGS+=(--no-nvidia)
    fi

    echo "  Running /usr/share/autoware/setup-prerequisites.sh ${PREREQ_ARGS[*]}..."
    # `yes` rather than a single y: the prompt loop re-asks on anything it does
    # not recognise, and a closed stdin would spin it.
    yes | sudo /usr/share/autoware/setup-prerequisites.sh "${PREREQ_ARGS[@]}"
else
    echo "  Warning: /usr/share/autoware/setup-prerequisites.sh not found. Skipping."
fi

echo "  Updating apt cache after localrepo installation..."
sudo apt update

# Fix: If time-daemon is not provided by any package, install chrony.
# This is to satisfy the time-daemon dependency of autoware-full-1-5-0.
if ! apt-cache search --names-only '^time-daemon$' | grep -q 'time-daemon'; then
    echo "  'time-daemon' not found in any package. Installing 'chrony' as a replacement."
    sudo apt install -y chrony
fi

AW_FULL="autoware-full-${AW_VERSION//./-}"
echo "  Installing ${AW_FULL}..."
sudo apt install -y "${AW_FULL}"

echo "✓ Autoware Localrepo $("$GET" autoware.package_version) and ${AW_FULL} installed successfully."

