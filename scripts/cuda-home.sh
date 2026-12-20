#!/usr/bin/env bash
# Print the CUDA toolkit directory this workspace should build and run with.
#
#     CUDA_HOME="$(scripts/cuda-home.sh)"
#
# Order, the ecosystem convention first:
#   1. CUDA_HOME, then CUDA_PATH, if set: the user's choice, always honoured
#      (a warning on stderr if the driver or the GPU cannot use it).
#   2. /usr/local/cuda, the administrator's symlink, if it is usable.
#   3. Otherwise the newest /usr/local/cuda-<version> that is usable, with a
#      note on stderr naming what was skipped and why.
#
# "Usable" means two things, and both have bitten this workspace:
#   - the driver can run it: the toolkit is no newer than the CUDA version
#     nvidia-smi reports. A newer toolkit links and even starts -- minor-version
#     compatibility -- but nothing JIT-compiles: NVRTC's PTX (cuda_ndt) and the
#     PTX nvcc embeds for an old -arch are refused with
#     cudaErrorUnsupportedPtxVersion. /usr/local/cuda moved to 13.4 on a 13.1
#     driver once, and every CUDA package broke without a word from the build.
#   - it knows the GPU: `nvcc --list-gpu-arch` lists compute_<cc>. NVRTC 12.3
#     stops at sm_90, and a Blackwell card is sm_120 (scripts/check-cuda-arch.sh).
#
# Without an NVIDIA GPU nothing can be checked; prints the convention's answer.
# Exit status: 0 with a directory printed, 1 if no toolkit is installed at all.
set -uo pipefail

note() { echo "cuda-home: $*" >&2; }

toolkit_version() {
    "$1/bin/nvcc" --version 2>/dev/null | sed -n 's/.*release \([0-9.]*\).*/\1/p'
}

# version_le A B: A <= B, compared as versions.
version_le() {
    [ "$(printf '%s\n%s\n' "$1" "$2" | sort -V | head -1)" = "$1" ]
}

driver_cuda=""
cc=""
if command -v nvidia-smi >/dev/null 2>&1; then
    driver_cuda="$(nvidia-smi 2>/dev/null | sed -n 's/.*CUDA Version: *\([0-9.]*\).*/\1/p' | head -1)"
    cc="$(nvidia-smi --query-gpu=compute_cap --format=csv,noheader 2>/dev/null \
        | tr -d ' .' | sort -n | head -1)"
fi

# why_unusable DIR: empty if usable, else the reason.
why_unusable() {
    local dir="$1" ver
    [ -x "$dir/bin/nvcc" ] || { echo "no nvcc"; return; }
    ver="$(toolkit_version "$dir")"
    if [ -n "$driver_cuda" ] && ! version_le "$ver" "$driver_cuda"; then
        echo "CUDA $ver is newer than the driver's $driver_cuda"
        return
    fi
    if [ -n "$cc" ] && ! "$dir/bin/nvcc" --list-gpu-arch 2>/dev/null | grep -qx "compute_$cc"; then
        echo "CUDA $ver cannot compile for sm_$cc"
        return
    fi
}

explicit="${CUDA_HOME:-${CUDA_PATH:-}}"
if [ -n "$explicit" ]; then
    reason="$(why_unusable "$explicit")"
    [ -n "$reason" ] && note "using $explicit as set, but $reason"
    echo "$explicit"
    exit 0
fi

default=/usr/local/cuda
if [ -z "$driver_cuda" ] && [ -z "$cc" ]; then
    # No GPU to check against: the convention's answer, if there is one.
    [ -x "$default/bin/nvcc" ] && { echo "$default"; exit 0; }
fi

reason="$(why_unusable "$default")"
if [ -z "$reason" ]; then
    echo "$default"
    exit 0
fi

# Newest usable versioned toolkit; aliases like cuda-12 resolve to a tree that
# is also listed by its full version, so compare real paths to skip repeats.
best="" best_ver="" seen=" "
for dir in /usr/local/cuda-*; do
    real="$(readlink -f "$dir")"
    case "$seen" in *" $real "*) continue ;; esac
    seen="$seen$real "
    [ -z "$(why_unusable "$dir")" ] || continue
    ver="$(toolkit_version "$dir")"
    if [ -z "$best" ] || version_le "$best_ver" "$ver"; then
        best="$real" best_ver="$ver"
    fi
done

if [ -n "$best" ]; then
    note "$default skipped ($reason); using $best (CUDA $best_ver)"
    note "set CUDA_HOME to choose another, or: sudo update-alternatives --config cuda"
    echo "$best"
    exit 0
fi

if [ -x "$default/bin/nvcc" ]; then
    note "no installed toolkit is usable; using $default anyway ($reason)"
    echo "$default"
    exit 0
fi
note "no CUDA toolkit found"
exit 1
