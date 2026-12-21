#!/usr/bin/env bash
# Clear a package's build/ and install/ trees when they hold dangling symlinks.
#
# Under --symlink-install, colcon symlinks every source file of a Python package
# into build/<pkg>/. When a file moves to another package (the ArUco launch files
# left the waypoint package for autosdv_aruco_localization), the old symlink stays
# behind, dangling, and the next build of that package fails with
#   error: can't copy 'build/<pkg>/launch/<file>': doesn't exist or not a regular file
# Removing that one package's build and install trees is the fix; this does it
# before `just build`, for exactly the packages that need it.
set -euo pipefail
root=${1:-.}
[ -d "$root/build" ] || exit 0
for dir in "$root"/build/*/; do
    pkg=$(basename "$dir")
    if [ -n "$(find "$dir" -maxdepth 4 -xtype l -print -quit 2>/dev/null)" ]; then
        echo "clearing build/$pkg and install/$pkg: a file it symlinked has moved or gone"
        rm -rf "$root/build/$pkg" "$root/install/$pkg"
    fi
done

# A CMake package configured with another nvcc keeps it: CMAKE_CUDA_COMPILER is
# cached on the first configure, and CUDACXX is read only then. When the chosen
# toolkit changes (scripts/cuda-home.sh), such a package would go on building
# with the old one -- and with its cached CMAKE_CUDA_ARCHITECTURES, which CUDA 13
# rejects outright when it is 52. Clear exactly those packages.
if [ -n "${CUDACXX:-}" ] && [ -x "$CUDACXX" ]; then
    want=$(readlink -f "$CUDACXX")
    for cache in "$root"/build/*/CMakeCache.txt; do
        [ -f "$cache" ] || continue
        have=$(sed -n 's/^CMAKE_CUDA_COMPILER:[A-Z]*=//p' "$cache")
        [ -n "$have" ] || continue
        if [ "$(readlink -f "$have")" != "$want" ]; then
            pkg=$(basename "$(dirname "$cache")")
            echo "clearing build/$pkg and install/$pkg: configured with $have, building with $CUDACXX"
            rm -rf "$root/build/$pkg" "$root/install/$pkg"
        fi
    done
fi
