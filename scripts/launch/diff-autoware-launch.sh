#!/usr/bin/env bash
# Compare autoware_launch's config/ and launch/ with ours (autosdv_launch).
# Sections: IDENTICAL, MODIFIED, MISSING (in autoware_launch, absent here),
# AUTOSDV-ONLY. Exit 1 if MISSING is non-empty.
set -u
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
ours="$root/src/launcher/autosdv_launch"

up=""
if command -v ros2 >/dev/null 2>&1; then
  prefix="$(ros2 pkg prefix autoware_launch 2>/dev/null || true)"
  [ -n "$prefix" ] && up="$prefix/share/autoware_launch"
fi
[ -d "$up" ] || up=/opt/autoware/1.5.0/share/autoware_launch
[ -d "$up" ] || { echo "autoware_launch not found" >&2; exit 2; }

ident=(); mod=(); miss=(); only=()
for d in config launch; do
  while IFS= read -r f; do
    rel="${f#"$up"/}"
    if [ ! -e "$ours/$rel" ]; then miss+=("$rel")
    elif cmp -s "$f" "$ours/$rel"; then ident+=("$rel")
    else mod+=("$rel"); fi
  done < <(find -L "$up/$d" -type f 2>/dev/null | sort)
  while IFS= read -r f; do
    rel="${f#"$ours"/}"
    [ -e "$up/$rel" ] || only+=("$rel")
  done < <(find -L "$ours/$d" -type f 2>/dev/null | sort)
done

section() { local t="$1"; shift; echo "== $t ($#)"; [ "$#" -gt 0 ] && printf '%s\n' "$@"; echo; }
echo "upstream: $up"
section IDENTICAL "${ident[@]}"
section MODIFIED "${mod[@]}"
section MISSING "${miss[@]}"
section AUTOSDV-ONLY "${only[@]}"
[ "${#miss[@]}" -eq 0 ]
