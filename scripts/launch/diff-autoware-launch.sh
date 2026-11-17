#!/usr/bin/env bash
# Compare autoware_launch 1.5.0's config/ and launch/ with ours (autosdv_launch), then each
# overlay (autosdv_launch/autoware/<version>/) with that version's files, where installed.
# Sections: IDENTICAL, MODIFIED, MISSING (in autoware_launch, absent here),
# AUTOSDV-ONLY. Exit 1 if MISSING is non-empty. The overlays' sections are
# diff_autoware_overlay.py's.
#
#   --check-headers  also exit 1 if a MODIFIED file's first line is not the
#                    fork header naming the upstream file:
#     <!-- autoware_launch <rel path> (1.5.0), AutoSDV: <what changed> -->   (XML)
#     # autoware_launch <rel path> (1.5.0), AutoSDV: <what changed>         (YAML, Python)
set -u
check_headers=0
for a in "$@"; do
  case "$a" in
    --check-headers) check_headers=1 ;;
    -h|--help) sed -n '2,12p' "$0"; exit 0 ;;
    *) echo "unknown argument: $a" >&2; exit 2 ;;
  esac
done
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
ours="$root/src/launcher/autosdv_launch"

# Always 1.5.0, whichever Autoware this shell carries: the base tree is its fork
up=/opt/autoware/1.5.0/share/autoware_launch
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

rc=0
[ "${#miss[@]}" -eq 0 ] || rc=1
if [ "$check_headers" -eq 1 ]; then
  bad=()
  for rel in "${mod[@]}"; do
    first="$(head -n1 "$ours/$rel")"
    case "$rel" in
      *.xml) want="<!-- autoware_launch $rel (1.5.0), AutoSDV: " ; tail=" -->" ;;
      *)     want="# autoware_launch $rel (1.5.0), AutoSDV: " ; tail="" ;;
    esac
    if [[ "$first" != "$want"?*"$tail" ]]; then bad+=("$rel"); fi
  done
  section "MODIFIED WITHOUT HEADER" "${bad[@]}"
  [ "${#bad[@]}" -eq 0 ] || rc=1
fi

for overlay in "$ours"/autoware/*/; do
  v="$(basename "$overlay")"
  share="/opt/autoware/$v/share"
  if [ ! -d "$share" ]; then echo "overlay $v: Autoware $v is not installed, not compared"; continue; fi
  args=(); [ "$check_headers" -eq 1 ] && args=(--check-headers)
  python3 "$root/scripts/launch/diff_autoware_overlay.py" "$ours" "$v" "$share" "${args[@]}" || rc=1
done
exit "$rc"
