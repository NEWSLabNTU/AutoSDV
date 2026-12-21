#!/usr/bin/env bash
# Report course-specific terms. Prints file:line:match per hit; exit 1 on any hit.
# Usage: no_course_terms.sh [PATH...]
#   Default: tracked files of this repo and of the fork submodules
#   src/param/autoware_individual_params, src/vehicle/autosdv_vehicle_launch and
#   src/localization/tier4_localization_launch.
# Allow-list: the organisation's names and hosts (NEWSLabNTU, NEWSLab, the release-tag
# suffix newslabN, the host newslabn, *.ntu.edu.tw: names this repository cannot rename), scenario-world-bridge's
# scripts/ntu_twin directory (an external path), paths containing docs/superpowers/,
# this script and its test. Words match whole-word where a substring would misfire
# (\bgrading, so "degrading" and "upgrading" pass).
set -u
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$root" || exit 2

PATTERN='(?i)(?:NEWSLab(?:NTU)?\b|newslab\d+\b|newslabn\b|[\w.-]*\.ntu\.edu\.tw|ntu_twin)(*SKIP)(*F)|lab ?[0-3]\b|\blab[23]\b|\bcourse\b|\bNTU(?! ?Lab)|\bgrading|\bgrader|team[0-9]|handout|\bPart [12]\b|coach|student|(?-i:\bTA\b)'

list_files() {
  if [ "$#" -eq 0 ]; then
    git ls-files
    for sub in src/param/autoware_individual_params src/vehicle/autosdv_vehicle_launch src/localization/tier4_localization_launch; do
      git -C "$sub" ls-files 2>/dev/null | sed "s|^|$sub/|"
    done
  else
    for p in "$@"; do
      if [ -d "$p" ]; then find "$p" -type f; else echo "$p"; fi
    done
  fi
}

hits="$(list_files "$@" \
  | grep -v -e 'docs/superpowers/' \
            -e 'scripts/testing/no_course_terms\.sh$' \
            -e 'scripts/testing/test_no_course_terms\.sh$' \
  | while IFS= read -r f; do
      [ -f "$f" ] && [ ! -L "$f" ] || continue
      grep -nIoP "$PATTERN" -- "$f" | sed "s|^|$f:|"
    done)"
[ -z "$hits" ] && exit 0
printf '%s\n' "$hits"
exit 1
