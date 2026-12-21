#!/usr/bin/env bash
# Test for no_course_terms.sh: a.md, d.md and e.md must be reported, b.md (allow-listed
# names) and the docs/superpowers/ file must not.
set -u
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root="$(cd "$here/../.." && pwd)"
fx="$root/tmp/nct"
rm -rf "$fx"
mkdir -p "$fx/docs/superpowers"
echo "Lab 2 grading" > "$fx/a.md"
printf '%s\n' "NEWSLabNTU route" "v2.20.6-newslab1" "https://newslabn.csie.ntu.edu.tw/x" \
  "scripts/ntu_twin" "degrading" > "$fx/b.md"
printf '%s\n' "NEWSLab NTU" > "$fx/d.md"
echo "newslab_lab2_handout" > "$fx/e.md"
echo "Lab 3" > "$fx/docs/superpowers/c.md"

out="$("$here/no_course_terms.sh" "$fx" 2>&1)"
rc=$?
fail=0
[ "$rc" -eq 1 ] || { echo "FAIL: expected exit 1, got $rc"; fail=1; }
echo "$out" | grep -q 'a\.md' || { echo "FAIL: a.md not reported"; fail=1; }
echo "$out" | grep -q 'b\.md' && { echo "FAIL: b.md reported"; fail=1; }
echo "$out" | grep -q 'c\.md' && { echo "FAIL: c.md reported"; fail=1; }
echo "$out" | grep -q 'd\.md' || { echo "FAIL: d.md (NTU after the organisation) not reported"; fail=1; }
echo "$out" | grep -q 'e\.md' || { echo "FAIL: e.md (a term behind a newslab prefix) not reported"; fail=1; }
rm -rf "$fx"
[ "$fail" -eq 0 ] && echo "PASS"
exit "$fail"
