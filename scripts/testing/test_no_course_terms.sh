#!/usr/bin/env bash
# Test for no_course_terms.sh: a.md must be reported, b.md and the
# docs/superpowers/ file must not.
set -u
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root="$(cd "$here/../.." && pwd)"
fx="$root/tmp/nct"
rm -rf "$fx"
mkdir -p "$fx/docs/superpowers"
echo "Lab 2 grading" > "$fx/a.md"
echo "NEWSLabNTU route" > "$fx/b.md"
echo "Lab 3" > "$fx/docs/superpowers/c.md"

out="$("$here/no_course_terms.sh" "$fx" 2>&1)"
rc=$?
fail=0
[ "$rc" -eq 1 ] || { echo "FAIL: expected exit 1, got $rc"; fail=1; }
echo "$out" | grep -q 'a\.md' || { echo "FAIL: a.md not reported"; fail=1; }
echo "$out" | grep -q 'b\.md' && { echo "FAIL: b.md reported"; fail=1; }
echo "$out" | grep -q 'c\.md' && { echo "FAIL: c.md reported"; fail=1; }
rm -rf "$fx"
[ "$fail" -eq 0 ] && echo "PASS"
exit "$fail"
