#!/bin/sh
# Second print fan ("FAN2", PA8): switches together with the print fan ("FAN0", PA14).
# Samples the output register of GPIOA at M106 S128 (both levels must appear), S255 and M107.
# Needs the Cheetah build (RENODE_BOARD=cheetah).
cd "$(dirname "$0")"
samples() { for _ in $(seq 40); do printf '%s\n' '@0.0021' '!sysbus ReadDoubleWord 0x40020014'; done; }
set -- '!echo "MODER"' '!sysbus ReadDoubleWord 0x40020000'
for g in "M106 S128" "M106 S255" "M107"; do
  set -- "$@" "$g" "!echo \"$g\""
  while IFS= read -r l; do set -- "$@" "$l"; done <<X
$(samples)
X
done
python3 run.py --board cheetah --boot 8 --wait 1.5 --quantum 0.0001 --monitor "$@" | python3 -c '
import re, sys
text = sys.stdin.read().split("=== serial")[0]
cur, d = None, {}
for l in text.splitlines():
    m = re.search(r"(MODER|M106 S\d+|M107)\s*$", l)
    if m: cur = m.group(1); d[cur] = []
    elif cur:
        d[cur] += [int(x, 16) for x in re.findall(r"0x([0-9A-Fa-f]{8})\b", l)]
ok = len(d.get("MODER", [])) == 1 and (d["MODER"][0] >> 16) & 3 == 1
print("PA8 output:", ok)
for k, want in (("M106 S128", {0, 1}), ("M106 S255", {1}), ("M107", {0})):
    v = d.get(k, [])
    f0, f2 = [x >> 14 & 1 for x in v], [x >> 8 & 1 for x in v]
    good = len(v) == 40 and f0 == f2 and set(f2) == want
    print("%s: %d samples, FAN0 on in %d, FAN2 on in %d: %s" % (k, len(v), sum(f0), sum(f2), "OK" if good else "FAILED"))
    ok = ok and good
sys.exit(not ok)'
