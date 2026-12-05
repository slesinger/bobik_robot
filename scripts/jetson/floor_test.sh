#!/bin/bash
# Floor drive, run on the Jetson from the home directory next to tick_test.py:
# check that the casters point straight, then 0.10 m/s for 3 s forward (about 30 cm).
# No obstacle detection. Motors on only with the owner at the red switch.
sudo stop bobik >/dev/null
trap 'sudo start bobik >/dev/null; sync' EXIT
pre=$(timeout 10 python -u tick_test.py 0 1 0.05)
echo "$pre"
ok=$(echo "$pre" | python -c 'import re,sys; v=re.findall(r"angle\s+(-?[0-9.]+)\.\.\s+(-?[0-9.]+) deg", sys.stdin.read()); print(1 if len(v)==3 and all(abs(float(x))<=5 for p in v for x in p) else 0)')
if [ "$ok" != 1 ]; then echo "ABORT: casters not straight or no data"; exit 1; fi
echo "### DRIVE"
timeout 20 python -u tick_test.py 0.10 3 0.05 trace; echo "rc=$?"
