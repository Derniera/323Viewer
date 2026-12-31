#!/bin/bash
# all checks of the model in two independent streams side by side (about 5 GB each)
cd /home/Derniera/Mazda/Model/cad; W=/tmp/claude-1000/s/059416708637/scratchpad/bay/chk; mkdir -p $W; P="nice taskset -c 0-6 ../.venv/bin/python"
r() { n=$1; shift; s=$(date +%s); "$@" > $W/$n.log 2>&1; echo "$n rc=$? $(( $(date +%s)-s )) s"; }
(r bolts $P bolts.py; r loose $P loose.py --pieces) & (r clash $P clash.py 12; r shell env DEPTH=.22 $P clash.py 3 90 shl.; r ends $P ends.py 3.5 60; r through $P through.py) & wait
date
