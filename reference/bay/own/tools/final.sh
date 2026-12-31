#!/bin/bash
# final.sh: seats (contacts of parts that belong together), weld nuts, bolt holes, then all checks in two streams
W=/tmp/claude-1000/s/059416708637/scratchpad/bay; cd /home/Derniera/Mazda/Model/cad; date +%H:%M:%S
nice taskset -c 0-6 ../.venv/bin/python clash.py 12 --seat > $W/seat.log 2>&1; grep "new seats" $W/seat.log; date +%H:%M:%S
$W/drill.sh; date +%H:%M:%S; echo "--- checks"; $W/chk2.sh
