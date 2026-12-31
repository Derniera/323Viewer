#!/bin/bash
# full.sh "route prefixes": route, scene, contacts, weld nuts, bolt holes, all checks, moving positions
W=/tmp/claude-1000/s/059416708637/scratchpad/bay; while pgrep -f "bolts.py --drill" > /dev/null; do sleep 1; done
[ -n "$1" ] && $W/route.sh $1; $W/scene.sh; cd $W; nice /home/Derniera/Mazda/Model/.venv/bin/python near.py -.2 ac. cool. ele. eng. fuel.hose vac. brk.vacuum brk.pipe_ clu. int. ste. ign. | grep -v "^{}" > near5.txt; echo "--- contacts"; python3 $W/real.py $W/near5.txt
$W/drill.sh; echo "--- checks"; $W/chk.sh
