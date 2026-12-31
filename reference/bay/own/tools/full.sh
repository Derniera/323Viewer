#!/bin/bash
# full.sh "route prefixes" [seat]: route, scene, contacts, weld nuts, seats (when "seat" is given), bolt holes, all checks
W=/tmp/claude-1000/s/059416708637/scratchpad/bay; C=/home/Derniera/Mazda/Model/cad
[ -n "$1" ] && $W/route.sh $1; $W/scene.sh; cd $W; N="nice /home/Derniera/Mazda/Model/.venv/bin/python near.py -.2"; ($N ac. cool. > n1.txt & $N ele. eng. fuel.hose > n2.txt & $N vac. brk.vacuum brk.pipe_ clu. > n3.txt & $N int. ste. ign. > n4.txt & wait); cat n1.txt n2.txt n3.txt n4.txt | grep -v "^{}" > near5.txt; echo "--- contacts"; python3 $W/real.py $W/near5.txt
if [ "$2" = seat ]; then cd $C; nice taskset -c 0-6 ../.venv/bin/python clash.py 12 --seat > $W/seat.log 2>&1; grep "new seats" $W/seat.log; fi
$W/drill.sh; echo "--- checks"; $W/chk2.sh
