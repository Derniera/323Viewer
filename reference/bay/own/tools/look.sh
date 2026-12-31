#!/bin/bash
# look.sh : scene for the photo views, all lines in car coordinates, list of real contacts between lines and parts
W=/tmp/claude-1000/s/059416708637/scratchpad/bay; P=/home/Derniera/Mazda/Model/.venv/bin/python
$W/scene.sh & (cd /home/Derniera/Mazda/Model/cad && nice $P $W/rcar.py 2>&1 | grep -v "^{}") & wait
cd $W; N="nice $P near.py -.2"; ($N ac. cool. > n1.txt & $N ele. eng. fuel.hose > n2.txt & $N vac. brk.vacuum brk.pipe_ clu. > n3.txt & $N int. ste. ign. > n4.txt & wait); cat n1.txt n2.txt n3.txt n4.txt | grep -v "^{}" > near5.txt; python3 real.py near5.txt
