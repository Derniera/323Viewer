#!/bin/bash
# route all lines of the bay, then rebuild the scene and list what they touch
W=/tmp/claude-1000/s/059416708637/scratchpad/bay; $W/route.sh ele. ign. vac. ste. ac. cool. int. fuel.hose eng. brk.vacuum brk.pipe_1 brk.pipe_2 brk.pipe_3 brk.pipe_4 brk.pipe_FL brk.pipe_FR clu.
$W/scene.sh; cd $W; /home/Derniera/Mazda/Model/.venv/bin/python near.py -.2 ac. cool. ele. eng. fuel.hose vac. brk.vacuum brk.pipe_ clu. int. ste. ign. | grep -v "^{}" > near5.txt; date
