#!/bin/bash
# v14.sh : visible lines over all interesting photo regions, four at a time
cd /tmp/claude-1000/s/059416708637/scratchpad/bay; P=/home/Derniera/Mazda/Model/.venv/bin/python
cat <<'L' | xargs -P 5 -L 1 nice $P vis.py 2>&1 | cut -c1-20 | sort | tr '\n' ' '
S/v13.jpg 13 0 0 1250 700 1.45
S/v07.jpg 7 400 100 1500 1000 1.5
S/v08.jpg 8 400 0 1400 900 1.7
S/v04.jpg 4 640 0 1340 640 1.9
S/v10.jpg 10 1000 300 1700 860 2.0
S/v14.jpg 14 560 180 1760 760 1.4
S/v06.jpg 6 0 100 1700 900 1.05
S/v09.jpg 9 400 0 2212 1659 .95
S/v11.jpg 11 0 480 700 1040 2.0
S/v05.jpg 5 200 0 1900 700 1.05
S/v01.jpg 1 0 0 2212 1659 .8
S/v02.jpg 2 0 0 2212 1659 .8
S/v03.jpg 3 0 0 2212 1659 .8
S/v12.jpg 12 0 0 2212 1659 .8
L
