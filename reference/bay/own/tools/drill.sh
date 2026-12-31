#!/bin/bash
# weld nuts and bolt holes for the new geometry
cd /home/Derniera/Mazda/Model/cad; W=/tmp/claude-1000/s/059416708637/scratchpad/bay
(time nice taskset -c 0-6 ../.venv/bin/python weld.py) > $W/weld.log 2>&1; tail -4 $W/weld.log | cut -c1-200
(time nice taskset -c 0-6 ../.venv/bin/python bolts.py --drill) > $W/drill.log 2>&1; tail -5 $W/drill.log | cut -c1-200
