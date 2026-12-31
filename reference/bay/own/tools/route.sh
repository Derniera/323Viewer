#!/bin/bash
# route.sh prefixes...  -> route.log
cd /home/Derniera/Mazda/Model/cad; (time nice taskset -c 0-6 ../.venv/bin/python route.py "$@") > /tmp/claude-1000/s/059416708637/scratchpad/bay/route.log 2>&1
