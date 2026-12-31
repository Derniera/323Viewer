#!/bin/bash
# builds the scene for view.py in the background of a tool call
cd /tmp/claude-1000/s/059416708637/scratchpad/bay; NOSEATS=1 nice taskset -c 0-6 /home/Derniera/Mazda/Model/.venv/bin/python view.py scene 2>&1 | tail -1
