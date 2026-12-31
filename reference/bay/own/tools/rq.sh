#!/bin/bash
# rq.sh "ids": routes only these lines and prints how close they come to each other and to everything else (quick look before full.sh)
cd /home/Derniera/Mazda/Model/cad; nice taskset -c 0-6 ../.venv/bin/python route.py $1 2>&1 | grep -v "^{}" | tail -${2:-8} | cut -c1-140
