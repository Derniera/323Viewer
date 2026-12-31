#!/bin/bash
cd /home/Derniera/Mazda/Model/cad; ../.venv/bin/python -c "
import $1 as m, core, time; t=time.time(); m.build(); print('$1',len(core.REG.parts), round(time.time()-t,1))" 2>&1 | grep -v "^  *File \"<string>" | tail -${2:-6} | cut -c1-600
