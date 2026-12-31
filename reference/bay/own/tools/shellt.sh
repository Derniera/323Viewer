#!/bin/bash
cd /home/Derniera/Mazda/Model/cad; ../.venv/bin/python - <<'P'
import asm, numpy as np
D=asm.load(['m_shell'],raw=True); q=D['m_shell']
for p in q['parts']:
    if p['id'] in ('shl.bulb_h4.L','shl.headlamp.L','shl.lampboot.L','shl.lamptop.L'):
        for v,t,m,*_ in q['geo'][p['geo']]: w=v@p['at'][:3,:3].T+p['at'][:3,3]; print(p['id'],m,w.min(0).round(0),w.max(0).round(0))
P
