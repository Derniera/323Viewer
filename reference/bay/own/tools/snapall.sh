#!/bin/bash
# runs the refinement in parallel, one process per line, results merged
cd /tmp/claude-1000/s/059416708637/scratchpad/bay; P=/home/Derniera/Mazda/Model/.venv/bin/python; export OPENBLAS_NUM_THREADS=1
mkdir -p L2; for a in "$@"; do echo "$a"; done | xargs -P 6 -I{} nice $P -c "
import sys,json; sys.argv=['x']; exec(open('snap.py').read().split(\"if __name__=='__main__':\")[0]); q='{}'.split(':'); LN=json.load(open(D+'lines.json')); P_,res=refine(q[0],LN[q[0]],float(q[1]),float(q[2])/100 if len(q)>2 else .2); json.dump(dict(P=P_.tolist(),D=float(q[1]),obs=LN[q[0]]['obs'],res=res),open('L2/'+q[0]+'.json','w'))"
$P -c "
import json,glob; o={f[3:-5]:json.load(open(f)) for f in sorted(glob.glob('L2/*.json'))}; json.dump(o,open('lines2.json','w')); print(len(o),'lines')"
