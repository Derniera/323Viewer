"""real.py file: contacts of near.py that are no fittings of the line itself"""
import re,sys
SK=('bolt:','ac.svc_lo','ac.unions','ac.liqnut','ac.clip','brk.union','eng.breathercl','int.nipples','fuel.canister','ign.comb','int.accelclip','int.accelbr','ele.washclip','vac.damper','ste.hiholder','ste.hiclip','cool.bypassbr','ele.ties','int.vacpot','ele.sol_vics')
h=''
for l in open(sys.argv[1]):
    if l[0]!=' ': h=l.split()[0]; continue
    v,n=l.split()[:2]
    if float(v)>-.45 or n.startswith(SK) or (h,n) in (('ele.harness.cover','ele.loomcover'),('eng.breather','eng.cover'),('ac.pipe_lo','ac.pipe_comp'),('cool.bac1','cool.bypass'),('cool.bac2','cool.bacnip')): continue
    print(h.ljust(22),l.rstrip()[7:])
