"""constants for the motion of the model (viewer/src/kin.js), taken from the CAD modules"""
import numpy as np, layout as L


def lst(a): return [round(float(x), 4) for x in np.asarray(a, float).ravel()]


def const(D):
    import m_bottom as mb, m_intake as mi, m_head as mh, m_timing as mt, m_gearbox as mg, m_front as mf, m_rear as mr, m_steer as ms
    P = {p['id']: p for q in D.values() for p in q['parts']}; one = lambda i: P[i]['info']; S = {k: [one(i)['z0'], one(i)['H']] for k, i in (('F', 'fsus.spring.L'), ('R', 'rsus.spring.L'))}; xt = mt.solve(); el = mb.r_, mb.d.rod
    return dict(spr=S, eng=lst(L.ENG), lean=L.LEAN, CY=lst(mb.CY), r=el[0], rod=el[1], CX=mh.CX, CZ=mh.CZ, VA=mh.VA, HZ=mh.HZ, fire=mh.FIRE, wi=mh.EX[-1]['w'], we=mh.EX[1]['w'], Li=mh.EX[-1]['L'], Le=mh.EX[1]['L'], pki=mh.EX[-1]['pk'], pke=mh.EX[1]['pk'],
                tens=[xt, 170.], idl=lst(mt.ID), rT=mt.PR, rCrk=mt.Rcrk, alt=lst(mt.ALT), ps=lst(mt.PS), ac=lst(mt.AC), wp=lst(mt.WPC), D=[mt.DC1, mt.DC2, mt.DW, mt.DA, mt.DP, mt.DK_], OU=lst(mg.OU), DF=lst(mg.DF), RI=lst(mg.RI), GR={k: v[:2] for k, v in mg.GR.items()}, FD=mg.FD[:2],
                fork=[lst(mg.fkp(mg.FKP, 109.)), lst((-mg.FKD[2], 0, mg.FKD[0])), 8. / mg.FKP, 8. / mg.FKP * (mg.SLR - mg.FKP)], pinion=[lst(ms.P0), lst(ms.PA), ms.PIN[0] * ms.PIN[1] / 2 / float(np.hypot(ms.PA[0], ms.PA[2]))],
                ishaft=one('ste.ishaft')['axis'], thr=lst(mi.ce(mi.THX, mi.YT + mi.SHV, mi.THZ + mi.SHW)), chx=lst(mi.dce(1, 0, 0)), chz=lst(mi.dce(0, 0, 1)), vic=lst(np.array(mi.ce(mi.XP, 0, mi.SZ))[[0, 2]]), fsta=[*one('fsta.link.L')['ends'], [-291., one('fsta.bar')['axz']]], rsta=[*one('rsta.link.L')['ends'], lst(one('rsta.bar')['axz'])],
                BJ=lst(L.BJ), TOP=lst(L.TOPM), FB=lst(L.FB), RB=lst(L.RB_), TIE=lst(L.TIE), RACK=[L.RACK_X, L.RACK_Y, L.RACK_Z], CVO=lst(L.CVO), SC=lst(mf.SC), diff=lst(L.DIFF), WB=L.WB, HT=L.HT, ground=L.GROUND, R_TOP=lst(L.R_TOP), R_SC=lst(mr.SC), LIF=lst(L.R_LI_F), LIR=lst(L.R_LI_R), LOF=lst(L.R_LO_F), LOR=lst(L.R_LO_R), TF=lst(L.R_TF), TR=lst(L.R_TR),
                hinge={k: v for q in D.values() for p in q['parts'] for k, v in (p['info'].get('hinge') or {}).items()})
