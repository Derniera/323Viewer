"""variants of the joint solve, run in parallel: python engsed3.py variant"""
import sys, numpy as np, engsed2 as Q, engsed as E, sedancam as S
v = np.load(S.H + '/engsed2.npy'); k = sys.argv[1]
if k[0] == 'a': a = np.radians(float(k[1:])); Q.show('lean fixed ' + k[1:], Q.solve(v, a=a), a)
elif k[0] == 'd': Q.show('shafts in line +-' + k[1:], Q.solve(v, diff=float(k[1:])))
elif k[0] == 'f': Q.FP[:] = [float(k[1:]), .002]; Q.show('focal length ' + k[1:], Q.solve(v))
elif k[0] == 'x': n = k[1:]; w = np.array([m != n for m in E.O['S']], float); Q.show('without ' + n, Q.solve(v, drop=w))
