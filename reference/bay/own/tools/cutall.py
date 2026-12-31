"""trims all parts (seats and holes) once and says how long each step took, so the other tools find it in the cache"""
import sys,time; sys.path.insert(0,'/home/Derniera/Mazda/Model/cad'); import asm
t=time.time(); D=asm.load(asm.MODS,drill=False,weld=False); print('seats',round(time.time()-t,1)); t=time.time(); D=asm.load(asm.MODS); print('all',round(time.time()-t,1))
