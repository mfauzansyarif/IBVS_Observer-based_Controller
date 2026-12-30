"""Buat inp.csv dan py.csv (tau dari control.py) untuk cek_vs_python.m.
Pakai: python3 cek_vs_python.py <folder IBVS yang berisi paket ibvs>
"""
import sys, numpy as np
sys.path.insert(0, sys.argv[1] if len(sys.argv) > 1 else '../IBVS')
from ibvs.control import IBVS_Controller
from ibvs.parameter import *
rng = np.random.default_rng(3)
h = TAG_SIZE/2
q = np.array([[-h,h,0],[h,h,0],[h,-h,0],[-h,-h,0]]).T
ud = FX*q[0]/Z_DES+CX; vd = FY*q[1]/Z_DES+CY
rows=[]; outs=[]
for k in range(30):
    Pc = q + np.array([[0.1*rng.standard_normal()],[0.1*rng.standard_normal()],[Z_DES+0.3*rng.standard_normal()]])
    Pc = Pc + 0.02*rng.standard_normal((3,4))
    u = FX*Pc[0]/Pc[2]+CX; v = FY*Pc[1]/Pc[2]+CY; Z = Pc[2]
    s = np.column_stack([u,v,Z]).reshape(-1)
    e = np.column_stack([u-ud, v-vd, Z-Z_DES]).reshape(-1,1)
    nu = 0.1*rng.standard_normal(6)
    res=[]
    for mode in ['classic','smc','stsmc']:
        c = IBVS_Controller(shared=None, N=4, matrix_3d=True, use_dls=True)
        t = c.compute_control(mode, s, Z.reshape(4,1), nu, None, e, e, 0.0, False, now=0.0)
        if mode=='stsmc':   # langkah kedua supaya z ikut teruji
            t = c.compute_control(mode, s, Z.reshape(4,1), nu, None, e, e, 0.0, False, now=0.01)
        res.append(np.asarray(t).reshape(6))
    rows.append(np.concatenate([s, e.reshape(-1), nu])); outs.append(np.concatenate(res))
np.savetxt('inp.csv', np.array(rows), delimiter=',')
np.savetxt('py.csv', np.array(outs), delimiter=',')
print('ok', np.array(outs)[:2].round(3))
