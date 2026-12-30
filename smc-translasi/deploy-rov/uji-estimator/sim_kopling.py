import os as _os; DEP = _os.path.abspath(_os.path.join(_os.path.dirname(__file__), '..'))  # folder deploy-rov
import sys, numpy as np
sys.path.insert(0, '/tmp/ujn')   # salinan paket terpasang (ibvs_smc) + parameter.py SBC
import shutil
for f in ['control.py']: shutil.copy(DEP+'/ibvs_smc/ibvs_smc/'+f, '/tmp/ujn/ibvs_smc/'+f)
from ibvs_smc.control import IBVS_Controller
from ibvs_smc.parameter import FX, FY, CX, CY, TAG_SIZE, Z_DES
T_CF=np.array([[0.02514123,-0.99910152,-0.03411855,0.06240867],[-0.08710579,0.03181017,-0.99569106,0.00550117],[0.99588177,0.02800482,-0.08622778,-0.19851982],[0,0,0,1.]])
T_BF=np.eye(4);T_BF[:3,:3]=np.diag([1,-1,-1]); T=T_CF@np.linalg.inv(T_BF); R=T[:3,:3]; p=T[:3,3]
h=TAG_SIZE/2; cor=np.array([[-h,h,0],[h,h,0],[h,-h,0],[-h,-h,0]])
cd=cor+[0,0,Z_DES]; ud=FX*cd[:,0]/cd[:,2]+CX; vd=FY*cd[:,1]/cd[:,2]+CY
m=np.array([40.1,41.8,67.4]); DL=np.array([36.18,11.66,30.44]); DQ=np.array([25.56,199.29,122.72]); K=4.0
def run(C, rho, tx, ty, z0, mode='smc', T=90.0, dt=0.02, noise=0.0, seed=0):
    rng=np.random.default_rng(seed)
    c=IBVS_Controller(shared=None, N=4, matrix_3d=True, use_dls=True)
    if mode=='smc': c.smc_C=np.array(C,float); c.smc_rho=np.array(rho,float)
    else: c.st_C=np.array(C,float); c.st_k1=np.array(rho,float); c.st_k2=np.zeros(6)
    # tag di dunia (= body saat P=0): terlihat di kamera pada cd + [tx, ty, z0-Z_DES] saat P=0
    W=(R.T@((cor+[tx,ty,z0]) - p).T).T
    P=np.zeros(3); v=np.zeros(3); taus=[]
    for i in range(int(T/dt)):
        Cc=(R@(W-P).T).T+p; u=FX*Cc[:,0]/Cc[:,2]+CX; vv=FY*Cc[:,1]/Cc[:,2]+CY; Z=Cc[:,2]+rng.normal(0,noise,4)
        fh=np.column_stack([u,vv,Z]).reshape(-1); e=np.column_stack([u-ud,vv-vd,Z-Z_DES]).reshape(-1)
        tau=np.array(c.compute_control(mode, fh, Z.reshape(4,1), np.r_[v,0,0,0], Z.mean(), e, e, dt, False, i*dt))
        taus.append(tau[:3].copy())
        a=(K*tau[:3]-DL*v-DQ*np.abs(v)*v)/m; v=v+a*dt; P=P+v*dt
    Cc=(R@(W-P).T).T+p; taus=np.array(taus)
    return Cc[:,2].mean(), P, np.abs(taus[-int(20/dt):]).max(axis=0)
z0=2.0
for nama, base, ext, ak in [('tahap1',[.5,0,0,0,0,0],[.5,.001,.001,0,0,0],[3,0,0,0,0,0]),
                            ('tahap2',[.5,.5,0,0,0,0],[.5,.5,.001,0,0,0],[3,3,0,0,0,0])]:
    print(f"== {nama} (mulai 0,5 m di belakang; target jarak 1,50 m)")
    for tx,ty in [(0,0),(0.1,0),(0.2,0),(-0.2,0),(0,0.1),(0,0.2),(0,-0.2),(0.2,0.2)]:
        r=[]
        for C in (base, ext):
            zf,P,tmax=run(C,ak,tx,ty,z0)
            r.append(f"jarak {zf:4.2f} m, |tau| nonaktif {np.round(tmax[[i for i in range(3) if ak[i]==0]],3)}")
        print(f"  tag geser samping {tx:+.1f}, atas/bawah {ty:+.1f} | lama: {r[0]} | C=0,001: {r[1]}")
    for tx,ty in [(0.2,0),(0,0.2)]:
        zf,P,tmax=run(ext,ak,tx,ty,1.2)
        print(f"  mulai 0,3 m terlalu dekat, geser ({tx},{ty}), C=0,001: jarak {zf:.2f} m")
    zf,P,tmax=run(ext,ak,0.2,0.0,z0,noise=0.05,seed=3)
    print(f"  dengan noise Z per pojok 5 cm, geser 0,2 samping, C=0,001: jarak {zf:.2f} m, |tau| nonaktif {np.round(tmax[[i for i in range(3) if ak[i]==0]],3)}")
