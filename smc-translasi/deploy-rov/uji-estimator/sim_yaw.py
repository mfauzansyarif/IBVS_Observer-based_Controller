import numpy as np
exec(open('/tmp/ujs/sim_kopling.py').read().split("z0=2.0")[0].replace("def run(","def run_x("))
KK=np.array([2.94,4.16,4.16])*(25*1.8/15)
def Rz(a): c,s=np.cos(a),np.sin(a); return np.array([[c,-s,0],[s,c,0],[0,0,1]])
def run(Tc=0.125,D=0.3,slope=0.5,kp=1.0,maks=40,db=2.0,yaw_on=True,drift=-1.0,psi0=15,ty0=0.2,T=120,dt=0.005,tanda=1):
    c=IBVS_Controller(shared=None,N=4,matrix_3d=True,use_dls=True)
    c.smc_C=np.array([.5,.5,.5,0,0,0.]); c.smc_rho=np.array([18,8,18,0,0,0.]); c.smc_phi=np.array([1,1,1,.2,.2,.2])
    # tag di dunia: 2 m di depan, geser kanan ty0 (body awal = dunia)
    Wb=(R.T@((cor+[0,0,2.0])-p).T).T + [0,ty0,0]
    P=np.zeros(3); v=np.zeros(3); psi=np.radians(psi0); r=0.0
    hist=[]; nd=int(round(D/dt)); tau=np.zeros(6); ch4=1500; nextc=0; out=[]
    for i in range(int(T/dt)):
        t=i*dt; hist.append((P.copy(),v.copy(),psi))
        if t>=nextc-1e-9:
            Pm,vm,pm=hist[max(0,len(hist)-1-nd)]
            Bp=(Rz(pm).T@(Wb-Pm).T).T
            Cc=(R@Bp.T).T+p; u=FX*Cc[:,0]/Cc[:,2]+CX; vv=FY*Cc[:,1]/Cc[:,2]+CY; Z=Cc[:,2]
            fh=np.column_stack([u,vv,Z]).reshape(-1); e=np.column_stack([u-ud,vv-vd,Z-Z_DES]).reshape(-1)
            tau=np.array(c.compute_control('smc',fh,Z.reshape(4,1),np.r_[vm,0,0,0],Z.mean(),e,e,Tc,False,t),float)
            if yaw_on:
                sud=np.degrees(np.arctan2(np.mean(e[0::3]),FX))
                ch4=1500 if abs(sud)<db else 1500+tanda*np.clip(kp*sud,-maks,maks)
            else: ch4=1500
            nextc+=Tc
        rc=np.radians(slope*(ch4-1500)) + (np.radians(drift) if ch4==1500 else 0.0)  # di luar dz (yaw_dz mengompensasi)
        r+= (rc-r)*dt/0.3; psi+=r*dt
        a=(KK*tau[:3]-DL*v-DQ*np.abs(v)*v)/m; v=v+a*dt; P=P+Rz(psi)@v*dt
        if i%20==0:
            Bp=(Rz(psi).T@(Wb-P).T).T; ctr=Bp.mean(0)
            out.append((t,np.degrees(psi),ctr[0],ctr[1],ctr[2],ch4,np.degrees(np.arctan2(ctr[1],ctr[0]))))
    return np.array(out)
def lap(o,nm):
    t=o[:,0]; L=o[t>80]
    print(f"{nm:38s} akhir: yaw {o[-1,1]:6.1f} deg, jarak {o[-1,2]:.2f} m, samping {100*o[-1,3]:5.1f} cm, sudut tag {o[-1,6]:5.1f} deg | 80-120 s: ayunan yaw {np.ptp(L[:,1]):4.1f} deg, samping {100*np.ptp(L[:,3]):4.1f} cm, ch4 {L[:,5].min():.0f}-{L[:,5].max():.0f}")
lap(run(yaw_on=False),"yaw MATI (drift -1 deg/s)")
for D in (0.3,0.5):
    for s in (0.25,0.5,1.0):
        lap(run(D=D,slope=s),f"yaw ON 8 Hz tunda {D} slope {s}")
lap(run(D=0.5,slope=1.0,kp=2.0),"yaw ON kp 2, tunda 0.5 slope 1")
import sys
if len(sys.argv)>1:
    pass
