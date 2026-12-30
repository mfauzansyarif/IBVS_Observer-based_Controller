import numpy as np
exec(open('/tmp/ujs/sim_kopling.py').read().split("z0=2.0")[0].replace("def run(","def run_x("))
KK=np.array([2.94,4.16,4.16])*(25*1.8/15)
def Rz(a): c,s=np.cos(a),np.sin(a); return np.array([[c,-s,0],[s,c,0],[0,0,1]])
TS=2*abs(cor[0,0])
def run(mode,Tc=1/7,D=0.4,slope=0.5,rho_y=8,db=2.0,cur=-3.0,T=120,dt=0.005,noise=0.03,seed=1,ktilt=1.0,tau_f=1.0,bmax=20.0,kb=2.0):
    rng=np.random.default_rng(seed)
    c=IBVS_Controller(shared=None,N=4,matrix_3d=True,use_dls=True)
    c.smc_C=np.array([.5,.5,.5,0,0,0.]); c.smc_rho=np.array([18,rho_y,18,0,0,0.]); c.smc_phi=np.array([1,1,1,.2,.2,.2])
    Wb=(R.T@((cor+[0,0,2.0])-p).T).T
    P=np.array([0,-0.3,0.]); v=np.zeros(3); psi=np.radians(10); r=0.0; filt=0.0
    hist=[]; nd=int(round(D/dt)); tau=np.zeros(6); ch4=1500; nextc=0; out=[]; lost=False
    for i in range(int(T/dt)):
        t=i*dt; hist.append((P.copy(),v.copy(),psi))
        if t>=nextc-1e-9:
            Pm,vm,pm=hist[max(0,len(hist)-1-nd)]
            Bp=(Rz(pm).T@(Wb-Pm).T).T
            Cc=(R@Bp.T).T+p; u=FX*Cc[:,0]/Cc[:,2]+CX; vv=FY*Cc[:,1]/Cc[:,2]+CY; Z=Cc[:,2]+rng.normal(0,noise,4)
            bear=np.degrees(np.arctan2(np.mean(u-ud),FX))
            if abs(bear)>40: lost=True
            fh=np.column_stack([u,vv,Z]).reshape(-1); e=np.column_stack([u-ud,vv-vd,Z-Z_DES]).reshape(-1)
            tau=np.array(c.compute_control('smc',fh,Z.reshape(4,1),np.r_[vm,0,0,0],Z.mean(),e,e,Tc,False,t),float)
            if mode=='off': ch4=1500
            elif mode=='bearing':
                ch4=1500 if abs(bear)<db else 1500+np.clip(1.0*bear,-40,40)
            elif mode=='bidang':
                eZ=e[2::3]; tilt=np.degrees(np.arctan2(0.5*(eZ[1]+eZ[2])-0.5*(eZ[0]+eZ[3]),TS))
                filt+= (tilt-filt)*Tc/(tau_f+Tc)
                cmd=-ktilt*filt if abs(filt)>3 else 0.0
                if abs(bear)>bmax: cmd+=kb*np.sign(bear)*(abs(bear)-bmax)
                ch4=1500+np.clip(cmd,-30,30)
            nextc+=Tc
        rc=np.radians(slope*(ch4-1500))
        r+=(rc-r)*dt/0.3; psi+=r*dt
        dB=Rz(psi).T@np.array([0,cur,0])
        a=(KK*tau[:3]+dB-DL*v-DQ*np.abs(v)*v)/m; v=v+a*dt; P=P+Rz(psi)@v*dt
        if i%40==0:
            rel=Rz(psi).T@(Wb.mean(0)-P)
            out.append((t,np.degrees(psi),P[1],np.degrees(np.arctan2(rel[1],rel[0])),ch4,np.linalg.norm(rel)))
    return np.array(out),lost
def lap(nm,**k):
    o,lost=run(**k); L=o[o[:,0]>90]
    print(f"{nm:34s} heading akhir {o[-1,1]:6.1f} deg (0 = sejajar tag) | geser samping dunia {100*o[-1,2]:6.1f} cm | sudut tag di kamera {o[-1,3]:5.1f} deg | jarak {o[-1,5]:.2f} | ayun heading {np.ptp(L[:,1]):4.1f} | tag lepas {lost}")
for D in (0.3,0.5):
  print(f"== 7 Hz tunda {D}, arus samping 3 N ke kiri, derau Z 3 cm")
  lap("yaw mati",mode='off',D=D)
  lap("yaw_tag sudut (sekarang, db 2)",mode='bearing',D=D)
  lap("yaw_tag db 10 + rho sway 14",mode='bearing',D=D,db=10,rho_y=14)
  lap("rho sway 14, yaw mati",mode='off',D=D,rho_y=14)
  lap("yaw bidang (k1, tau 1s)",mode='bidang',D=D)
  lap("yaw bidang + rho sway 14",mode='bidang',D=D,rho_y=14)
