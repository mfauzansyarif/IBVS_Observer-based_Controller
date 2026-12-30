import sys, numpy as np
exec(open('/tmp/ujs/sim_kopling.py').read().split("z0=2.0")[0].replace("def run(","def run_unused("))
K=np.array([2.94,4.16,4.16])   # N nyata per N perintah (prediksi mixer UDIN, PERKIRAAN)
def run(C, g, d_real, mode='smc', T=120.0, dt=0.02, t_on=20, t_off=80, impuls=None, noise=0.0):
    rng=np.random.default_rng(1)
    c=IBVS_Controller(shared=None, N=4, matrix_3d=True, use_dls=True)
    if mode=='smc': c.smc_C=np.array(C,float); c.smc_rho=np.array(g,float)
    else: c.st_C=np.array(C,float); c.st_k1=np.array(g,float); c.st_k2=np.zeros(6)
    W=(R.T@((cor+[0,0,Z_DES]) - p).T).T
    P=np.zeros(3); v=np.zeros(3); log=[]
    for i in range(int(T/dt)):
        t=i*dt
        Cc=(R@(W-P).T).T+p; u=FX*Cc[:,0]/Cc[:,2]+CX; vv=FY*Cc[:,1]/Cc[:,2]+CY; Z=Cc[:,2]+rng.normal(0,noise,4)
        fh=np.column_stack([u,vv,Z]).reshape(-1); e=np.column_stack([u-ud,vv-vd,Z-Z_DES]).reshape(-1)
        tau=np.array(c.compute_control(mode, fh, Z.reshape(4,1), np.r_[v,0,0,0], Z.mean(), e, e, dt, False, t))
        d=np.array(d_real,float) if t_on<=t<t_off else np.zeros(3)
        if impuls is not None and abs(t-t_on)<dt/2: v=v+np.array(impuls)
        a=(K*tau[:3]+d-DL*v-DQ*np.abs(v)*v)/m; v=v+a*dt; P=P+v*dt
        log.append((t,*P,*tau[:3]))
    L=np.array(log); return L
def metrik(L, ax, t_on=20, t_off=80, dt=0.02):
    t=L[:,0]; x=L[:,1+ax]; base=x[(t>10)&(t<t_on)].mean()
    on=(t>=t_on)&(t<t_off); err=np.abs(x-base)
    emax=err[on].max(); ess=(x[(t>t_off-10)&(t<t_off)]-base).mean()
    band=max(0.3*abs(ess)+0.02, 0.03)
    # waktu pulih setelah dilepas: sampai |x-base| < band dan tetap
    post=(t>=t_off); ep=err[post]; tp=t[post]
    out=[i for i in range(len(ep)) if np.all(ep[i:]<band)]
    trec=(tp[out[0]]-t_off) if out else np.inf
    taumax=np.abs(L[on,4+ax]).max()
    return base, emax, ess, trec, taumax
C4=[.5,.5,.5,0,0,0]; R4=[6,6,6,0,0,0]
print("SMC tahap 4 (C 0,5, rho 6), gangguan tetap 60 s lalu dilepas. galat = pergeseran posisi ROV dari posisi acuan")
for nama, ax, d in [('heave beban 2 N',2,[0,0,2]),('heave beban 4 N',2,[0,0,4]),('heave beban 8 N',2,[0,0,8]),('heave beban 15 N',2,[0,0,15]),
                    ('surge tarik 2 N',0,[-2,0,0]),('surge tarik 4 N',0,[-4,0,0]),('surge tarik 8 N',0,[-8,0,0]),('surge tarik 15 N',0,[-15,0,0]),
                    ('sway tarik 4 N',1,[0,4,0]),('sway tarik 8 N',1,[0,8,0])]:
    b,emax,ess,trec,tm=metrik(run(C4,R4,d),ax)
    print(f"  {nama:17s}: galat maks {100*emax:5.1f} cm, tunak {100*ess:+6.1f} cm, pulih {trec:5.1f} s setelah dilepas, |tau| maks {tm:4.2f} N perintah")
for imp in ([0.3,0,0],[0,0,0.3],[0,0.3,0]):
    L=run(C4,R4,[0,0,0],impuls=imp,t_off=20.001)
    ax=int(np.argmax(imp)); t=L[:,0]; x=L[:,1+ax]
    em=np.abs(x[t>20]).max(); post=np.abs(x)>0.03; idx=np.where(post&(t>20))[0]; trec=(t[idx[-1]]-20) if len(idx) else 0
    print(f"  dorongan sesaat 0,3 m/s sumbu {'xyz'[ax]}: galat maks {100*em:.1f} cm, kembali < 3 cm dalam {trec:.1f} s")
print("STSMC k2=0 (C 1, k1 1 seperti jalankan_smc_rov.sh stsmc), beban heave 4 N:")
b,emax,ess,trec,tm=metrik(run([1,1,1,0,0,0],[1,1,1,0,0,0],[0,0,4],mode='stsmc'),2)
print(f"  galat maks {100*emax:.1f} cm, tunak {100*ess:+.1f} cm, pulih {trec:.1f} s")
b,emax,ess,trec,tm=metrik(run([1,1,1,0,0,0],[3,3,3,0,0,0],[0,0,4],mode='stsmc'),2)
print(f"  (k1 3) galat maks {100*emax:.1f} cm, tunak {100*ess:+.1f} cm, pulih {trec:.1f} s")
