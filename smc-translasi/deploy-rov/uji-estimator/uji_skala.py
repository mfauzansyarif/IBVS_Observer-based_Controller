import os as _os; DEP = _os.path.abspath(_os.path.join(_os.path.dirname(__file__), '..'))  # folder deploy-rov
import sys, numpy as np
sys.path.insert(0, DEP); import importlib; hs = importlib.import_module('hitung_skala')
S2=np.sqrt(.5); F=np.array([[0,1,0],[0,1,0],[1,0,-1],[1,0,1],[1,0,1],[1,0,-1]],float); rev=np.array([-1,1,1,-1,-1,1.])
rng=np.random.default_rng(1)
def ardusub(ovr):  # mixer UDIN STABILIZE (tanpa koreksi sikap) -> PWM motor
    thr=(ovr[:,2]-1500)/400; fwd=(ovr[:,4]-1500)/400; lat=(ovr[:,5]-1500)/400
    out=np.column_stack([thr,fwd,lat])@F.T
    return 1500+400*rev*out
def buat(tandasalah=False, fd_tiru=False):
    n=3000; t=np.arange(n)*0.02
    tau=np.column_stack([3*np.sin(t*0.7), 2*np.sin(t*0.4+1), 2.5*np.sin(t*0.3+2)])
    ovr=np.full((n,8),1500.0); ovr[:,4]=1500+15*tau[:,0]; ovr[:,5]=1500+15*tau[:,1]; ovr[:,2]=1500-15*tau[:,2]+20
    pwm=np.zeros((n,8)); pwm[:,:6]=ardusub(ovr)+rng.normal(0,2,(n,6))
    if tandasalah: pwm[:,2]=3000-pwm[:,2]; pwm[:,3]=3000-pwm[:,3]; pwm[:,4]=3000-pwm[:,4]; pwm[:,5]=3000-pwm[:,5]
    FB=hs.gaya_body(pwm[:,:6])
    fd=rng.normal([2,0,-5],1.0,(n,3)) + (0.5*FB if fd_tiru else 0)
    return t,pwm,t,ovr,t,fd,t,['ok']*n,t,np.ones(n)
print("=== data benar ==="); h=hs.analisis(*buat())
print("\n=== tanda T3-T6 salah (config Zia lama) ==="); hs.analisis(*buat(tandasalah=True))
print("\n=== F_d meniru gaya thruster (kurva salah) ==="); hs.analisis(*buat(fd_tiru=True))
