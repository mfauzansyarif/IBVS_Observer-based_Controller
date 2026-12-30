import sys, numpy as np
sys.path.insert(0, '/tmp/uj')
from baru.control import IBVS_Controller as B
base = []
for (u, v) in [(380,200),(470,200),(470,280),(380,280)]: base += [u, v, 1.5]
base = np.array(base, float)
ld = base[2::3].reshape(4,1)
# ambil L_b sekali untuk membuat galat piksel dari galat posisi (linear di sekitar target)
c0 = B(shared=None, N=4, matrix_3d=True, use_dls=True); c0.smc_C=np.array([.5,0,0,0,0,0.]); c0.smc_rho=np.array([3.,0,0,0,0,0])
c0.compute_control('smc', base, ld, np.zeros(6), 1.5, np.zeros(12), np.zeros(12), 0.04, False, 0.0)
Lb = c0.L_hat @ c0.geometry.T_bc_0
e1 = Lb[:, 0]                      # galat piksel per 1 m galat surge (tanda dicek di bawah)
c0.komp_Fd = None
t = c0.compute_control('smc', base, ld, np.zeros(6), 1.5, 0.3*e1, 0.3*e1, 0.04, False, 0.04)
SGN = -1.0 if t[0] > 0 else 1.0    # e = SGN*e1*(x - x_des): ROV di belakang target -> harus maju (tau_x > 0)

def sim(mode_komp, Fd=8.0, k=4.0, T=60.0, dt=0.02):
    c = B(shared=None, N=4, matrix_3d=True, use_dls=True)
    c.smc_C=np.array([.5,0,0,0,0,0.]); c.smc_rho=np.array([3.,0,0,0,0,0])
    m, DL, DQ = 40.1, 36.18, 25.56           # nominal Zia (massa termasuk massa tambah)
    x, v = -0.5, 0.0                          # mulai 0,5 m di belakang target
    xs = []
    for i in range(int(T/dt)):
        e = SGN*e1*(x - 0.0)
        if mode_komp == 'benar':  c.komp_Fd = np.array([Fd/k, 0, 0])      # F_d estimasi sempurna, skala 1/k
        elif mode_komp == 'salah': c.komp_Fd = np.array([-Fd/k, 0, 0])
        else: c.komp_Fd = None
        tau = c.compute_control('smc', base, ld, np.array([v,0,0,0,0,0]), 1.5, e, e, dt, False, i*dt)
        a = (k*tau[0] + Fd - DL*v - DQ*abs(v)*v)/m
        v += a*dt; x += v*dt; xs.append(x)
    xs = np.array(xs)
    return xs[-int(10/dt):].mean(), np.abs(xs[-int(10/dt):]).max()
print(f"gangguan +8 N nyata (mendorong maju), 1 N perintah = 4 N nyata, tahap 1 (surge):")
for mk in ('mati', 'benar', 'salah'):
    mu, mx = sim(mk)
    print(f"  kompensasi {mk:5s}: galat posisi akhir rata-rata {100*mu:+6.1f} cm, maks |galat| 10 s terakhir {100*mx:5.1f} cm")
# tanda: F_d positif harus mengurangi perintah maju
c = B(shared=None, N=4, matrix_3d=True, use_dls=True); c.smc_C=np.array([.5,.5,.5,0,0,0.]); c.smc_rho=np.array([3.,3,3,0,0,0])
t0 = c.compute_control('smc', base, ld, np.zeros(6), 1.5, 0.05*e1, 0.05*e1, 0.04, False, 0.0)
c.komp_Fd = np.array([1.0, -0.5, 0.3])
c2 = B(shared=None, N=4, matrix_3d=True, use_dls=True); c2.smc_C=c.smc_C; c2.smc_rho=c.smc_rho; c2.komp_Fd=c.komp_Fd
t1 = c2.compute_control('smc', base, ld, np.zeros(6), 1.5, 0.05*e1, 0.05*e1, 0.04, False, 0.0)
print("  selisih tau (nyala - mati) untuk komp [1, -0.5, 0.3]:", np.round(np.array(t1)-np.array(t0), 6)[:3], "(harus -komp)")
c3 = B(shared=None, N=4, matrix_3d=True, use_dls=True); c3.smc_C=np.array([.5,0,0,0,0,0.]); c3.smc_rho=np.array([3.,0,0,0,0,0]); c3.komp_Fd=c.komp_Fd
t3 = c3.compute_control('smc', base, ld, np.zeros(6), 1.5, 0.05*e1, 0.05*e1, 0.04, False, 0.0)
print("  tahap 1 (hanya surge aktif): tau sway/heave =", np.round(np.array(t3)[1:3], 6), "(kompensasi tidak menyentuh DOF mati)")
