import sys, numpy as np
sys.path.insert(0, '/tmp/uj')
from lama.control import IBVS_Controller as A
from baru.control import IBVS_Controller as B
rng = np.random.default_rng(0)
def mk(cls, mode, C, g):
    c = cls(shared=None, N=4, matrix_3d=True, use_dls=True)
    if mode == 'smc': c.smc_C = C.copy(); c.smc_rho = g.copy()
    else: c.st_C = C.copy(); c.st_k1 = g.copy(); c.st_k2 = 0.5*g
    return c
base = []
for (u, v) in [(380,200),(470,200),(470,280),(380,280)]: base += [u, v, 1.8]
base = np.array(base, float)
cases = [(np.array([.5,0,0,0,0,0.]), np.array([3.,0,0,0,0,0])),
         (np.array([.5,.5,0,0,0,0.]), np.array([3.,3,0,0,0,0])),
         (np.array([.5,.5,.5,0,0,0.]), np.array([6.,6,6,0,0,0])),
         (np.array([.5,.5,.5,1,1,1.]), np.array([3.,3,3,1.2,1.2,1.2]))]
nmax = 0; n = 0
for mode in ('smc', 'stsmc'):
    for C, g in cases:
        a, b = mk(A, mode, C, g), mk(B, mode, C, g)
        for k in range(400):
            fh = base + rng.normal(0, 3, 12); fh[2::3] = 1.8 + rng.normal(0, 0.08, 4)
            e = rng.normal(0, 25, 12); e[2::3] = rng.normal(0, 0.3, 4)
            nu = rng.normal(0, 0.2, 6); ld = fh[2::3].reshape(4, 1)
            lost = (k % 97 == 0)
            ta = a.compute_control(mode, fh, ld, nu, 1.8, e, e, 0.04, lost, 0.04*k)
            tb = b.compute_control(mode, fh, ld, nu, 1.8, e, e, 0.04, lost, 0.04*k)
            pa, pb = a.compute_force_pwm(np.array(ta)), b.compute_force_pwm(np.array(tb))
            assert np.array_equal(ta, tb) and np.array_equal(pa, pb) and np.array_equal(a.st_z, b.st_z), (mode, k, ta, tb)
            n += 1
print(f"OPSI MATI: {n} langkah (SMC+STSMC, tahap 1-5, tag hilang sesekali) -> tau, PWM, dan state STSMC IDENTIK bit per bit")
