# grafik_supri_2.py : grafik dari data_sim/ (hasil analisis_supri_2_tanpa_simulink.m)
import numpy as np, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
NAMA = ['C1 tether + daya apung','C2 arus step 10 N','C3 arus sinus 5 N','C4 model mismatch',
        'C5 manuver 8 s (saturasi)','C6 derau sensor','C7 derau + dinamika thruster']
KON = [('SMC_klasik','SMC klasik','#D9731F'),('Super-twisting','Super-twisting (STSMC)','#1A59BF')]
SUM = ['surge','sway','heave']; REF=[3.0,2.0,1.5]; TSIM=60
D = {(s,k): np.loadtxt(f'data_sim/C{s}_{k}.csv', delimiter=',') for s in range(1,8) for k,_,_ in KON}
Tm = lambda s: 8.0 if s==5 else 12.0

def galat(ax_i, fn):
    fig, axs = plt.subplots(7,1, figsize=(10,13), sharex=True)
    for s in range(1,8):
        a = axs[s-1]
        for k,lab,col in KON:
            d = D[(s,k)]; m = d[:,0] >= Tm(s)
            a.plot(d[m,0], 1000*(d[m,1+ax_i]-d[m,4+ax_i]), color=col, lw=1.1, label=lab)
        a.axhline(0, color='gray', ls='--', lw=.8); a.grid(alpha=.3)
        a.set_title(f'{NAMA[s-1]}  (galat {SUM[ax_i]})', fontsize=9, loc='left'); a.set_ylabel('mm')
    axs[0].legend(fontsize=8, loc='upper right'); axs[-1].set_xlabel('waktu (s)')
    axs[-1].set_xlim(8, TSIM); fig.tight_layout(); fig.savefig(fn, dpi=110); plt.close(fig)
for i,sm in enumerate(SUM): galat(i, f'skenario_galat_{sm}.png')

fig, axs = plt.subplots(7,1, figsize=(10,13), sharex=True)
for s in range(1,8):
    a = axs[s-1]
    for k,lab,col in KON:
        d = D[(s,k)]; a.plot(d[:,0], d[:,1], color=col, lw=1.2, label=lab)
    a.axhline(REF[0], color='gray', ls='--', lw=.8, label='target'); a.grid(alpha=.3)
    a.set_title(NAMA[s-1], fontsize=9, loc='left'); a.set_ylabel('surge (m)')
axs[0].legend(fontsize=8, loc='lower right'); axs[-1].set_xlabel('waktu (s)')
fig.tight_layout(); fig.savefig('skenario_posisi.png', dpi=110); plt.close(fig)

fig, axs = plt.subplots(7,1, figsize=(10,13), sharex=True)
for s in range(1,8):
    a = axs[s-1]
    for k,lab,col in KON:
        d = D[(s,k)]; a.plot(d[:,0], d[:,10], color=col, lw=.9, label=lab+' (perintah)')
    d = D[(s,'SMC_klasik')]; a.plot(d[:,0], d[:,13], ':', color='#3A9A3A', lw=1.4, label='gangguan')
    a.grid(alpha=.3); a.set_title(NAMA[s-1]+' - gaya surge perintah', fontsize=9, loc='left'); a.set_ylabel('N')
axs[0].legend(fontsize=8, loc='upper right'); axs[-1].set_xlabel('waktu (s)')
fig.tight_layout(); fig.savefig('skenario_gaya.png', dpi=110); plt.close(fig)

TMAX=4*9.80665; TREV=.8*TMAX
fig, axs = plt.subplots(2,2, figsize=(11,6.5), sharex=True)
for r,(k,lab,_) in enumerate(KON):
    d = D[(5,k)]
    for j,(cols,ttl) in enumerate([((16,17),'motor 1-2 (surge)'),((18,19,20,21),'motor 3-6 (sway + heave)')]):
        a = axs[r,j]
        for c in cols: a.plot(d[:,0], d[:,c], lw=1.1, label=f'M{c-15}')
        a.axhline(TMAX, color='r', ls='--', lw=.8); a.axhline(-TREV, color='r', ls='--', lw=.8)
        a.set_title(f'C5 {lab}: {ttl}', fontsize=9, loc='left'); a.grid(alpha=.3); a.legend(fontsize=7)
        a.set_ylabel('N')
for a in axs[1]: a.set_xlabel('waktu (s)'); a.set_xlim(0,20)
fig.tight_layout(); fig.savefig('thruster_manuver_cepat.png', dpi=110); plt.close(fig)
print('ok')
