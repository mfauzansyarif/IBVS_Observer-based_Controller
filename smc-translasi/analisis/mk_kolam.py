import numpy as np, csv, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
import os, sys
# Folder CSV dataset uji kolam (disimpan di Teams DEEP-UNDER ROV). Default: analisis/data/
D = os.path.join(sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), 'data'), '')
OUT = os.environ.get('OUT', 'hasil'); os.makedirs(OUT, exist_ok=True)
plt.rcParams.update({'font.size':8,'axes.labelweight':'bold','axes.titleweight':'bold'})
K=[('SMC','SMC_final_smc_3','#D9731F'),('STSMC','STSMC_final_stsmc_lembut_1','#1A59BF'),('PD','PD_final_pd_lembut_2','#2E9E57')]
# Gambar 8: error vs waktu
fig,axs=plt.subplots(3,1,figsize=(3.5,3.5),sharex=True)
for lab,f,c in K:
    d=np.genfromtxt(D+f'galat_waktu_{f}.csv',delimiter=',',names=True)
    for ax,k in zip(axs,['surge','sway','heave']):
        ax.plot(d['waktu_sejak_arm_s'],d[f'galat_{k}_cm'],color=c,lw=1.0,label=lab)
for ax,k in zip(axs,['Surge','Sway','Heave']):
    ax.axhline(0,color='0.5',lw=0.6); ax.set_ylabel(f'{k} (cm)'); ax.grid(alpha=.3)
    ax.spines[['top','right']].set_visible(False); ax.tick_params(labelsize=7.5)
axs[-1].set_xlabel('Waktu sejak arm (s)'); axs[-1].set_xlim(0,90)
axs[0].legend(ncol=3,fontsize=7.5,frameon=False,loc='lower center',bbox_to_anchor=(0.5,1.0),prop={'weight':'bold','size':7.5})
fig.tight_layout(pad=0.3,h_pad=0.4); fig.subplots_adjust(right=0.96); fig.savefig(OUT+'/galat_waktu_new.png',dpi=300)
# Gambar 7: RMS per run
rows=list(csv.DictReader(open(D+'rms_per_run.csv')))
fig,axs=plt.subplots(1,3,figsize=(3.5,2.3),sharey=True)
for ax,k in zip(axs,['surge','sway','heave']):
    for i,(lab,f,c) in enumerate(K):
        v=[float(r[f'rms_{k}_cm']) for r in rows if r['controller']==lab]
        ax.scatter([i]*len(v),v,s=18,color=c,edgecolor='k',lw=0.5,zorder=3)
        ax.hlines(np.mean(v),i-0.3,i+0.3,color='k',lw=1.2)
    ax.set_title(k.capitalize(),fontsize=8); ax.set_xticks(range(3)); ax.set_xticklabels([x[0] for x in K],fontsize=6.5,rotation=0)
    ax.grid(axis='y',alpha=.3); ax.spines[['top','right']].set_visible(False); ax.tick_params(axis='y',labelsize=7.5); ax.set_xlim(-0.6,2.6)
axs[0].set_ylabel('RMS error (cm)'); axs[0].set_ylim(4,36)
fig.tight_layout(pad=0.3,w_pad=0.3); fig.savefig(OUT+'/rms_new.png',dpi=300)
