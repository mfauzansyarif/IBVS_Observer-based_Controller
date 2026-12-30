import numpy as np, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
import os, sys
# Folder CSV dataset uji kolam (disimpan di Teams DEEP-UNDER ROV). Default: analisis/data/
D = os.path.join(sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(os.path.abspath(__file__)), 'data'), '')
OUT = os.environ.get('OUT', 'hasil'); os.makedirs(OUT, exist_ok=True)
plt.rcParams.update({'font.size':8,'axes.labelweight':'bold','axes.titleweight':'bold'})
R=[('final_smc_3','(a) SMC'),('final_stsmc_lembut_1','(b) STSMC'),('final_pd_lembut_2','(c) PD')]
fig,axs=plt.subplots(3,1,figsize=(3.5,3.6),sharey=True)
def spans(ax,t,m,c):
    m=m.astype(bool); i=0; n=len(m)
    while i<n:
        if m[i]:
            j=i
            while j+1<n and m[j+1]: j+=1
            ax.axvspan(t[i],t[min(j+1,n-1)],color=c,alpha=0.35,lw=0)
            i=j+1
        else: i+=1
for ax,(r,lab) in zip(axs,R):
    d=np.genfromtxt(D+f'sway_jenuh_{r}.csv',delimiter=',',names=True)
    t=d['waktu_sejak_arm_s']
    spans(ax,t,d['jenuh_m3_m6'],'#E06666'); spans(ax,t,d['jenuh_m4_m5'],'#6D9EEB')
    ax.plot(t,d['galat_sway_cm'],color='k',lw=0.9)
    ax.axhline(0,color='0.5',lw=0.6); ax.set_title(lab,fontsize=8,loc='left')
    ax.set_ylabel('Sway (cm)'); ax.set_xlim(0,t[-1]); ax.grid(alpha=.3)
    ax.spines[['top','right']].set_visible(False); ax.tick_params(labelsize=7.5)
axs[-1].set_xlabel('Waktu sejak arm (s)')
from matplotlib.patches import Patch
from matplotlib.lines import Line2D
h=[Line2D([],[],color='k',lw=1,label='Error sway'),Patch(color='#E06666',alpha=0.5,label='Motor 3 & 6 jenuh'),Patch(color='#6D9EEB',alpha=0.5,label='Motor 4 & 5 jenuh')]
fig.legend(handles=h,ncol=3,loc='upper center',frameon=False,prop={'weight':'bold','size':7})
fig.tight_layout(pad=0.3,h_pad=0.5,rect=(0,0,1,0.95)); fig.subplots_adjust(right=0.96)
fig.savefig(OUT+'/sway_new_3.png',dpi=300)
