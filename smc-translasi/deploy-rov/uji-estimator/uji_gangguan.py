import os as _os; DEP = _os.path.abspath(_os.path.join(_os.path.dirname(__file__), '..'))  # folder deploy-rov
import sys, numpy as np
sys.path.insert(0,DEP); import hitung_gangguan as hg
t=np.arange(0,120,0.04); eps=np.zeros((len(t),3)); fd=np.zeros((len(t),3))
on=(t>=30)&(t<80); eps[on,2]=0.077*(1-np.exp(-(t[on]-30)/1.5)); fd[on,2]=4.0
off=t>=80; eps[off,2]=0.077*np.exp(-(t[off]-80)/0.8)
eps[(t>=100),0]=0.149*np.exp(-(t[t>=100]-100)/3)
eps+=np.random.default_rng(0).normal(0,0.005,eps.shape)
hg.cetak(hg.metrik(t,eps,t,fd,[(30,'pasang_heave4'),(80,'lepas_heave4'),(100,'dorong_x')]))
