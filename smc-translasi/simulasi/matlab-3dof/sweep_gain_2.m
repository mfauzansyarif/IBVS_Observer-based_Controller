%% sweep_gain_2.m  -- cek cepat: apakah gain perlu dituning ulang?
% Diuji pada C2 (arus step) dan C6 (derau sensor), sumbu surge.
% CARA PAKAI: supri_params_2; sweep_gain_2
supri_params_2;
BUAT_GRAFIK = 0;
P = struct();
P.DT = DT; P.T_SIM = T_SIM; P.REF = REF; P.T_MOVE = T_MOVE;
P.T_MOVE_CPT = T_MOVE_CPT; P.MISMATCH = MISMATCH;
P.Mv=[M.surge;M.sway;M.heave]; P.dlv=[dl.surge;dl.sway;dl.heave];
P.dqv=[dq.surge;dq.sway;dq.heave]; P.dkab=TETHER.d_drag(:);
P.DERAU_POS=DERAU_POS; P.DERAU_VEL=DERAU_VEL; P.TAU_THR=TAU_THR;
P.T_alloc=T_alloc; P.T_MAX=T_MAX; P.T_MAX_REV=T_MAX_REV;
P.TETHER=TETHER; P.F_APUNG=F_APUNG; P.ARUS=ARUS;
P.STW = STW; P.SMC = SMC;
G = {2, 25, 0.05; 2, 50, 0.05; 2, 25, 0.02; 2, 50, 0.02; ...
     3, 12, 8;    3, 20, 8;    3, 12, 20;   3, 20, 20};
fid = fopen('sweep_gain.csv','w');
fprintf(fid,'Kontroler,gain1,gain2,C2_ErrAkhir_mm,C2_ErrMaks_mm,C6_ErrAkhir_mm,C6_RiakPerintah_N\n');
for g = 1:size(G,1)
  Q = P;
  if G{g,1}==2, Q.SMC.rho=G{g,2}; Q.SMC.eps=G{g,3}; nm='SMC (rho,eps)';
  else, Q.STW.k1=G{g,2}; Q.STW.k2=G{g,3}; nm='STSMC (k1,k2)'; end
  o2 = sim_supri_2(Q, G{g,1}, 2, 1); o6 = sim_supri_2(Q, G{g,1}, 6, 1);
  i2 = o2.t>0.5; i6 = o6.t>(o6.Tm+20);
  r = [1000*abs(o2.pos(end,1)-REF(1)), 1000*max(abs(o2.pos(i2,1)-o2.ref(i2,1))), ...
       1000*abs(o6.pos(end,1)-REF(1)), max(o6.tau_cmd(i6,1))-min(o6.tau_cmd(i6,1))];
  fprintf(fid,'%s,%g,%g,%.2f,%.2f,%.2f,%.2f\n', nm, G{g,2}, G{g,3}, r);
  fprintf('%s %g %g -> %.2f %.2f %.2f %.2f\n', nm, G{g,2}, G{g,3}, r);
end
fclose(fid);
