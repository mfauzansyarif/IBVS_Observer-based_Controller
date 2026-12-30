ibvs_params; P.MODE = 'STABILIZE';
V = {'SMC', 2, P.SMC; 'STSMC', 3, P.ST};
for s = 1:4
  for v = 1:2
    o = ibvs_sim(P, V{v,2}, s, V{v,3}); m = ibvs_metrik(o, P);
    printf('S%d %s emax %.4f ess %.4f\n', s, V{v,1}, m.e_max, m.e_ss); fflush(stdout);
    ep = sqrt(sum(o.p.^2,1)); k = 1:5:numel(o.t);
    dlmwrite(sprintf('ts_S%d_%s.csv', s, V{v,1}), [o.t(k)(:) ep(k)(:) o.p(:,k)'], 'precision', 6);
  end
end
