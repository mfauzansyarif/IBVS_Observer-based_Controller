%% cek_vs_python.m -- bandingkan tau dari ibvs_kendali.m dengan control.py
% inp.csv & py.csv dibuat oleh cek_vs_python.py (folder yang sama)
ibvs_params;
X = csvread('inp.csv');  Y = csvread('py.csv');
err = zeros(size(Y,1), 3);
for k = 1:size(X,1)
    s = X(k,1:12)';  e = X(k,13:24)';  nu = X(k,25:30)';
    C0.z = zeros(6,1); C0.sat_dir = zeros(6,1);
    t1 = ibvs_kendali(1, P.CL, C0, s, nu, e, P, 0.01);
    t2 = ibvs_kendali(2, P.SMC, C0, s, nu, e, P, 0.01);
    [~, C3] = ibvs_kendali(3, P.ST, C0, s, nu, e, P, 0.01);
    t3 = ibvs_kendali(3, P.ST, C3, s, nu, e, P, 0.01);
    err(k,:) = [max(abs(t1 - Y(k,1:6)')), max(abs(t2 - Y(k,7:12)')), max(abs(t3 - Y(k,13:18)'))];
end
printf('selisih maks |tau_matlab - tau_python|: classic %.2e, SMC %.2e, STSMC %.2e\n', max(err));
