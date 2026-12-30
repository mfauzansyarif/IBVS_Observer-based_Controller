function out = sim_supri_2(P, kontroler, skn, seed)
% sim_supri_2.m
% Port model Simulink "supri_translasi" (build_supri_translasi_2.m, Rofi)
% ke skrip biasa, supaya bisa jalan di MATLAB TANPA Simulink dan di Octave.
%
% Persamaan, urutan blok, dan angka diambil persis dari file build:
%   referensi -> ZOH 400 Hz -> kontroler -> alokasi (pinv + saturasi
%   asimetris [+ lag thruster C7]) -> plant (Fossen per sumbu + drag kabel)
%   + gangguan (tether + daya apung + arus).
%
% Bedanya dengan Simulink:
%   - Kontroler dan alokasi dihitung tiap DT = 2,5 ms (sama dengan ZOH).
%   - Plant diintegrasikan RK4 dengan gaya thruster DITAHAN selama satu
%     langkah (setara ZOH). Simulink FixedStepAuto memakai ode3; selisihnya
%     jauh di bawah besaran galat yang diukur.
%   - Derau sensor memakai generator acak dengan seed tetap, jadi angka C6/C7
%     bisa sedikit beda dari MATLAB.
%
% kontroler: 2 = SMC klasik, 3 = Super-twisting
% skn      : 1..7 (lihat SKENARIO_NAMA di supri_params_2.m)

if nargin < 4, seed = 1; end
randn('seed', seed);   % Octave & MATLAB (mode lama), cukup untuk reproduksi

DT = P.DT;  N = round(P.T_SIM/DT);
t  = (0:N)'*DT;

% ---- parameter kontroler (C4: model di kontroler meleset) ----
if skn == 4, mis = P.MISMATCH; else, mis = 1.0; end
Mc  = mis*P.Mv;  dlc = mis*P.dlv;  dqc = mis*P.dqv;
if kontroler == 2, c = P.SMC.c; else, c = P.STW.c; end

if skn == 5, Tm = P.T_MOVE_CPT; else, Tm = P.T_MOVE; end
a_lag = DT/(P.TAU_THR + DT);
Tp    = pinv(P.T_alloc);

% ---- state ----
pos = zeros(3,1); vel = zeros(3,1);
v_st = zeros(3,1); u_lag = zeros(6,1);

% ---- log ----
L_pos = zeros(N+1,3); L_ref = L_pos; L_tau = L_pos; L_cmd = L_pos;
L_dist = L_pos; L_u = zeros(N+1,6);

for k = 1:N+1
    tk = t(k);
    [xr, vr, ar] = referensi(tk, Tm, P.REF(:));

    % ---------- KONTROLER (400 Hz) ----------
    pm = pos; vm = vel;
    if skn >= 6
        pm = pm + P.DERAU_POS*randn(3,1);
        vm = vm + P.DERAU_VEL*randn(3,1);
    end
    e = xr - pm;  ed = vr - vm;
    tau = zeros(3,1);
    for i = 1:3
        sig  = ed(i) + c*e(i);
        u_eq = Mc(i)*(ar(i) + c*ed(i)) + dlc(i)*vm(i) + dqc(i)*vm(i)*abs(vm(i));
        if kontroler == 2
            u_sw = P.SMC.rho * sig/(abs(sig) + P.SMC.eps);
        else
            v_st(i) = v_st(i) + P.STW.k2*sign(sig)*DT;
            u_sw = P.STW.k1*sqrt(abs(sig))*sign(sig) + v_st(i);
        end
        tau(i) = u_eq + u_sw;
    end

    % ---------- ALOKASI ----------
    u = Tp*tau;
    u = max(min(u, P.T_MAX), -P.T_MAX_REV);
    if skn >= 7
        u_lag = u_lag + a_lag*(u - u_lag);
        u = u_lag;
    end
    tau_n = P.T_alloc*u;

    % ---------- LOG (nilai di awal langkah) ----------
    L_pos(k,:) = pos.';  L_ref(k,:) = xr.';  L_cmd(k,:) = tau.';
    L_tau(k,:) = tau_n.'; L_u(k,:) = u.';
    L_dist(k,:) = gangguan(tk, pos, skn, P).';

    if k == N+1, break; end

    % ---------- PLANT: RK4, tau_n ditahan selama DT ----------
    f = @(tt, x) dinamika(tt, x, tau_n, skn, P);
    x  = [pos; vel];
    k1 = f(tk,        x);
    k2 = f(tk+DT/2,   x + DT/2*k1);
    k3 = f(tk+DT/2,   x + DT/2*k2);
    k4 = f(tk+DT,     x + DT*k3);
    x  = x + DT/6*(k1 + 2*k2 + 2*k3 + k4);
    pos = x(1:3); vel = x(4:6);
end

out.t = t; out.pos = L_pos; out.ref = L_ref; out.tau = L_tau;
out.tau_cmd = L_cmd; out.u = L_u; out.dist = L_dist; out.Tm = Tm;
end

% =====================================================================
function dx = dinamika(t, x, tau_n, skn, P)
pos = x(1:3); vel = x(4:6);
F = gangguan(t, pos, skn, P);
damp = P.dlv.*vel + (P.dqv + P.dkab).*vel.*abs(vel);
acc  = (tau_n + F - damp)./P.Mv;
dx = [vel; acc];
end

function F = gangguan(t, pos, skn, P)
% ---- tether + daya apung (blok "tether") ----
F = zeros(3,1);
F(3) = P.F_APUNG;
if P.TETHER.aktif >= 0.5
    r = sqrt(pos(1)^2 + pos(2)^2) + 1e-9;
    tarik = P.TETHER.k_horiz*min(r, P.TETHER.r_sat);
    F(1) = -tarik*pos(1)/r;
    F(2) = -tarik*pos(2)/r;
    F(3) = F(3) - P.TETHER.k_depth*abs(pos(3));
end
% ---- arus (blok "arus") ----
if skn == 2
    if t >= P.ARUS.step_t, F(1) = F(1) + P.ARUS.step_N; end
elseif skn == 3
    if t >= P.ARUS.sin_t
        F(1) = F(1) + P.ARUS.sin_N*sin(2*pi*(t - P.ARUS.sin_t)/P.ARUS.sin_T);
    end
end
end

function [xr, vr, ar] = referensi(t, Tm, target)
xr = zeros(3,1); vr = xr; ar = xr;
if t <= 0, return; end
s = min(t/Tm, 1);
if s >= 1, xr = target; return; end
p   = 10*s^3 - 15*s^4 + 6*s^5;
dp  = (30*s^2 - 60*s^3 + 30*s^4)/Tm;
ddp = (60*s - 180*s^2 + 120*s^3)/Tm^2;
xr = target*p; vr = target*dp; ar = target*ddp;
end
