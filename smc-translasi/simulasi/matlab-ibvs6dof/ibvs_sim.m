function out = ibvs_sim(P, ctrl, skn, G)
%IBVS_SIM  Simulasi IBVS 6-DOF ROV SUPRI dengan satu hukum kendali.
%
%   out = ibvs_sim(P, ctrl, skn)       gain dari P (P.CL / P.SMC / P.ST)
%   out = ibvs_sim(P, ctrl, skn, G)    gain diganti G
%
% ALUR (meniru rantai di ROV dan di Gazebo):
%   plant 6-DOF (model.sdf, 1 kHz)  ->  kamera stereo virtual 30 Hz + delay
%   (pojok AprilTag kiri + Z dari disparitas, seperti stereo_triangulator)
%   ->  kendali control.py (100 Hz)  ->  force_to_pwm (1500 + 15F)
%   ->  RC override 25 Hz + watchdog tag hilang  ->  ArduSub MANUAL atau STABILIZE (P.MODE)
%   ->  mixer
%   (SUB_FRAME_CUSTOM, MOT_3..6_DIRECTION = -1)  ->  thruster +-50 N + lag.
% UKF TIDAK disimulasikan: kontroler menerima fitur kamera terakhir dan
% nu_B sebenarnya + derau. Di Gazebo UKF asli ikut jalan.
% Metrik dihitung dari pose SEBENARNYA.

if nargin < 4 || isempty(G)
    switch ctrl
        case 1, G = P.CL;
        case 2, G = P.SMC;
        case 3, G = P.ST;
    end
end
SK = P.skenario(skn);
h  = P.DT_PLANT;
N  = round(SK.T/h);
n_ctrl = round(1/(P.ctrl_rate*h));
n_cam  = round(1/(P.cam_rate*h));
n_rc   = round(1/(P.rc_rate*h));
n_log  = n_ctrl;

% derau dengan seed tetap -> semua kendali menerima derau identik
if exist('OCTAVE_VERSION', 'builtin'), randn('state', P.SEED + 100*skn); %#ok<RAND>
else, rng(P.SEED + 100*skn, 'twister'); end
ncam = ceil(N/n_cam) + 2;
NZ_px = P.px_std*randn(8, ncam);
NZ_dp = P.disp_std*randn(4, ncam);
NZ_nu = diag(P.nu_std)*randn(6, ceil(N/n_ctrl) + 2);

%% geometri tag (tag ditaruh supaya pose awal = pose tujuan)
hs = P.TAG_SIZE/2;
q_tag = [-hs hs 0; hs hs 0; hs -hs 0; -hs -hs 0]';          % frame tag = frame kamera tujuan
R_nT = P.R_CB';  p_T = P.c_b + P.R_CB'*[0;0;P.Z_DES];
corn_n = p_T + R_nT*q_tag;                                    % 3x4, dunia NED
ud = P.FX*q_tag(1,:)/P.Z_DES + P.CX;   vd = P.FY*q_tag(2,:)/P.Z_DES + P.CY;

%% massa & state plant
Mtot = blkdiag(P.m*eye(3), P.Ib) + P.MA;
A1 = P.MA(1:3,1:3);  A2 = P.MA(4:6,4:6);
o  = SK.ofs;
p  = o(1:3)';  R = eul2R(deg2rad(o(4:6)));  nu = zeros(6,1);
u_thr = zeros(6,1);

%% state kontroler / jalur perintah
FW = [];
C.z = zeros(6,1);  C.sat_dir = zeros(6,1);  C.sig = zeros(6,1);  C.eps = zeros(6,1);
pwm = 1500*ones(1,6);  pwm_rc = pwm;  tau_cmd = zeros(6,1);
q_meas = {};  q_rel = [];          % antrean pengukuran kamera (delay)
s_hat = [];  e_px = [];  t_last_tag = -inf;  valid = false;
t_ctrl_prev = NaN;  ic = 0;  icam = 0;

nl = floor(N/n_log);
L.t = zeros(1,nl); L.p = zeros(3,nl); L.eul = zeros(3,nl); L.nu = zeros(6,nl);
L.tau_cmd = zeros(6,nl); L.wr = zeros(6,nl); L.epx = nan(1,nl); L.vis = false(1,nl);
L.sat = false(1,nl); L.pwm = zeros(6,nl); L.z = zeros(6,nl); L.sig = zeros(6,nl);
il = 0;  sat_now = false;

for k = 0:N-1
    t = k*h;

    %% kamera (capture + delay)
    if mod(k, n_cam) == 0
        icam = icam + 1;
        [ok, m] = kamera(p, R, corn_n, P, NZ_px(:,icam), NZ_dp(:,icam));
        q_meas{end+1} = struct('ok', ok, 'm', m); %#ok<AGROW>
        q_rel(end+1) = t + P.cam_delay;            %#ok<AGROW>
    end
    while ~isempty(q_rel) && q_rel(1) <= t + 1e-12
        mm = q_meas{1};  q_meas(1) = [];  q_rel(1) = [];
        if mm.ok
            % s_hat: fitur yang sudah dihaluskan (pengganti state fitur UKF),
            % e_px: galat mentah dari kamera (seperti e_pixel_left di ibvs2)
            if isempty(s_hat) || ~valid
                s_hat = mm.m;
            else
                a = (1/P.cam_rate)/(P.shat_tau + 1/P.cam_rate);
                s_hat = s_hat + a*(mm.m - s_hat);
            end
            e_px  = reshape([mm.m(1:3:end)' - ud; mm.m(2:3:end)' - vd; mm.m(3:3:end)' - P.Z_DES], [], 1);
            t_last_tag = t;  valid = true;
        end
    end
    % watchdog (ibvs2.tag_watchdog)
    tag_lost = (t - t_last_tag) > P.tag_timeout;
    if tag_lost && valid
        valid = false;
    end
    if tag_lost, pwm = 1500*ones(1,6); end

    %% kendali
    if mod(k, n_ctrl) == 0
        ic = ic + 1;
        if valid && ~isempty(s_hat)
            nu_hat = nu + NZ_nu(:,ic);
            if isnan(t_ctrl_prev), hc = 0.01; else, hc = min(max(t - t_ctrl_prev, 1e-4), 0.1); end
            t_ctrl_prev = t;
            [tau_cmd, C] = ibvs_kendali(ctrl, G, C, s_hat, nu_hat, e_px, P, hc);
            pwm = force_pwm(tau_cmd, P);
        end
    end

    %% RC override 25 Hz
    if mod(k, n_rc) == 0, pwm_rc = pwm; end

    %% mixer ArduSub MANUAL -> thruster
    nrm = min(max((pwm_rc - 1500)/400, -1), 1);
    % pwm: [ch1 pitch, ch2 roll, ch3 heave, ch4 yaw, ch5 surge, ch6 sway]
    inp = [nrm(2) nrm(1) nrm(4) nrm(3) nrm(5) nrm(6)] .* P.k_rc;   % [roll pitch yaw thr fwd lat]
    if strcmpi(P.MODE, 'STABILIZE')
        % ch1/ch2 = target sudut, ch4 = laju yaw / tahan heading; roll-pitch-yaw dari SMC firmware
        [rpy, FW] = ardusub_stabilize(FW, pwm_rc, R2eul(R)', nu(4:6) + P.gyro_std*randn(3,1), t, h, P);
        inp(1:3) = rpy;
    end
    raw = P.mot_rev(:) .* (P.mix*inp(:));
    out_m = min(max(raw, -1), 1);
    sat_now = any(abs(raw) > 1);
    u_thr = u_thr + h*(P.T_MAX*out_m - u_thr)/P.T_LAG;
    wr = P.thr_B*u_thr;

    %% plant 6-DOF (body NED)
    vc_n = arus(t, SK);
    nur = nu - [R'*vc_n; 0;0;0];
    v = nur(1:3); w = nu(4:6);
    Crb = [P.m*cross(w, nu(1:3)); cross(w, P.Ib*w)];
    Ca  = [cross(w, A1*v); cross(v, A1*v) + cross(w, A2*w)];
    D   = P.DLp*nur + P.DQp*(abs(nur).*nur);
    gq  = [R'*[0;0;P.W_N - P.B_N]; cross(-P.r_cb, R'*[0;0;-P.B_N])];
    nud = Mtot \ (wr - Crb - Ca - D - gq);
    nu  = nu + h*nud;
    p   = p + h*(R*nu(1:3));
    R   = R*expm_so3(nu(4:6)*h);

    %% log
    if mod(k, n_log) == 0
        il = il + 1;
        L.t(il) = t;  L.p(:,il) = p;  L.eul(:,il) = R2eul(R);  L.nu(:,il) = nu;
        L.tau_cmd(:,il) = tau_cmd;  L.wr(:,il) = wr;  L.vis(il) = ~tag_lost;
        if ~isempty(e_px), E3 = reshape(e_px,3,4); E2 = E3(1:2,:); L.epx(il) = sqrt(mean(E2(:).^2)); end
        L.sat(il) = sat_now;  L.pwm(:,il) = pwm_rc(:);  L.z(:,il) = C.z;  L.sig(:,il) = C.sig;
    end
    if any(~isfinite(nu)) || norm(p) > 50, break; end
end
L.t = L.t(1:il); f = fieldnames(L);
for i = 1:numel(f), L.(f{i}) = L.(f{i})(:,1:il); end
out = L;  out.ctrl = ctrl;  out.skn = skn;  out.SK = SK;  out.G = G;
out.stabil = all(isfinite(nu)) && norm(p) < 50 && il == nl;
end

%% =====================================================================
function [ok, m] = kamera(p, R, corn_n, P, nz_px, nz_dp)
Pc  = P.R_CB*(R'*(corn_n - p)) + P.t_CB;          % kiri, 3x4
Pcr = Pc - [P.bline; 0; 0];                       % kanan
m = [];
ok = all(Pc(3,:) > 0.1);
if ~ok, return; end
u  = P.FX*Pc(1,:)./Pc(3,:) + P.CX + nz_px(1:4)';
v  = P.FY*Pc(2,:)./Pc(3,:) + P.CY + nz_px(5:8)';
ur = P.FX*Pcr(1,:)./Pcr(3,:) + P.CX + nz_dp';
ok = all(u >= 0 & u < P.W & v >= 0 & v < P.H);
if ~ok, return; end
Z = P.FX*P.bline ./ (u - ur);                     % stereo_triangulator: Z = bf/disparity
if any(~isfinite(Z) | Z <= 0), ok = false; return; end
m = reshape([u; v; Z], [], 1);
end

function pwm = force_pwm(tau, P)
% control.py compute_force_pwm (int() = potong ke arah nol)
f = @(F, b) fix(min(max(1500 + F*P.pwm_per_N + b, 1100), 1900));
pwm = [f(tau(5),0), f(tau(4),0), f(P.heave_sign*tau(3), P.heave_bias), f(tau(6),0), f(tau(1),0), f(tau(2),0)];
end

function vc = arus(t, SK)
vc = zeros(3,1);
if all(SK.arus == 0) || t < SK.t_on, return; end
vc = SK.arus(:)*min((t - SK.t_on)/SK.t_ramp, 1);
end

function R = eul2R(e)
cr = cos(e(1)); sr = sin(e(1)); cp = cos(e(2)); sp = sin(e(2)); cy = cos(e(3)); sy = sin(e(3));
R = [cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr;
     sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr;
     -sp,   cp*sr,            cp*cr];
end

function e = R2eul(R)
e = [atan2(R(3,2), R(3,3)); -asin(max(min(R(3,1),1),-1)); atan2(R(2,1), R(1,1))];
end

function E = expm_so3(w)
th = norm(w);
S = [0 -w(3) w(2); w(3) 0 -w(1); -w(2) w(1) 0];
if th < 1e-12, E = eye(3) + S; return; end
E = eye(3) + sin(th)/th*S + (1 - cos(th))/th^2*(S*S);
end
