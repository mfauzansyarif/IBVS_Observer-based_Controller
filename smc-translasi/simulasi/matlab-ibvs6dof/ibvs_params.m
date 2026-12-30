%% ibvs_params.m
% Parameter simulasi IBVS DEEP-UNDER ROV (SUPRI) di MATLAB / GNU Octave.
% Tujuan: membandingkan dan men-tuning tiga hukum kendali di control.py
%   1 = classic  (compute_control_tau_classic, PD + kompensasi, gain sekarang)
%   2 = SMC      (SMC klasik lapisan batas, tambahan baru)
%   3 = STSMC    (generalized super-twisting, sama dengan MATLAB v4)
% sebelum dipasang di Gazebo. Hukum kendali di ibvs_kendali.m adalah port
% baris-per-baris dari control.py (cek dengan cek_vs_python.m).
%
% URUTAN JALAN:
%   ibvs_params        -> struct P
%   ibvs_analisis      -> 3 kendali x semua skenario, tabel + grafik + CSV
%   (opsional) ibvs_tuning -> grid search gain SMC/STSMC
%
% SITASI
%  [CTRL] = IBVS_Observer-based_Controller (FIFISH): parameter.py, control.py, ibvs2.py
%  [SDF]  = supri_gz/models/udin_rov/model.sdf
%  [FW]   = Ardusupri: AP_Motors6DOF.cpp (SUB_FRAME_CUSTOM), mode_manual.cpp
%  [GZ]   = pengujian di Gazebo (Panduan Setup Ulang, langkah 8-9)
%  [ASUMSI] = belum ada pengukuran

clear P;
g0 = 9.81;

%% ---------- 1. KAMERA (kiri, RealSense D455 IR) ----------          [CTRL]
P.FX = 422.639;  P.FY = 424.172;  P.CX = 426.330;  P.CY = 240.828;
P.W  = 848;      P.H  = 480;
P.bline = 0.0963889490758516;          % baseline stereo [m]
P.TAG_SIZE = 0.2065;
P.Z_DES = 1.5;
P.dead_band = 5;                        % [px]
P.mu = 1e-3;                            % DLS
P.MAX_FORCE = 10;  P.MAX_MOMEN = 10;    % batas norma gaya/momen di control.py

% T_{C<-F} kamera kiri dari IMU FCU (FLU), dan FLU -> NED body
T_CF = [ 0.02514123, -0.99910152, -0.03411855,  0.06240867;
        -0.08710579,  0.03181017, -0.99569106,  0.00550117;
         0.99588177,  0.02800482, -0.08622778, -0.19851982;
         0 0 0 1];
T_BF = eye(4);  T_BF(1:3,1:3) = diag([1 -1 -1]);
P.T_CB = T_CF / T_BF;                   % T_CLB = T_CF_left * inv(T_BF)
P.R_CB = P.T_CB(1:3,1:3);  P.t_CB = P.T_CB(1:3,4);
P.c_b  = -P.R_CB' * P.t_CB;             % posisi kamera di body NED [m]

%% ---------- 2. MODEL DI KONTROLER (parameter.py) ----------          [CTRL]
mC = 29.0;
P.Mc   = diag([mC mC mC, 0.492558+0.16, 0.758506+0.30, 0.919455+0.30]);
P.Dlin = diag([4.0 4.0 5.0 0.0 0.0 0.8]);
P.Dquad= diag([6.0 6.0 8.0 0.4 1.19 0.482]);

%% ---------- 3. PLANT (model Gazebo) ----------                      [SDF]
P.m   = 18.485;
P.Ib  = [0.492558 0.002052 0.019287; 0.002052 0.758506 0.000148; 0.019287 0.000148 0.919455];
P.MA  = diag([8 8 12 0.16 0.30 0.30]);
P.DLp = diag([0 0 0 0.8 0 0]);
P.DQp = diag([69.8 66.3 133 0.4 1.19 0.482]);
P.Vol = 0.5*0.4*0.09017;                % volume kotak collision [m^3]
P.rho_w = 1025;
P.W_N = P.m*g0;  P.B_N = P.rho_w*P.Vol*g0;   % berat ~ apung (selisih < 0,1 N)
P.r_cb = [0;0;0];                       % pusat apung = pusat massa -> TIDAK ada momen pemulih
P.g0 = g0;

%% ---------- 4. THRUSTER + MIXER ArduSub MANUAL ----------
% Posisi & arah dorong dari model.sdf (FLU), diubah ke NED body.
% MOT_3..6_DIRECTION = -1 (Setup Ulang langkah 8, terbukti di Gazebo).    [GZ]
fl2ned = diag([1 -1 -1]);
pos = [0 0.278 0; 0 -0.278 0; 0.189 0.215 0; 0.189 -0.215 0; -0.189 0.215 0; -0.189 -0.215 0]';
rl  = [0 0 -0.785 0.785 0.785 -0.785];
ax  = [1 0 0; 1 0 0; 0 0 -1; 0 0 -1; 0 0 -1; 0 0 -1]';
P.thr_dir = zeros(3,6);  P.thr_pos = zeros(3,6);
for i = 1:6
    c = cos(rl(i)); s = sin(rl(i));
    Rx = [1 0 0; 0 c -s; 0 s c];
    P.thr_dir(:,i) = fl2ned*(Rx*ax(:,i));
    P.thr_pos(:,i) = fl2ned*pos(:,i);
end
P.thr_B = [P.thr_dir; cross(P.thr_pos, P.thr_dir)];   % 6x6, kolom = wrench per 1 N
P.mot_rev = [1 1 -1 -1 -1 -1];                        % MOT_x_DIRECTION
P.T_MAX = 50;                                         % cmd_thrust = 100*(norm-0.5) -> +-50 N [SDF]
P.T_LAG = 0.05;                                       % [ASUMSI]
% Faktor add_motor_raw_6dof(SUB_FRAME_CUSTOM): [roll pitch yaw throttle forward lateral] [FW]
P.mix = [ 0  0  1  0  1  0;
          0  0 -1  0  1  0;
          1  1  0  1  0 -1;
         -1  1  0  1  0  1;
          1 -1  0  1  0  1;
         -1 -1  0  1  0 -1];
% Penguatan RC -> input mixer. rc 3 1600 di Gazebo menghasilkan motor 3-6 = 1540
% (Setup Ulang, alasan no. 4), jadi throttle hanya ~0,4x sumbu lain.   [GZ/ASUMSI]
P.k_rc = [1 1 1 0.4 1 1];   % [roll pitch yaw throttle forward lateral]

%% ---------- 4b. MODE ArduSub ----------                              [FW]
% 'MANUAL'   : semua kanal langsung ke mixer.
% 'STABILIZE': ch1/ch2 jadi target sudut pitch/roll (dead zone 30 us, ANGLE_MAX 45 deg),
%              ch4 jadi laju yaw (dead zone 40*JS_GAIN us) atau tahan heading,
%              roll/pitch/yaw dikendalikan SMC rate firmware (rate_controller_run).
P.MODE = 'MANUAL';
P.ATC.angle_max  = deg2rad(45);        % ANGLE_MAX 4500
P.ATC.js_gain    = 0.5;                % JS_GAIN_DEFAULT
P.ATC.acro_yaw_p = 3.375;              % ACRO_YAW_P
P.ATC.input_tc   = 0.15;               % ATC_INPUT_TC
P.ATC.ang_p      = [6 6 6];            % ATC_ANG_RLL/PIT/YAW_P (Sub)
P.ATC.rate_y_max = deg2rad(180);       % ATC_RATE_Y_MAX
P.ATC.P    = [0.135 0.135 0.18];       % ATC_RAT_RLL/PIT/YAW_P   (SMC: c0 / lambda)
P.ATC.I    = [0.09 0.09 0.018];        % ATC_RAT_*_I              (SMC: alpha)
P.ATC.D    = [0.0036 0.0036 0];        % ATC_RAT_*_D              (SMC: lb)
P.ATC.IMAX = [0.444 0.444 0.222];      % ATC_RAT_*_IMAX           (SMC: eps)
P.ATC.filt_T = [30 30 5];  P.ATC.filt_D = [30 30 5];   % FLTT / FLTD [Hz]
P.ATC.MAX_T  = [10 10 8];              % normalisasi torsi di kode SMC
P.gyro_std = 0.002;

%% ---------- 5. JALUR PERINTAH (ibvs2.py) ----------                 [CTRL]
P.pwm_per_N  = 15;          % force_to_pwm: 1500 + 15*F
P.heave_bias = 0;           % control.py pakai +20 (kompensasi apung ROV asli). Di Gazebo ROV netral -> 0
P.heave_sign = -1;          % tau_z NED (+ ke bawah) -> ch3 (+ naik). Kode asli pakai +1 (lihat README)
P.rc_rate = 25;             % publish_rc [Hz]
P.tag_timeout = 0.5;        % watchdog [s]

%% ---------- 6. SENSOR / ESTIMATOR (pengganti UKF) ----------
P.DT_PLANT = 1/500;
P.ctrl_rate = 100;          % kendali dipanggil tiap sampel IMU kamera [ASUMSI 100 Hz]
P.cam_rate  = 30;           % AprilTag [Hz]
P.cam_delay = 0.05;         % [s]                                  [ASUMSI]
P.px_std    = 0.3;          % derau pojok [px]                     [ASUMSI]
P.disp_std  = 0.3;          % derau disparitas [px] -> Z           [ASUMSI]
P.shat_tau  = 0.15;         % penghalusan fitur oleh UKF (orde-1) [s] [ASUMSI]
P.nu_std    = [0.01 0.01 0.01 0.005 0.005 0.005];   % derau nu_B_hat UKF [ASUMSI]
P.SEED = 11;

%% ---------- 7. GAIN ----------
% classic (control.py sekarang, JANGAN diubah: ini baseline)
P.CL.Kp = diag([0.6 0.6 0.6 20 20 20]);
P.CL.Kd = diag([0.06 0.06 0.06 2 2 2]);
% SMC: sigma = nu + C*eps ; tau = gamma - Mc*C*nu - rho*sigma/(|sigma|+phi)
% translasi hasil ibvs_tuning (riak <= 8 N): rho 10, phi 0,2, C 0,5; rotasi diskalakan inersia
P.SMC.C   = [0.5 0.5 0.5 1 1 1];
P.SMC.rho = [10 10 10 1.5 1.5 1.5];
P.SMC.phi = [0.2 0.2 0.2 0.2 0.2 0.2];
% STSMC (GSTA): tau = gamma - Mc*C*nu - k1*(|s|^.5 sgn s + k3 s) + z ; zdot = -k2(sgn s + 3k3|s|^.5 sgn s + 2k3^2 s)
% translasi hasil ibvs_tuning (riak <= 8 N): k1 3, k2 2, k3 0 (STSMC standar), C 1.
% Gain MATLAB v4 (k1 15, k2 5, k3 4) di sini riaknya ~20 N karena 1 N perintah
% = 3,8-5,3 N gaya nyata (force_to_pwm 15 us/N) dan umpan balik dari kamera 30 Hz.
P.ST.C  = [1 1 1 1 1 1];
P.ST.k1 = [3 3 3 0.6 0.6 0.6];
P.ST.k2 = [2 2 2 0.2 0.2 0.2];
P.ST.k3 = [0 0 0 4 4 4];
P.ST.zmax = [10 10 10 10 10 10];
P.NAMA = {'classic (PD sekarang)', 'SMC', 'STSMC'};

%% ---------- 8. SKENARIO ----------
% ofs = pose awal ROV relatif pose tujuan [x y z (m, body NED) roll pitch yaw (deg)]
% arus = kecepatan air di frame dunia NED [m/s], naik linear t_ramp detik mulai t_on
mk = @(nama, T, ofs, arus, t_on) struct('nama', nama, 'T', T, 'ofs', ofs, ...
        'arus', arus, 't_on', t_on, 't_ramp', 3);
P.skenario = [ ...
    mk('S1 konvergen dari offset', 40, [-0.4 0.25 0.15 0 0 10], [0 0 0], 0), ...
    mk('S2 tahan, arus 0,5 m/s ke samping', 50, [0 0 0 0 0 0], [0 0.5 0], 5), ...
    mk('S3 tahan, arus 0,5 m/s ke arah tag', 50, [0 0 0 0 0 0], [0.5 0 0], 5), ...
    mk('S4 tahan, arus 0,3 m/s naik-turun', 50, [0 0 0 0 0 0], [0 0 0.3], 5)];
P.T_EVAL_S1 = 10;   % S1: metrik tunak pada 10 s terakhir
