function [rpy_out, F] = ardusub_stabilize(F, pwm, eul, w, t, h, P)
%ARDUSUB_STABILIZE  Model mode STABILIZE ArduSub (Ardusupri) untuk satu langkah.
%   Sumber: ArduSub/mode_stabilize.cpp, Attitude.cpp, RC_Channel (dead zone),
%   AC_AttitudeControl_Sub.cpp rate_controller_run() (SMC Riswandha).
%   pwm : [ch1 pitch, ch2 roll, ch3 heave, ch4 yaw, ch5 surge, ch6 sway]
%   eul : [roll pitch yaw] sebenarnya (AHRS dianggap sempurna) [rad]
%   w   : gyro body FRD [rad/s]
%   rpy_out : keluaran SMC ke mixer (set_roll/pitch/yaw), -1..1
% Penyederhanaan: loop sudut = P (ATC_ANG_*_P) pada galat Euler, input shaping
% orde-1 (ATC_INPUT_TC), tanpa sqrt_controller (linear di galat < ~30 deg).
A = P.ATC;
if isempty(F)
    F.tgt = [0 0 eul(3)];  F.head = eul(3);  F.t_yaw_in = -inf;
    F.ts = zeros(1,3);  F.prev = zeros(1,3);  F.pdot = zeros(1,3);
    F.int = zeros(1,3); F.out = zeros(1,3);  F.err = zeros(1,3);
end
%% input pilot (RC override) -> target sudut / laju yaw
dz_in = @(d, dz) sign(d).*max(abs(d) - dz, 0)./(400 - dz);           % pwm_to_angle_dz, ternormalisasi
roll_t  = dz_in(pwm(2) - 1500, 30) * A.angle_max;                     % [rad]
pitch_t = dz_in(pwm(1) - 1500, 30) * A.angle_max;
yaw_in  = dz_in(pwm(4) - 1500, 40*A.js_gain);                          % dead_zone * gain
yaw_rate_t = yaw_in * deg2rad(45) * A.acro_yaw_p;                     % stick 4500 cd * ACRO_YAW_P -> cd/s
if yaw_rate_t ~= 0
    F.head = eul(3);  F.t_yaw_in = t;  yaw_mode = 1;
elseif t < F.t_yaw_in + 0.25
    yaw_rate_t = 0;  F.head = eul(3);  yaw_mode = 1;
else
    yaw_mode = 2;
end
%% input shaping + loop sudut (P) -> target laju body
a = h/(A.input_tc + h);
F.tgt(1:2) = F.tgt(1:2) + a*([roll_t pitch_t] - F.tgt(1:2));
rate_t = zeros(1,3);
rate_t(1:2) = A.ang_p(1:2).*(F.tgt(1:2) - eul(1:2));
if yaw_mode == 1
    rate_t(3) = yaw_rate_t;
else
    rate_t(3) = A.ang_p(3)*wrapToPi_(F.head - eul(3));
end
rate_t(3) = max(min(rate_t(3), A.rate_y_max), -A.rate_y_max);
%% SMC rate (rate_controller_run)
aT = h./(h + 1./(2*pi*A.filt_T));   aD = h./(h + 1./(2*pi*A.filt_D));
F.ts = F.ts + aT.*(rate_t - F.ts);
err = F.ts - w(:)';                                     % FILT_E = 0 -> tanpa filter
pdot_raw = (F.ts - F.prev)/h;  F.prev = F.ts;
F.pdot = F.pdot + aD.*(pdot_raw - F.pdot);
lim = abs(F.out) >= 1 - 1e-6;                           % pendekatan _motors.limit
F.int(~lim) = min(max(F.int(~lim) + err(~lim)*h, -1), 1);
c0 = A.P;  alph = A.I;  lb = A.D;  epsv = A.IMAX + 1e-6;
sig = err + c0.*F.int;
rho = alph/1.4142 + lb;
I = [0.492558+0.16, 0.758506+0.3, 0.919455+0.3];
Dl = [0 0 0.8];  Dq = [0.4 1.19 0.482];
aa = F.pdot + c0.*err;
p = w(1); q = w(2); r = w(3);
cor = [(I(3)-I(2))*q*r, (I(1)-I(3))*p*r, (I(2)-I(1))*p*q];
ueq = I.*aa + cor + Dl.*w(:)' + Dq.*w(:)'.*abs(w(:)');
usw = rho.*sig./(abs(sig) + epsv);
o = min(max((ueq + usw)./A.MAX_T, -1), 1);
slew = 0.5*h*400;
o = min(max(o, F.out - slew), F.out + slew);
F.out = o;  F.err = err;
rpy_out = o;
end

function a = wrapToPi_(a)
a = mod(a + pi, 2*pi) - pi;
end
