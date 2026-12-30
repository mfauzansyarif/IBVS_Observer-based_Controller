function [tau, C] = ibvs_kendali(ctrl, G, C, s_hat, nu, e_px, P, h)
%IBVS_KENDALI  Port baris-per-baris hukum kendali di control.py.
%   ctrl  : 1 = classic (compute_control_tau_classic, control_dls=True)
%           2 = SMC     (compute_control_tau_smc)
%           3 = STSMC   (compute_control_tau_stsmc)
%   G     : gain (P.CL / P.SMC / P.ST)
%   C     : state kontroler (z STSMC, arah jenuh)
%   s_hat : fitur [u1 v1 Z1 ... u4 v4 Z4]' (matrix_3d=True, matrix_delta=False)
%   nu    : kecepatan body NED [u v w p q r]'
%   e_px  : galat fitur [u-ud, v-vd, Z-Zdes] x 4
%   h     : selang waktu sejak panggilan sebelumnya [s]

L   = build_L(s_hat, P);
Tbc = transform_matrix(P.R_CB, P.t_CB);
Lb  = L*Tbc;
gam = compute_gamma(nu, P);
M   = P.Mc;

switch ctrl
    case 1  % ---------------- classic -----------------
        alpha = Lb / M;
        Ldot  = build_Ldot(s_hat, Lb*nu, P);
        e_dot = Lb*nu;
        l_dot = Ldot*Tbc*nu;
        gams  = alpha*gam;
        A = alpha'*alpha + P.mu^2*eye(6);
        tau_P = -G.Kp*(A\(alpha'*e_px));
        tau_D = -G.Kd*(A\(alpha'*e_dot));
        tau_L = -(A\(alpha'*l_dot));
        tau_G =  (A\(alpha'*gams));
        tau = tau_P + tau_D + tau_L + tau_G;
        [tau, C] = finish(tau, e_px, C, P);

    case 2  % ---------------- SMC -----------------
        eps_ = (Lb'*Lb + P.mu^2*eye(6)) \ (Lb'*e_px);
        sig  = nu + G.C(:).*eps_;
        u_eq = gam - diag(M).*G.C(:).*nu;
        u_sw = -G.rho(:).*sig./(abs(sig) + G.phi(:));
        tau  = u_eq + u_sw;
        [tau, C] = finish(tau, e_px, C, P);
        C.sig = sig;  C.eps = eps_;

    case 3  % ---------------- STSMC (GSTA) -----------------
        eps_ = (Lb'*Lb + P.mu^2*eye(6)) \ (Lb'*e_px);
        sig  = nu + G.C(:).*eps_;
        sq   = sqrt(abs(sig)).*sign(sig);
        k3   = G.k3(:);
        u_eq = gam - diag(M).*G.C(:).*nu;
        tau  = u_eq - G.k1(:).*(sq + k3.*sig) + C.z;
        [tau, C, in_db] = finish(tau, e_px, C, P);
        dz = -G.k2(:).*(sign(sig) + 3*k3.*sq + 2*k3.^2.*sig)*h;
        dz(sign(dz) == C.sat_dir) = 0;           % anti-windup (a)
        if in_db, dz(:) = 0; end                 % beku di deadband
        C.z = min(max(C.z + dz, -G.zmax(:)), G.zmax(:));   % anti-windup (b)
        C.sig = sig;  C.eps = eps_;
end
end

%% =====================================================================
function [tau, C, in_db] = finish(tau, e_px, C, P)
in_db = max(abs(e_px)) < P.dead_band;
if in_db, tau(:) = 0; end
t0 = tau;
f = norm(tau(1:3));  if f > P.MAX_FORCE, tau(1:3) = tau(1:3)*P.MAX_FORCE/f; end
mm = norm(tau(4:6)); if mm > P.MAX_MOMEN, tau(4:6) = tau(4:6)*P.MAX_MOMEN/mm; end
sat = abs(tau) < abs(t0) - 1e-9;
C.sat_dir = sat.*sign(t0);
end

%% =====================================================================
function T = transform_matrix(R, p)
% sama dengan IBVS_Geometry.transform_matrix (parameter.py)
S = [0 -p(3) p(2); p(3) 0 -p(1); -p(2) p(1) 0];
T = [R, -R*S; zeros(3), R];
end

function g = compute_gamma(nu, P)
m = P.Mc(1,1); Ixx = P.Mc(4,4); Iyy = P.Mc(5,5); Izz = P.Mc(6,6);
u=nu(1); v=nu(2); w=nu(3); p=nu(4); q=nu(5); r=nu(6);
Cm = [0 0 0      0     m*w   -m*v;
      0 0 0    -m*w    0      m*u;
      0 0 0     m*v   -m*u    0;
      0    m*w  -m*v   0      Izz*r -Iyy*q;
     -m*w  0     m*u  -Izz*r  0      Ixx*p;
      m*v -m*u   0     Iyy*q -Ixx*p  0];
g = Cm*nu + P.Dlin*nu + P.Dquad*(abs(nu).*nu);
end

function L = build_L(s, P)
L = zeros(12,6);
for i = 1:4
    u = s(3*i-2); v = s(3*i-1); Z = s(3*i);
    x = (u-P.CX)/P.FX;  y = (v-P.CY)/P.FY;
    L(3*i-2:3*i,:) = [-P.FX/Z, 0, (u-P.CX)/Z, (u-P.CX)*y, -(P.FX+P.FX*x^2), P.FX*y;
                      0, -P.FY/Z, (v-P.CY)/Z, P.FY+P.FY*y^2, -(v-P.CY)*x, -P.FY*x;
                      0, 0, -1/Z, -y, x, 0];
end
end

function Ld = build_Ldot(s, fdot, P)
Ld = zeros(12,6);
for i = 1:4
    u = s(3*i-2); v = s(3*i-1); Z = s(3*i);
    ud = fdot(3*i-2); vd = fdot(3*i-1); Zd = fdot(3*i);
    Z2 = Z*Z;
    x = (u-P.CX)/P.FX;  y = (v-P.CY)/P.FY;  xd = ud/P.FX;  yd = vd/P.FY;
    FX = P.FX; FY = P.FY;
    Ld(3*i-2:3*i,:) = [FX*(Zd/Z2), 0, FX*(xd/Z - x*Zd/Z2), FX*(xd*y + x*yd), FX*(-2*x*xd), FX*yd;
                       0, FY*(Zd/Z2), FY*(yd/Z - y*Zd/Z2), FY*(2*y*yd), FY*-(xd*y + x*yd), FY*-xd;
                       0, 0, Zd/Z2, -yd, xd, 0];
end
end
