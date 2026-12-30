import numpy as np
from .parameter import *

class IBVS_Controller:
    def __init__(self, shared, N=4, matrix_3d=True, use_dls=False, matrix_delta=False,):
        self.matrix_3d = matrix_3d
        self.matrix_delta = matrix_delta
        self.control_dls = use_dls
        self.N = N
        self.shared = shared

        self.geometry = IBVS_Geometry(N=self.N, matrix_3d=self.matrix_3d,)

        self.Minv = np.linalg.inv(M)

                # Camera PID Sway - Heave - Surge - Pitch - Yaw - Roll

                  # Tau PID Surge - Sway - Heave - Roll - Pitch - Yaw
        self.Kp = np.diag([0.6, 0.6, 0.6, 20.0, 20.0, 20.0]) 
        self.Kd = np.diag([0.06, 0.06, 0.06, 2.0, 2.0, 2.0]) # --> 10% from Kp
        self.Ki = np.diag([0.1, 0.1, 0.1, 0.1, 0.1, 0.1])

        self.kz = 0.5
        self.kw = 0.5

        self.L_prev = None
        self.L_hat = None
        self.L_dot = None
        self.e_integral = None

        # ---------------- SMC / STSMC (tambahan) ----------------
        # Urutan DOF: Surge - Sway - Heave - Roll - Pitch - Yaw (body NED)
        # sigma = nu_B + C * eps,   eps = (L_b^T L_b + mu^2 I)^-1 L_b^T e_pixel
        # eps ~ galat pose (m, rad) yang dilihat kamera, nu_B dari UKF.
        # Bentuk hukum kendali sama dengan MATLAB v4 (supri_sim_4.m).
        # Gain translasi dari tuning MATLAB/Octave (short-report/matlab-ibvs, riak <= 8 N)
        self.smc_C   = np.array([0.5, 0.5, 0.5, 1.0, 1.0, 1.0])
        self.smc_rho = np.array([10.0, 10.0, 10.0, 1.5, 1.5, 1.5])   # [N, N.m]
        self.smc_phi = np.array([0.2, 0.2, 0.2, 0.2, 0.2, 0.2])      # lapisan batas [m/s, rad/s]

        self.st_C    = np.array([1.0, 1.0, 1.0, 1.0, 1.0, 1.0])
        self.st_k1   = np.array([3.0, 3.0, 3.0, 0.6, 0.6, 0.6])
        self.st_k2   = np.array([2.0, 2.0, 2.0, 0.2, 0.2, 0.2])
        self.st_k3   = np.array([0.0, 0.0, 0.0, 4.0, 4.0, 4.0])       # 0 -> STSMC standar
        self.st_zmax = np.array([MAX_FORCE, MAX_FORCE, MAX_FORCE, MAX_MOMEN, MAX_MOMEN, MAX_MOMEN])

        self.z_rata = True     # Z keempat pojok dirata-rata (perbaikan ROV 25 Des), parameter ROS z_rata
        self.st_z = np.zeros(6)
        self.sat_dir = np.zeros(6)
        self.last_ctrl_time = None
        self.last_sigma = np.zeros(6)
        self.last_eps = np.zeros(6)

        # --- masukan dari estimator Zia (diisi node tiap langkah; None = mati, perilaku sama persis dengan 25 Des) ---
        self.komp_Fd = None      # (3,) gaya gangguan F_d body FRD dalam satuan "N perintah" (sudah diskala+dibatasi)
        self.v_luar = None       # (3,) kecepatan linear body FRD [m/s] pengganti nu_B_hat[:3]
        self.model_luar = None   # dict(M, DL, DQ) (3,) nominal translasi untuk u_eq, satuan "N perintah"
        self.last_komp = np.zeros(3)
        self._aktif = np.ones(6, dtype=bool)
        self._Mdiag = None

    # =========================================================
    @property
    def feature_dim(self):
        return 3 * self.N if self.matrix_3d else 2 * self.N

    # =========================================================
    def reset(self):
        self.L_prev = None
        self.L_hat = None
        self.L_dot = None
        self.e_integral = None
        self.st_z = np.zeros(6)
        self.sat_dir = np.zeros(6)
        self.last_ctrl_time = None
       
    # =========================================================
    def update_L_hat(self, feature_hat, last_distance=None, tag_lost=False):
        if last_distance is None:
            self.L_hat = None
            return
        
        if tag_lost and self.L_hat is not None:
            return self.L_hat
        
        feature_hat = np.asarray(feature_hat, dtype=float).flatten()

        if self.matrix_3d and self.matrix_delta:
            self.L_hat = self.geometry.build_interaction_matrix_delta(feature_hat)

        elif self.matrix_3d and not self.matrix_delta:
            self.L_hat = self.geometry.build_interaction_matrix(feature_hat)

        elif not self.matrix_3d and self.matrix_delta:
            self.L_hat = self.geometry.build_interaction_matrix_delta(feature_hat, last_distance)

        elif not self.matrix_3d and not self.matrix_delta:
            self.L_hat = self.geometry.build_interaction_matrix(feature_hat, last_distance)

        return self.L_hat
       
    # =========================================================
    def compute_Ldot(self, dt):
        if self.L_hat is None:
            self.L_dot = None
            return None

        if dt <= 1e-6:
            self.L_dot = np.zeros_like(self.L_hat)
            return self.L_dot

        if self.L_prev is None:
            self.L_prev = self.L_hat.copy()
            self.L_dot = np.zeros_like(self.L_hat)
            return self.L_dot

        self.L_dot = (self.L_hat - self.L_prev) / dt
        self.L_prev = self.L_hat.copy()
        return self.L_dot

    # =========================================================
    def compute_Ldot_analytical(self, feature_hat, nu_B_hat, last_distance=None,):
        if self.L_hat is None or nu_B_hat is None:
            self.L_dot = None
            return None

        if last_distance is None:
            self.L_dot = None
            return None

        feature_hat = np.asarray(feature_hat, dtype=float).flatten()
        nu_B_hat = np.asarray(nu_B_hat, dtype=float).reshape(6)
        camera_nu = self.geometry.T_bc_0 @ nu_B_hat.reshape(6, 1)
        feature_dot = self.L_hat @ camera_nu

        Ldot_rows = []

        if self.matrix_3d and self.matrix_delta:
            for i in range(self.N):
                idx = 3 * i
                x, y, delta = feature_hat[idx:idx + 3]
                x_dot = feature_dot[idx, 0]
                y_dot = feature_dot[idx + 1, 0]
                delta_dot = feature_dot[idx + 2, 0]
                Ldot_rows.append(self.geometry.interaction_matrix_delta_3d_dot_pixel(x, y, delta, x_dot, y_dot, delta_dot))

        elif self.matrix_3d and not self.matrix_delta:
            for i in range(self.N):
                idx = 3 * i
                x, y, Z = feature_hat[idx:idx + 3]
                x_dot = feature_dot[idx, 0]
                y_dot = feature_dot[idx + 1, 0]
                Z_dot = feature_dot[idx + 2, 0]
                Ldot_rows.append(self.geometry.interaction_matrix_3d_dot_pixel(x, y, Z, x_dot, y_dot, Z_dot))

        elif not self.matrix_3d and self.matrix_delta:
            last_distance = np.asarray(last_distance, dtype=float).reshape(self.N)
            for i in range(self.N):
                idx = 2 * i
                x, y = feature_hat[idx:idx + 2]
                delta = last_distance[i]
                x_dot = feature_dot[idx, 0]
                y_dot = feature_dot[idx + 1, 0]

                L3 = self.geometry.interaction_matrix_delta_3d(x, y, delta)
                delta_dot = float(L3[2, :] @ camera_nu.flatten())

                Ldot_rows.append(self.geometry.interaction_matrix_delta_2d_dot_pixel(x, y, delta, x_dot, y_dot, delta_dot))

        elif not self.matrix_3d and not self.matrix_delta:
            last_distance = np.asarray(last_distance, dtype=float).reshape(self.N)
            for i in range(self.N):
                idx = 2 * i
                x, y = feature_hat[idx:idx + 2]
                Z = last_distance[i]
                x_dot = feature_dot[idx, 0]
                y_dot = feature_dot[idx + 1, 0]

                L3 = self.geometry.interaction_matrix_3d(x, y, Z)
                Z_dot = float(L3[2, :] @ camera_nu.flatten())

                Ldot_rows.append(self.geometry.interaction_matrix_2d_dot_pixel(x, y, Z, x_dot, y_dot, Z_dot))

        self.L_dot = np.vstack(Ldot_rows)
        return self.L_dot
    
    # =========================================================
    def compute_control_tau(self, feature_hat, last_distance, nu_B_hat, distance, e_norm, e_pixel, dt, tag_lost=False,):
        _ = distance
        nu_B_hat = np.asarray(nu_B_hat, dtype=float).reshape(6, 1)
        e_norm = np.asarray(e_norm, dtype=float).reshape(-1, 1)
        e_pixel = np.asarray(e_pixel, dtype=float).reshape(-1, 1)

        L = self.update_L_hat(feature_hat, last_distance, tag_lost)
        L_dot = self.compute_Ldot(dt)

        if self.L_hat is None or self.L_dot is None or nu_B_hat is None:
            return np.zeros(6)

        alpha = self.geometry.compute_alpha(self.L_hat)
        gamma = self.geometry.compute_gamma(nu_B_hat)
        nu_C_hat = self.geometry.T_bc_0 @ nu_B_hat
        e_dot_hat = L @ nu_C_hat
        l_dot = self.L_dot @ nu_B_hat
        gams = alpha @ gamma

        if self.control_dls:
            A = L.T @ L + mu**2 * np.eye(6)
            L_pinv = np.linalg.solve(A, L.T)
            v_P = - self.Kp @ L_pinv @ e_pixel
            v_D = - self.Kd @ L_pinv @ e_dot_hat
            v_dt = - L_pinv @ L_dot @ nu_C_hat
        else:
            A = np.linalg.pinv(alpha)
            tau_P = -self.Kp @ A @ e_norm
            tau_D = -self.Kd @ A @ e_dot_hat
            tau_L = -A @ l_dot
            tau_gamma = A @ alpha @ gamma

        Vc = v_P + v_D + v_dt

        return Vc.reshape(6)

    # =========================================================
    def compute_control_tau_classic(self, feature_hat, last_distance, nu_B_hat, distance, e_norm, e_pixel, dt, tag_lost=False,):
        _ = distance
        nu_B_hat = np.asarray(nu_B_hat, dtype=float).reshape(6, 1)
        e_norm = np.asarray(e_norm, dtype=float).reshape(-1, 1)
        e_pixel = np.asarray(e_pixel, dtype=float).reshape(-1, 1)

        self.update_L_hat(feature_hat, last_distance, tag_lost)
        self.compute_Ldot_analytical(feature_hat, nu_B_hat, last_distance)

        if self.L_hat is None or self.L_dot is None or nu_B_hat is None:
            return np.zeros(6)

        alpha = self.geometry.compute_alpha(self.L_hat)
        gamma = self.geometry.compute_gamma(nu_B_hat)
        e_dot_hat = self.L_hat @ self.geometry.T_bc_0 @ nu_B_hat
        l_dot = self.L_dot @ self.geometry.T_bc_0 @ nu_B_hat
        gams = alpha @ gamma

        if self.control_dls:
            A = alpha.T @ alpha + mu**2 * np.eye(6)
            tau_P = - self.Kp @ np.linalg.solve(A, alpha.T @ e_pixel).reshape(6)
            tau_D = - self.Kd @ np.linalg.solve(A, alpha.T @ e_dot_hat).reshape(6)
            tau_L = - np.linalg.solve(A, alpha.T @ l_dot).reshape(6)
            tau_G = np.linalg.solve(A, alpha.T @ gams).reshape(6)
        else:
            A_pinv = np.linalg.pinv(alpha)
            tau_P = (- self.Kp @ A_pinv @ e_pixel).reshape(6)
            tau_D = (- self.Kd @ A_pinv @ e_dot_hat).reshape(6)
            tau_L = (- A_pinv @ l_dot).reshape(6)
            tau_G = (A_pinv @ gams).reshape(6)

        tau = tau_P + tau_D + tau_L + tau_G

        if np.max(np.abs(e_pixel)) < dead_band:
            tau[:] = 0

        self.limit_force(tau)

        return tau.reshape(6), tau_P, tau_D, tau_L, tau_G

    # =========================================================
    #  SMC & STSMC (tambahan untuk perbandingan dengan compute_control_tau_classic)
    # =========================================================
    def _smc_common(self, feature_hat, last_distance, nu_B_hat, e_pixel, tag_lost, aktif=None):
        """Bagian yang sama untuk SMC dan STSMC: galat pose eps, nu, gamma.

        Perbaikan ROV (25 Des 2026):
        1. z_rata: Z stereo tiap pojok di ROV asli berselisih 4-10 cm. Selisih itu terbaca sebagai yaw/pitch dan
           menelan galat samping (uji kering: tag geser 34 cm, sway tetap 1503/1502). Dengan z_rata = True,
           Z keempat pojok (di fitur untuk L dan di galat) diganti rata-ratanya, yaitu tag dianggap sejajar kamera.
        2. aktif: DOF yang C dan gain-nya 0 (dimatikan, mis. rotasi di tahap 1-4) tidak ikut diselesaikan di DLS,
           jadi galat piksel harus dijelaskan oleh translasi saja dan tidak "dibuang" ke rotasi yang tidak dikendalikan.
        """
        nu = np.asarray(nu_B_hat, dtype=float).reshape(6)
        if self.v_luar is not None:
            nu = nu.copy()
            nu[:3] = np.asarray(self.v_luar, dtype=float).reshape(3)
        e_pixel = np.asarray(e_pixel, dtype=float).reshape(-1).copy()
        fh = np.asarray(feature_hat, dtype=float).reshape(-1).copy()

        if getattr(self, 'z_rata', True) and self.matrix_3d and not self.matrix_delta:
            fh[2::3] = np.mean(fh[2::3])
            e_pixel[2::3] = np.mean(e_pixel[2::3])
            if last_distance is not None:
                last_distance = np.full_like(np.asarray(last_distance, dtype=float), np.mean(fh[2::3]))
        e_pixel = e_pixel.reshape(-1, 1)

        self.update_L_hat(fh, last_distance, tag_lost)
        if self.L_hat is None:
            return None

        L_b = self.L_hat @ self.geometry.T_bc_0               # e_dot = L_b nu_B
        idx = np.arange(6) if aktif is None else np.flatnonzero(aktif)
        if idx.size == 0:
            idx = np.arange(6)
        Lb_a = L_b[:, idx]
        A = Lb_a.T @ Lb_a + mu**2 * np.eye(idx.size)
        eps = np.zeros(6)
        eps[idx] = np.linalg.solve(A, Lb_a.T @ e_pixel).reshape(-1)   # galat pose [m, rad]
        gamma = self.geometry.compute_gamma(nu.reshape(6, 1)) # C(nu)nu + D(nu)nu
        self._aktif = np.zeros(6, dtype=bool)
        self._aktif[idx] = True
        self._Mdiag = np.diag(M)
        if self.model_luar is not None:
            # nominal translasi estimator Zia: M a + w x (M v) + DL v + DQ |v| v  (sama dengan h_fos di ukf_gangguan.py)
            Mz, DLz, DQz = (np.asarray(self.model_luar[k], dtype=float).reshape(3) for k in ('M', 'DL', 'DQ'))
            gamma = np.asarray(gamma, dtype=float).reshape(-1).copy()
            gamma[:3] = np.cross(nu[3:], Mz * nu[:3]) + DLz * nu[:3] + DQz * np.abs(nu[:3]) * nu[:3]
            self._Mdiag = self._Mdiag.copy()
            self._Mdiag[:3] = Mz
        return nu, eps, gamma, e_pixel

    def _ctrl_dt(self, now):
        if now is None or self.last_ctrl_time is None:
            dt = 0.01
        else:
            dt = float(np.clip(now - self.last_ctrl_time, 1e-4, 0.1))
        self.last_ctrl_time = now
        return dt

    def _finish(self, tau, e_pixel):
        """Deadband dan pembatas gaya sama dengan versi classic (aturan sama)."""
        in_deadband = np.max(np.abs(e_pixel)) < dead_band
        if in_deadband:
            tau[:] = 0
        if self.komp_Fd is not None:
            # tau_total = tau_kendali - F_d (README Zia), hanya pada DOF translasi yang aktif di tahap ini
            komp = np.where(self._aktif[:3], np.asarray(self.komp_Fd, dtype=float).reshape(3), 0.0)
            tau[:3] = tau[:3] - komp
            self.last_komp = komp
        tau_before = tau.copy()
        self.limit_force(tau)
        # arah komponen yang jenuh (untuk anti-windup STSMC)
        sat = np.abs(tau) < np.abs(tau_before) - 1e-9
        self.sat_dir = np.where(sat, np.sign(tau_before), 0.0)
        return tau, in_deadband

    # ---------------------------------------------------------
    def compute_control_tau_smc(self, feature_hat, last_distance, nu_B_hat, distance, e_norm, e_pixel, dt, tag_lost=False, now=None):
        """SMC klasik dengan lapisan batas.
        sigma = nu + C*eps
        tau   = gamma - M*C*nu - rho * sigma/(|sigma| + phi)
        """
        _ = (distance, e_norm, dt)
        aktif = (np.asarray(self.smc_C) != 0) | (np.asarray(self.smc_rho) != 0)
        out = self._smc_common(feature_hat, last_distance, nu_B_hat, e_pixel, tag_lost, aktif)
        if out is None:
            return np.zeros(6), np.zeros(6), np.zeros(6)
        nu, eps, gamma, e_pixel = out
        self._ctrl_dt(now)

        sigma = nu + self.smc_C * eps
        u_eq = gamma - self._Mdiag * self.smc_C * nu
        u_sw = - self.smc_rho * sigma / (np.abs(sigma) + self.smc_phi)
        tau = u_eq + u_sw

        tau, _ = self._finish(tau, e_pixel)
        self.last_sigma, self.last_eps = sigma, eps
        return tau.reshape(6), u_eq, u_sw

    # ---------------------------------------------------------
    def compute_control_tau_stsmc(self, feature_hat, last_distance, nu_B_hat, distance, e_norm, e_pixel, dt, tag_lost=False, now=None):
        """Super-twisting (generalized, Moreno & Osorio 2012), sama dengan MATLAB v4.
        sigma = nu + C*eps
        tau   = gamma - M*C*nu - k1*(|sigma|^0.5 sign(sigma) + k3*sigma) + z
        z_dot = -k2*(sign(sigma) + 3*k3*|sigma|^0.5 sign(sigma) + 2*k3^2*sigma)
        Anti-windup: z dibekukan saat gaya jenuh searah, dan |z| <= zmax.
        k3 = 0 -> STSMC standar.
        """
        _ = (distance, e_norm, dt)
        aktif = (np.asarray(self.st_C) != 0) | (np.asarray(self.st_k1) != 0) | (np.asarray(self.st_k2) != 0)
        out = self._smc_common(feature_hat, last_distance, nu_B_hat, e_pixel, tag_lost, aktif)
        if out is None:
            return np.zeros(6), np.zeros(6), np.zeros(6)
        nu, eps, gamma, e_pixel = out
        h = self._ctrl_dt(now)

        sigma = nu + self.st_C * eps
        sq = np.sqrt(np.abs(sigma)) * np.sign(sigma)
        k3 = self.st_k3

        u_eq = gamma - self._Mdiag * self.st_C * nu
        u_st = - self.st_k1 * (sq + k3 * sigma) + self.st_z
        tau = u_eq + u_st

        tau, in_deadband = self._finish(tau, e_pixel)

        dz = - self.st_k2 * (np.sign(sigma) + 3.0 * k3 * sq + 2.0 * k3**2 * sigma) * h
        dz[np.sign(dz) == self.sat_dir] = 0.0          # anti-windup (a)
        if in_deadband:
            dz[:] = 0.0                                # dibekukan di deadband
        self.st_z = np.clip(self.st_z + dz, -self.st_zmax, self.st_zmax)   # anti-windup (b)

        self.last_sigma, self.last_eps = sigma, eps
        return tau.reshape(6), u_eq, u_st

    # ---------------------------------------------------------
    def compute_control(self, mode, feature_hat, last_distance, nu_B_hat, distance, e_norm, e_pixel, dt, tag_lost=False, now=None):
        """Pemilih kendali: 'classic' (PID/PD sekarang), 'smc', 'stsmc'. Selalu kembalikan tau (6)."""
        if mode == 'smc':
            return self.compute_control_tau_smc(feature_hat, last_distance, nu_B_hat, distance, e_norm, e_pixel, dt, tag_lost, now)[0]
        if mode == 'stsmc':
            return self.compute_control_tau_stsmc(feature_hat, last_distance, nu_B_hat, distance, e_norm, e_pixel, dt, tag_lost, now)[0]
        out = self.compute_control_tau_classic(feature_hat, last_distance, nu_B_hat, distance, e_norm, e_pixel, dt, tag_lost)
        return out[0] if isinstance(out, tuple) else out

    # =========================================================
    def compute_control_tau_L_analytical(self, feature_hat, last_distance, nu_B_hat, distance, e_norm, e_pixel, dt, tag_lost=False,):
        _ = distance
        nu_B_hat = np.asarray(nu_B_hat, dtype=float).reshape(6, 1)
        e_norm = np.asarray(e_norm, dtype=float).reshape(-1, 1)
        e_pixel = np.asarray(e_pixel, dtype=float).reshape(-1, 1)

        self.update_L_hat(feature_hat, last_distance, tag_lost)
        self.compute_Ldot_analytical(feature_hat, nu_B_hat, last_distance)

        if self.L_hat is None or self.L_dot is None:
            return np.zeros(6)

        alpha = self.geometry.compute_alpha(self.L_hat)
        gamma = self.geometry.compute_gamma(nu_B_hat)

        A = alpha.T @ alpha + mu**2 * np.eye(6)

        e_dot_hat = self.L_hat @ self.geometry.T_bc_0 @ nu_B_hat
        l_dot = self.L_dot @ self.geometry.T_bc_0 @ nu_B_hat
        gams = alpha @ gamma

        tau_P = - self.Kp @ np.linalg.solve(A, alpha.T @ e_pixel).reshape(6)
        tau_D = - self.Kd @ np.linalg.solve(A, alpha.T @ e_dot_hat).reshape(6)
        tau_L = - np.linalg.solve(A, alpha.T @ l_dot).reshape(6)
        tau_gamma = np.linalg.solve(A, alpha.T @ gams).reshape(6)

        tau = tau_P + tau_D + tau_L + tau_gamma

        if np.max(np.abs(e_pixel)) < dead_band:
            tau[:] = 0

        self.limit_force(tau)

        return tau.reshape(6)
    
    # =========================================================
    def compute_control_ibvs1(self, L, distance, e_norm, e_pixel, dt):
        _ = distance
        L = np.asarray(L, dtype=float)
        e_norm = np.asarray(e_norm, dtype=float).reshape(-1, 1)
        e_pixel = np.asarray(e_pixel, dtype=float).reshape(-1, 1)

        A = L.T @ L + mu**2 * np.eye(6)

        if self.e_integral is None:
            self.e_integral = np.zeros_like(e_pixel)

        self.e_integral += e_norm * dt

        vp = np.linalg.solve(A, L.T @ e_pixel).flatten()
        vi = np.linalg.solve(A, L.T @ self.e_integral).flatten()
        Vc = -lambda_gain * (self.Kp @ vp + self.Ki @ vi)

        if np.max(np.abs(e_pixel)) < dead_band:
            Vc[:] = 0

        self.limit_velocity(Vc)

        return Vc.reshape(6)

    # =========================================================
    def compute_control_tau__xy(self, feature_hat, last_distance, nu_B_hat, distance, 
                                e_norm, e_pixel, dt, tag_lost=False,):
        
        nu_B_hat = np.asarray(nu_B_hat, dtype=float).reshape(6, 1)
        e_norm = np.asarray(e_norm, dtype=float).reshape(-1, 1)
        e_pixel = np.asarray(e_pixel, dtype=float).reshape(-1, 1)

        self.update_L_hat(feature_hat, last_distance, tag_lost)

        alpha = self.geometry.compute_alpha(self.L_hat)
        idx_xy = [0, 1, 3, 4]
        idx_z  = [2, 5]
        
        alpha_xy = alpha[:, idx_xy]
        alpha_z  = alpha[:, idx_z]

        A = alpha.T @ alpha + mu**2 * np.eye(6)
        
        # CORRECT MATRIX SLICING (Square Matrices)
        A_xy = A[np.ix_(idx_xy, idx_xy)] # 4x4 matrix
        A_z  = A[np.ix_(idx_z, idx_z)]   # 2x2 matrix

        gamma = self.geometry.compute_gamma(nu_B_hat)
        e_dot_hat = self.L_hat @ self.geometry.T_bc_0 @ nu_B_hat
        l_dot = self.L_dot @ self.geometry.T_bc_0 @ nu_B_hat
        
        # Extract corresponding rows from the vectors
        l_dot_xy = l_dot[idx_xy] # Assuming l_dot is 6x1
        l_dot_z  = l_dot[idx_z]

        gams = alpha @ gamma
        gams_xy = gams[idx_xy]
        gams_z  = gams[idx_z]

        # Solve the decoupled systems
        tau_xy = -self.Kp_xy @ np.linalg.solve(A_xy, alpha_xy.T @ e_norm).reshape(4) \
                 -self.Kd_xy @ np.linalg.solve(A_xy, alpha_xy.T @ e_dot_hat).reshape(4) \
                 -np.linalg.solve(A_xy, alpha_xy.T @ l_dot_xy).reshape(4) \
                 +np.linalg.solve(A_xy, alpha_xy.T @ gams_xy).reshape(4)

        tau_z  = -self.Kp_z @ np.linalg.solve(A_z, alpha_z.T @ e_norm).reshape(2) \
                 -self.Kd_z @ np.linalg.solve(A_z, alpha_z.T @ e_dot_hat).reshape(2) \
                 -np.linalg.solve(A_z, alpha_z.T @ l_dot_z).reshape(2) \
                 +np.linalg.solve(A_z, alpha_z.T @ gams_z).reshape(2)

        # Recombine into the full 6-DOF tau vector
        tau = np.zeros(6)
        tau[idx_xy] = tau_xy
        tau[idx_z]  = tau_z

        self.limit_force(tau)

        return tau.reshape(6)

    # =========================================================
    def compute_control_ibvs3(self, L, distance, e_norm, pixel_norm):
        _ = distance

    # =========================================================
    def compute_control_ibvs4(self, L, distance, e_norm, pixel_norm):
        _ = distance

    # =========================================================
    def limit_velocity(self, Vc):
        Vc = np.asarray(Vc)
        vnorm = np.linalg.norm(Vc[:3])
        if vnorm > MAX_LIN_VEL:
            Vc[:3] *= MAX_LIN_VEL / vnorm

        wnorm = np.linalg.norm(Vc[3:])
        if wnorm > MAX_ANG_VEL:
            Vc[3:] *= MAX_ANG_VEL / wnorm

    # =========================================================
    def limit_force(self, tau):
        force = np.linalg.norm(tau[:3])
        if force > MAX_FORCE:
            tau[:3] *= MAX_FORCE / force

        moment = np.linalg.norm(tau[3:])
        if moment > MAX_MOMEN:
            tau[3:] *= MAX_MOMEN / moment

    # =========================================================
    def force_to_pwm(self, F, bias=0):
        return int(np.clip(1500 + F * getattr(self, 'pwm_per_N', 15.0) + bias, 1100, 1900))

    # =========================================================
    def compute_force_pwm(self, tau, heave_bias=20):
        tau = np.asarray(tau, dtype=float).reshape(6)
        pwm = [1500] * 18
        sk = getattr(self, 'skala_translasi', None)   # 28 Des kolam: pengali gaya translasi sebelum PWM (default 1)
        if sk is not None:
            tau = tau.copy(); tau[:3] = tau[:3] * sk
        pwm[4] = self.force_to_pwm(tau[0])
        pwm[5] = self.force_to_pwm(tau[1])
        pwm[2] = self.force_to_pwm(tau[2], heave_bias)
        pwm[1] = self.force_to_pwm(tau[3])
        pwm[0] = self.force_to_pwm(tau[4])
        pwm[3] = self.force_to_pwm(tau[5])
        return pwm

    # =========================================================
    def compute_vel_pwm(self, Vb, Wb, heave_bias=0):
        Vb = np.asarray(Vb, dtype=float).reshape(3)
        Wb = np.asarray(Wb, dtype=float).reshape(3)

        pwm = [1500] * 18
        pwm[4] = int(np.clip(1500 + 400 * Vb[0], 1100, 1900))
        pwm[5] = int(np.clip(1500 + 400 * Vb[1], 1100, 1900))
        pwm[2] = int(np.clip(1500 + 400 * Vb[2] + heave_bias, 1100, 1900))
        pwm[1] = int(np.clip(1500 + 400 * Wb[0], 1100, 1900))
        pwm[0] = int(np.clip(1500 + 400 * Wb[1], 1100, 1900))
        pwm[3] = int(np.clip(1500 + 400 * Wb[2], 1100, 1900))
        return pwm
