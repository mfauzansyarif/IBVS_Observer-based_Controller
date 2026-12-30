#!/usr/bin/env python3
"""hitung_skala.py -- dari rekaman sesi A (rekam_uji.sh), hitung est_skala dan cek syarat lolos sebelum sesi B.

Pakai di SBC (setelah Ctrl+C rekaman):
  source /opt/ros/jazzy/setup.bash
  python3 ~/deploy-rov/hitung_skala.py ~/rosbag_smc_<...>_sesiA [heave_sign=-1] [heave_bias=20]
  Uji darat (disarm, hanya membuktikan rekaman terbaca): tambahkan --uji-darat

Yang dihitung:
  F_B (N nyata menurut model thruster estimator) dari /mavros/rc/out, dengan arah/tanda/channel dari
  estimator-config/rov_supri_kolam_udin.yaml dan gaya_thruster_maks 39,2 N linear (sama dengan config Zia).
  tau perintah (N perintah) dari /mavros/rc/override: ch5 surge, ch6 sway, ch3 heave (heave_sign, heave_bias).
  est_skala per sumbu = kemiringan regresi tau_perintah terhadap F_B (N perintah per N nyata).
Syarat lolos (semua harus LOLOS untuk menyalakan est_komp di sumbu itu):
  1. status estimator 'ok' >= 80 % selama ROV armed
  2. sumbu cukup tereksitasi (>= 200 sampel dengan |tau| > 0,7 N) dan R^2 >= 0,7
  3. est_skala positif dan dalam +-30 % dari prediksi mixer ArduSub frame UDIN (x 0,340; y 0,240; z 0,240)
     -> kalau negatif: arah/tanda thruster di config SALAH, jangan lanjut
  4. F_d tidak meniru gaya thruster: |korelasi(F_d, F_B)| < 0,5. Kalau lebih, kurva thruster (39,2 N linear) tidak cocok
     dan F_d hanya mengulang perintah; kompensasi akan melawan controller sendiri.
  5. F_d wajar: |rata-rata| < 15 N dan simpangan < 8 N (N nyata)
"""
import sys
import numpy as np

S2 = np.sqrt(0.5)
ARAH_FLU = np.array([[1, 0, 0], [1, 0, 0], [0, S2, S2], [0, -S2, S2], [0, -S2, S2], [0, S2, S2]], float)
TANDA = np.array([-1, 1, 1, -1, -1, 1], float)        # MOT_n_DIRECTION
CH = [0, 1, 2, 3, 4, 5]
FMAX, PWM0, PWMR = 39.2, 1500.0, 400.0
FRD = np.array([1.0, -1.0, -1.0])
PREDIKSI = np.array([400 / 15 / (2 * FMAX), 400 / 15 / (4 * S2 * FMAX), 400 / 15 / (4 * S2 * FMAX)])


def gaya_body(pwm6):
    """pwm6: (n,6) PWM thruster T1..T6 -> F_B body FRD (n,3), sama persis dengan cb_rc di ukf_gangguan_node.py."""
    pwm6 = np.asarray(pwm6, float)
    g = (pwm6 - PWM0) / PWMR * FMAX
    g = np.where(pwm6 > 0, g, 0.0)
    return (g @ (ARAH_FLU * TANDA[:, None])) * FRD


def tau_perintah(ovr, heave_sign=-1, heave_bias=20):
    """ovr: (n,>=6) kanal RC override [us] -> tau perintah body FRD (n,3), kebalikan compute_force_pwm."""
    ovr = np.asarray(ovr, float)
    return np.column_stack([(ovr[:, 4] - 1500) / 15.0, (ovr[:, 5] - 1500) / 15.0,
                            heave_sign * (ovr[:, 2] - 1500 - heave_bias) / 15.0])


def tahan(t_src, v_src, t_q):
    """zero-order hold: nilai v_src terakhir pada tiap waktu t_q (NaN sebelum sampel pertama)."""
    i = np.searchsorted(t_src, t_q, side='right') - 1
    out = np.full((len(t_q),) + np.asarray(v_src).shape[1:], np.nan)
    ok = i >= 0
    out[ok] = np.asarray(v_src)[i[ok]]
    return out


def analisis(t_out, pwm_out, t_ovr, ovr, t_fd, fd, t_st, st, t_arm, arm, heave_sign=-1, heave_bias=20, abaikan_arm=False):
    hasil = {}
    FB = gaya_body(np.asarray(pwm_out)[:, CH])
    T = tahan(np.asarray(t_ovr), np.asarray(ovr, float), np.asarray(t_out))
    ada = np.all(np.isfinite(T[:, :6]), axis=1) if len(T) else np.zeros(0, bool)
    A = tahan(np.asarray(t_arm), np.asarray(arm, float)[:, None], np.asarray(t_out))[:, 0] if len(t_arm) else np.ones(len(t_out))
    m = ada & ((A > 0.5) | abaikan_arm)
    if m.sum() < 50:
        print("[GAGAL] terlalu sedikit sampel armed dengan RC override + rc/out (cek SERVO_OUTPUT_RAW 50 Hz dan ibvs_smc jalan)")
        return None
    tau = tau_perintah(T[m], heave_sign, heave_bias); FBm = FB[m]; tm = np.asarray(t_out)[m]
    # status
    if len(t_st):
        S = tahan(np.asarray(t_st), np.array([1.0 if s == 'ok' else 0.0 for s in st])[:, None], tm)[:, 0]
        frac_ok = float(np.nanmean(np.nan_to_num(S, nan=0.0)))
    else:
        frac_ok = 0.0
    lolos_status = frac_ok >= 0.8
    print(f"1. status 'ok' selama armed: {100*frac_ok:.0f} %  -> {'LOLOS' if lolos_status else 'GAGAL'}")
    FD = tahan(np.asarray(t_fd), np.asarray(fd, float), tm) if len(t_fd) else np.full((len(tm), 3), np.nan)
    skala = np.zeros(3); lolos = np.zeros(3, bool)
    for k, nama in enumerate('xyz'):
        y, x = tau[:, k], FBm[:, k]
        ex = np.abs(y) > 0.7
        print(f"-- sumbu {nama}: sampel tereksitasi {int(ex.sum())}")
        if ex.sum() < 200:
            print(f"   2. GAGAL: kurang tereksitasi (sumbu ini tidak aktif di tahap yang direkam?). est_skala {nama} belum terukur.")
            continue
        X = np.column_stack([x, np.ones_like(x)])
        coef, *_ = np.linalg.lstsq(X, y, rcond=None)
        r2 = 1 - np.sum((y - X @ coef) ** 2) / max(np.sum((y - y.mean()) ** 2), 1e-12)
        s = coef[0]; rel = s / PREDIKSI[k] - 1
        ok2 = r2 >= 0.7; ok3 = s > 0 and abs(rel) <= 0.3
        print(f"   2. R^2 = {r2:.2f} -> {'LOLOS' if ok2 else 'GAGAL'}")
        print(f"   3. est_skala = {s:.3f} (prediksi {PREDIKSI[k]:.3f}, selisih {100*rel:+.0f} %) -> "
              f"{'LOLOS' if ok3 else ('GAGAL: TANDA TERBALIK, cek config thruster' if s <= 0 else 'GAGAL')}")
        f = FD[:, k]; okf = np.isfinite(f)
        if okf.sum() < 200:
            print("   4/5. GAGAL: F_d estimator tidak terekam"); continue
        r = np.corrcoef(f[okf], x[okf])[0, 1] if np.std(x[okf]) > 1e-6 and np.std(f[okf]) > 1e-6 else 0.0
        ok4 = abs(r) < 0.5
        mu, sd = float(np.mean(f[okf])), float(np.std(f[okf]))
        ok5 = abs(mu) < 15 and sd < 8
        print(f"   4. korelasi(F_d, F_B) = {r:+.2f} -> {'LOLOS' if ok4 else 'GAGAL: F_d meniru gaya thruster'}")
        print(f"   5. F_d rata-rata {mu:+.1f} N, simpangan {sd:.1f} N -> {'LOLOS' if ok5 else 'GAGAL'}")
        skala[k] = s; lolos[k] = lolos_status and ok2 and ok3 and ok4 and ok5
        hasil[nama] = dict(skala=s, r2=r2, r=r, mu=mu, sd=sd)
    print()
    if lolos.any():
        sk = np.where(lolos, skala, PREDIKSI)
        print(f"SESI B BOLEH untuk sumbu {''.join(n for n, l in zip('xyz', lolos) if l)} "
              f"(kompensasi hanya bekerja di sumbu yang aktif di tahap yang dijalankan; jalankan tahap yang sama dengan sesi A).")
        print(f"  bash ~/deploy-rov/jalankan_smc_rov.sh <tahap> {heave_sign} {heave_bias} -p est_komp:=true "
              f"-p est_skala:=\"[{sk[0]:.3f},{sk[1]:.3f},{sk[2]:.3f}]\" -p est_batas:=2.0")
        if not lolos.all():
            print("  (sumbu yang belum lolos diisi nilai prediksi hanya agar parameter valid; JANGAN aktifkan tahap yang memakai sumbu itu)")
    else:
        print("SESI B JANGAN dijalankan: belum ada sumbu yang lolos. Rekaman tetap berguna untuk analisis di laptop.")
    return hasil


def baca_bag(uri):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=uri, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    tipe = {t.name: t.type for t in r.get_all_topics_and_types()}
    perlu = ['/mavros/rc/out', '/mavros/rc/override', '/estimator/gaya_gangguan', '/estimator/status', '/mavros/state']
    for p in perlu:
        if p not in tipe:
            print(f"[PERINGATAN] topik {p} tidak ada di rekaman")
    cls = {p: get_message(tipe[p]) for p in perlu if p in tipe}
    d = {p: ([], []) for p in perlu}
    while r.has_next():
        topik, data, t = r.read_next()
        if topik not in cls:
            continue
        msg = deserialize_message(data, cls[topik]); ts = t * 1e-9
        if topik == '/mavros/rc/out':
            ch = list(msg.channels) + [0] * 8; d[topik][0].append(ts); d[topik][1].append(ch[:8])
        elif topik == '/mavros/rc/override':
            ch = list(msg.channels) + [65535] * 8
            ch = [c if 900 <= c <= 2100 else 1500 for c in ch[:8]]
            d[topik][0].append(ts); d[topik][1].append(ch)
        elif topik == '/estimator/gaya_gangguan':
            d[topik][0].append(ts); d[topik][1].append([msg.vector.x, msg.vector.y, msg.vector.z])
        elif topik == '/estimator/status':
            d[topik][0].append(ts); d[topik][1].append(msg.data)
        elif topik == '/mavros/state':
            d[topik][0].append(ts); d[topik][1].append(1.0 if msg.armed else 0.0)
    print("pesan terbaca: " + ", ".join(f"{p} {len(d[p][0])}" for p in perlu))
    g = lambda p, w: (np.array(d[p][0]), np.array(d[p][1]) if d[p][1] else np.zeros((0, w)))
    t_out, pwm = g('/mavros/rc/out', 8); t_ovr, ovr = g('/mavros/rc/override', 8)
    t_fd, fd = g('/estimator/gaya_gangguan', 3); t_arm, arm = g('/mavros/state', 1)
    t_st, st = np.array(d['/estimator/status'][0]), d['/estimator/status'][1]
    return t_out, pwm, t_ovr, ovr, t_fd, fd, t_st, st, t_arm, arm


if __name__ == '__main__':
    if len(sys.argv) < 2:
        print(__doc__); sys.exit(1)
    ab = '--uji-darat' in sys.argv          # uji darat saat disarm: pakai semua sampel, hanya untuk membuktikan pembacaan bag
    arg = [a for a in sys.argv[1:] if a != '--uji-darat']
    hs = int(arg[1]) if len(arg) > 1 else -1
    hb = int(arg[2]) if len(arg) > 2 else 20
    if ab:
        print("[UJI DARAT] sampel disarm ikut dipakai; angka skala TIDAK berarti (motor diam), yang diuji hanya pembacaan rekaman.")
    analisis(*baca_bag(arg[0]), heave_sign=hs, heave_bias=hb, abaikan_arm=ab)
