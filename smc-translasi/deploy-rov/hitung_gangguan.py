#!/usr/bin/env python3
"""hitung_gangguan.py -- metrik uji gangguan dari rekaman rekam_uji.sh dengan penanda tandai.sh.

Pakai di SBC:  python3 ~/deploy-rov/hitung_gangguan.py ~/rosbag_smc_<...>_gangguan
Penanda: pasang_<nama> ... lepas_<nama> (beban tetap / tarikan), atau dorong_<nama> (dorongan sesaat).
Galat = eps dari /ibvs/smc/sigma_eps_z (galat pose yang dipakai controller, m; sumbu x maju, y kanan, z bawah).
Di mode posisi (pos_mode) eps translasi ini sudah berisi galat posisi estimator, jadi skrip yang sama berlaku.
Pengaturan controller (gain, mode) dicetak dari /rosout, baterai dari /mavros/battery.
Per kejadian dicetak: acuan (rata-rata 10 s sebelum), galat maks, galat tunak (rata-rata 10 s terakhir sebelum lepas),
waktu pulih (setelah lepas/dorong sampai |galat - acuan| < pita dan tetap), dan perubahan F_d estimator Zia
(rata-rata 10 s terakhir sebelum lepas dikurangi acuan; N nyata, frame FRD; beban di bawah ROV -> F_d z positif).
"""
import sys
import numpy as np

PITA = np.array([0.15, 0.04, 0.04])   # surge punya deadband piksel ±12 cm di 1,5 m, jadi pitanya lebih lebar


def metrik(t_e, eps, t_f, fd, penanda, pita=PITA):
    t_e = np.asarray(t_e); eps = np.asarray(eps); t_f = np.asarray(t_f); fd = np.asarray(fd) if len(fd) else np.zeros((0, 3))
    rata = lambda t, x, a, b: (x[(t >= a) & (t < b)].mean(axis=0) if np.any((t >= a) & (t < b)) else np.full(3, np.nan))
    hasil = []
    pasang = {}
    waktu = sorted(t for t, _ in penanda)
    for t0, teks in penanda:
        if teks.startswith('pasang_'):
            pasang[teks[7:]] = t0
        elif teks.startswith('lepas_') or teks.startswith('dorong_'):
            nama = teks.split('_', 1)[1]
            t_on = pasang.pop(nama, t0) if teks.startswith('lepas_') else t0
            t_off = t0
            base = rata(t_e, eps, t_on - 10, t_on)
            on = (t_e >= t_on) & (t_e < t_off + (0 if teks.startswith('lepas_') else 15))
            dev = np.abs(eps - base)
            emax = dev[on].max(axis=0) if np.any(on) else np.full(3, np.nan)
            ess = rata(t_e, eps, t_off - 10, t_off) - base if teks.startswith('lepas_') else np.full(3, np.nan)
            nxt = [t for t in waktu if t > t_off + 1e-6]
            post = (t_e >= t_off) & (t_e < min(nxt[0] if nxt else np.inf, t_off + 30))   # sampai kejadian berikutnya, maks 30 s
            trec = np.full(3, np.nan)
            for k in range(3):
                d = dev[post, k]; tp = t_e[post]
                luar = np.where(d >= pita[k])[0]
                trec[k] = 0.0 if len(luar) == 0 else (tp[luar[-1] + 1] - t_off if luar[-1] + 1 < len(tp) else np.inf)
            dF = rata(t_f, fd, t_off - 10, t_off) - rata(t_f, fd, t_on - 10, t_on) if len(t_f) and teks.startswith('lepas_') else np.full(3, np.nan)
            hasil.append(dict(nama=nama, jenis='tetap' if teks.startswith('lepas_') else 'sesaat', durasi=t_off - t_on,
                              base=base, emax=emax, ess=ess, trec=trec, dF=dF))
    return hasil


def cetak(hasil):
    f = lambda v, s=100, u='cm': '/'.join('-' if not np.isfinite(x) else f"{s*x:+.1f}" for x in v) + ' ' + u
    for h in hasil:
        print(f"== {h['nama']} ({h['jenis']}, {h['durasi']:.0f} s)   nilai per sumbu x/y/z")
        print(f"   acuan {f(h['base'])} | galat maks {f(h['emax'])} | tunak {f(h['ess'])}")
        print(f"   pulih {'/'.join('-' if not np.isfinite(x) else f'{x:.1f}' for x in h['trec'])} s | perubahan F_d Zia {f(h['dF'], 1, 'N')}")


def baca(uri):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=uri, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    tipe = {t.name: t.type for t in r.get_all_topics_and_types()}
    perlu = ['/ibvs/smc/sigma_eps_z', '/estimator/gaya_gangguan', '/uji/penanda', '/rosout', '/mavros/battery']
    cls = {p: get_message(tipe[p]) for p in perlu if p in tipe}
    for p in perlu[:3]:
        if p not in tipe:
            print(f"[PERINGATAN] {p} tidak ada di rekaman")
    t_e, eps, t_f, fd, pen = [], [], [], [], []
    atur, volt = [], []
    while r.has_next():
        topik, data, t = r.read_next()
        if topik not in cls:
            continue
        m = deserialize_message(data, cls[topik]); ts = t * 1e-9
        if topik == '/ibvs/smc/sigma_eps_z':
            t_e.append(ts); eps.append(list(m.data)[6:9])
        elif topik == '/estimator/gaya_gangguan':
            t_f.append(ts); fd.append([m.vector.x, m.vector.y, m.vector.z])
        elif topik == '/uji/penanda':
            pen.append((ts, m.data))
        elif topik == '/rosout':
            if m.name == 'IBVS_SMC_Controller' and any(k in m.msg for k in ('gain ', 'Controller =', 'z_rata', 'estimator Zia:',
                                                                           'MODE GALAT POSISI', 'target posisi', 'mode posisi')):
                atur.append(m.msg)
        elif topik == '/mavros/battery':
            volt.append(m.voltage)
    print(f"pesan terbaca: eps {len(t_e)}, F_d {len(t_f)}, penanda {len(pen)}: {[p[1] for p in pen]}")
    for a in dict.fromkeys(atur):
        print("   controller:", a[:160])
    if volt:
        print(f"   baterai: {volt[0]:.2f} V -> {volt[-1]:.2f} V")
    return t_e, eps, t_f, fd, pen


if __name__ == '__main__':
    if len(sys.argv) < 2:
        print(__doc__); sys.exit(1)
    cetak(metrik(*baca(sys.argv[1])))
