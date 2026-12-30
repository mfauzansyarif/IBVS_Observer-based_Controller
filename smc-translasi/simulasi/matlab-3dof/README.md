# Model translasi SUPRI v2 (Rofi), dijalankan tanpa Simulink

> Di repo ini hanya kode yang disertakan. `hasil_metrik.csv`, `sweep_gain.csv`, `data_sim/`, dan grafik dibuat ulang
> oleh skrip, atau ambil dari dataset di Teams DEEP-UNDER ROV.

Model asli Rofi (`build_supri_translasi_2.m`) adalah model Simulink. Di sini persamaannya
di-port ke skrip biasa supaya jalan di MATLAB tanpa Simulink dan di GNU Octave.
Parameter TIDAK diubah sama sekali: `supri_params_2.m` adalah file Rofi apa adanya.

## Isi folder

| File | Fungsi |
|---|---|
| `supri_params_2.m` | File parameter dari Rofi (asli, tidak diubah) |
| `sim_supri_2.m` | Satu simulasi = satu kontroler di satu skenario. Port blok referensi, arus, kontroler, alokasi, tether, plant |
| `analisis_supri_2_tanpa_simulink.m` | Pengganti `analisis_supri_2.m`: 7 skenario x 2 kontroler, metrik sama persis |
| `sweep_gain_2.m` | Cek cepat 8 kombinasi gain di C2 (arus step) dan C6 (derau) |
| `grafik_supri_2.py` | Menggambar grafik dari `data_sim/` (dipakai karena Octave di server tidak bisa gambar) |
| `hasil_metrik.csv` | Tabel metrik lengkap (42 baris) |
| `sweep_gain.csv` | Hasil cek gain |
| `data_sim/` | Deret waktu 100 Hz tiap simulasi (kolom: t, pos x3, ref x3, tau x3, tau_cmd x3, gangguan x3, thruster x6) |
| `*.png` | Grafik |

## Cara pakai

```matlab
supri_params_2
analisis_supri_2_tanpa_simulink   % ~3 menit di Octave, lebih cepat di MATLAB
```

## Cara port (supaya sama dengan Simulink)

- Kontroler dan alokasi dihitung tiap 2,5 ms (400 Hz), sama dengan ZOH di model.
- Plant diintegrasikan RK4 dengan gaya thruster ditahan selama satu langkah.
  Simulink memakai ode3 dengan langkah yang sama; bedanya jauh di bawah besaran galat yang diukur.
- Urutan persamaan, tanda, saturasi asimetris, lag thruster C7, derau C6/C7, dan
  persistent `v_st` disalin dari kode blok MATLAB Function.
- Derau memakai seed tetap, jadi angka C6/C7 bisa beda sedikit dari MATLAB.

## Hasil (sumbu surge, gain bawaan Rofi)

| Skenario | Galat akhir SMC / STSMC | Galat maks SMC / STSMC | Riak gaya perintah SMC / STSMC | Thruster jenuh |
|---|---|---|---|---|
| C1 tether + apung | 7,0 / 0,0 mm | 13,8 / 0,0 mm | 0 / 0,1 N | 0 % |
| C2 arus step 10 N | 14,3 / 0,0 mm | 14,3 / **44,1** mm | 0,1 / 5,3 N | 0 % |
| C3 arus sinus 5 N | 13,4 / 0,0 mm | 19,8 / 0,0 mm | 9,8 / 10,1 N | 0 % |
| C4 model meleset 25 % | 7,0 / 0,0 mm | 12,5 / 0,0 mm | 0 / 0,1 N | 0 % |
| C5 manuver 8 s | 7,0 / 0,0 mm | 93 / **240** mm (overshoot 8 %) | 0 / 0,1 N | 3,3 / 4,3 % |
| C6 derau sensor | 8,6 / 0,6 mm | 14,8 / 2,9 mm | **21,1** / 3,9 N | 0 % |
| C7 derau + lag thruster | 8,6 / 0,6 mm | 14,4 / 2,4 mm | **20,9** / 4,3 N | 0 % |

Sway dan heave polanya sama (lihat `hasil_metrik.csv`). Semua skenario stabil, tidak ada yang gagal.

### Arti sederhananya

1. **STSMC menang di galat akhir di semua skenario.** SMC selalu menyisakan galat 2 sampai 14 mm
   karena "boundary layer" (eps): di dekat target, SMC melemah sehingga gangguan kecil yang terus
   menerus (tarikan tether, daya apung, arus) tidak bisa dihapus penuh. STSMC punya suku integral
   (`v_st`) yang terus menumpuk sampai gangguan itu hilang.
2. **Saat derau sensor masuk (C6, C7), SMC jauh lebih "bergetar".** Gaya perintahnya naik turun
   ±21 N, STSMC cuma ±4 N. Ini argumen paling kuat untuk STSMC.
3. **Dua kelemahan STSMC yang harus jujur ditulis:**
   - **C2 (arus mendadak):** STSMC sempat melenceng 44 mm sebelum pulih ±4 s, lebih besar dari SMC
     (14 mm). Gain k2 = 8 terlalu kecil untuk gangguan yang muncul tiba-tiba.
   - **C5 (manuver cepat):** STSMC overshoot 8 % (240 mm). Penyebabnya integral `v_st` terus menumpuk
     saat thruster mentok (windup). Model Rofi belum punya anti-windup.
4. Di C5, motor 3 dan 5 ikut mentok (39 N) karena sway dan heave berbagi motor 3–6, dan galat sway
   naik ke 12–16 mm. Efek berbagi motor ini memang terlihat di model.
5. Catatan untuk Rofi: cek kelayakan di `supri_params_2.m` bilang manuver 8 s "melebihi wewenang"
   (butuh 99 N dari 78,5 N), tapi simulasi menunjukkan thruster hanya jenuh 3–4 % waktu dan tetap
   sampai. Cek itu menjumlahkan puncak kecepatan dan percepatan yang tidak terjadi bersamaan, jadi
   terlalu konservatif. Komentar Rofi "jenuh 3–4 % waktu" cocok dengan hasil ini.

## Apakah gain perlu dituning ulang?

Tidak wajib: semua skenario stabil, karena kontroler memakai model (u_eq) yang sudah ikut massa
baru, jadi kenaikan massa 2,3x sudah "ditangani" di situ. Tapi ada ruang perbaikan
(`sweep_gain.csv`, surge):

| Gain | C2 galat maks | C6 galat akhir | C6 riak perintah |
|---|---|---|---|
| SMC rho 25, eps 0,05 (bawaan) | 14,3 mm | 8,6 mm | 21 N |
| SMC rho 50, eps 0,02 | 2,5 mm | 2,7 mm | **67 N** |
| STSMC k1 12, k2 8 (bawaan) | 44,1 mm | 0,6 mm | 3,9 N |
| STSMC k1 12, k2 20 | **14,3 mm** | 0,4 mm | 5,0 N |
| STSMC k1 20, k2 20 | 10,3 mm | 0,7 mm | 7,0 N |

- SMC: memperkecil galat selalu dibayar dengan getaran (chattering) yang jauh lebih besar.
- STSMC: menaikkan **k2 dari 8 ke 20** memotong lonjakan C2 dari 44 ke 14 mm dengan tambahan riak
  kecil (3,9 → 5,0 N). Ini usulan tuning paling murah.
- Untuk C5, yang dibutuhkan bukan gain, tapi **anti-windup** di STSMC (bekukan `v_st` saat thruster
  jenuh), seperti yang sudah dipakai di versi v4.

## Yang masih asumsi (dari file Rofi)

Added mass dan drag (skala BlueROV2, luas masih kotak penuh), sudut thruster 45°, gaya mundur 80 %,
panjang kabel 20 m dan fraksi drag kabel, tarikan tether horizontal 1,2 N/m, besar arus, derau
sensor, serta air tawar. Angka di atas akan bergeser kalau data ini diganti.
