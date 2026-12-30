%% supri_params_2.m
% Parameter model kendali translasi ROV SUPRI (surge, sway, heave)
% Revisi 10 Desember 2026: parameter diganti ke data SUPRI yang asli.
%
% URUTAN JALAN:
%   1. supri_params_2
%   2. build_supri_translasi_2
%   3. analisis_supri_2
%
% SITASI PARAMETER
%  [CAD]      = Physical Properties "Supri Laba Laba Jawa ver 2" (Wafi)
%  [TIM]      = slide perancangan propulsi / spesifikasi kabel dari tim
%  [FIRMWARE] = repo Ardusupri (ArduSub SUPRI), AP_Motors6DOF.cpp
%  [SKALA]    = diturunkan dari BlueROV2 (von Benzon dkk. 2022,
%               JMSE 10(12):1898) lewat penskalaan geometri. BUKAN
%               hasil ukur SUPRI. Lihat catatan di tiap nilai.
%  [ASUMSI]   = ditetapkan sendiri, belum ada dasar pengukuran.
%
% YANG MASIH DITUNGGU (semua sudah dibuat jadi satu variabel di bawah,
% jadi begitu datanya datang cukup ganti satu angka):
%   THETA_THR   sudut pasang thruster vektor T3..T6
%   T_MAX_REV   gaya mundur maksimum thruster
%   RHO_AIR     air tawar atau air laut tempat pengujian
%   KABEL.*     apakah 5 mm / 20 g/m itu kabel FO saja atau seluruh umbilical
%   KABEL.L     panjang kabel terulur saat pengujian
%   LUAS        luas proyeksi frame sebenarnya (sekarang masih kotak penuh)

clear; clc;
g = 9.80665;

%% ---------- 1. DATA TERUKUR SUPRI ----------
m     = 26.60744316;        % massa kering [kg]                      [CAD]
V_rov = 26577.9038e-6;      % volume terendam [m^3]                  [CAD]
DIM   = [0.638, 0.631, 0.400];   % panjang, lebar, tinggi [m]        [CAD]

% Inersia rotasi CAD ver 2 TIDAK dipakai model translasi, tapi dicatat
% di sini karena firmware masih memuat nilai lama (Iyy firmware 0,758506
% vs CAD ver 2 yang 1,75x lebih besar). Itu urusan subsistem kendali
% sikap, perlu diteruskan ke mereka.

%% ---------- 2. MEDIUM PENGUJIAN ----------
% Angka ini menentukan TANDA daya apung, jadi pengaruhnya besar.
%   air tawar 997 kg/m^3  -> ROV tenggelam pelan (+1,07 N)
%   air laut 1025 kg/m^3  -> ROV mengapung      (-6,23 N)
% Rapat massa ROV sendiri 1001,1 kg/m^3, jadi SUPRI praktis netral
% di air tawar dan jelas mengapung di air laut.
RHO_AIR = 997.0;            % [ASUMSI: uji kolam air tawar]

%% ---------- 3. DINAMIKA TRANSLASI ----------
% Tidak ada data hidrodinamika SUPRI. Nilai di bawah diskalakan dari
% BlueROV2 dengan dua aturan yang eksplisit:
%
%  Added mass : koefisien Ca = mA/(rho*V) dianggap sama, lalu dikalikan
%               rho*V SUPRI. Ca BlueROV2 = 0,544 / 0,609 / 1,599.
%               Asumsinya bentuk kedua wahana serupa secara hidrodinamika.
%
%  Drag       : d = 0,5*rho*Cd*A, jadi diskalakan dengan rasio luas
%               proyeksi per sumbu. Cd dianggap sama.
%               Rasio luas SUPRI/BlueROV2: 2,940 / 2,199 / 2,606.
%
% Luas proyeksi di bawah masih KOTAK PENUH dari dimensi luar. Frame ROV
% berongga, jadi luas sebenarnya lebih kecil dan drag ini kemungkinan
% KELEBIHAN. Perlu luas proyeksi asli atau persen solidity dari CAD.

LUAS = [DIM(2)*DIM(3), DIM(1)*DIM(3), DIM(1)*DIM(2)];   % [CAD, kotak penuh]
SOLIDITY = 1.00;            % 1,0 = kotak penuh          [ASUMSI, perlu CAD]
LUAS = LUAS * SOLIDITY;

Ca = [0.544, 0.609, 1.599];                              % [SKALA]
mA_v = Ca * RHO_AIR * V_rov;
mA = struct('surge', mA_v(1), 'sway', mA_v(2), 'heave', mA_v(3));

dl_v = [25.15, 7.364, 17.95] .* [2.940, 2.199, 2.606];   % [SKALA]
dq_v = [17.77, 125.9,  72.36] .* [2.940, 2.199, 2.606];  % [SKALA]
dl = struct('surge', dl_v(1), 'sway', dl_v(2), 'heave', dl_v(3));
dq = struct('surge', dq_v(1), 'sway', dq_v(2), 'heave', dq_v(3));

M.surge = m + mA.surge;
M.sway  = m + mA.sway;
M.heave = m + mA.heave;

%% ---------- 4. DAYA APUNG ----------
% Gaya statis vertikal. Konvensi heave POSITIF = ke bawah (makin dalam),
% jadi berat bersih positif berarti ROV cenderung tenggelam.
F_APUNG = (m - RHO_AIR*V_rov) * g;   % [N] positif = tenggelam
% Suku ini SEBELUMNYA TIDAK ADA di model. Kontroler tidak diberi tahu
% nilainya, jadi harus dilawan sebagai gangguan. Itu disengaja: kalau
% diberi feedforward, perbandingan SMC vs STSMC jadi kurang informatif.

%% ---------- 5. ALOKASI DAN BATAS THRUSTER ----------
% [TIM] Slide propulsi: thruster 4 kg pada 16 V, arus 12,5 A.
% Slide juga menulis T3..T6 sebagai thruster VEKTOR dengan komponen
% F*cos(theta) dan F*sin(theta), tapi matriks alokasinya masih +-1 untuk
% sway DAN heave sekaligus. Itu mustahil: kontribusi sway sebanding
% sin(theta) dan heave sebanding cos(theta), jumlah kuadratnya = 1.
% Matriks di bawah dibangun dari theta supaya konsisten.
THETA_THR = 45.0;           % sudut pasang T3..T6 [deg]   [ASUMSI, DITUNGGU]
st = sind(THETA_THR);
ct = cosd(THETA_THR);

% Tanda sway: firmware SUPRI yang dibaca memberi KIRI positif, sedangkan
% slide tim dan konvensi SNAME memberi KANAN positif. Keduanya saling
% negatif. Model dibuat konsisten sendiri lewat flag ini. Harus
% disamakan sebelum digabung dengan state estimation frame NED.
SWAY_KANAN_POSITIF = 0;     % 0 = ikut firmware, 1 = ikut SNAME/slide
ss = 1 - 2*SWAY_KANAN_POSITIF;

T_alloc = [ 1  1     0      0      0      0   ;   % surge <- motor 1,2
            0  0  -ss*st  ss*st  ss*st -ss*st ;   % sway  <- motor 3..6
            0  0    ct     ct     ct     ct   ];  % heave <- motor 3..6

T_MAX     = 4.0 * g;        % gaya maju maksimum satu thruster [N]   [TIM]
T_MAX_REV = 0.80 * T_MAX;   % gaya mundur maksimum [N]  [ASUMSI, DITUNGGU]
% Thruster bidirectional umumnya mundur 75-80% dari maju. Saturasi di
% blok alokasi sekarang asimetris memakai dua angka ini.

%% ---------- 6. TETHER: DIHITUNG DARI KABEL ASLI ----------
% Kabel FO SUPRI: diameter 5 mm, 20 gram/meter  [TIM]
% Rapat massanya 1018,6 kg/m^3, jadi kabel ini praktis NETRAL.
% Berat efektif di air tawar cuma +0,0042 N/m, di air laut -0,0012 N/m.
%
% KONSEKUENSI PENTING: model lama memakai k_depth = 0,8 N/m, yaitu
% 190x lebih besar dari kabel yang sebenarnya. Tarikan statis tether
% yang jadi dasar galat tunak SMC di laporan sebelumnya ternyata
% hampir tidak ada pada kabel SUPRI.
%
% Yang justru dominan adalah DRAG kabel yang terulur, bukan beratnya:
% kabel 20 m pada 0,3 m/s memberi sekitar 5,5 N. Suku ini sekarang
% dimasukkan, dan sifatnya bergantung KECEPATAN bukan posisi.
KABEL.m_per_m = 0.020;      % massa per meter [kg/m]                 [TIM]
KABEL.diam    = 0.005;      % diameter [m]                           [TIM]
KABEL.L       = 20.0;       % panjang terulur [m]       [ASUMSI, DITUNGGU]
KABEL.Cd      = 1.2;        % Cd silinder tegak lurus aliran         [ASUMSI]
KABEL.pakai_drag = 1;

% Tidak seluruh panjang kabel tegak lurus aliran. Kabel terulur membentuk
% kurva: sebagian sejajar arah gerak, dan drag tangensial silinder
% (Cd sekitar 0,02) praktis nol dibanding yang tegak lurus (Cd 1,2).
% Untuk gerak vertikal kabel hampir seluruhnya sejajar, jadi fraksinya
% jauh lebih kecil. INI ASUMSI PALING LEMAH di berkas ini.
KABEL.f_broadside = [0.35, 0.35, 0.05];                          % [ASUMSI]

A_kab = pi*(KABEL.diam/2)^2;
w_kabel = (KABEL.m_per_m - RHO_AIR*A_kab) * g;    % berat efektif [N/m]

TETHER.k_depth = max(w_kabel, 0);                 % [N per meter kedalaman]
TETHER.k_horiz = 1.2;       % tegangan kabel per meter simpangan [N/m]
                            % [ASUMSI] masih angka lama. Kabel netral
                            % sebetulnya memberi tegangan statis jauh
                            % lebih kecil; dipertahankan supaya ada
                            % gangguan statis yang bisa diuji, dan
                            % dibandingkan di sweep.
TETHER.r_sat = 5.0;                                              % [ASUMSI]
TETHER.aktif = 1;
TETHER.d_drag = 0.5 * RHO_AIR * KABEL.Cd * (KABEL.diam*KABEL.L) ...
                * KABEL.pakai_drag .* KABEL.f_broadside;   % [N s^2/m^2]

%% ---------- 7. ARUS ----------
ARUS.step_N = 10.0;  ARUS.step_t = 30.0;                         % [ASUMSI]
ARUS.sin_N  = 5.0;   ARUS.sin_T  = 10.0;  ARUS.sin_t = 20.0;     % [ASUMSI]

%% ---------- 8. SKENARIO ----------
SKENARIO_NAMA = {'C1 tether + daya apung', 'C2 arus step 10 N', ...
                 'C3 arus sinus 5 N', 'C4 model mismatch', ...
                 'C5 manuver 8 s (saturasi)', 'C6 derau sensor', ...
                 'C7 derau + dinamika thruster'};
MISMATCH = 1.25;

%% ---------- 9. PARAMETER KENDALI ----------
DT    = 0.0025;             % [FIRMWARE] rate loop ArduSub = 400 Hz
T_SIM = 60;

STW.c  = 1.2;  STW.k1 = 12.0;  STW.k2 = 8.0;      % [perlu tuning ulang]
SMC.c  = 1.2;  SMC.rho = 25.0; SMC.eps = 0.05;    % [perlu tuning ulang]
% Massa efektif naik 2,3x dari versi BlueROV2, jadi u_eq ikut naik 2,3x.
% Gain belum disesuaikan; sweep di grafik_laporan yang akan menunjukkan
% apakah perlu digeser.

DERAU_POS = 0.002;  DERAU_VEL = 0.010;                           % [ASUMSI]
TAU_THR   = 0.076;  % konstanta waktu thruster [s]        [LAPORAN 2025]

%% ---------- 10. REFERENSI ----------
REF        = [3.0, 2.0, 1.5];
T_MOVE     = 12.0;
T_MOVE_CPT = 8.0;   % C5. Dinaikkan dari 4 detik: pada 4 detik lintasan
                    % menuntut 3,7x gaya surge yang tersedia, jadi yang
                    % diuji bukan saturasi melainkan lintasan mustahil.
                    % Pada 8 detik thruster jenuh 3-4% waktu.

%% ---------- 11. CEK OTOMATIS ----------
ax = {'surge','sway','heave'};
M_lama  = [17.757 18.521 30.090];
dq_lama = [17.77  125.9  72.36];

fprintf('=== Data SUPRI terukur ===\n');
fprintf('massa %.3f kg | volume %.6f m^3 | rapat massa %.1f kg/m^3\n', ...
        m, V_rov, m/V_rov);
fprintf('dimensi %.3f x %.3f x %.3f m\n', DIM);
fprintf('medium uji rho = %.0f kg/m^3\n', RHO_AIR);
if F_APUNG > 0
    ket_apung = 'tenggelam pelan';
else
    ket_apung = 'mengapung';
end
fprintf('daya apung bersih %+.2f N (%s)\n\n', F_APUNG, ket_apung);

fprintf('=== Dinamika translasi: lama -> baru ===\n');
for k = 1:3
    a = ax{k};
    fprintf('%-6s: M %6.2f -> %6.2f (%.2fx)   d_kuad %6.2f -> %6.2f (%.2fx)\n', ...
        a, M_lama(k), M.(a), M.(a)/M_lama(k), ...
        dq_lama(k), dq.(a), dq.(a)/dq_lama(k));
end

fprintf('\n=== Wewenang gaya per sumbu (theta = %.0f deg) ===\n', THETA_THR);
lama_wew = [60 120 120];
for k = 1:3
    w = sum(abs(T_alloc(k,:)))*T_MAX;
    fprintf('%-6s: %6.1f N  (sebelumnya %5.1f N)\n', ax{k}, w, lama_wew(k));
end

fprintf('\n=== Tether dari kabel asli ===\n');
fprintf('rapat massa kabel %.1f kg/m^3, berat efektif %+.5f N/m\n', ...
        KABEL.m_per_m/A_kab, w_kabel);
fprintf('k_depth %.5f N/m (model lama 0,8 N/m, jadi %.0fx lebih kecil)\n', ...
        TETHER.k_depth, 0.8/max(TETHER.k_depth,eps));
for k = 1:3
    fprintf('drag kabel %-6s: %6.2f N s^2/m^2 = %4.1f%% drag ROV\n', ...
            ax{k}, TETHER.d_drag(k), TETHER.d_drag(k)/dq.(ax{k})*100);
end

fprintf('\n=== Kelayakan lintasan ===\n');
for k = 1:3
    a = ax{k};
    W = sum(abs(T_alloc(k,:)))*T_MAX;
    for Tm = [T_MOVE, T_MOVE_CPT]
        v_pk = 1.875/Tm * REF(k);
        a_pk = 5.7727/Tm^2 * REF(k);
        F_pk = M.(a)*a_pk + dl.(a)*v_pk + (dq.(a)+TETHER.d_drag(k))*v_pk^2;
        tanda = '  ';
        if F_pk > W, tanda = ' <-- MELEBIHI WEWENANG'; end
        fprintf('%-6s T=%4.1f s: v_pk %.3f m/s, butuh %6.1f N dari %6.1f N%s\n', ...
                a, Tm, v_pk, F_pk, W, tanda);
    end
    % durasi minimum yang masih layak
    for Tm = 2:0.25:30
        v_pk = 1.875/Tm * REF(k);
        a_pk = 5.7727/Tm^2 * REF(k);
        if M.(a)*a_pk + dl.(a)*v_pk + (dq.(a)+TETHER.d_drag(k))*v_pk^2 <= W
            fprintf('%-6s durasi minimum yang layak: %.2f s\n', a, Tm);
            break;
        end
    end
end

fprintf('\nParameter siap. Lanjut: build_supri_translasi_2\n');
