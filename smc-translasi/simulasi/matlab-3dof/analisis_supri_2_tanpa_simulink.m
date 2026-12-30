%% analisis_supri_2_tanpa_simulink.m
% Versi analisis_supri_2.m yang TIDAK butuh Simulink (jalan di MATLAB
% biasa dan GNU Octave). Metrik dan grafiknya sama dengan analisis Rofi.
%
% CARA PAKAI (satu folder dengan supri_params_2.m dan sim_supri_2.m):
%   supri_params_2
%   analisis_supri_2_tanpa_simulink
%
% Gain bisa diganti dulu sebelum baris kedua, misalnya:
%   supri_params_2; SMC.rho = 40; analisis_supri_2_tanpa_simulink

if ~exist('M','var'), error('Jalankan supri_params_2 dulu.'); end
if ~exist('LABEL_HASIL','var'), LABEL_HASIL = ''; end

% ---- kemas parameter ke satu struct ----
P = struct();
P.DT = DT; P.T_SIM = T_SIM; P.REF = REF; P.T_MOVE = T_MOVE;
P.T_MOVE_CPT = T_MOVE_CPT; P.MISMATCH = MISMATCH;
P.Mv  = [M.surge; M.sway; M.heave];
P.dlv = [dl.surge; dl.sway; dl.heave];
P.dqv = [dq.surge; dq.sway; dq.heave];
P.dkab = TETHER.d_drag(:);
P.SMC = SMC; P.STW = STW;
P.DERAU_POS = DERAU_POS; P.DERAU_VEL = DERAU_VEL; P.TAU_THR = TAU_THR;
P.T_alloc = T_alloc; P.T_MAX = T_MAX; P.T_MAX_REV = T_MAX_REV;
P.TETHER = TETHER; P.F_APUNG = F_APUNG; P.ARUS = ARUS;

kode  = [2, 3];
nama  = {'SMC klasik', 'Super-twisting'};
sumbu = {'surge','sway','heave'};
nS = 7; nC = 2;
simpan = cell(nS, nC);
R = [];   % baris: s c k ErrAkhir ErrMaks ErrRMS OS RiakCmd RiakAkt Akt Sat

for s = 1:nS
    for c = 1:nC
        out = sim_supri_2(P, kode(c), s, 1);
        simpan{s,c} = out;
        t = out.t; p = out.pos; xr = out.ref;
        i_trk = t > 0.5;
        i_ss  = t > (out.Tm + 20);
        for k = 1:3
            err_akhir = abs(p(end,k) - REF(k));
            e_trk = abs(p(i_trk,k) - xr(i_trk,k));
            os   = max(0, (max(p(:,k)) - REF(k))/REF(k)*100);
            riak = max(out.tau_cmd(i_ss,k)) - min(out.tau_cmd(i_ss,k));
            akt  = sum(abs(diff(out.tau_cmd(i_ss,k))))/(t(end) - t(find(i_ss,1)));
            riak_real = max(out.tau(i_ss,k)) - min(out.tau(i_ss,k));
            batas = sum(abs(T_alloc(k,:)))*T_MAX;
            sat  = 100*mean(abs(out.tau(:,k)) > 0.995*batas);
            % saturasi per thruster (lebih jujur untuk batas asimetris)
            R = [R; s c k err_akhir max(e_trk) sqrt(mean(e_trk.^2)) os ...
                 riak riak_real akt sat]; %#ok<AGROW>
        end
    end
    fprintf('Skenario %d selesai\n', s);
end

% ---- saturasi per thruster (% waktu ada motor yang mentok) ----
SATM = zeros(nS,nC);
for s = 1:nS
    for c = 1:nC
        u = simpan{s,c}.u;
        SATM(s,c) = 100*mean(any(u >= 0.999*T_MAX | u <= -0.999*T_MAX_REV, 2));
    end
end

%% ---------- TABEL ----------
fn = ['hasil_metrik' LABEL_HASIL '.csv'];
fid = fopen(fn,'w');
fprintf(fid, ['Skenario,Kontroler,Sumbu,ErrAkhir_m,ErrMaks_m,ErrRMS_m,' ...
    'Overshoot_pct,RiakPerintah_N,RiakAktual_N,Aktivitas_Nps,Saturasi_pct,' ...
    'MotorJenuh_pct\n']);
for r = 1:size(R,1)
    fprintf(fid, '%s,%s,%s,%.6f,%.6f,%.6f,%.3f,%.4f,%.4f,%.2f,%.3f,%.3f\n', ...
        SKENARIO_NAMA{R(r,1)}, nama{R(r,2)}, sumbu{R(r,3)}, R(r,4:11), ...
        SATM(R(r,1),R(r,2)));
end
fclose(fid);

fprintf('\n%-30s %-15s %-6s %9s %9s %9s %7s %9s %9s %6s %6s\n', 'Skenario', ...
    'Kontroler','Sumbu','ErrAkh_mm','ErrMax_mm','ErrRMS_mm','OS_%', ...
    'RiakCmd_N','RiakAkt_N','Sat_%','MotJ_%');
for r = 1:size(R,1)
    fprintf('%-30s %-15s %-6s %9.2f %9.1f %9.1f %7.2f %9.2f %9.2f %6.2f %6.2f\n', ...
        SKENARIO_NAMA{R(r,1)}, nama{R(r,2)}, sumbu{R(r,3)}, ...
        1000*R(r,4), 1000*R(r,5), 1000*R(r,6), R(r,7), R(r,8), R(r,9), R(r,11), ...
        SATM(R(r,1),R(r,2)));
end

fprintf('\nTabel: %s\n', fn);

%% ---------- SIMPAN DERET WAKTU (100 Hz) ----------
% Untuk dipakai ulang tanpa simulasi lagi (mis. grafik di Python/Excel).
if ~exist('data_sim','dir'), mkdir('data_sim'); end
for s = 1:nS
    for c = 1:nC
        o = simpan{s,c}; ii = 1:4:numel(o.t);
        D = [o.t(ii) o.pos(ii,:) o.ref(ii,:) o.tau(ii,:) o.tau_cmd(ii,:) ...
             o.dist(ii,:) o.u(ii,:)];
        dlmwrite(sprintf('data_sim/C%d_%s.csv', s, ...
            strrep(nama{c},' ','_')), D, 'precision', '%.6g');
    end
end
% kolom: t, pos(3), ref(3), tau(3), tau_cmd(3), dist(3), u_thruster(6)

%% ---------- GRAFIK ----------
if exist('BUAT_GRAFIK','var') && ~BUAT_GRAFIK, return; end
try
warna = [0.85 0.45 0.15; 0.10 0.35 0.75];
hl = @(y) plot(xlim, [y y], '--', 'Color', [.5 .5 .5]);

% 1. posisi surge
f = figure('visible','off','Position',[60 40 1000 1100]);
for s = 1:nS
    subplot(nS,1,s); hold on; grid on;
    for c = 1:nC
        plot(simpan{s,c}.t, simpan{s,c}.pos(:,1), 'LineWidth',1.3, 'Color',warna(c,:));
    end
    plot([0 T_SIM],[REF(1) REF(1)],'--','Color',[.5 .5 .5]);
    title(SKENARIO_NAMA{s}); ylabel('surge (m)');
    if s == 1, legend([nama {'target'}],'Location','southeast'); end
    if s == nS, xlabel('waktu (s)'); end
end
print(f, ['skenario_posisi' LABEL_HASIL '.png'], '-dpng', '-r110'); close(f);

% 2. galat, di-zoom ke fase tunak, tiga sumbu
for k = 1:3
    f = figure('visible','off','Position',[80 60 1000 1100]);
    for s = 1:nS
        subplot(nS,1,s); hold on; grid on;
        Tm = simpan{s,1}.Tm;
        for c = 1:nC
            o = simpan{s,c};
            plot(o.t, 1000*(o.pos(:,k) - o.ref(:,k)), 'LineWidth',1.2, 'Color',warna(c,:));
        end
        xlim([Tm, T_SIM]); plot([Tm T_SIM],[0 0],'--','Color',[.5 .5 .5]);
        title([SKENARIO_NAMA{s} ' - galat ' sumbu{k}]); ylabel('mm');
        if s == 1, legend(nama,'Location','best'); end
        if s == nS, xlabel('waktu (s)'); end
    end
    print(f, ['skenario_galat_' sumbu{k} LABEL_HASIL '.png'], '-dpng', '-r110'); close(f);
end

% 3. gaya surge + gangguan
f = figure('visible','off','Position',[100 80 1000 1100]);
for s = 1:nS
    subplot(nS,1,s); hold on; grid on;
    for c = 1:nC
        plot(simpan{s,c}.t, simpan{s,c}.tau(:,1), 'LineWidth',1.0, 'Color',warna(c,:));
    end
    plot(simpan{s,1}.t, simpan{s,1}.dist(:,1), ':', 'LineWidth',1.4, 'Color',[0.3 0.6 0.3]);
    title([SKENARIO_NAMA{s} ' - gaya surge']); ylabel('N');
    if s == 1, legend([nama {'gangguan'}],'Location','best'); end
    if s == nS, xlabel('waktu (s)'); end
end
print(f, ['skenario_gaya' LABEL_HASIL '.png'], '-dpng', '-r110'); close(f);

% 4. thruster pada C5, super-twisting
f = figure('visible','off','Position',[120 100 1000 420]);
o = simpan{5,2};
subplot(1,2,1); plot(o.t, o.u(:,1:2), 'LineWidth',1.2); grid on; hold on;
plot([0 T_SIM],[T_MAX T_MAX],'--r'); plot([0 T_SIM],-[T_MAX_REV T_MAX_REV],'--r');
title('C5 STSMC: motor 1-2 (surge)'); xlabel('waktu (s)'); ylabel('N'); xlim([0 20]);
legend('M1','M2');
subplot(1,2,2); plot(o.t, o.u(:,3:6), 'LineWidth',1.2); grid on; hold on;
plot([0 T_SIM],[T_MAX T_MAX],'--r'); plot([0 T_SIM],-[T_MAX_REV T_MAX_REV],'--r');
title('C5 STSMC: motor 3-6 (sway + heave)'); xlabel('waktu (s)'); ylabel('N'); xlim([0 20]);
legend('M3','M4','M5','M6');
print(f, ['thruster_manuver_cepat' LABEL_HASIL '.png'], '-dpng', '-r110'); close(f);

catch err
    fprintf('\nGrafik dilewati (%s). Data ada di folder data_sim/.\n', err.message);
end
