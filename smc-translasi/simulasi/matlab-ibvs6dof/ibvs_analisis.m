%% ibvs_analisis.m  -- classic vs SMC vs STSMC (+ classic teredam) di semua skenario
% Jalankan ibvs_params dulu. Hasil: tabel di layar, hasil_ibvs.csv, grafik PNG.
if ~exist('P', 'var'), ibvs_params; end
if ~exist('OUTDIR', 'var'), OUTDIR = 'hasil'; end
outdir = OUTDIR;  if ~exist(outdir, 'dir'), mkdir(outdir); end
% varian: {nama, ctrl, gain}
Gd = P.CL;  Gd.Kd = diag(2*sqrt(diag(P.CL.Kp)));     % classic dengan Kd teredam kritis (pembanding tambahan)
V = {'classic (sekarang)', 1, P.CL; 'classic Kd=2*sqrt(Kp)', 1, Gd; 'SMC', 2, P.SMC; 'STSMC', 3, P.ST};
if ~exist('SKN_LIST', 'var'), SKN_LIST = 1:numel(P.skenario); end
nS = numel(P.skenario);  nV = size(V, 1);
R = cell(nV, nS);  M = cell(nV, nS);
if numel(SKN_LIST) == nS, fcsv = 'hasil_ibvs.csv'; else, fcsv = sprintf('hasil_ibvs_S%s.csv', sprintf('%d', SKN_LIST)); end
fid = fopen(fullfile(outdir, fcsv), 'w');
fprintf(fid, 'skenario,kendali,ok,e_max_m,e_rms_m,e_ss_m,a_max_deg,t_set_s,px_rms,riak_N,sat_pct,tag_terlihat_pct\n');
for s = SKN_LIST
    fprintf('\n=== %s ===\n', P.skenario(s).nama);
    fprintf('%-24s %3s %7s %7s %7s %7s %6s %6s %6s %5s %6s\n', 'kendali', 'ok', 'e_max', 'e_rms', 'e_ss', 'a_max', 't_set', 'px', 'riak', 'sat', 'lihat');
    for v = 1:nV
        o = ibvs_sim(P, V{v,2}, s, V{v,3});  m = ibvs_metrik(o, P);
        R{v,s} = o;  M{v,s} = m;
        fprintf('%-24s %3d %7.3f %7.3f %7.3f %7.1f %6.1f %6.1f %6.2f %5.1f %6.0f\n', V{v,1}, m.ok, m.e_max, m.e_rms, m.e_ss, m.a_max, m.t_set, m.px, m.riak, m.sat, m.lihat);
        fprintf(fid, '"%s","%s",%d,%.4f,%.4f,%.4f,%.2f,%.2f,%.2f,%.3f,%.2f,%.1f\n', P.skenario(s).nama, V{v,1}, m.ok, m.e_max, m.e_rms, m.e_ss, m.a_max, m.t_set, m.px, m.riak, m.sat, m.lihat);
    end
end
fclose(fid);
%% grafik: posisi, sudut, gaya per skenario
warna = [0.55 0.55 0.55; 0.2 0.2 0.2; 0.85 0.45 0.1; 0.1 0.4 0.8];
for s = SKN_LIST
    fh = figure('visible', 'off', 'position', [0 0 1100 800]);
    lbl = {'x maju [m]', 'y kanan [m]', 'z bawah [m]', 'roll [deg]', 'pitch [deg]', 'yaw [deg]'};
    for k = 1:6
        subplot(4, 2, k); hold on; grid on;
        for v = 1:nV
            o = R{v,s};
            if k <= 3, y = o.p(k,:); else, y = rad2deg(o.eul(k-3,:)); end
            plot(o.t, y, 'color', warna(v,:), 'linewidth', 1.1);
        end
        ylabel(lbl{k});
        if k <= 3, ylim([-0.6 0.6]); else, ylim([-30 30]); end
    end
    subplot(4, 2, 7); hold on; grid on;
    for v = 1:nV, plot(R{v,s}.t, R{v,s}.epx, 'color', warna(v,:)); end
    ylabel('galat piksel RMS'); xlabel('t [s]'); ylim([0 60]);
    subplot(4, 2, 8); hold on; grid on;
    for v = 1:nV, plot(R{v,s}.t, sqrt(sum(R{v,s}.wr(1:3,:).^2,1)), 'color', warna(v,:)); end
    ylabel('|gaya translasi| aktual [N]'); xlabel('t [s]');
    legend(V(:,1), 'location', 'northeast');
    axes('position', [0 0.96 1 0.04], 'visible', 'off');
    text(0.5, 0.5, P.skenario(s).nama, 'horizontalalignment', 'center', 'fontweight', 'bold');
    print(fh, fullfile(outdir, sprintf('grafik_S%d.png', s)), '-dpng', '-r90');
    close(fh);
end
save(fullfile(outdir, sprintf('hasil_ibvs_S%s.mat', sprintf('%d', SKN_LIST))), 'M', 'V');
