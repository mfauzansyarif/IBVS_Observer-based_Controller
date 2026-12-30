%% ibvs_tuning.m -- grid search gain translasi SMC / STSMC (rotasi tetap)
% Kriteria sama untuk keduanya (gaya MATLAB v4):
%   J = max(e_max S1, e_max S2) + rata-rata(e_rms S1, e_rms S2), dengan syarat
%   riak gaya translasi aktual <= RIAK_CAP [N] di kedua skenario dan tag tidak hilang.
% Set TUNE_KONTROLER = 2 (SMC) atau 3 (STSMC), dan opsional TUNE_BAGIAN = [i n]
% untuk membagi grid ke n proses paralel.
if ~exist('P', 'var'), ibvs_params; end
if ~exist('RIAK_CAP', 'var'), RIAK_CAP = 8; end
if ~exist('TUNE_KONTROLER', 'var'), TUNE_KONTROLER = 3; end
if ~exist('TUNE_BAGIAN', 'var'), TUNE_BAGIAN = [1 1]; end
SKN = [1 2];
if TUNE_KONTROLER == 2
    [a, b, c] = ndgrid([3 6 10], [0.1 0.2 0.4], [0.5 1 2]);  % rho, phi, C
    grid = [a(:) b(:) c(:)];  kol = 'rho,phi,C';
else
    [a, b, c, d] = ndgrid([3 6 10], [2 5], [0 1 2], [0.5 1]); % k1, k2, k3, C
    grid = [a(:) b(:) c(:) d(:)];  kol = 'k1,k2,k3,C';
end
idx = TUNE_BAGIAN(1):TUNE_BAGIAN(2):size(grid,1);
fn = sprintf('hasil/tuning_%d_%d.csv', TUNE_KONTROLER, TUNE_BAGIAN(1));
if ~exist('hasil', 'dir'), mkdir('hasil'); end
fid = fopen(fn, 'w');  fprintf(fid, '%s,J,e_max1,e_max2,e_rms1,e_rms2,riak1,riak2,ok\n', kol);
for i = idx
    g = grid(i,:);
    if TUNE_KONTROLER == 2
        G = P.SMC;  G.rho(1:3) = g(1);  G.phi(1:3) = g(2);  G.C(1:3) = g(3);
    else
        G = P.ST;   G.k1(1:3) = g(1);  G.k2(1:3) = g(2);  G.k3(1:3) = g(3);  G.C(1:3) = g(4);
    end
    m = cell(1,2);
    for s = 1:2, m{s} = ibvs_metrik(ibvs_sim(P, TUNE_KONTROLER, SKN(s), G), P); end
    ok = m{1}.ok && m{2}.ok && m{1}.riak <= RIAK_CAP && m{2}.riak <= RIAK_CAP;
    J = max(m{1}.e_max, m{2}.e_max) + (m{1}.e_rms + m{2}.e_rms)/2;
    fprintf(fid, '%s,%.4f,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%d\n', strjoin(arrayfun(@num2str, g, 'uni', 0), ','), J, ...
        m{1}.e_max, m{2}.e_max, m{1}.e_rms, m{2}.e_rms, m{1}.riak, m{2}.riak, ok);
    if exist('OCTAVE_VERSION', 'builtin'), fflush(fid); end
    printf('%s  J=%.3f riak=%.1f/%.1f ok=%d\n', mat2str(g), J, m{1}.riak, m{2}.riak, ok);
end
fclose(fid);
