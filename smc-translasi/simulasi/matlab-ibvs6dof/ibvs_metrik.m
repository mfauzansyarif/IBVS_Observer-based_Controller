function m = ibvs_metrik(o, P)
%IBVS_METRIK  Metrik dari satu hasil ibvs_sim (pose SEBENARNYA, tujuan = 0).
%   e_max  simpangan posisi maks (norma xyz) [m]   (S1: setelah 15 s)
%   e_rms  RMS simpangan posisi [m]                (jendela yang sama)
%   e_ss   rata-rata simpangan 10 s terakhir [m]
%   a_max  sudut maks |roll|,|pitch|,|yaw| [deg]   (jendela yang sama)
%   t_set  waktu masuk & tetap di 5 cm dan 3 deg [s] (NaN = tidak pernah)
%   px     RMS galat piksel 10 s terakhir [px]
%   riak   RMS komponen frekuensi tinggi gaya translasi aktual [N]
%   sat    persentase waktu ada thruster jenuh [%]
%   lihat  persentase waktu tag terlihat [%]
%   ok     stabil dan tag tidak pernah hilang
SK = o.SK;  t = o.t;
ep = sqrt(sum(o.p.^2, 1));
ea = rad2deg(max(abs(o.eul), [], 1));
if all(SK.arus == 0), w = t >= 15; else, w = t >= SK.t_on; end
if ~any(w), w = true(size(t)); end
m.e_max = max(ep(w));  m.e_rms = sqrt(mean(ep(w).^2));
wl = t >= t(end) - 10;
m.e_ss = mean(ep(wl));  m.a_max = max(ea(w));
in = ep < 0.05 & ea < 3;
j = find(~in, 1, 'last');
if isempty(j), m.t_set = 0; elseif j == numel(t), m.t_set = NaN; else, m.t_set = t(j+1); end
m.px = sqrt(mean(o.epx(wl).^2, 'omitnan'));
dtl = t(2) - t(1);  nw = round(1/dtl);
F = o.wr(1:3, w);  m.riak = sqrt(mean(sum((F - movmean(F, nw, 2)).^2, 1)));
m.sat = 100*mean(o.sat(w));  m.lihat = 100*mean(o.vis);
m.ok = o.stabil && all(o.vis(t > 0.2));
end
