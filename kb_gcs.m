function out = kb_gcs(v, t)
%KB_GCS  자율운항 GCS — 위성지도 · 현재 임무 상태 · 지령 대 실제 그래프 넷
%
%   kb_gcs('init', mdl)   모델 InitFcn 이 실행 전에 창을 세운다 (animate = 0 이면 기록만)
%   kb_gcs(bus)           GCS 블록이 제어 주기마다 부른다 (coder.extrinsic)
%   S = kb_gcs('result')  지금까지의 기록 [n x 24]
%   f = kb_gcs()          그림 핸들 (캡처용)
%
%   bus 의 순서 — build_kaboat.m 의 busTags() 와 같은 표다. 순서가 곧 계약이다
%      1 x_n   2 y_n   3 psi   4 u   5 v   6 r   7 FL   8 FR   9 FB
%     10 mode 11 sub  12 psi_ref 13 u_cmd 14 v_cmd 15 x_ref 16 y_ref 17 pos_on
%     18 d_tgt 19 laps 20 x_true 21 y_true 22 valid 23 bay 24 t
%
%   화면 (TP_manual/TP_gcs.m 의 배치를 따르고, 조종 버튼 자리에 임무 상태 판을 넣었다)
%     왼쪽 위    위성지도 — 장애물, 계획 경로, 위치유지 링, 선회 원, 항적, 선체와 선수 방향선
%     왼쪽 아래  지금 Stateflow 상태 (이름 · 번호 · 단계) 와 판정량 · 현재값
%     오른쪽     지령 대 실제 — 선수각 / 전후 속도 u / 횡 속도 v / 위치 x·y

persistent G

if nargin == 0
    out = [];
    if ~isempty(G) && isfield(G, 'fig') && isvalid(G.fig), out = G.fig; end
    return
end

if ischar(v) || isstring(v)
    switch char(v)
        case 'init'
            G = build(char(t));
            if nargout, out = 1; end
        case 'result'
            if isempty(G) || G.n == 0, out = []; else, out = G.D(1:G.n, :); end
    end
    return
end

if nargout, out = 1; end
v = double(v(:)).';
if isempty(G), G = build(''); end
if v(22) < 0.5, return; end                       % 첫 센서 메시지 전 (VRX) — 그리지 않는다

G.n = G.n + 1;
if G.n > size(G.D, 1), G.D(end + 10000, 1) = 0; end
G.D(G.n, :) = v;

if ~G.show, return; end
if ~isvalid(G.fig), G = rebuild(G); end
tt = v(24);
if tt - G.tDraw < G.every, return; end
G.tDraw = tt;
draw(G, v);
drawnow limitrate

%  녹화 — appdata 'KB_rec' 에 struct('dir', 폴더, 'every', 모델 시간 간격) 를 주면 창을 한 장씩 남긴다
%  파일 이름에 벽시계(ms)와 모델 시각을 넣는다 — 과목 TP_make_video.m 이 가제보 화면과 벽시계로 맞춘다
rec = getappdata(0, 'KB_rec');
if isstruct(rec) && tt - G.tRec >= rec.every
    if ~isfolder(rec.dir), mkdir(rec.dir); end
    G.tRec = tt;
    try
        fr = getframe(G.fig);  im = fr.cdata;
    catch
        im = print(G.fig, '-RGBImage', '-r0');      % 화면 없는 실행 (matlab -batch)
    end
    if size(im, 2) > 2000, im = im(1:2:end, 1:2:end, :); end
    imwrite(im, fullfile(rec.dir, sprintf('gcs_%013.0f_%07.1f.jpg', ...
            double(java.lang.System.currentTimeMillis()), tt)), 'Quality', 90);
end
end

% =====================================================================
function G = build(mdl)
B = @(nm, def) base_or(nm, def);
G.mdl   = mdl;
G.D     = zeros(20000, 24);   G.n = 0;   G.tDraw = -inf;   G.tRec = -inf;
G.show  = B('animate', 1) > 0.5;
G.every = B('animate_every', 0.5);
G.win   = B('gcs_window', 90);
G.scale = B('boat_scale', 1.0);
G.lat0  = B('lat0', 35.1862095);
G.lon0  = B('lon0', 128.5665903);
G.TP    = B('TP', struct());
[G.dLat, G.dLon] = deg_per_m(G.lat0);
G.names = {'GateFollow','HoldWP1','DockApproach','DockAlign','DockCrab','DockExit', ...
           'SearchRed','SearchGreen','SearchYellow','HoldWP2','Avoid','Finish'};
G.kor   = {'게이트 통과','WP1 위치유지','도크 접근','도크 자세 맞춤','옆걸음 접안','도크 이탈', ...
           '빨강 부표 선회','초록 부표 선회','노랑 부표 선회','WP2 위치유지','장애물 회피','종료'};
G.mcol  = lines(7);  G.mcol = [G.mcol; G.mcol(1:5, :)];
if ~G.show, return; end

delete(findall(0, 'Type', 'figure', 'Tag', 'KB_gcs'));
scr = get(0, 'ScreenSize');
w = min(1560, scr(3) - 40);   h = min(900, scr(4) - 100);
G.fig = figure('Name', 'KABOAT 자율운항 GCS', 'NumberTitle', 'off', 'Tag', 'KB_gcs', ...
               'Color', 'w', 'Position', [scr(3) - w - 10, 50, w, h]);

% --- 위성지도 ---------------------------------------------------------
G.gx = geoaxes(G.fig, 'Position', [0.060 0.300 0.440 0.660]);
G.basemap = 'none';
for b = {B('basemap_name', 'satellite'), 'satellite', 'topographic', 'none'}
    try, geobasemap(G.gx, b{1}); drawnow; G.basemap = b{1}; break; catch, end
end
hold(G.gx, 'on');
[la, lo] = ll(G, [-50 36], [-80 15]);
geolimits(G.gx, la, lo);
G.gx.LatitudeLabel.String = '';   G.gx.LongitudeLabel.String = '';

W = kb_world();
th = linspace(0, 2*pi, 25);
for k = 1:size(W.circ, 1)                         % 부표 · 돔 · 기둥
    [a, o] = ll(G, W.circ(k,1) + W.circ(k,3)*cos(th), W.circ(k,2) + W.circ(k,3)*sin(th));
    geoplot(G.gx, a, o, '-', 'Color', [1 1 1], 'LineWidth', 1.0);
end
for k = 1:size(W.caps, 1)                         % 차단벽 · 도크 벽
    [a, o] = ll(G, W.caps(k,[1 3]), W.caps(k,[2 4]));
    geoplot(G.gx, a, o, '-', 'Color', [0.95 0.95 0.95], 'LineWidth', 3);
end
TP = G.TP;
if isfield(TP, 'gate_wp')                         % 계획 경로 (점선)
    [a, o] = ll(G, TP.gate_wp(:,1), TP.gate_wp(:,2));
    geoplot(G.gx, a, o, ':', 'Color', [0.7 0.9 1], 'LineWidth', 1.2);
    [a, o] = ll(G, TP.obs_wp(:,1), TP.obs_wp(:,2));
    geoplot(G.gx, a, o, ':', 'Color', [0.7 0.9 1], 'LineWidth', 1.2);
    bc = [1 0.2 0.2; 0.2 1 0.3; 1 0.95 0.1];      % 탐색 부표 — 색 · 선회 원
    for k = 1:3
        [a, o] = ll(G, TP.buoy(k,1) + TP.R_orbit*cos(th), TP.buoy(k,2) + TP.R_orbit*sin(th));
        geoplot(G.gx, a, o, '--', 'Color', bc(k,:), 'LineWidth', 1.0);
        [a, o] = ll(G, TP.buoy(k,1), TP.buoy(k,2));
        geoplot(G.gx, a, o, 'o', 'MarkerSize', 7, 'MarkerFaceColor', bc(k,:), 'MarkerEdgeColor', 'k');
    end
    wb = [TP.wp1_buoy; TP.wp2_buoy];               % 위치유지 링 (5 m)
    for k = 1:2
        [a, o] = ll(G, wb(k,1) + 5*cos(th), wb(k,2) + 5*sin(th));
        geoplot(G.gx, a, o, '-', 'Color', [1 0.6 0.15], 'LineWidth', 1.4);
    end
    be = TP.bay_e(TP.bay);                         % 지정 베이
    [a, o] = ll(G, [22.5 29.5 29.5 22.5 22.5], be + [-4.3 -4.3 4.3 4.3 -4.3]);
    geoplot(G.gx, a, o, '-', 'Color', [0.2 1 0.4], 'LineWidth', 1.6);
end
G.hTrail = geoplot(G.gx, NaN, NaN, '-', 'Color', [1.00 0.90 0.10], 'LineWidth', 2.0);
G.hRef   = geoplot(G.gx, NaN, NaN, 'x', 'Color', [1 0.3 1], 'MarkerSize', 12, 'LineWidth', 2.5);
G.hHull  = geoplot(G.gx, NaN, NaN, '-', 'Color', [0.10 0.95 1.00], 'LineWidth', 2.2);
G.hHead  = geoplot(G.gx, NaN, NaN, '-', 'Color', [1.00 0.20 0.20], 'LineWidth', 2.0);
G.hHref  = geoplot(G.gx, NaN, NaN, '--', 'Color', [1.00 0.60 0.60], 'LineWidth', 1.5);
title(G.gx, '노랑 항적 · 하늘색 선체 · 빨강 선수 방향 (점선 = 지령 선수각) · 분홍 × 위치 지령', 'FontSize', 10);

% --- 임무 상태 판 -----------------------------------------------------
axS = axes('Parent', G.fig, 'Position', [0.015 0.015 0.230 0.235], 'XLim', [0 1], 'YLim', [0 1], ...
           'XTick', [], 'YTick', [], 'Box', 'on');
G.hModeBg = patch(axS, [0 1 1 0], [0.62 0.62 1 1], [0.9 0.9 0.9], 'EdgeColor', 'none');
G.hMode   = text(axS, 0.5, 0.86, '대기', 'HorizontalAlignment', 'center', 'FontSize', 20, ...
                 'FontWeight', 'bold', 'Interpreter', 'none');
G.hMode2  = text(axS, 0.5, 0.68, 'Stateflow : -', 'HorizontalAlignment', 'center', 'FontSize', 11, ...
                 'Interpreter', 'none');
G.hChain  = text(axS, 0.03, 0.48, '', 'FontSize', 9, 'Interpreter', 'none', 'VerticalAlignment', 'top', ...
                 'FontName', 'Consolas');
axT = axes('Parent', G.fig, 'Position', [0.255 0.015 0.265 0.235], 'XLim', [0 1], 'YLim', [0 1], ...
           'XTick', [], 'YTick', [], 'Box', 'on', 'Color', [0.97 0.98 1.00]);
G.txt = text(axT, 0.03, 0.96, 'Simulink 에서 Run 을 누르면 값이 들어온다.', 'FontSize', 10, ...
             'Interpreter', 'none', 'VerticalAlignment', 'top');

% --- 지령 대 실제 그래프 넷 --------------------------------------------
x0 = 0.585;  wd = 0.395;  ht = 0.175;  yb = [0.785 0.550 0.315 0.075];
ttl = {'선수각 [deg] — 지령 \psi_{ref} 대 실제 \psi', '전후 속도 u [m/s] — 지령 대 실제', ...
       '횡 속도 v [m/s] — 지령 대 실제 (옆걸음 접안)', '위치 [m] — 지령 x_{ref} · y_{ref} 대 실제 (위치제어 중)'};
for k = 1:4
    G.ax(k) = axes('Parent', G.fig, 'Position', [x0 yb(k) wd ht]); %#ok<LAXES>
    hold(G.ax(k), 'on');  grid(G.ax(k), 'on');  box(G.ax(k), 'on');
    title(G.ax(k), ttl{k}, 'FontSize', 10);
end
xlabel(G.ax(4), '시간 [s]');
cR = [0.86 0.08 0.08];  cK = [0.15 0.15 0.15];
G.hPr = plot(G.ax(1), NaN, NaN, '--', 'Color', cK, 'LineWidth', 1.2);
G.hP  = plot(G.ax(1), NaN, NaN, '-',  'Color', cR, 'LineWidth', 1.5);
legend(G.ax(1), {'지령', '실제'}, 'Location', 'northwest', 'FontSize', 8);
set(G.ax(1), 'YLim', [-200 200], 'YTick', -180:90:180);
G.hUr = plot(G.ax(2), NaN, NaN, '--', 'Color', cK, 'LineWidth', 1.2);
G.hU  = plot(G.ax(2), NaN, NaN, '-',  'Color', cR, 'LineWidth', 1.5);
legend(G.ax(2), {'u 지령', 'u 실제'}, 'Location', 'northwest', 'FontSize', 8);
G.hVr = plot(G.ax(3), NaN, NaN, '--', 'Color', cK, 'LineWidth', 1.2);
G.hV  = plot(G.ax(3), NaN, NaN, '-',  'Color', cR, 'LineWidth', 1.5);
legend(G.ax(3), {'v 지령', 'v 실제'}, 'Location', 'northwest', 'FontSize', 8);
cB = [0.11 0.31 0.85];  cG = [0.05 0.58 0.53];
G.hXr = plot(G.ax(4), NaN, NaN, '--', 'Color', cB, 'LineWidth', 1.1);
G.hX  = plot(G.ax(4), NaN, NaN, '-',  'Color', cB, 'LineWidth', 1.5);
G.hYr = plot(G.ax(4), NaN, NaN, '--', 'Color', cG, 'LineWidth', 1.1);
G.hY  = plot(G.ax(4), NaN, NaN, '-',  'Color', cG, 'LineWidth', 1.5);
legend(G.ax(4), {'x 지령', 'x 북', 'y 지령', 'y 동'}, 'Location', 'northwest', 'FontSize', 8, 'NumColumns', 2);
drawnow
end

function G = rebuild(G)
D = G.D;  n = G.n;  m = G.mdl;
G = build(m);  G.D = D;  G.n = n;
end

% =====================================================================
function draw(G, v)
D  = G.D(1:G.n, :);
tt = v(24);
md = min(max(round(v(10)), 1), 12);

%  지도
st = max(1, floor(G.n/3000));                     % 항적 점이 많으면 솎아서 그린다
[a, o] = ll(G, D(1:st:end, 1), D(1:st:end, 2));
set(G.hTrail, 'LatitudeData', a, 'LongitudeData', o);
Lh = 2.45*G.scale;  Bh = 1.23*G.scale;
bx = Lh*[-1 -1 0.45 1 0.45 -1];   by = Bh*[1 -1 -1 0 1 1];
c = cos(v(3));  s = sin(v(3));
[a, o] = ll(G, v(1) + bx*c - by*s, v(2) + bx*s + by*c);
set(G.hHull, 'LatitudeData', a, 'LongitudeData', o);
[a, o] = ll(G, v(1) + [0 6]*c, v(2) + [0 6]*s);
set(G.hHead, 'LatitudeData', a, 'LongitudeData', o);
[a, o] = ll(G, v(1) + [0 6]*cos(v(12)), v(2) + [0 6]*sin(v(12)));
set(G.hHref, 'LatitudeData', a, 'LongitudeData', o);
if v(17) > 0.5
    [a, o] = ll(G, v(15), v(16));
    set(G.hRef, 'LatitudeData', a, 'LongitudeData', o);
else
    set(G.hRef, 'LatitudeData', NaN, 'LongitudeData', NaN);
end

%  임무 상태 — Stateflow 상태 이름을 그대로 띄운다
set(G.hModeBg, 'FaceColor', 0.55 + 0.45*G.mcol(md, :));
set(G.hMode,  'String', sprintf('%d  %s', md, G.names{md}));
bn = {'미정', '서 1', '가운데 2', '동 3'};
set(G.hMode2, 'String', sprintf('%s   (sub %d · 도킹 베이 %s)', G.kor{md}, round(v(11)), ...
                                bn{min(max(round(v(23)), 0), 3) + 1}));
ch = '';
for k = 1:12
    if k < md, mk = '✓'; elseif k == md, mk = '▶'; else, mk = '·'; end
    ch = [ch sprintf('%s%-2d', mk, k)]; %#ok<AGROW>
    if k == 6, ch = [ch newline]; end %#ok<AGROW>
end
set(G.hChain, 'String', ch);

%  현재값 · 판정량
e = atan2(sin(v(12) - v(3)), cos(v(12) - v(3)))*180/pi;
set(G.txt, 'String', { ...
    sprintf('t = %.1f s   (%d 분 %04.1f 초)', tt, floor(tt/60), mod(tt, 60)), ...
    sprintf('북 x %+7.2f m   동 y %+7.2f m', v(1), v(2)), ...
    sprintf('선수각 %+6.1f°  지령 %+6.1f°  오차 %+5.1f°', wrap(v(3)), wrap(v(12)), e), ...
    sprintf('u %+5.2f (지령 %+5.2f)   v %+5.2f (지령 %+5.2f) m/s', v(4), v(13), v(5), v(14)), ...
    sprintf('선회율 %+5.1f °/s   속력 %4.2f m/s', v(6)*180/pi, hypot(v(4), v(5))), ...
    sprintf('추력  좌 %+4.0f  우 %+4.0f  선수 %+4.0f N', v(7), v(8), v(9)), ...
    sprintf('목표까지 %5.2f m   선회 %4.2f 바퀴   %s', v(18), v(19), ternary(v(17) > 0.5, '위치제어', 'LOS/선회'))});

%  그래프 — 최근 win 초
i0 = find(D(:, 24) >= tt - G.win, 1);  if isempty(i0), i0 = 1; end
E = D(i0:end, :);  T = E(:, 24);
set(G.hPr, 'XData', T, 'YData', cut(wrap(E(:, 12))));
set(G.hP,  'XData', T, 'YData', cut(wrap(E(:, 3))));
set(G.hUr, 'XData', T, 'YData', E(:, 13));   set(G.hU, 'XData', T, 'YData', E(:, 4));
set(G.hVr, 'XData', T, 'YData', E(:, 14));   set(G.hV, 'XData', T, 'YData', E(:, 5));
xr = E(:, 15);  yr = E(:, 16);  po = E(:, 17) < 0.5;  xr(po) = NaN;  yr(po) = NaN;
set(G.hXr, 'XData', T, 'YData', xr);   set(G.hX, 'XData', T, 'YData', E(:, 1));
set(G.hYr, 'XData', T, 'YData', yr);   set(G.hY, 'XData', T, 'YData', E(:, 2));
te = 15*ceil(max(tt, 1)/15);
xl = [max(0, te - G.win), te];
if ~isequal(get(G.ax(1), 'XLim'), xl), set(G.ax, 'XLim', xl); end
pad_y(G.ax(2), E(:, [4 13]), 0.5);
pad_y(G.ax(3), E(:, [5 14]), 0.5);
pad_y(G.ax(4), E(:, [1 2]), 20);
end

% =====================================================================
function d = wrap(a)
d = atan2(sin(a), cos(a))*180/pi;
end

function y = cut(y)
y([false; abs(diff(y)) > 180]) = NaN;             % ±180 을 건너뛰는 자리에서 선을 끊는다
end

function [lat, lon] = ll(G, x_n, y_n)
lat = G.lat0 + x_n*G.dLat;
lon = G.lon0 + y_n*G.dLon;
end

function [dLat, dLon] = deg_per_m(lat0)
a  = 6378137.0;   f = 1/298.257223563;   e2 = f*(2 - f);
W  = 1 - e2*sind(lat0)^2;
M  = a*(1 - e2)/W^1.5;
N  = a/sqrt(W);
dLat = rad2deg(1/M);
dLon = rad2deg(1/(N*cosd(lat0)));
end

function val = base_or(nm, def)
val = def;
try
    if evalin('base', sprintf('exist(''%s'',''var'')', nm)) == 1, val = evalin('base', nm); end
catch
end
end

function pad_y(ax, D, step)
lo = min(D(:));   hi = max(D(:));
if ~isfinite(lo) || ~isfinite(hi), return; end
yl = [step*floor((lo - 0.05*step)/step), step*ceil((hi + 0.05*step)/step)];
if yl(2) <= yl(1), yl(2) = yl(1) + step; end
if ~isequal(get(ax, 'YLim'), yl), set(ax, 'YLim', yl); end
end

function s = ternary(c, a, b)
if c, s = a; else, s = b; end
end
