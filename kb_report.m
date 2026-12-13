function S = kb_report(D, mdl)
%KB_REPORT  주행 기록 log_kb 로 채점 항목을 스스로 재 본다 (요구조건 4 장 A · B 기준)
%
%   S = kb_report(log_kb)          % 오프라인 · VRX 공통
%
%   재는 것
%     구간별 진입 시각 (Stateflow 상태가 바뀐 시각)
%     게이트 6 쌍 — 순서대로, 부표 사이로 지났는가
%     위치유지 — 부표 5 m 이내 · 0.1 m/s 이하 · 5 s
%     옆걸음 도킹 — 자세오차 ≤ 5°, |u| ≤ 0.25 m/s, |v| > 0.3 m/s 가 2 s 이상, 베이 안에 들었는가
%     탐색 — 색마다 몇 바퀴, 어느 방향
%     접촉 여유 — 선체 사각형과 장애물 사이 최소 거리 (0 보다 작으면 접촉)
%     가상경계선 — 장애물 구간에서 선체가 경계를 넘었는가 (넘으면 실격)

if nargin < 2, mdl = ''; end
tags = {'x_n','y_n','psi','u','v','r','FL','FR','FB', ...
        'mode','sub','psi_ref','u_cmd','v_cmd','x_ref','y_ref','pos_on', ...
        'd_tgt','laps','x_true','y_true','valid','bay','t'};
for k = 1:numel(tags), L.(tags{k}) = D(:, k); end
ok = L.valid > 0.5;
for k = 1:numel(tags), L.(tags{k}) = L.(tags{k})(ok); end
t = L.t;  x = L.x_n;  y = L.y_n;  psi = L.psi;  md = round(L.mode);
TP = evalin('base', 'TP');
W  = kb_world();
names = {'GateFollow','HoldWP1','DockApproach','DockAlign','DockCrab','DockExit', ...
         'SearchRed','SearchGreen','SearchYellow','HoldWP2','Avoid','Finish'};
S = struct();

fprintf('\n===== 주행 요약 %s =====\n', mdl);
fprintf('  주행 시간 %.1f s,  마지막 상태 %d %s\n', t(end) - t(1), md(end), names{max(md(end),1)});

%% 구간별 진입 시각
S.t_enter = nan(1, 12);
for k = 1:12
    i = find(md == k, 1);
    if ~isempty(i), S.t_enter(k) = t(i); end
end
fprintf('  상태 진입 시각 [s] :');
for k = 1:12, fprintf(' %s %.1f |', names{k}, S.t_enter(k)); end
fprintf('\n');

%% 게이트 6 쌍
G = [-26.0 0.0; -20.5 2.6; -15.0 2.6; -9.5 0.0; -4.0 -2.6; 1.5 -2.6];
S.gate = false(1, 6);  last = 0;
for k = 1:6
    i = find(x(1:end-1) < G(k,1) & x(2:end) >= G(k,1), 1);
    if ~isempty(i) && i > last
        S.gate(k) = abs(y(i) - G(k,2)) < 4.5 - 0.75;   last = i;
    end
end
fprintf('  게이트 통과 : %s  (%d / 6)\n', mat2str(double(S.gate)), sum(S.gate));

%% 위치유지 — 부표에서 5 m · 0.1 m/s · 5 s
U = hypot(L.u, L.v);  dt = [0; diff(t)];
bu = {TP.wp1_buoy, TP.wp2_buoy};
S.hold_t = nan(1, 2);
for k = 1:2
    d = hypot(x - bu{k}(1), y - bu{k}(2));
    h = 0;
    for i = 1:numel(t)
        if d(i) <= 5.0 && U(i) <= 0.1, h = h + dt(i); else, h = 0; end
        if h >= 5.0, S.hold_t(k) = t(i); break; end
    end
    fprintf('  WP%d 위치유지 : %s\n', k, ternary(~isnan(S.hold_t(k)), sprintf('성공 (t = %.1f s)', S.hold_t(k)), '실패'));
end

%% 옆걸음 도킹 (상태 5 DockCrab 전체)
c = md == 5;
if any(c)
    ep = abs(atan2(sin(psi(c) - TP.psi_dock), cos(psi(c) - TP.psi_dock)))*180/pi;
    S.crab_psi = max(ep);  S.crab_u = max(abs(L.u(c)));
    tv = sum(dt(c & abs(L.v) > 0.3));
    S.crab_v_time = tv;
    i = find(c, 1, 'last');
    S.bay = round(L.bay(i));                    % 차트가 고른 베이
    kb = S.bay;  if kb < 1 || kb > 3, kb = TP.bay; end
    be = TP.bay_e(kb);
    inside = x(i) - 1.23 > 22.5 && x(i) + 1.23 < 29.5 && abs(y(i) - be) + 2.45 < 4.0;
    S.berth_in = inside;
    fprintf('  도킹 베이 : 차트가 고른 베이 %d (동 %+.1f m),  기본(setup) 베이 %d\n', S.bay, be, TP.bay);
    fprintf('  옆걸음 : 자세오차 최대 %.2f° (≤5)  |u| 최대 %.3f m/s (≤0.25)  |v|>0.3 인 시간 %.1f s (≥2)  베이 안 %s\n', ...
            S.crab_psi, S.crab_u, tv, ternary(inside, '예', '아니오'));
else
    fprintf('  옆걸음 : 상태 5 에 들지 못함\n');
end

%% 탐색 — 부표 둘레 방위의 누적 변화
col = {'빨강','초록','노랑'};
S.laps = zeros(1, 3);
for k = 1:3
    c = md == 6 + k;
    if ~any(c), fprintf('  %s : 상태에 들지 못함\n', col{k}); continue; end
    th = unwrap(atan2(y(c) - TP.buoy(k,2), x(c) - TP.buoy(k,1)));
    S.laps(k) = (th(end) - th(1)) / (2*pi);
    fprintf('  %s 선회 : %+.2f 바퀴 (%s, 규정 %s)\n', col{k}, S.laps(k), ...
            ternary(S.laps(k) > 0, '시계', '반시계'), ternary(TP.turn_dir(k) > 0, '시계', '반시계'));
end

%% 접촉 여유 — 선체 사각형 둘레의 점들과 장애물 사이
idx = 1:max(1, round(0.2/median(diff(t)))):numel(t);
[px, py] = hullPts(W.hull);
clr = inf(numel(idx), 1);  who = zeros(numel(idx), 1);
for j = 1:numel(idx)
    i = idx(j);
    cs = cos(psi(i));  sn = sin(psi(i));
    PN = x(i) + cs*px - sn*py;   PE = y(i) + sn*px + cs*py;
    dc = sqrt((PN - W.circ(:,1).').^2 + (PE - W.circ(:,2).').^2) - W.circ(:,3).';
    [m1, a1] = min(min(dc, [], 1));
    dk = inf(1, size(W.caps,1));
    for q = 1:size(W.caps,1)
        dk(q) = min(segDist(PN, PE, W.caps(q,1:2), W.caps(q,3:4))) - W.caps(q,5);
    end
    [m2, a2] = min(dk);
    if m1 < m2, clr(j) = m1; who(j) = a1; else, clr(j) = m2; who(j) = -a2; end
end
[S.clear_min, jm] = min(clr);
S.contacts = sum(diff([0; clr < 0]) == 1);
ep = find(diff([0; clr < 0]) == 1);
for q = 1:numel(ep)
    j = ep(q);  j2 = j;
    while j2 < numel(clr) && clr(j2+1) < 0, j2 = j2 + 1; end
    fprintf('    접촉 %d : t = %.1f~%.1f s, 상태 %s, 장애물 %d, 깊이 %.2f m\n', q, t(idx(j)), t(idx(j2)), ...
            names{max(md(idx(j)),1)}, who(j), min(clr(j:j2)));
end
fprintf('  최소 여유 %.2f m (t = %.1f s, 상태 %s, 장애물 %d)   접촉 %d 회\n', ...
        S.clear_min, t(idx(jm)), names{max(md(idx(jm)),1)}, who(jm), S.contacts);

%% 가상경계선 — 장애물 구간 안에 들어온 뒤 선체 점이 경계를 넘으면 실격
b = W.bound;  S.dq = false;
for j = 1:numel(idx)
    i = idx(j);
    if md(i) ~= 11, continue; end
    cs = cos(psi(i));  sn = sin(psi(i));
    PN = x(i) + cs*px - sn*py;   PE = y(i) + sn*px + cs*py;
    inE = PE > b(3) & PE < b(4);
    if any(inE & (PN < b(1) | PN > b(2))), S.dq = true; break; end
end
fprintf('  가상경계선 : %s\n', ternary(S.dq, '** 넘었다 (실격) **', '안 넘음'));

%% 종료 게이트 — 계측은 여기서 끝난다 (과목 계획서: 4 구간의 끝이 계측 종료 시점)
i = find(y(1:end-1) > -70 & y(2:end) <= -70, 1);
S.finish_t = nan;
if ~isempty(i) && x(i) > -44 + 0.75 && x(i) < -34 - 0.75, S.finish_t = t(i); end
win = t <= ternary(isnan(S.finish_t), inf, S.finish_t);

%% 실시간 플롯 넷의 성능 기준 (요구조건 4-D2) — 지령 대 실제 RMS
%   출발 ~ 종료 게이트만 잰다 (win). 그 뒤 Finish 제자리 유지는 오차가 거의 0 이라 넣으면
%   오래 돌릴수록 RMS 가 작아진다 — 5 회 집계 첫 판은 560 s 까지 넣어 선수각 4.51° 로 낮게 나왔다
%   정상상태만 본다
%     상태가 바뀐 뒤 5 s 는 뺀다 (지령이 계단으로 바뀌는 과도 구간)
%     선수각 : 지난 5 s 동안 지령이 10° 안에서만 움직인 때 (계단·모서리 뒤 과도 구간을 뺌).
%              부표 선회(7~9)는 지령이 일정한 비율로 도는 경사 입력이므로 넣는다
%     위치   : 위치유지 상태에서 지령점 R_hold 안에 처음 든 뒤부터 (다가오는 구간을 뺌)
chg = [true; diff(md) ~= 0];
tc  = t(chg);   ic = cumsum(chg);   ts = t - tc(ic);    % 지금 상태에 든 뒤 지난 시간
ss  = ts > 5 & win;
n5  = max(1, round(5/median(diff(t))));
pu  = unwrap(L.psi_ref);
rg  = movmax(pu, [n5 0]) - movmin(pu, [n5 0]);
sp  = ss & (rg < 10*pi/180 | (md >= 7 & md <= 9));
e   = atan2(sin(L.psi_ref - psi), cos(L.psi_ref - psi))*180/pi;
S.rms_psi = sqrt(mean(e(sp).^2));
S.rms_u   = sqrt(mean((L.u_cmd(ss) - L.u(ss)).^2));
c5 = md == 5 & ss;
S.rms_v   = sqrt(mean((L.v_cmd(c5) - L.v(c5)).^2));
ch = false(size(t));
for k = [2 10]
    i0 = find(md == k & L.pos_on > 0.5 & hypot(L.x_ref - x, L.y_ref - y) < TP.R_hold, 1);
    i1 = find(md == k & win, 1, 'last');
    if ~isempty(i0), ch(i0:i1) = true; end
end
S.rms_xy  = sqrt(mean((L.x_ref(ch) - x(ch)).^2 + (L.y_ref(ch) - y(ch)).^2));
fprintf('  플롯 RMS : 선수각 %.2f° (≤5, 정상상태 %.0f%%)  u %.3f m/s (≤0.2)  v 옆걸음 %.3f m/s (≤0.15)  위치유지 xy %.2f m (≤1.0)\n', ...
        S.rms_psi, 100*sum(sp)/max(1, sum(win)), S.rms_u, S.rms_v, S.rms_xy);

%% 진입 게이트 — 장애물 구간 입구 (동 -30, 북 -10 빨강 ~ -20 초록). 요구조건의 게이트 8 개 = 항로 6 + 진입 + 종료
i = find(y(1:end-1) > -30 & y(2:end) <= -30 & md(1:end-1) >= 10, 1);
S.entry_ok = ~isempty(i) && x(i) > -20 + 0.75 && x(i) < -10 - 0.75;
if S.entry_ok, fprintf('  진입 게이트 : 통과 (t = %.1f s)\n', t(i));
else,          fprintf('  진입 게이트 : 통과 못 함\n'); end

%% 종료 게이트 (위에서 잰 값)
fprintf('  종료 게이트 : %s\n', ternary(~isnan(S.finish_t), sprintf('통과 (t = %.1f s, %d 분 %.0f 초)', ...
        S.finish_t, floor(S.finish_t/60), mod(S.finish_t, 60)), '통과 못 함'));
S.L = L;
end

% ---------------------------------------------------------------------
function [px, py] = hullPts(H)
    a = H(1)/2;  b = H(2)/2;
    s = linspace(-1, 1, 15);
    px = [a*s, a*s, -a*ones(1,7), a*ones(1,7)];
    py = [b*ones(1,15), -b*ones(1,15), b*linspace(-1,1,7), b*linspace(-1,1,7)];
    px = px(:);  py = py(:);            % 열 — 장애물(행)과 바로 견준다
end

function d = segDist(PN, PE, A, B)
    v = B - A;  w2 = v*v.';
    tt = ((PN - A(1))*v(1) + (PE - A(2))*v(2)) / w2;
    tt = min(max(tt, 0), 1);
    d = hypot(PN - (A(1) + tt*v(1)), PE - (A(2) + tt*v(2)));
end

function s = ternary(c, a, b)
    if c, s = a; else, s = b; end
end
