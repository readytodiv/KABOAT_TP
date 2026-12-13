function q = kb_time_ratio(S)
%KB_TIME_RATIO  기록으로 잰 시간 비율 — 모델 1 초 동안 가제보는 몇 초 흘렀나
%
%   q = kb_time_ratio(S)     S = kb_report 결과 (runs/runN/result.mat 의 S, 주행 기록 S.L 포함)
%
%   q = 실제로 지나간 거리 / 오도메트리 속력을 모델 시각으로 적분한 거리   (출발 ~ 종료 게이트)
%   1 이면 두 시각이 같다. 1 보다 작으면 모델 시각이 빨리 흘렀다 (모델 시각으로 잰 시간이 실제보다 길다)
%   과목 동기 점검 k (kaboat_stop) 는 시작 10 초의 가제보 RTF 만 보므로, 주행 중 어긋남은 이것으로 본다
%   오프라인 모델은 1.000 이 나온다 — 재는 방법 확인용 (docs/report.md 2 절)

L = S.L;
w = L.t <= min(S.finish_t, inf);                    % 종료 게이트가 없으면 (NaN) 기록 전체
t = L.t(w);
d = hypot(diff(L.x_true(w)), diff(L.y_true(w)));    % 실제 위치 (ground truth) 로 잰 이동거리 [m]
U = hypot(L.u(w), L.v(w));                          % 오도메트리 속력 — 가제보 시각 기준 [m/s]
q = sum(d) / sum(U(1:end-1) .* diff(t));
end
