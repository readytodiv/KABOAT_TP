function R = kb_tally(runs_dir)
%KB_TALLY  가제보 반복 시행 집계표 — runs/runN/result.mat 를 읽어 runs/README.md 를 쓴다
%
%   kb_tally               % 이 저장소의 runs/
%   R = kb_tally(dir)      % 회차별 값도 구조체로 돌려준다
%
%   result.mat 의 S 는 그 회차가 끝날 때 kaboat_stop → kb_report 가 주행 기록(log_kb)에서 잰 값이다.
%   S.L 에 주행 기록 자체가 들어 있어 kb_report 로 다시 잴 수 있다.
%   접촉은 두 가지로 센다
%     계산  선체 사각형과 장애물 사이 최소 거리가 0 미만으로 들어간 횟수 (kb_report)
%     센서  가제보 접촉 센서 /vrx/contacts 가 남긴 contacts.csv 의 줄 수 (rec_gazebo.py)
%   임무 점수 = 종료 시각 [s] + 접촉 × 30 s   (과목 계획서의 규정 식, 낮을수록 좋다)
%   runs/failed/ 의 시행은 동기 점검(k ≤ 1.08)을 못 넘어 집계에서 뺀 것 — 표 끝에 따로 적는다
%   시간 비율 = 실제로 지나간 거리 / 오도메트리 속력의 모델 시각 적분 (kb_time_ratio). 1 이면 모델 시각 = 가제보 시각

if nargin < 1, runs_dir = fullfile(fileparts(mfilename('fullpath')), 'runs'); end
nm = {'GateFollow','HoldWP1','DockApproach','DockAlign','DockCrab','DockExit', ...
      'SearchRed','SearchGreen','SearchYellow','HoldWP2','Avoid','Finish'};

R  = readRuns(runs_dir, 'run*');
Fl = readRuns(fullfile(runs_dir, 'failed'), '*');
[~, o] = sort([R.n]);  R = R(o);

F  = [R.finish];  T = reshape([R.t_enter], 12, []).';  RM = reshape([R.rms], 4, []).';
NC = max([R.contacts; R.gzc], [], 1);           % 계산 · 센서 가운데 큰 쪽
SC = F + 30*NC;
mmss = @(t) sprintf('%d:%02d', floor(t/60), round(mod(t, 60)));
pm   = @(v, f) sprintf([f ' ± ' f], mean(v), std(v));

f = fopen(fullfile(runs_dir, 'README.md'), 'w', 'n', 'UTF-8');
w = @(varargin) fprintf(f, varargin{:});
w('# 가제보 반복 시행 집계 — %d 회\n\n', numel(R));
w('- 같은 설정(`setup.m`)으로 `GZ_RTF=0.45 bash run_all.sh` → `KABOAT_vrx` Run 을 %d 번. 회차 사이에 가제보를 끄고 다시 띄움\n', numel(R));
w('- 이 파일은 `kb_tally` 가 `runN/result.mat` 에서 만든다. 회차별 원문은 `runN/summary.txt`, 항적은 `runN/track.png`, GCS 마지막 화면은 `runN/gcs_end.png`\n');
w('- 시각은 Simulink 모델 시각 [s] (과목 정의). 동기 점검 k (= 시작 10 초의 가제보 RTF / 모델 빠르기) 는 1.08 이하. 주행 내내의 어긋남은 기록으로 잰 **시간 비율** (`kb_time_ratio`, 1 이면 두 시각이 같음) 로 본다 — 2 번 표 끝 열\n');
w('- 접촉은 두 가지로 셈 — 선체 사각형과 장애물 사이 최소 거리가 0 미만인 횟수(`kb_report`), 가제보 접촉 센서 `/vrx/contacts` 보고 건수(`runN/contacts.csv`)\n');
w('- 평균 ± 표준편차는 표본 표준편차 (n − 1)\n\n');

w('## 1. 구간별 진입 시각 [s]\n\n| 회차 |');
for k = 2:12, w(' %s |', nm{k}); end
w(' 종료 게이트 |\n|---|'); for k = 1:12, w('---|'); end; w('\n');
for r = R
    w('| %d |', r.n); for k = 2:12, w(' %.1f |', r.t_enter(k)); end
    w(' **%.1f (%s)** |\n', r.finish, mmss(r.finish));
end
w('| **평균 ± 표준편차** |'); for k = 2:12, w(' %s |', pm(T(:,k), '%.1f')); end
w(' **%s** |\n', pm(F, '%.1f'));

w('\n## 2. 구간별 성공 여부\n\n');
w('| 회차 | 게이트 (항로 6 · 진입 · 종료) | WP1 | WP2 | 도킹 베이 · 진입 | 옆걸음 자세오차 · \\|u\\| 최대 · \\|v\\|>0.3 | 선회 빨강 · 초록 · 노랑 [바퀴] | 장애물 최소 여유 | 접촉 (계산 · 센서) | 경계 | 동기 k | 시간 비율 |\n');
w('|---|---|---|---|---|---|---|---|---|---|---|---|\n');
for r = R
    w('| %d | %d/8 | %s | %s | %d · %s | %.2f° · %.3f m/s · %.1f s | %+.2f · %+.2f · %+.2f | %.2f m | %d · %d | %s | %.3f | %.3f |\n', ...
      r.n, r.gates, ok(~isnan(r.hold(1))), ok(~isnan(r.hold(2))), r.bay, ok(r.berth), r.crab, r.laps, r.clr, ...
      r.contacts, r.gzc, pick(r.dq, '이탈', '안 넘음'), r.k, r.q);
end

w('\n## 3. 실시간 플롯 성능 (정상상태 RMS)\n\n');
w('계측 구간 = 출발 ~ 종료 게이트 (`kb_report`). 그 뒤 Finish 제자리 유지는 넣지 않는다 — 넣으면 오래 돌릴수록 RMS 가 작아진다.\n\n');
w('| 회차 | 선수각 [°] (≤5) | 전진속도 u [m/s] (≤0.2) | 횡속도 v [m/s] (≤0.15) | 위치 xy [m] (≤1.0) |\n|---|---|---|---|---|\n');
for r = R, w('| %d | %.2f | %.3f | %.3f | %.2f |\n', r.n, r.rms); end
w('| **평균 ± 표준편차** | %s | %s | %s | %s |\n', pm(RM(:,1), '%.2f'), pm(RM(:,2), '%.3f'), pm(RM(:,3), '%.3f'), pm(RM(:,4), '%.2f'));

w('\n## 4. 규정 식 임무 점수 — 종료 시각 + 접촉 × 30 s (낮을수록 좋음)\n\n| 회차 | 종료 시각 [s] | 접촉 | 임무 점수 [s] |\n|---|---|---|---|\n');
for q = 1:numel(R), w('| %d | %.1f | %d | %.1f |\n', R(q).n, F(q), NC(q), SC(q)); end
w('| **평균 ± 표준편차** | %s | %s | **%s** |\n', pm(F, '%.1f'), pm(NC, '%.1f'), pm(SC, '%.1f'));

if ~isempty(Fl)
    w('\n## 5. 버린 시행 — 동기 점검 실패 (집계에서 뺌)\n\n');
    w('끝까지 돌았지만 모델이 가제보보다 느리게 돌아(k > 1.08) 모델 시각을 가제보 시각으로 볼 수 없어 뺐다. 회차별 설정 · 문제 · 고친 것은 [`failed/README.md`](failed/README.md).\n\n');
    w('| 폴더 | 동기 k | 종료 시각 [s] | 장애물 최소 여유 | 접촉 (계산 · 센서) |\n|---|---|---|---|---|\n');
    for r = Fl
        w('| `failed/%s` | %.3f | %.1f | %.2f m | %d · %d |\n', r.name, r.k, r.finish, r.clr, r.contacts, r.gzc);
    end
end

w('\n## %d. 요약\n\n', 5 + ~isempty(Fl));
allok = all([R.gates] == 8) && all(~isnan([R.hold])) && all([R.berth]) && all(abs([R.laps]) >= 1) && ...
        all(NC == 0) && ~any([R.dq]) && ~any(isnan(F));
if allok
    w('- **%d 회 모두 12 상태 완주** — 게이트 8/8 (항로 6 · 진입 · 종료), WP1·WP2 성공, 지정 베이(%d) 선택·진입, 세 색 1 회전 이상, 접촉 0 (계산·센서 둘 다), 경계 이탈 없음\n', ...
      numel(R), mode([R.bay]));
else
    w('- 완주 %d / %d 회 — 회차별 성공 여부는 2 번 표\n', sum(~isnan(F)), numel(R));
end
if max(F) <= 450, tl = '모두 7 분 30 초 안';
elseif mean(F) <= 900, tl = '**7 분 30 초(450 s) 는 못 맞춤**, 15 분 안';
else, tl = '15 분 넘김'; end
w('- 종료 시각 %s s (%s), 가장 빠름 %.1f s, 가장 느림 %.1f s — %s\n', pm(F, '%.1f'), mmss(mean(F)), min(F), max(F), tl);
lim = [5 0.2 0.15 1.0];  okn = sum(RM <= lim, 1);
w('- RMS 기준 안에 든 회차 — 선수각 %d/%d · u %d/%d · v %d/%d · 위치 %d/%d\n', [okn; repmat(numel(R), 1, 4)]);
w('- 장애물 최소 여유 가장 작은 값 %.2f m · 임무 점수 %s s\n', min([R.clr]), pm(SC, '%.1f'));
Q = [R.q];
if all(Q < 1), qs = sprintf('모델 시각이 가제보 시각보다 %.0f ~ %.0f %% 빨리 흘렀다', 100*(1 - max(Q)), 100*(1 - min(Q)));
else, qs = '1 을 넘는 회차가 있다 — 그 회차는 모델 시각이 느리게 흘렀다'; end
w('- 동기 — 과목 k %.3f ~ %.3f (≤ 1.08). 기록으로 잰 시간 비율 %.3f ~ %.3f — %s. 종료 시각 × 비율 ≈ 가제보 시각 %s s (`docs/report.md` 2 절)\n', ...
  min([R.k]), max([R.k]), min(Q), max(Q), qs, pm(F .* Q, '%.1f'));
fclose(f);
fprintf('runs/README.md — %d 회 집계, 버린 시행 %d\n', numel(R), numel(Fl));
end

% ---------------------------------------------------------------------
function R = readRuns(d0, pat)
    R = struct([]);
    if ~isfolder(d0), return; end
    d = dir(fullfile(d0, pat));  d = d([d.isdir] & ~startsWith({d.name}, '.') & ~strcmp({d.name}, 'failed'));
    for q = 1:numel(d)
        p = fullfile(d0, d(q).name);
        if ~isfile(fullfile(p, 'result.mat')), continue; end
        L = load(fullfile(p, 'result.mat'));  S = L.S;
        r = struct();
        r.name = d(q).name;  r.n = sscanf(d(q).name, 'run%d');
        if isempty(r.n), r.n = NaN; end
        %  게이트 8 개 (요구조건 집계 기준) = 항로 6 쌍 + 장애물 진입 게이트 + 종료 게이트
        r.t_enter = S.t_enter;  r.finish = S.finish_t;
        r.gates = sum(S.gate) + (isfield(S, 'entry_ok') && S.entry_ok) + ~isnan(S.finish_t);
        r.hold = S.hold_t;  r.bay = S.bay;  r.berth = S.berth_in;
        r.crab = [S.crab_psi S.crab_u S.crab_v_time];  r.laps = S.laps;
        r.clr = S.clear_min;  r.contacts = S.contacts;  r.dq = S.dq;
        r.rms = [S.rms_psi S.rms_u S.rms_v S.rms_xy];
        r.k = NaN;  if isfield(S, 'k'), r.k = S.k; end
        if isnan(r.k)                                % k 를 못 남긴 시행은 폴더 이름(…_k1.30)에서
            t = regexp(r.name, 'k(\d+\.\d+)', 'tokens', 'once');
            if ~isempty(t), r.k = str2double(t{1}); end
        end
        r.q = NaN;  if isfield(S, 'L') && ~isempty(S.L), r.q = kb_time_ratio(S); end   % 기록으로 잰 시간 비율
        r.gzc = NaN;
        c = fullfile(p, 'contacts.csv');
        if isfile(c), r.gzc = numel(splitlines(strtrim(fileread(c)))) - 1; end
        R = [R r]; %#ok<AGROW>
    end
end

function s = ok(b), if b, s = '성공'; else, s = '실패'; end, end
function s = pick(c, a, b), if c, s = a; else, s = b; end, end
