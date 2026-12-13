function kb_save_run(n, contacts_csv)
%KB_SAVE_RUN  방금 끝난 KABOAT_vrx 주행을 runs/runN/ 에 남긴다 — kb_tally 가 이것들을 모아 집계표를 만든다
%
%   >> kb_save_run(6)                    % Run 이 끝난 뒤 (StopFcn 이 KB_last 를 남긴 다음)
%   >> kb_save_run(6, 'contacts.csv')    % 가제보 접촉 센서 기록(과목 rec_gazebo.py)이 있으면 같이
%   >> kb_tally                          % runs/README.md 다시 쓰기
%
%   남기는 것
%     result.mat   요약 S (kaboat_stop → kb_report 가 잰 값, 동기 점검 k) — S.L 에 주행 기록 자체
%     summary.txt  kb_report 원문 + 동기 점검 k (+ 접촉 센서 건수)
%     track.png    항적 (색 = Stateflow 상태)
%     gcs_end.png  GCS 마지막 화면

here = fileparts(mfilename('fullpath'));
o = fullfile(here, 'runs', sprintf('run%d', n));
if ~isfolder(o), mkdir(o); end

S = evalin('base', 'KB_last');
D = evalin('base', 'log_kb');
save(fullfile(o, 'result.mat'), 'S');

txt = evalc('kb_report(D, sprintf(''KABOAT_vrx — 가제보 %d 회차'', n));');
if isfield(S, 'k')
    txt = [txt sprintf('  동기 점검 : 모델 빠르기 %.3f · 가제보 RTF %.3f → k = %.3f   (1.08 이하면 정상)\n', S.pace, S.rtf, S.k)];
end
if nargin > 1 && isfile(contacts_csv)
    copyfile(contacts_csv, fullfile(o, 'contacts.csv'));
    nc = numel(splitlines(strtrim(fileread(contacts_csv)))) - 1;
    txt = [txt sprintf('  가제보 접촉 센서(/vrx/contacts) 보고 : %d 건\n', nc)];
end
fid = fopen(fullfile(o, 'summary.txt'), 'w', 'n', 'UTF-8');  fwrite(fid, txt, 'char');  fclose(fid);

kb_plot(S, fullfile(o, 'track.png'));          % 파일로 쓰고 창은 닫는다
g = kb_gcs();
if ~isempty(g) && isvalid(g), exportgraphics(g, fullfile(o, 'gcs_end.png'), 'Resolution', 100); end
fprintf('%s 에 남김 — kb_tally 로 집계표를 다시 만든다\n', o);
end
