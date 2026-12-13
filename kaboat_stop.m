function S = kaboat_stop(mdl)
%KABOAT_STOP  모델의 StopFcn — 추력을 0 으로 돌려놓고 주행 요약을 찍는다
%
%   VRX 의 추진기 플러그인은 명령이 끊기면 마지막 값을 유지한다. 그래서 끝에서 0 을 보낸다
%   요약은 kb_report.m 이 log_kb 에서 계산한다 (구간별 시각 · 위치유지 · 옆걸음 · 접촉 여유)

mdl = char(mdl);
if endsWith(mdl, '_vrx')
    try
        nd = ros2node(sprintf('/kb_stop_%d', randi(9999)));
        for side = {'left', 'right', 'bow'}
            pb  = ros2publisher(nd, ['/wamv/thrusters/' side{1} '/thrust'], 'std_msgs/Float64');
            msg = ros2message(pb);   msg.data = 0;
            for k = 1:5, send(pb, msg); pause(0.05); end
        end
        clear pb nd
        fprintf('\n[%s] 추력 셋을 0 으로 돌려놓았다\n', mdl);
    catch e
        warning('kaboat:stop', '추력 0 을 보내지 못했다 (%s)', e.message);
    end
end
S = kb_gcs('result');
if evalin('base', 'exist(''log_kb'',''var'')') == 1
    try
        D = evalin('base', 'log_kb');
        S = kb_report(D, mdl);
        %  동기 점검 (과목 TP_manual_stop.m 과 같은 정의) — k = 가제보 RTF / 모델 빠르기.
        %  1.08 을 넘으면 모델이 가제보를 못 따라간 것이다. 그 주행의 시각은 믿지 않는다
        if endsWith(mdl, '_vrx') && isappdata(0, 'KB_wall0') && evalin('base', 'exist(''KB_RTF'',''var'')') == 1
            S.pace = (D(end, 24) - D(1, 24)) / toc(getappdata(0, 'KB_wall0'));
            S.rtf  = evalin('base', 'KB_RTF');
            S.k    = S.rtf / S.pace;
            fprintf('  동기 점검 : 모델 빠르기 %.3f · 가제보 RTF %.3f → k = %.3f   (1.08 이하면 정상)\n', S.pace, S.rtf, S.k);
        end
        assignin('base', 'KB_last', S);
    catch e
        warning('kaboat:report', '요약을 만들지 못했다 (%s)', e.message);
    end
end
end
