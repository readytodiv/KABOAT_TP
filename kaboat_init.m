function kaboat_init(mdl)
%KABOAT_INIT  모델의 InitFcn — Run 을 누르면 블록 파라미터를 읽기 전에 먼저 돈다
%
%   1. 경로와 설정   이 폴더를 경로에 넣고 setup.m 을 돌린다
%   2. VRX 준비      (KABOAT_vrx 만) Domain ID · 토픽 확인 · RTF 측정 → 페이싱
%   3. GCS           위성지도 창을 첫 스텝 전에 세운다
%
%   TP_manual/TP_manual_init.m 의 순서를 그대로 따랐다 (과목 제공물)

mdl  = char(mdl);
here = fileparts(get_param(mdl, 'FileName'));
if isempty(here), here = fileparts(mfilename('fullpath')); end
addpath(here);

if ~isequal(getappdata(0, 'KB_skip_setup'), true)
    evalin('base', 'setup');
end
evalin('base', 'clear log_kb');
B = @(v) evalin('base', v);

if endsWith(mdl, '_vrx')
    dom = B('ros_domain_id');
    setenv('ROS_DOMAIN_ID', dom);
    try
        prof = getpref('ROS_Toolbox', 'ROS_NetworkAddress_Profiles');
        dom_prof = double(prof{1}.DomainID);
        if ~isempty(dom_prof) && dom_prof ~= str2double(dom)
            error('kaboat:domain', ['Simulink ROS 프로필의 Domain ID 는 %d, setup.m 은 %s 이다.\n' ...
                  '  시뮬레이션 탭 -> ROS 네트워크 에서 Domain ID 를 %s 로 바꾸고 다시 Run'], dom_prof, dom, dom);
        end
    catch e
        if strcmp(e.identifier, 'kaboat:domain'), rethrow(e); end
    end

    fprintf('\n[%s] VRX 준비 1/2 — ROS_DOMAIN_ID = %s, 토픽 확인\n', mdl, getenv('ROS_DOMAIN_ID'));
    tl   = ros2('topic', 'list');
    need = {'/wamv/thrusters/bow/thrust', '/wamv/sensors/gps/gps/fix', ...
            '/wamv/sensors/position/ground_truth_odometry'};
    miss = need(~ismember(need, tl));
    if ~isempty(miss)
        error('kaboat:notopic', ['토픽이 보이지 않는다 : %s\n' ...
              '  - WSL 에서 bash run_all.sh 를 실행했는가\n' ...
              '  - 그 터미널의 ROS_DOMAIN_ID 가 %s 인가'], strjoin(miss, ', '), dom);
    end
    fprintf('     OK — 토픽 %d 개\n', numel(tl));

    fprintf('[%s] VRX 준비 2/2 — RTF 측정 (10 초)\n', mdl);
    nd = ros2node(sprintf('/kb_rtf_probe_%d', randi(9999)));
    sb = ros2subscriber(nd, need{3}, 'nav_msgs/Odometry');
    m0 = receive(sb, 15);   w = tic;
    t0 = double(m0.header.stamp.sec) + double(m0.header.stamp.nanosec)*1e-9;
    pause(10);
    m1 = receive(sb, 15);   tw = toc(w);
    t1 = double(m1.header.stamp.sec) + double(m1.header.stamp.nanosec)*1e-9;
    clear sb nd
    RTF = (t1 - t0)/tw;
    assignin('base', 'KB_RTF', RTF);
    %  페이싱은 계산 시간만큼 목표보다 늦게 돈다 (이 PC 실측 : 목표의 77~85 %). 그만큼 목표를 올려
    %  모델 빠르기 = 가제보 RTF 가 되게 한다. 끝에 찍히는 동기 점검 k 를 보고 setup.m 의 pace_boost 를 고친다
    boost = B('pace_boost');
    set_param(mdl, 'EnablePacing', 'on', 'PacingRate', sprintf('%.3f', min(max(RTF*boost, 0.1), 1.0)));
    assignin('base', 'animate_every', max(B('animate_every'), 1.0));
    fprintf('     배 위치 (북 %.2f, 동 %.2f) m,  RTF = %.3f — 페이싱 비율로 둔다\n', ...
            m0.pose.pose.position.y, m0.pose.pose.position.x, RTF);
end

kb_gcs('init', mdl);
setappdata(0, 'KB_wall0', tic);        % 동기 점검 k 를 재려고 — 모델이 실제로 얼마나 빨리 돌았는가 (kaboat_stop)
end
