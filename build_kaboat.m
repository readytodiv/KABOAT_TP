function build_kaboat(which)
% BUILD_KABOAT  KABOAT 종합임무 자율운항 모델 둘을 만든다 — 모델이 깨지면 이 한 줄로 되돌린다
%
%     >> build_kaboat            % 둘 다
%     >> build_kaboat offline    % KABOAT_offline.slx 만 (가제보 없이, 운동방정식)
%     >> build_kaboat vrx        % KABOAT_vrx.slx 만     (가제보 해양누리 월드)
%
%   두 모델은 최상위에서 한 자리만 다르다 (쌍둥이)
%     offline : Mission → Guidance → Control → Allocation → MotionModel          → [태그]
%     vrx     : Mission → Guidance → Control → Allocation → Thrusters …가제보… Navigation → [태그]
%
%   상자마다 하는 일
%     Mission      Stateflow 차트 하나(MissionFSM)가 12 상태로 전 구간을 돌린다. 판단은 여기만 한다
%     Guidance     지금 상태에 맞는 기준값을 만든다 — LOS · 위치유지점 · 접안점 · 선회 벡터필드
%                  그리고 차트가 볼 판정량(거리 · 속력 · 자세오차 · 바퀴 수)을 낸다
%     Control      외부 루프(위치 P) + 내부 루프(전후·횡 속도 PI, 선수각 P–D) → 요구 힘 X · Y · N
%     Allocation   X · Y · N 을 세 추진기(좌·우·선수)로 나눈다 (6주차 배분식)
%     MotionModel  3 자유도 운동방정식 (offline)
%     Thrusters    /wamv/thrusters/{left,right,bow}/thrust 발행 (vrx)
%     Navigation   GPS → 위치, 오도메트리 → 선수각·속도 (vrx)
%     GCS          위성지도 · 현재 모드 · 실시간 플롯 넷 (kb_gcs.m)
%     Logging      log_kb 로 남긴다
%
%   출처 — 과목 자료에서 가져와 고친 곳
%     Allocation · Navigation · Thrusters · MotionModel   60-텀프로젝트/TP_manual/build_tp_manual.m
%     위치 P · 속도 PI · 선수각 P–D 의 구조와 게인         8주차 build_w08_dock.m (6주차 구조)
%     LOS 식 · 선회 벡터필드 식                            8주차 WpManager · LoiterVF

    if nargin < 1, which = 'all'; end
    here = fileparts(mfilename('fullpath'));
    cd(here);
    evalin('base', 'setup');

    if any(strcmp(which, {'offline', 'all'}))
        build_one('KABOAT_offline', false);
    end
    if any(strcmp(which, {'vrx', 'all'}))
        load_system('ros2lib');
        build_one('KABOAT_vrx', true);
    end
end

% =====================================================================
function build_one(m, is_vrx)
    try, close_system(m, 0); catch, end
    if exist([m '.slx'], 'file'), delete([m '.slx']); end
    new_system(m);

    if is_vrx
        set_param(m, 'SolverType','Fixed-step', 'SolverName','FixedStepDiscrete', ...
                     'EnablePacing','on', 'PacingRate','1');
    else
        %  오프라인은 빨리 돌려 검증한다 (페이싱 끔). 실시간으로 보고 싶으면 EnablePacing 을 켠다
        set_param(m, 'SolverType','Fixed-step', 'SolverName','ode4', 'EnablePacing','off');
    end
    set_param(m, 'FixedStep','Ts', 'StopTime','T_end', 'SimulationMode','normal', ...
                 'ReturnWorkspaceOutputs','off');      % log_kb 를 베이스 워크스페이스에 바로 둔다
    set_param(m, 'PostLoadFcn', sprintf('addpath(fileparts(get_param(''%s'',''FileName'')));', m), ...
                 'InitFcn',     sprintf('kaboat_init(''%s'');', m), ...
                 'StopFcn',     sprintf('kaboat_stop(''%s'');', m));

    %  배치 — 왼쪽에서 오른쪽으로 한 줄. 포트 간격을 40 으로 맞춰 Guidance → Control → Allocation →
    %  추진기 사이 선이 곧게 이어지게 했다 (Guidance 출력 13 개 = 높이 520, Control 입력 8 개 = 높이 320)
    addMission(m,    [ 60 100 260 620]);
    addGuidance(m,   [440 100 640 620]);
    addControl(m,    [780 100 980 420]);
    addAllocation(m, [1100 100 1300 420]);
    if is_vrx
        addThrusters(m,  [1420 100 1620 420]);
        addNavigation(m, [1420 500 1620 620]);
        plant = 'Thrusters';
    else
        addMotionModel(m, [1420 100 1620 420]);
        plant = 'MotionModel';
    end
    addGcs(m,     [780 500 980 620]);
    addLogging(m, [1100 500 1300 620]);
    addAutoStop(m, [60 760 260 840]);   % Finish 에 든 뒤 stop_hold 초면 멈춘다 (되돌아가는 선 다섯 아래)
    %  포트를 붙이면 Simulink 가 상자 높이를 조금 바꾼다 — 자리를 다시 못 박고, 다음 상자의 첫 입력을
    %  앞 상자의 첫 출력 높이에 맞춘다 (그림 자리만 바꾼다. 선이 꺾이지 않게)
    set_param([m '/Mission'],  'Position', [ 60 100 260 620]);
    set_param([m '/Guidance'], 'Position', [440 100 640 620]);
    alignTo(m, 'Guidance', 'Control');  alignTo(m, 'Control', 'Allocation');  alignTo(m, 'Allocation', plant);

    %  Mission → (한 스텝 지연) → Guidance.  지연이 없으면 대수 루프다 —
    %  차트가 낸 mode 로 Guidance 가 판정량을 내고, 그 판정량이 다시 차트로 들어간다
    nm = {'ModeDly','SubDly','BayDly'};   ic = {'1','0','0'};
    yd = 100 + 520*([1 3 5]/6);           % Mission 출력 · Guidance 입력 세 포트의 높이
    for k = 1:3
        add_block('simulink/Discrete/Unit Delay', [m '/' nm{k}], ...
                  'Position', [320 yd(k)-15 360 yd(k)+15], ...
                  'InitialCondition', ic{k}, 'SampleTime','Ts');
        L(m, sprintf('Mission/%d', k), [nm{k} '/1']);
        L(m, [nm{k} '/1'], sprintf('Guidance/%d', k));
    end
    %  Guidance 의 판정량 다섯 → Mission. 되돌아가는 선 다섯이 겹치지 않게 아래로 한 칸씩 비켜 그린다
    %  (맨 위 path_end 가 가장 바깥 길, laps 가 가장 안쪽 길 — 이렇게 해야 서로 건너지 않는다)
    pg = get_param([m '/Guidance'], 'PortHandles');  pm = get_param([m '/Mission'], 'PortHandles');
    for k = 1:5
        a = get_param(pg.Outport(8 + k), 'Position');  b = get_param(pm.Inport(k), 'Position');
        d  = 14*(5 - k);
        xr = a(1) + 20 + d;  yb = 650 + d;  xl = b(1) - 20 - d;
        add_line(m, [a; xr a(2); xr yb; xl yb; xl b(2); b]);
    end
    %  Guidance 기준값 여덟 → Control → Allocation → 추진기
    for k = 1:8, L(m, sprintf('Guidance/%d', k), sprintf('Control/%d', k)); end
    for k = 1:3
        L(m, sprintf('Control/%d', k),    sprintf('Allocation/%d', k));
        L(m, sprintf('Allocation/%d', k), sprintf('%s/%d', plant, k));
    end

    add_block('built-in/Note', [m '/n1'], 'Position', [60 -60 60 -60], 'Text', ...
        ['KABOAT 종합임무 자율운항 — ' ternary(is_vrx, '가제보 해양누리 월드', '오프라인 (운동방정식)') newline ...
         'Mission(Stateflow 12 상태) → Guidance → Control → Allocation → ' plant newline ...
         '값은 setup.m 에서 고친다. Run 만 누르면 InitFcn(kaboat_init)이 설정·GCS 를 준비한다.']);
    save_system(m);
    close_system(m, 0);
    fprintf('  %s.slx 생성\n', m);
end

% =====================================================================
% 공통 헬퍼
% =====================================================================
function s = ternary(c, a, b)
    if c, s = a; else, s = b; end
end

function alignTo(m, a, b)
%  b 의 첫 입력 포트가 a 의 첫 출력 포트와 같은 높이가 되게 b 를 위아래로만 옮긴다
    pa = get_param([m '/' a], 'PortHandles');  pb = get_param([m '/' b], 'PortHandles');
    ya = get_param(pa.Outport(1), 'Position');  yb = get_param(pb.Inport(1), 'Position');
    p  = get_param([m '/' b], 'Position');      dy = ya(2) - yb(2);
    set_param([m '/' b], 'Position', p + [0 dy 0 dy]);
end

function ss = newSub(m, name, pos)
    ss = [m '/' name];
    add_block('simulink/Ports & Subsystems/Subsystem', ss, 'Position', pos);
    set_param(ss, 'ContentPreviewEnabled', 'off');   % 상자 속을 작게 비추지 않는다 — 최상위 그림에서 신호 이름이 잘 보이게
    delete_line(ss, 'In1/1', 'Out1/1');
    delete_block([ss '/In1']);
    delete_block([ss '/Out1']);
end

function inP(ss, name, k)
    y = 60 + (k-1)*60;
    add_block('simulink/Sources/In1', [ss '/' name], 'Port', num2str(k), 'Position', [20 y 50 y+14]);
end

function outP(ss, name, k, x)
    if nargin < 4, x = 1100; end
    y = 60 + (k-1)*60;
    add_block('simulink/Sinks/Out1', [ss '/' name], 'Port', num2str(k), 'Position', [x y x+30 y+14]);
end

function C(sys, name, value, x, y)
    add_block('simulink/Sources/Constant', [sys '/' name], 'Position', [x y x+110 y+30], 'Value', value);
end

function addFcn(sys, name, pos, code)
    add_block('simulink/User-Defined Functions/MATLAB Function', [sys '/' name], 'Position', pos);
    ch = sfroot().find('-isa','Stateflow.EMChart','Path',[sys '/' name]);
    ch.Script = code;
    set_param([sys '/' name], 'Position', pos);
end

function asParam(sys, name, dname)
%  MATLAB Function 의 입력 하나를 파라미터(베이스 워크스페이스의 같은 이름 변수)로 바꾼다
    ch = sfroot().find('-isa','Stateflow.EMChart','Path',[sys '/' name]);
    d  = ch.find('-isa','Stateflow.Data','Name',dname);
    d.Scope = 'Parameter';
end

function fcnTs(sys, name)
%  MATLAB Function 의 샘플 시간을 Ts 로 못 박는다 (영속 변수를 쓰는 블록)
    rt  = sfroot;
    ech = rt.find('-isa','Stateflow.EMChart','Path',[sys '/' name]);
    set(ech, 'ChartUpdate', 'DISCRETE', 'SampleTime', 'Ts');
end

function G(sys, tag, x, y, vis)
    if nargin < 5, vis = 'global'; end
    add_block('simulink/Signal Routing/Goto', [sys '/Go_' tag], ...
              'Position', [x y x+80 y+25], 'GotoTag', tag, 'TagVisibility', vis, 'ShowName','off');
end

function nm = F(sys, tag, x, y)
    k = 1;  nm = ['Fr_' tag];
    while getSimulinkBlockHandle([sys '/' nm]) > 0
        k = k + 1;  nm = sprintf('Fr_%s_%d', tag, k);
    end
    add_block('simulink/Signal Routing/From', [sys '/' nm], 'Position', [x y x+70 y+25], ...
              'GotoTag', tag, 'ShowName','off');
end

function L(sys, src, dst)
    add_line(sys, src, dst, 'autorouting','on');
end

function blk(sys, lib, name, pos, varargin)
    add_block(lib, [sys '/' name], 'Position', pos, varargin{:});
end

% =====================================================================
% Mission — Stateflow 차트 하나. 12 상태가 임무 사슬 순서대로 이어진다
%   입력  path_end · d_tgt · U · e_psi · laps   (Guidance 가 낸 판정량)
%   출력  mode (1~12) · sub (상태 안의 작은 단계 — 경유점을 지났는가)
% =====================================================================
function addMission(m, pos)
    ss = newSub(m, 'Mission', pos);
    ins = {'path_end','d_tgt','U','e_psi','laps'};
    for k = 1:5, inP(ss, ins{k}, k); end
    outP(ss, 'mode', 1, 900);  outP(ss, 'sub', 2, 900);  outP(ss, 'bay', 3, 900);

    add_block('sflib/Chart', [ss '/MissionFSM'], 'Position', [300 40 600 360]);
    ch = sfroot().find('-isa','Stateflow.Chart','Path',[ss '/MissionFSM']);
    ch.ActionLanguage = 'MATLAB';
    ch.ChartUpdate    = 'DISCRETE';
    ch.SampleTime     = 'Ts';

    for k = 1:5
        d = Stateflow.Data(ch);  d.Name = ins{k};  d.Scope = 'Input';  d.Port = k;
    end
    %  bay_seen — 인지 노드가 본 지정 표식의 베이 번호 (0 모름, 1·2·3). 어느 베이로 갈지는 차트가 정한다
    d = Stateflow.Data(ch);  d.Name = 'bay_seen';  d.Scope = 'Input';  d.Port = 6;
    d = Stateflow.Data(ch);  d.Name = 'mode';  d.Scope = 'Output';  d.Port = 1;  d.DataType = 'double';
    d = Stateflow.Data(ch);  d.Name = 'sub';   d.Scope = 'Output';  d.Port = 2;  d.DataType = 'double';
    d = Stateflow.Data(ch);  d.Name = 'bay';   d.Scope = 'Output';  d.Port = 3;  d.DataType = 'double';
    %  입출력은 모두 스칼라로 못 박는다 — bay 가 지연을 거쳐 되돌아오는 고리가 생겨 크기 추론이 안 됐다
    io = ch.find('-isa','Stateflow.Data');
    for q = 1:numel(io)
        if any(strcmp(io(q).Scope, {'Input','Output'})), io(q).Props.Array.Size = '1'; end
    end
    d = Stateflow.Data(ch);  d.Name = 'cnt';   d.Scope = 'Local';   d.DataType = 'double';
    d.Props.InitialValue = '0';
    d = Stateflow.Data(ch);  d.Name = 'tk';    d.Scope = 'Local';   d.DataType = 'double';
    d.Props.InitialValue = '0';
    d = Stateflow.Data(ch);  d.Name = 'TP';    d.Scope = 'Parameter';

    %  상태 정의 — {이름, en 동작, du 동작}
    %    tk  : 상태에 들어온 뒤 지난 스텝 수. 전이 조건마다 [tk > 2] 를 붙여
    %          앞 상태의 판정량(한 스텝 지연)이 새 상태를 곧바로 넘기지 못하게 한다
    %    cnt : "조건이 연속으로 참이었던 스텝 수" — 위치유지 5 초, 자세 맞춤 2 초 등을 센다
    TICK = 'tk = tk + 1;';
    holdDu = @(cond) sprintf(['du:\n' TICK '\nif %s\n    cnt = cnt + 1;\nelse\n    cnt = 0;\nend'], cond);
    S = {
      'GateFollow',   'mode = 1; sub = 0; tk = 0; bay = 0;',  ['du: ' TICK]
      'HoldWP1',      'mode = 2; sub = 0; tk = 0; cnt = 0;', [holdDu('d_tgt < TP.R_hold && U < TP.U_hold') ...
            sprintf(['\n%% 베이 결정 — 인지 번호를 굳힘, 늦으면 기본 베이\n' ...
                     'if bay < 0.5 && bay_seen > 0.5 && bay_seen < 3.5\n    bay = round(bay_seen);\nend\n' ...
                     'if bay < 0.5 && tk*TP.Ts > TP.T_bay\n    bay = TP.bay;\nend'])]
      'DockApproach', 'mode = 3; sub = 0; tk = 0;',  ['du: ' TICK]
      'DockAlign',    'mode = 4; sub = 0; tk = 0; cnt = 0;', holdDu('e_psi < TP.e_align && U < TP.U_hold && d_tgt < 1.0')
      'DockCrab',     'mode = 5; sub = 0; tk = 0; cnt = 0;', holdDu('d_tgt < TP.R_berth && U < TP.U_hold')
      'DockExit',     'mode = 6; sub = 0; tk = 0;',  ['du: ' TICK]
      'SearchRed',    'mode = 7; sub = 0; tk = 0;',  sprintf(['du:\n' TICK '\nif sub < 0.5 && tk > 2 && d_tgt < 3\n    sub = 1;\nend'])
      'SearchGreen',  'mode = 8; sub = 1; tk = 0;',  ['du: ' TICK]
      'SearchYellow', 'mode = 9; sub = 1; tk = 0;',  ['du: ' TICK]
      'HoldWP2',      'mode = 10; sub = 0; tk = 0; cnt = 0;', ...
            sprintf(['du:\n' TICK '\nif sub < 0.5 && tk > 2 && d_tgt < 3\n    sub = 1;\nend\n' ...
                     'if sub > 0.5 && d_tgt < TP.R_hold && U < TP.U_hold\n    cnt = cnt + 1;\nelse\n    cnt = 0;\nend'])
      'Avoid',        'mode = 11; sub = 0; tk = 0;', ['du: ' TICK]
      'Finish',       'mode = 12; sub = 0; tk = 0;', ['du: ' TICK]
      };
    %  전이 조건 — 상태 k 에서 k+1 로. 한 상태에 전이 하나 (임무 사슬이 곧 차트다)
    T = {
      '[tk > 2 && path_end > 0.5]'                    % 게이트 6 쌍을 지나 WP1 앞 6 m
      '[cnt*TP.Ts >= TP.T_hold && bay > 0.5]'         % WP1 링 안에서 정지 6 s, 베이 결정됨
      '[tk > 2 && d_tgt < 1.0 && U < 0.15]'           % 접근점 도착
      '[cnt*TP.Ts >= TP.T_align]'                     % 자세오차 < 3°, 정지 2 s
      '[cnt*TP.Ts >= TP.T_berth]'                     % 베이 안 접안점에서 정지 4 s
      '[tk > 2 && d_tgt < 1.0]'                       % 옆걸음으로 접근점까지 나옴
      '[tk > 2 && laps >= TP.laps_req && path_end > 0.5]'   % 빨강 1 회전 (시계), 초록 쪽 길이 트임
      '[tk > 2 && laps >= TP.laps_req && path_end > 0.5]'   % 초록 1 회전 (시계), 노랑 쪽 길이 트임
      '[tk > 2 && laps >= TP.laps_req && path_end > 0.5]'   % 노랑 1 회전 (반시계), WP2 쪽 길이 트임
      '[cnt*TP.Ts >= TP.T_hold]'                      % WP2 링 안에서 정지 6 s
      '[tk > 2 && path_end > 0.5]'                    % 종료 게이트 통과
      };

    %  배치 — 3 줄 뱀 모양 (1~4 →, 5~8 ←, 9~12 →)
    %    상자는 동작 글이 다 들어갈 크기, 가로 간격은 가장 긴 전이 조건(51 자)이 상자와 겹치지 않을 크기.
    %    줄마다 높이가 다르다 — 첫 줄은 HoldWP1 의 16 줄, 셋째 줄은 HoldWP2 의 12 줄이 들어가야 한다
    w = 310;  hr = [240 140 180];  gx = 290;  gy = 90;
    st = cell(12, 1);
    for k = 1:12
        row = floor((k-1)/4);  col = mod(k-1, 4);
        if row == 1, col = 3 - col; end
        s = Stateflow.State(ch);
        s.Name = S{k,1};
        s.LabelString = sprintf('%s\nen: %s\n%s', S{k,1}, S{k,2}, S{k,3});
        s.Position = [40 + col*(w+gx), 60 + sum(hr(1:row)) + row*gy, w, hr(row+1)];
        st{k} = s;
    end
    t0 = Stateflow.Transition(ch);
    t0.Destination = st{1};  t0.DestinationOClock = 0;
    t0.SourceEndPoint = [40 + w/2, 20];  t0.MidPoint = [40 + w/2, 40];
    for k = 1:11
        t = Stateflow.Transition(ch);
        t.Source = st{k};  t.Destination = st{k+1};
        rk = floor((k-1)/4);  rk1 = floor(k/4);
        if rk ~= rk1                       % 줄이 바뀐다 — 아래로
            t.SourceOClock = 6;  t.DestinationOClock = 0;
        elseif rk == 1                     % 둘째 줄은 왼쪽으로
            t.SourceOClock = 9;  t.DestinationOClock = 3;
        else
            t.SourceOClock = 3;  t.DestinationOClock = 9;
        end
        t.LabelString = T{k};
        %  조건 글 자리 — 기본은 화살촉 옆이라 다음 상자의 글과 겹쳤다. 가로 전이는 두 상자 사이 가운데
        %  선 위에, 세로 전이는 두 줄 사이 가운데 선 옆에 둔다 (동작과는 상관없는 그림 자리)
        a = st{k}.Position;  b = st{k+1}.Position;  lp = t.LabelPosition;
        lw = max(lp(3), 5.5*numel(T{k}));  lh = max(lp(4), 14);
        if rk ~= rk1
            xl = a(1) + a(3)/2;  yc = (a(2) + a(4) + b(2))/2;
            if xl > 40 + 2*(w + gx), x0 = xl - lw - 8; else, x0 = xl + 8; end   % 오른쪽 끝 열이면 선 왼쪽
            t.LabelPosition = [x0, yc - lh/2, lw, lh];
        else
            xc = (min(a(1) + a(3), b(1) + b(3)) + max(a(1), b(1)))/2;            % 두 상자 사이 빈칸 가운데
            t.LabelPosition = [xc - lw/2, a(2) + a(4)/2 - lh - 4, lw, lh];
        end
    end

    for k = 1:5, L(ss, [ins{k} '/1'], sprintf('MissionFSM/%d', k)); end
    F(ss, 'bay_seen', 60, 400);   L(ss, 'Fr_bay_seen/1', 'MissionFSM/6');
    L(ss, 'MissionFSM/1', 'mode/1');
    L(ss, 'MissionFSM/2', 'sub/1');
    L(ss, 'MissionFSM/3', 'bay/1');
    G(ss, 'mode', 700, 420);   L(ss, 'MissionFSM/1', 'Go_mode/1');
    G(ss, 'sub',  700, 470);   L(ss, 'MissionFSM/2', 'Go_sub/1');
    G(ss, 'bay',  700, 520);   L(ss, 'MissionFSM/3', 'Go_bay/1');
end

% =====================================================================
% Guidance — 상태 번호를 받아 기준값과 판정량을 만든다 (판단은 하지 않는다)
%   입력  mode · sub (한 스텝 지연된 것),  항법량은 태그로
%   출력  1 psi_ref 2 u_ref 3 x_ref 4 y_ref 5 pos_on 6 u_lim 7 v_lim
%         8 path_end 9 d_tgt 10 U 11 e_psi 12 laps
% =====================================================================
function addGuidance(m, pos)
    ss = newSub(m, 'Guidance', pos);
    inP(ss, 'mode', 1);  inP(ss, 'sub', 2);  inP(ss, 'bay', 3);
    outs = {'psi_ref','u_ref','x_ref','y_ref','pos_on','u_lim','v_lim','r_ref', ...
            'path_end','d_tgt','U','e_psi','laps'};
    for k = 1:numel(outs), outP(ss, outs{k}, k, 900); end
    nav = {'x_n','y_n','psi','u','v'};
    for k = 1:5, F(ss, nav{k}, 60, 250 + (k-1)*50); end

    addFcn(ss, 'GuidanceLaw', [300 40 600 760], guidanceCode());
    asParam(ss, 'GuidanceLaw', 'TP');
    %  영속 변수(웨이포인트 번호 · 바퀴 수)를 쓰므로 이산 주기 Ts 로 못 박는다
    fcnTs(ss, 'GuidanceLaw');

    L(ss, 'mode/1', 'GuidanceLaw/1');
    L(ss, 'sub/1',  'GuidanceLaw/2');
    L(ss, 'bay/1',  'GuidanceLaw/3');
    for k = 1:5, L(ss, ['Fr_' nav{k} '/1'], sprintf('GuidanceLaw/%d', k+3)); end
    for k = 1:numel(outs), L(ss, sprintf('GuidanceLaw/%d', k), [outs{k} '/1']); end
    tg = {'psi_ref',1; 'x_ref',3; 'y_ref',4; 'pos_on',5; 'd_tgt',10; 'laps',13};
    for k = 1:size(tg,1)
        G(ss, tg{k,1}, 700, 800 + (k-1)*45);
        L(ss, sprintf('GuidanceLaw/%d', tg{k,2}), ['Go_' tg{k,1} '/1']);
    end
end

function src = guidanceCode()
src = strjoin({
'function [psi_ref, u_ref, x_ref, y_ref, pos_on, u_lim, v_lim, r_ref, path_end, d_tgt, U, e_psi, laps] = ...'
'         GuidanceLaw(mode, sub, bay, x_n, y_n, psi, u, v, TP)'
'%#codegen'
'% 유도 — 미션 상태(mode)에 맞는 기준값을 내고, 차트가 볼 판정량을 계산한다.'
'%   판단(다음 상태로 갈지)은 하지 않는다. 그것은 Mission/MissionFSM 한 곳에만 있다.'
'%'
'%   mode  1 GateFollow   게이트 중심을 잇는 길을 LOS 로 따라감'
'%         2 HoldWP1      WP1 위치유지 (멀면 LOS 로 다가가고, 6 m 안이면 위치제어)'
'%         3 DockApproach 지정 베이 앞 접근점으로 (위치제어, 선수각은 접안 자세)'
'%         4 DockAlign    접근점에서 자세를 맞추고 멈춤'
'%         5 DockCrab     순수 옆걸음으로 베이 안 접안점까지 — 전후 속도를 묶는다'
'%         6 DockExit     옆걸음으로 접근점까지 빠져나옴'
'%         7~9 Search*    빨강 · 초록 · 노랑 부표 선회 (벡터필드). sub 0 은 경유점으로'
'%         10 HoldWP2     경유점 → WP2 위치유지'
'%         11 Avoid       장애물 구간 통로 중심을 잇는 길을 LOS 로'
'%         12 Finish      종료점에서 위치 유지'
''
'persistent idx m_prev acc th_prev armed near'
'if isempty(idx)'
'    idx = 1; m_prev = 0; acc = 0; th_prev = 0; armed = 0; near = 0;'
'end'
'if mode ~= m_prev            % 상태가 바뀌면 기억을 지운다'
'    idx = 1; acc = 0; th_prev = 0; armed = 0; near = 0; m_prev = mode;'
'end'
''
'U = sqrt(u*u + v*v);'
'psi_ref = psi;  u_ref = 0;  x_ref = x_n;  y_ref = y_n;  pos_on = 0;'
'u_lim = TP.u_dp;  v_lim = TP.v_dp;  path_end = 0;  d_tgt = 0;  laps = 0;  r_ref = 0;'
'%   도킹 베이 — 차트가 정한 번호 (1 서 · 2 가운데 · 3 동). 아직 0 이면 기본 베이'
'kb = TP.bay;'
'if bay > 0.5 && bay < 3.5, kb = round(bay); end'
'bay_e = TP.bay_e(kb);'
''
'if mode < 1.5                                        % 1 GateFollow'
'    [psi_ref, idx, d_tgt] = los(TP.gate_wp, idx, x_n, y_n, TP.Delta, TP.R_sw_gate);'
'    u_ref = TP.gate_u;'
'    n = size(TP.gate_wp, 1);'
'    if idx >= n - 1 && d_tgt < TP.R_near, path_end = 1; end'
'elseif mode < 2.5                                    % 2 HoldWP1'
'    [psi_ref, u_ref, x_ref, y_ref, pos_on, d_tgt, near] = holdPoint(TP.wp1, TP.hold_psi1, x_n, y_n, near, TP);'
'elseif mode < 4.5                                    % 3 DockApproach · 4 DockAlign'
'    x_ref = TP.app_n;  y_ref = bay_e;  psi_ref = TP.psi_dock;  pos_on = 1;'
'    %   WP1 부표 옆에서 곧장 접근점(북동)으로 가면 선미 모서리가 부표에 0.13 m 까지 붙었다.'
'    %   부표를 3.5 m 지나 북쪽으로 벗어날 때까지는 위치유지점의 동 좌표를 지키며 북향으로 똑바로 올라간다'
'    %   (오프라인 5 차 시험)'
'    if x_n < TP.wp1_buoy(1) + 3.5, psi_ref = TP.hold_psi1;  y_ref = TP.wp1(2); end'
'    d_tgt = hypot(x_ref - x_n, y_ref - y_n);'
'elseif mode < 6.5                                    % 5 DockCrab · 6 DockExit'
'    if mode < 5.5, x_ref = TP.berth_n; else, x_ref = TP.app_n; end'
'    y_ref = bay_e;  psi_ref = TP.psi_dock;  pos_on = 1;'
'    u_lim = TP.u_crab;  v_lim = TP.v_crab;'
'    if mode > 5.5, v_lim = TP.v_dp; end              %   나올 때는 채점 대상이 아니므로 조금 빨리'
'    d_tgt = hypot(x_ref - x_n, y_ref - y_n);'
'elseif mode < 9.5                                    % 7~9 Search'
'    k = round(mode) - 6;'
'    if sub < 0.5                                     %   경유점으로'
'        psi_ref = atan2(TP.red_via(2) - y_n, TP.red_via(1) - x_n);'
'        u_ref = TP.transit_u;'
'        d_tgt = hypot(TP.red_via(1) - x_n, TP.red_via(2) - y_n);'
'    else                                             %   선회 — 벡터필드 (8주차 LoiterVF 식 30)'
'        dx = x_n - TP.buoy(k,1);  dy = y_n - TP.buoy(k,2);'
'        r  = max(sqrt(dx*dx + dy*dy), 1e-6);'
'        th = atan2(dy, dx);                          %   부표에서 본 배의 방위 (북에서 시계 +)'
'        pc = TP.p_c * TP.turn_dir(k);                %   + 시계, - 반시계'
'        chi = th + atan2(pc*r, -(r - TP.R_orbit));'
'        psi_ref = atan2(sin(chi), cos(chi));'
'        %   원에서 멀면(2R 밖) 이동 속도로 다가가고, 원에 가까워질수록 선회 속도로 줄인다'
'        a = min(1, max(0, (r - 2*TP.R_orbit) / TP.R_orbit));'
'        u_ref = TP.orbit_u + a*(TP.transit_u - TP.orbit_u);'
'        %   원을 도는 선회율 — 선수각 고리의 앞먹임. 원 가까이에서만 건다'
'        %   (멀리서도 걸면 다가가는 동안 배가 제자리 고리를 그렸다 — 오프라인 2 차 시험)'
'        wr = max(0, 1 - abs(r - TP.R_orbit)/(0.5*TP.R_orbit));'
'        r_ref = wr * TP.turn_dir(k) * u_ref / TP.R_orbit;'
'        d_tgt = abs(r - TP.R_orbit);'
'        %   바퀴 수 — 궤도에 올라탄 뒤부터 방위 변화를 모은다. 규정 방향으로 돈 만큼만 센다'
'        if armed < 0.5'
'            if abs(r - TP.R_orbit) <= 0.5*TP.R_orbit'
'                armed = 1;  th_prev = th;  acc = 0;'
'            end'
'        else'
'            dth = atan2(sin(th - th_prev), cos(th - th_prev));'
'            acc = acc + dth;  th_prev = th;'
'        end'
'        laps = max(0, TP.turn_dir(k)*acc) / (2*pi);'
'        %   떠나도 되는가 — 다음 목표로 곧장 가는 선이 지금 부표에서 R_clear 넘게 떨어질 때만.'
'        %   빨강 북쪽에서 초록으로 곧장 꺾었더니 그 선이 빨강 부표를 지나 배가 부표에 걸려'
'        %   370 s 동안 갇혔다 (가제보 1 차 시험). 차트는 laps 와 이 값(path_end)을 함께 본다'
'        if k < 2.5, T = TP.buoy(k+1,:); else, T = TP.wp2_via; end'
'        PT = [T(1) - x_n, T(2) - y_n];  PB = [-dx, -dy];'
'        s = min(max((PB(1)*PT(1) + PB(2)*PT(2)) / max(PT(1)^2 + PT(2)^2, 1e-6), 0), 1);'
'        if hypot(s*PT(1) - PB(1), s*PT(2) - PB(2)) > TP.R_clear, path_end = 1; end'
'    end'
'elseif mode < 10.5                                   % 10 HoldWP2'
'    if sub < 0.5'
'        psi_ref = atan2(TP.wp2_via(2) - y_n, TP.wp2_via(1) - x_n);'
'        u_ref = TP.transit_u;'
'        d_tgt = hypot(TP.wp2_via(1) - x_n, TP.wp2_via(2) - y_n);'
'    else'
'        [psi_ref, u_ref, x_ref, y_ref, pos_on, d_tgt, near] = holdPoint(TP.wp2, TP.hold_psi2, x_n, y_n, near, TP);'
'    end'
'elseif mode < 11.5                                   % 11 Avoid'
'    [psi_ref, idx, d_tgt] = los(TP.obs_wp, idx, x_n, y_n, TP.obs_Delta, TP.R_sw);'
'    u_ref = TP.obs_u;'
'    if y_n < TP.finish_e, path_end = 1; end'
'else                                                 % 12 Finish'
'    n = size(TP.obs_wp, 1);'
'    x_ref = TP.obs_wp(n,1);  y_ref = TP.obs_wp(n,2);  psi_ref = TP.hold_psi2;  pos_on = 1;'
'    d_tgt = hypot(x_ref - x_n, y_ref - y_n);'
'end'
''
'e = atan2(sin(psi_ref - psi), cos(psi_ref - psi));'
'e_psi = abs(e) * 180/pi;'
'%   먼저 돌고 나서 간다 — 선수각 오차가 크면 속도를 cos(e) 만큼 줄인다 (최소 40 %).'
'%   초록 → 노랑으로 넘어갈 때 1.5 m/s 로 180° 를 돌며 반경 10 m 고리를 그렸다 (오프라인 6 차 시험)'
'if pos_on < 0.5, u_ref = u_ref * max(0.4, cos(e)); end'
'end'
''
'% ---------------------------------------------------------------------'
'function [chi, k, d_end] = los(W, k, x, y, Delta, Rsw)'
'% LOS 경로 추종 (5주차). 구간 k 는 W(k) -> W(k+1).'
'%   다음 점에 Rsw 안으로 들거나, 구간 끝의 수직선을 넘으면 다음 구간으로 간다'
'n = size(W, 1);'
'k = min(max(k, 1), n - 1);'
'for it = 1:3'
'    dN = W(k+1,1) - W(k,1);  dE = W(k+1,2) - W(k,2);'
'    Lk = sqrt(dN*dN + dE*dE);'
'    s  = ((x - W(k,1))*dN + (y - W(k,2))*dE) / Lk;      % 구간을 따라 온 거리'
'    dk = hypot(W(k+1,1) - x, W(k+1,2) - y);'
'    if k < n - 1 && (dk < Rsw || s > Lk)'
'        k = k + 1;'
'    end'
'end'
'a   = atan2(W(k+1,2) - W(k,2), W(k+1,1) - W(k,1));'
'y_e = -(x - W(k,1))*sin(a) + (y - W(k,2))*cos(a);      % 횡 오차 (우현 +)'
'chi = a - atan(y_e / Delta);'
'chi = atan2(sin(chi), cos(chi));'
'd_end = hypot(W(n,1) - x, W(n,2) - y);'
'end'
''
'% ---------------------------------------------------------------------'
'function [psi_ref, u_ref, x_ref, y_ref, pos_on, d, near] = holdPoint(P, psi_h, x, y, near, TP)'
'% 위치유지점. 멀면 그 점을 바라보고 다가가고(LOS), R_near 안에 한 번 들면 위치제어로 붙잡는다.'
'%   near 는 걸쇠다 — 한 번 들면 풀지 않는다 (경계에서 두 방식이 번갈아 떨리지 않게)'
'd = hypot(P(1) - x, P(2) - y);'
'if d < TP.R_near, near = 1; end'
'x_ref = P(1);  y_ref = P(2);'
'if near > 0.5'
'    psi_ref = psi_h;  u_ref = 0;  pos_on = 1;'
'else'
'    psi_ref = atan2(P(2) - y, P(1) - x);  u_ref = min(TP.transit_u, 0.3*d);  pos_on = 0;'
'end'
'end'
}, newline);
end

% =====================================================================
% Control — 외부 루프(위치 P) + 내부 루프(속도 PI 둘 · 선수각 P–D) → X · Y · N
%   입력  1 psi_ref 2 u_ref 3 x_ref 4 y_ref 5 pos_on 6 u_lim 7 v_lim,  항법량은 태그로
%   출력  X · Y · N
%   구조와 게인 — 8주차 OuterLoop · InnerLoop (6주차 동적위치제어)
% =====================================================================
function addControl(m, pos)
    ss = newSub(m, 'Control', pos);
    ins = {'psi_ref','u_ref','x_ref','y_ref','pos_on','u_lim','v_lim','r_ref'};
    for k = 1:8, inP(ss, ins{k}, k); end
    outP(ss, 'X', 1, 1400);  outP(ss, 'Y', 2, 1400);  outP(ss, 'N', 3, 1400);
    nav = {'x_n','y_n','psi','u','v','r'};
    for k = 1:6, F(ss, nav{k}, 60, 520 + (k-1)*50); end

    % ---- 외부 루프: 위치 오차 → 선체고정 → P → 속도 포화 ----
    blk(ss, 'simulink/Math Operations/Sum', 'ErrN', [200 100 230 130], 'Inputs','+-');
    blk(ss, 'simulink/Math Operations/Sum', 'ErrE', [200 160 230 190], 'Inputs','+-');
    L(ss, 'x_ref/1', 'ErrN/1');  L(ss, 'Fr_x_n/1', 'ErrN/2');
    L(ss, 'y_ref/1', 'ErrE/1');  L(ss, 'Fr_y_n/1', 'ErrE/2');
    addFcn(ss, 'Rotate', [300 90 420 200], strjoin({
        'function [e_x, e_y] = Rotate(e_N, e_E, psi)'
        '%#codegen'
        '% NED 위치 오차를 선체고정 오차로 돌린다. e_x 앞쪽 +, e_y 우현 + [m]'
        'e_x =  cos(psi)*e_N + sin(psi)*e_E;'
        'e_y = -sin(psi)*e_N + cos(psi)*e_E;'}, newline));
    L(ss, 'ErrN/1', 'Rotate/1');  L(ss, 'ErrE/1', 'Rotate/2');  L(ss, 'Fr_psi/1', 'Rotate/3');
    blk(ss, 'simulink/Math Operations/Gain', 'Kp_x', [470 95 520 125], 'Gain','Kp_x');
    blk(ss, 'simulink/Math Operations/Gain', 'Kp_y', [470 165 520 195], 'Gain','Kp_y');
    L(ss, 'Rotate/1', 'Kp_x/1');  L(ss, 'Rotate/2', 'Kp_y/1');
    %  속도 포화 — 한계가 상태마다 다르다 (옆걸음 중에는 전후 0.12 m/s). 그래서 동적 포화
    blk(ss, 'simulink/Discontinuities/Saturation Dynamic', 'SatU', [580 80 620 140]);
    blk(ss, 'simulink/Discontinuities/Saturation Dynamic', 'SatV', [580 160 620 220]);
    blk(ss, 'simulink/Math Operations/Gain', 'NegU', [500 300 530 320], 'Gain','-1');
    blk(ss, 'simulink/Math Operations/Gain', 'NegV', [500 340 530 360], 'Gain','-1');
    L(ss, 'u_lim/1', 'SatU/1');  L(ss, 'Kp_x/1', 'SatU/2');  L(ss, 'u_lim/1', 'NegU/1');  L(ss, 'NegU/1', 'SatU/3');
    L(ss, 'v_lim/1', 'SatV/1');  L(ss, 'Kp_y/1', 'SatV/2');  L(ss, 'v_lim/1', 'NegV/1');  L(ss, 'NegV/1', 'SatV/3');

    %  모드 선택 — pos_on = 1 이면 위치제어가 속도 지령을 낸다, 0 이면 u_ref (LOS·선회)
    blk(ss, 'simulink/Signal Routing/Switch', 'SelU', [700 80 740 140], ...
        'Criteria','u2 >= Threshold', 'Threshold','0.5');
    L(ss, 'SatU/1', 'SelU/1');  L(ss, 'pos_on/1', 'SelU/2');  L(ss, 'u_ref/1', 'SelU/3');
    blk(ss, 'simulink/Math Operations/Product', 'GateV', [700 170 730 210]);
    L(ss, 'SatV/1', 'GateV/1');  L(ss, 'pos_on/1', 'GateV/2');
    G(ss, 'u_cmd', 780, 30);   L(ss, 'SelU/1', 'Go_u_cmd/1');
    G(ss, 'v_cmd', 780, 240);  L(ss, 'GateV/1', 'Go_v_cmd/1');

    % ---- 내부 루프: 속도 PI 둘 ----
    blk(ss, 'simulink/Math Operations/Sum', 'SumU', [820 90 850 120], 'Inputs','+-');
    blk(ss, 'simulink/Math Operations/Sum', 'SumV', [820 170 850 200], 'Inputs','+-');
    L(ss, 'SelU/1', 'SumU/1');   L(ss, 'Fr_u/1', 'SumU/2');
    L(ss, 'GateV/1', 'SumV/1');  L(ss, 'Fr_v/1', 'SumV/2');
    %  횡 오차의 문 — 위치제어가 아닐 때(LOS·선회)는 횡 속도를 쫓지 않는다.
    %  쫓으면 선회 중 생기는 자연스러운 횡미끄럼(크랩)을 선수추진기가 지우려 한다 (8주차 GateSway)
    blk(ss, 'simulink/Math Operations/Product', 'GateSway', [880 170 910 210]);
    L(ss, 'SumV/1', 'GateSway/1');  L(ss, 'pos_on/1', 'GateSway/2');
    pid = {'Controller','PI', 'SampleTime','Ts', 'IntegratorMethod','Forward Euler', ...
           'LimitOutput','on', 'AntiWindupMode','back-calculation', 'Kb','Kb'};
    blk(ss, 'simulink/Discrete/Discrete PID Controller', 'PI_u', [960 80 1060 130], ...
        'P','Kp_u', 'I','Ki_u', 'UpperSaturationLimit','2*F_max', 'LowerSaturationLimit','-2*F_max', pid{:});
    blk(ss, 'simulink/Discrete/Discrete PID Controller', 'PI_v', [960 160 1060 210], ...
        'P','Kp_v', 'I','Ki_v', 'UpperSaturationLimit','F_bow_max', 'LowerSaturationLimit','-F_bow_max', pid{:});
    %  위치제어가 꺼져 있는 동안 PI_v 의 적분을 0 에 묶는다 (level 리셋).
    %  입력만 0 으로 막으면 적분이 도킹 때 값(-71 N)을 그대로 들고 있어서, 선회 내내
    %  선수추진기가 옆으로 밀어 배가 0.7 m/s 로 미끄러졌다 (오프라인 3 차 시험 — 노랑 꽃잎 궤적)
    set_param([ss '/PI_v'], 'ExternalReset', 'level');
    blk(ss, 'simulink/Logic and Bit Operations/Compare To Constant', 'PosOff', [880 230 930 260], ...
        'relop','<', 'const','0.5');
    L(ss, 'pos_on/1', 'PosOff/1');  L(ss, 'PosOff/1', 'PI_v/2');
    L(ss, 'SumU/1', 'PI_u/1');  L(ss, 'GateSway/1', 'PI_v/1');
    L(ss, 'PI_u/1', 'X/1');     L(ss, 'PI_v/1', 'Y/1');

    % ---- 선수각 PI–D: e = ssa(psi_ref - psi),  N = PI(e) + Kd*(r_ref - r) ----
    %  8주차의 P–D 에 두 가지를 더했다 (오프라인 1 차 시험에서 드러남 — docs/agent_log.md)
    %    적분   일정하게 도는 동안 감쇠 모멘트를 P 혼자 버티면 선수각이 17~33° 뒤처졌다
    %    r_ref  선회율 지령 — 선회 중 D 항이 회전을 막지 않게 (원 반경 9 m → 5 m)
    addFcn(ss, 'Ssa', [700 300 820 360], strjoin({
        'function e = Ssa(psi_ref, psi)'
        '%#codegen'
        '% 선수각 오차를 -pi..pi 로 접는다 (가장 짧은 쪽으로 돈다)'
        'e = atan2(sin(psi_ref - psi), cos(psi_ref - psi));'}, newline));
    L(ss, 'psi_ref/1', 'Ssa/1');  L(ss, 'Fr_psi/1', 'Ssa/2');
    blk(ss, 'simulink/Discrete/Discrete PID Controller', 'PI_psi', [860 300 960 350], ...
        'Controller','PI', 'SampleTime','Ts', 'IntegratorMethod','Forward Euler', ...
        'P','Kp_psi', 'I','Ki_psi', 'LimitOutput','on', 'UpperSaturationLimit','N_max', ...
        'LowerSaturationLimit','-N_max', 'AntiWindupMode','back-calculation', 'Kb','Ki_psi/Kp_psi', ...
        'ExternalReset','level');
    %  적분을 비우는 두 경우 (level 리셋 — 신호가 참인 동안 0 에 묶임)
    %    상태가 바뀐 스텝  앞 상태에서 쌓인 모멘트를 다음 상태로 넘기지 않는다
    %    |e| > 45°        크게 도는 동안 쌓으면 다 돈 뒤 넘쳐 흔들린다 (장애물 구간 ±20° 흔들림,
    %                     오프라인 5 차 시험). 적분은 기준 가까이에서 남은 뒤처짐만 지운다.
    %                     20° 로 두었더니 선회 중 오차(34°)가 늘 넘어서 적분이 못 쌓여 원이 9 m 로 커졌다
    %                     → 45° 로 올리고, 선회 모멘트는 앞먹임 Kff_psi*r_ref 로 미리 낸다 (6 차 시험)
    F(ss, 'mode', 640, 420);
    blk(ss, 'simulink/Logic and Bit Operations/Detect Change', 'ModeChg', [740 415 790 445]);
    blk(ss, 'simulink/Math Operations/Abs', 'AbsE', [700 460 730 490]);
    blk(ss, 'simulink/Logic and Bit Operations/Compare To Constant', 'BigE', [750 460 800 490], ...
        'relop','>', 'const','45*pi/180');
    blk(ss, 'simulink/Logic and Bit Operations/Logical Operator', 'RstPsi', [820 430 850 480], ...
        'Operator','OR', 'Inputs','2');
    L(ss, 'Fr_mode/1', 'ModeChg/1');  L(ss, 'ModeChg/1', 'RstPsi/1');
    L(ss, 'Ssa/1', 'AbsE/1');  L(ss, 'AbsE/1', 'BigE/1');  L(ss, 'BigE/1', 'RstPsi/2');
    L(ss, 'RstPsi/1', 'PI_psi/2');
    blk(ss, 'simulink/Math Operations/Sum', 'ErrR', [820 390 850 420], 'Inputs','+-');
    blk(ss, 'simulink/Math Operations/Gain', 'Kd_psi', [880 380 930 410], 'Gain','Kd_psi');
    blk(ss, 'simulink/Math Operations/Sum', 'SumN', [980 320 1010 400], 'Inputs','+++');
    blk(ss, 'simulink/Math Operations/Gain', 'Kff_psi', [880 500 930 530], 'Gain','Kff_psi');
    L(ss, 'r_ref/1', 'Kff_psi/1');  L(ss, 'Kff_psi/1', 'SumN/3');
    blk(ss, 'simulink/Discontinuities/Saturation', 'SatN', [1060 345 1100 375], ...
        'UpperLimit','N_max', 'LowerLimit','-N_max');
    L(ss, 'Ssa/1', 'PI_psi/1');
    L(ss, 'r_ref/1', 'ErrR/1');  L(ss, 'Fr_r/1', 'ErrR/2');  L(ss, 'ErrR/1', 'Kd_psi/1');
    L(ss, 'PI_psi/1', 'SumN/1'); L(ss, 'Kd_psi/1', 'SumN/2');
    L(ss, 'SumN/1', 'SatN/1');   L(ss, 'SatN/1', 'N/1');
end

% =====================================================================
% Allocation — X · Y · N → 세 추진기 (6주차 배분식, TP_manual 과 같은 식)
% =====================================================================
function addAllocation(m, pos)
    ss = newSub(m, 'Allocation', pos);
    ins = {'X','Y','N'};  outs = {'FL','FR','FB'};
    for k = 1:3, inP(ss, ins{k}, k); outP(ss, outs{k}, k, 900); end
    C(ss, 'p', 'alloc_prm', 60, 300);
    addFcn(ss, 'Alloc', [300 40 480 420], strjoin({
        'function [FL, FR, FB] = Alloc(X, Y, N, p)'
        '%#codegen'
        '% 추력 배분 — 요구 힘·모멘트를 세 추진기로 나눈다 (6주차 배분식)'
        '%    X = FL + FR,   Y = FB,   N = (FL - FR)*b + l3*FB'
        '%  p = [b; l3; Fmax; Fbmax]'
        '%  선수추진기가 횡력을 내면 요 모멘트 l3*FB 가 딸려 온다. 좌·우 추진기가 되받아 뺀다'
        'b = p(1);  l3 = p(2);  Fmax = p(3);  Fbmax = p(4);'
        'FB = min(max(Y, -Fbmax), Fbmax);'
        'M  = N - l3*FB;'
        'FL = X/2 + M/(2*b);'
        'FR = X/2 - M/(2*b);'
        '%  한쪽이 포화되면 선수각 모멘트를 지키려고 전후력을 줄인다 (회전 우선)'
        'over = max(abs(FL), abs(FR)) - Fmax;'
        'if over > 0'
        '    s = sign(X);'
        '    FL = FL - s*over;  FR = FR - s*over;'
        'end'
        'FL = min(max(FL, -Fmax), Fmax);'
        'FR = min(max(FR, -Fmax), Fmax);'}, newline));
    for k = 1:3, L(ss, [ins{k} '/1'], sprintf('Alloc/%d', k)); end
    L(ss, 'p/1', 'Alloc/4');
    for k = 1:3
        L(ss, sprintf('Alloc/%d', k), [outs{k} '/1']);
        G(ss, outs{k}, 620, 450 + (k-1)*50);
        L(ss, sprintf('Alloc/%d', k), ['Go_' outs{k} '/1']);
        G(ss, ins{k}, 160, 450 + (k-1)*50);
        L(ss, [ins{k} '/1'], ['Go_' ins{k} '/1']);
    end
end

% =====================================================================
% Thrusters — 추력 셋을 가제보로 (vrx) — TP_manual 과 같다
% =====================================================================
function addThrusters(m, pos)
    ss = newSub(m, 'Thrusters', pos);
    side = {'left','right','bow'};   tag = {'L','R','B'};   in = {'FL','FR','FB'};
    for k = 1:3
        inP(ss, in{k}, k);
        y = 40 + (k-1)*200;
        add_block('ros2lib/Blank Message', [ss '/Blank' tag{k}], 'Position', [120 y 230 y+40]);
        set_param([ss '/Blank' tag{k}], 'entityType','std_msgs/Float64', ...
                  'messageType','std_msgs/Float64', 'SampleTime','Ts');
        add_block('simulink/Signal Routing/Bus Assignment', [ss '/Asg' tag{k}], ...
                  'Position', [360 y-10 420 y+100]);
        set_param([ss '/Asg' tag{k}], 'AssignedSignals','data');
        add_block('ros2lib/Publish', [ss '/Pub' tag{k}], 'Position', [540 y+15 650 y+55]);
        set_param([ss '/Pub' tag{k}], 'topicSource','Specify your own', ...
                  'topic', ['/wamv/thrusters/' side{k} '/thrust'], 'messageType','std_msgs/Float64');
        L(ss, ['Blank' tag{k} '/1'], ['Asg' tag{k} '/1']);
        L(ss, [in{k} '/1'],          ['Asg' tag{k} '/2']);
        L(ss, ['Asg' tag{k} '/1'],   ['Pub' tag{k} '/1']);
    end
end

% =====================================================================
% Navigation — GPS → 위치, 오도메트리 → 선수각·속도 (vrx) — TP_manual 과 같다
% =====================================================================
function addNavigation(m, pos)
    ss = newSub(m, 'Navigation', pos);
    add_block('ros2lib/Subscribe', [ss '/GpsSub'], 'Position', [60 60 190 120]);
    set_param([ss '/GpsSub'], 'topicSource','Specify your own', ...
        'topic','/wamv/sensors/gps/gps/fix', 'messageType','sensor_msgs/NavSatFix', 'sampleTime','Ts');
    add_block('simulink/Signal Routing/Bus Selector', [ss '/SelGps'], 'Position', [280 150 330 250]);
    set_param([ss '/SelGps'], 'OutputSignals', 'latitude,longitude');
    add_block('ros2lib/Subscribe', [ss '/OdomSub'], 'Position', [60 330 190 390]);
    set_param([ss '/OdomSub'], 'topicSource','Specify your own', ...
        'topic','/wamv/sensors/position/ground_truth_odometry', 'messageType','nav_msgs/Odometry', ...
        'sampleTime','Ts');
    add_block('simulink/Signal Routing/Bus Selector', [ss '/SelOdom'], 'Position', [280 290 330 760]);
    set_param([ss '/SelOdom'], 'OutputSignals', ...
        ['pose.pose.position.x,pose.pose.position.y,' ...
         'pose.pose.orientation.x,pose.pose.orientation.y,' ...
         'pose.pose.orientation.z,pose.pose.orientation.w,' ...
         'twist.twist.linear.x,twist.twist.linear.y,twist.twist.angular.z']);
    C(ss, 'lat0', 'lat0', 280, 800);
    C(ss, 'lon0', 'lon0', 280, 860);
    C(ss, 'dgps', 'd_gps', 280, 920);
    addFcn(ss, 'Nav', [520 40 720 980], strjoin({
'function [x_n, y_n, psi, u, v, r, x_true, y_true, valid] = Nav(gps_new, odo_new, lat, lon, ex, ey, qx, qy, qz, qw, bx, by, wz, lat0, lon0, d_gps)'
'%#codegen'
'% 항법 — 위치는 GPS, 선수각·속도는 오도메트리 (ENU → NED). TP_manual/Navigation 과 같다'
'%   x_true · y_true 는 가제보 참값 — GPS 위치와 견줄 때만 쓴다'
'persistent seen_gps seen_odo'
'if isempty(seen_gps), seen_gps = false; seen_odo = false; end'
'if gps_new, seen_gps = true; end'
'if odo_new, seen_odo = true; end'
'valid = double(seen_gps && seen_odo);'
'yaw = atan2(2*(qw*qz + qx*qy), 1 - 2*(qy*qy + qz*qz));'
'p   = pi/2 - yaw;'
'psi = atan2(sin(p), cos(p));'
'u =  bx;   v = -by;   r = -wz;'
'x_true = ey;   y_true = ex;'
'a  = 6378137.0;  e2 = 6.69437999014e-3;  s2 = sind(lat0)^2;'
'Rm = a*(1 - e2)/(1 - e2*s2)^1.5;'
'Rn = a/sqrt(1 - e2*s2);'
'xa = (lat - lat0)*pi/180*Rm;'
'ya = (lon - lon0)*pi/180*Rn*cosd(lat0);'
'x_n = xa + d_gps*cos(psi);'
'y_n = ya + d_gps*sin(psi);'
'if valid < 0.5'
'    x_n = -32; y_n = 0; psi = 0; u = 0; v = 0; r = 0; x_true = -32; y_true = 0;'
'end'}, newline));
    fcnTs(ss, 'Nav');
    L(ss, 'GpsSub/1',  'Nav/1');
    L(ss, 'OdomSub/1', 'Nav/2');
    L(ss, 'GpsSub/2',  'SelGps/1');
    L(ss, 'OdomSub/2', 'SelOdom/1');
    for k = 1:2, L(ss, sprintf('SelGps/%d', k),  sprintf('Nav/%d', k+2)); end
    for k = 1:9, L(ss, sprintf('SelOdom/%d', k), sprintf('Nav/%d', k+4)); end
    L(ss, 'lat0/1', 'Nav/14');  L(ss, 'lon0/1', 'Nav/15');  L(ss, 'dgps/1', 'Nav/16');
    tg = {'x_n','y_n','psi','u','v','r','x_true','y_true','valid'};
    for k = 1:9
        G(ss, tg{k}, 860, 60 + (k-1)*100);
        L(ss, sprintf('Nav/%d', k), ['Go_' tg{k} '/1']);
    end
    %  인지 노드(perception/kb_dock_select.py)가 본 지정 표식의 베이 번호 — 0 모름, 1·2·3
    %  받은 적이 없으면 빈 메시지(0)가 나온다. 결정은 Mission 차트가 한다
    add_block('ros2lib/Subscribe', [ss '/BaySub'], 'Position', [60 1040 190 1100]);
    set_param([ss '/BaySub'], 'topicSource','Specify your own', ...
        'topic','/kb/dock_bay', 'messageType','std_msgs/Float64', 'sampleTime','Ts');
    add_block('simulink/Signal Routing/Bus Selector', [ss '/SelBay'], 'Position', [280 1060 330 1100]);
    set_param([ss '/SelBay'], 'OutputSignals', 'data');
    add_block('simulink/Sinks/Terminator', [ss '/BayNew'], 'Position', [280 1020 300 1040]);
    L(ss, 'BaySub/1', 'BayNew/1');
    L(ss, 'BaySub/2', 'SelBay/1');
    G(ss, 'bay_seen', 860, 1060);  L(ss, 'SelBay/1', 'Go_bay_seen/1');
end

% =====================================================================
% MotionModel — 3 자유도 운동방정식 (offline) — TP_manual 과 같다
% =====================================================================
function addMotionModel(m, pos)
    ss = newSub(m, 'MotionModel', pos);
    in = {'FL','FR','FB'};
    for k = 1:3, inP(ss, in{k}, k); end
    F(ss, 's', 60, 300);
    C(ss, 'p', 'usv_p', 60, 360);
    addFcn(ss, 'EOM', [260 30 430 340], strjoin({
'function xdot = EOM(FL, FR, FB, s, p)'
'%#codegen'
'% 3 자유도 운동방정식 (NED).  s = [u v r x_n y_n psi]''   p = [m Izz Xu Xuu Yv Yvv Nr Nrr b l3]'''
'u = s(1);  v = s(2);  r = s(3);  psi = s(6);'
'X = FL + FR;  Y = FB;  N = (FL - FR)*p(9) + p(10)*FB;'
'Dx = (p(3) + p(4)*abs(u))*u;'
'Dy = (p(5) + p(6)*abs(v))*v;'
'Dn = (p(7) + p(8)*abs(r))*r;'
'xdot = [(X - Dx)/p(1) + v*r; (Y - Dy)/p(1) - u*r; (N - Dn)/p(2); ...'
'        u*cos(psi) - v*sin(psi); u*sin(psi) + v*cos(psi); r];'}, newline));
    add_block('simulink/Continuous/Integrator', [ss '/Integ'], 'Position', [500 165 540 205], ...
              'InitialCondition', 'x0_off');
    G(ss, 's', 620, 260, 'local');
    addFcn(ss, 'States', [620 30 780 230], strjoin({
'function [x_n, y_n, psi, u, v, r] = States(s)'
'%#codegen'
'u = s(1);  v = s(2);  r = s(3);  x_n = s(4);  y_n = s(5);'
'psi = atan2(sin(s(6)), cos(s(6)));'}, newline));
    C(ss, 'One', '1', 620, 420);
    for k = 1:3, L(ss, [in{k} '/1'], sprintf('EOM/%d', k)); end
    L(ss, 'Fr_s/1', 'EOM/4');
    L(ss, 'p/1', 'EOM/5');
    L(ss, 'EOM/1', 'Integ/1');
    L(ss, 'Integ/1', 'States/1');
    L(ss, 'Integ/1', 'Go_s/1');
    tg = {'x_n','y_n','psi','u','v','r'};
    for k = 1:6
        G(ss, tg{k}, 880, 30 + (k-1)*40);
        L(ss, sprintf('States/%d', k), ['Go_' tg{k} '/1']);
    end
    G(ss, 'x_true', 880, 290);   L(ss, 'States/1', 'Go_x_true/1');
    G(ss, 'y_true', 880, 340);   L(ss, 'States/2', 'Go_y_true/1');
    G(ss, 'valid',  880, 420);   L(ss, 'One/1',    'Go_valid/1');
    %  오프라인에는 카메라가 없다 — 인지 노드가 지정 베이(TP.bay)를 본 것으로 둔다
    C(ss, 'BaySim', 'TP.bay', 620, 480);
    G(ss, 'bay_seen', 880, 480);  L(ss, 'BaySim/1', 'Go_bay_seen/1');
end

% =====================================================================
% GCS · Logging — 같은 신호 묶음. 순서가 곧 계약이다 (kb_gcs.m 머리말의 표와 같다)
% =====================================================================
function tags = busTags()
    tags = {'x_n','y_n','psi','u','v','r','FL','FR','FB', ...
            'mode','sub','psi_ref','u_cmd','v_cmd','x_ref','y_ref','pos_on', ...
            'd_tgt','laps','x_true','y_true','valid','bay'};
end

function addGcs(m, pos)
    ss = newSub(m, 'GCS', pos);
    tags = busTags();   n = numel(tags);
    add_block('simulink/Signal Routing/Mux', [ss '/Mux'], 'Inputs', num2str(n + 1), ...
              'Position', [220 30 228 30 + (n + 1)*40]);
    for k = 1:n
        f = F(ss, tags{k}, 60, 40 + (k-1)*40);
        L(ss, [f '/1'], sprintf('Mux/%d', k));
    end
    add_block('simulink/Sources/Digital Clock', [ss '/Clk'], 'Position', [60 40+n*40 130 65+n*40], ...
              'SampleTime','Ts');
    L(ss, 'Clk/1', sprintf('Mux/%d', n + 1));
    add_block('simulink/Discrete/Zero-Order Hold', [ss '/Hold'], 'Position', [300 465 340 495], ...
              'SampleTime','Ts');
    addFcn(ss, 'GcsFcn', [440 440 600 520], strjoin({
'function ok = GcsFcn(bus)'
'%#codegen'
'% GCS 창(위성지도 · 현재 모드 · 실시간 플롯)을 부른다 — kb_gcs.m'
'% 그림은 코드 생성 대상이 아니므로 extrinsic 으로 부른다'
'coder.extrinsic(''kb_gcs'');'
'ok = 1;'
'kb_gcs(bus);'}, newline));
    add_block('simulink/Sinks/Terminator', [ss '/End'], 'Position', [680 470 700 490]);
    G(ss, 'bus_kb', 440, 580);
    L(ss, 'Mux/1', 'Hold/1');
    L(ss, 'Hold/1', 'GcsFcn/1');
    L(ss, 'Hold/1', 'Go_bus_kb/1');
    L(ss, 'GcsFcn/1', 'End/1');
end

function addAutoStop(m, pos)
%  과목 AutoStop 과 같은 꼴 (A3 addAutoStop) — 종료 게이트를 지나 Finish(12) 에 든 뒤 stop_hold 초가
%  지나면 시뮬레이션을 멈춘다. 계측은 종료 게이트에서 끝난다 (과목 계획서). 없으면 T_end 까지 돈다
    ss = newSub(m, 'AutoStop', pos);
    f  = F(ss, 'mode', 40, 110);
    add_block('simulink/Logic and Bit Operations/Compare To Constant', [ss '/NotFinish'], ...
              'relop', '~=', 'const', '12', 'Position', [160 105 230 135]);
    C(ss, 'One', '1', 160, 40);
    %  NotFinish 가 1 인 동안(아직 임무 중) 적분기를 0 에 묶는다. Finish 가 되면 초를 센다
    add_block('simulink/Discrete/Discrete-Time Integrator', [ss '/HeldFor'], ...
              'ExternalReset', 'level', 'InitialCondition', '0', 'SampleTime', 'Ts', ...
              'Position', [330 40 380 140]);
    C(ss, 'Hold', 'stop_hold', 330, 190);
    add_block('simulink/Logic and Bit Operations/Relational Operator', [ss '/Done'], ...
              'Operator', '>=', 'Position', [500 90 530 150]);
    add_block('simulink/Sinks/Stop Simulation', [ss '/StopSim'], 'Position', [600 105 640 135]);
    L(ss, 'One/1', 'HeldFor/1');
    L(ss, [f '/1'], 'NotFinish/1');
    L(ss, 'NotFinish/1', 'HeldFor/2');
    L(ss, 'HeldFor/1', 'Done/1');
    L(ss, 'Hold/1', 'Done/2');
    L(ss, 'Done/1', 'StopSim/1');
    add_block('built-in/Note', [ss '/n'], 'Position', [40 260 40 260], 'Text', ...
        sprintf(['AutoStop — 종료 게이트를 지나 Finish(12) 에 든 뒤 stop_hold 초(setup.m) 가 지나면 멈춘다\n' ...
                 'NotFinish 가 1 인 동안 HeldFor 를 0 에 묶는다 (level 리셋). Finish 가 되면 초를 센다\n' ...
                 '과목 계획서 — 4 구간의 끝(종료 게이트)이 계측 종료 시점']));
end

function addLogging(m, pos)
    ss = newSub(m, 'Logging', pos);
    F(ss, 'bus_kb', 60, 60);
    add_block('simulink/Sinks/To Workspace', [ss '/log_kb'], 'Position', [220 55 320 90]);
    set_param([ss '/log_kb'], 'VariableName','log_kb', 'SaveFormat','Array', 'SampleTime','Ts');
    L(ss, 'Fr_bus_kb/1', 'log_kb/1');
    tags = busTags();
    txt = 'log_kb 의 열 순서';
    for k = 1:numel(tags), txt = sprintf('%s\n%2d %s', txt, k, tags{k}); end
    txt = sprintf('%s\n%2d t', txt, numel(tags) + 1);
    add_block('built-in/Note', [ss '/n'], 'Position', [60 140 60 140], 'Text', txt);
end
