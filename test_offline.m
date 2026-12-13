%% test_offline.m — 오프라인 모델을 만들고 전 구간을 한 번 돌려 채점 항목을 잰다
%   >> test_offline
%   가제보 없이 몇십 초면 끝난다. 제어기를 고칠 때마다 이것부터 돌린다
here = fileparts(mfilename('fullpath'));  cd(here);
setup;
if ~exist('KABOAT_offline.slx', 'file') || ~isequal(getappdata(0, 'KB_no_rebuild'), true)
    build_kaboat offline
end
animate = 0;
setappdata(0, 'KB_skip_setup', true);       % 위에서 바꾼 animate 를 InitFcn 이 덮지 않게
c = onCleanup(@() setappdata(0, 'KB_skip_setup', false));
load_system('KABOAT_offline');
set_param('KABOAT_offline', 'StopTime', '700');
tic;  sim('KABOAT_offline');  fprintf('시뮬레이션 %.1f s 걸림\n', toc);
R = KB_last;                                % 요약은 StopFcn(kaboat_stop → kb_report)이 이미 찍었다
