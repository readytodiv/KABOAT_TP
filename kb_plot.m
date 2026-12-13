function f = kb_plot(S, png)
%KB_PLOT  항적을 코스 위에 그린다 — 상태마다 색을 달리한다
%   kb_plot(KB_last)                    % 창
%   kb_plot(KB_last, 'img/track.png')   % 파일로
L = S.L;  W = kb_world();  TP = evalin('base', 'TP');
f = figure('Color','w', 'Position',[100 100 1100 900], 'Visible', ternary(nargin > 1, 'off', 'on'));
ax = axes(f);  hold(ax, 'on');  axis(ax, 'equal');  grid(ax, 'on');
th = linspace(0, 2*pi, 40);
for k = 1:size(W.circ,1)
    fill(ax, W.circ(k,2) + W.circ(k,3)*cos(th), W.circ(k,1) + W.circ(k,3)*sin(th), [.4 .4 .4], 'EdgeColor','none');
end
for k = 1:size(W.caps,1)
    plot(ax, W.caps(k,[2 4]), W.caps(k,[1 3]), '-', 'Color',[.3 .3 .3], 'LineWidth', 2*W.caps(k,5)*6);
end
b = W.bound;
plot(ax, [b(3) b(4) b(4) b(3) b(3)], [b(1) b(1) b(2) b(2) b(1)], ':', 'Color',[.8 .4 0]);
for k = 1:3
    plot(ax, TP.buoy(k,2) + TP.R_orbit*cos(th), TP.buoy(k,1) + TP.R_orbit*sin(th), '--', 'Color',[.6 .6 .6]);
end
plot(ax, TP.wp1_buoy(2) + 5*cos(th), TP.wp1_buoy(1) + 5*sin(th), '-', 'Color',[1 .6 0]);
plot(ax, TP.wp2_buoy(2) + 5*cos(th), TP.wp2_buoy(1) + 5*sin(th), '-', 'Color',[1 .6 0]);
cm = lines(12);
names = {'GateFollow','HoldWP1','DockApproach','DockAlign','DockCrab','DockExit', ...
         'SearchRed','SearchGreen','SearchYellow','HoldWP2','Avoid','Finish'};
h = gobjects(0);  nm = {};
for k = 1:12
    c = round(L.mode) == k;
    if ~any(c), continue; end
    y = L.y_n;  x = L.x_n;  y(~c) = nan;  x(~c) = nan;
    h(end+1) = plot(ax, y, x, '-', 'Color', cm(k,:), 'LineWidth', 1.6); %#ok<AGROW>
    nm{end+1} = sprintf('%d %s', k, names{k}); %#ok<AGROW>
end
legend(ax, h, nm, 'Location','eastoutside');
xlabel(ax, '동 y [m]');  ylabel(ax, '북 x [m]');
title(ax, sprintf('항적 — 접촉 %d 회, 최소 여유 %.2f m, 종료 %.1f s', S.contacts, S.clear_min, S.finish_t));
xlim(ax, [-80 15]);  ylim(ax, [-50 36]);
if nargin > 1
    exportgraphics(f, png, 'Resolution', 110);
    close(f);
end
end

function s = ternary(c, a, b)
    if c, s = a; else, s = b; end
end
