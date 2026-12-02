%% make_gait_comparison.m - footfall patterns of the CPG pair next to Lanini et al. 2017 (Pair 02 figure)
% Left: the paper's footfall figure (image lanini2017_pair02_footfalls.png: gold = Subject A / front,
% black = Subject B / back; Trial 1 ~ pace, Trial 4 ~ trot, Trial 3 ~ diagonal sequence).
% Right: the same style from our simulations (leg-damper CPG walkers, identical, H2 runs in h2_cases.mat):
%   pace     : same stance legs, started in step, after 60 s (locked, lag 0)
%   trot     : walker 2 on its other leg, started in step, after 60 s (locked, lag 180: same body motion)
%   diagonal : the moment the lag of a 240 deg start passes 225 deg on its way to 180 (not sustained)
% Bar = right foot on the ground; walker 2 (front) gold, walker 1 (back) black.  Window 4 s.
% Output: ../results/h2/fig_gaits_vs_lanini.png / .svg
here = fileparts(mfilename('fullpath'));  res = fullfile(here, '..', 'results', 'h2');
load(fullfile(res, 'h2_cases.mat'), 'C');
get = @(nm) C(strcmp({C.name}, nm));
gold = [0.85 0.65 0.13];  black = [0 0 0];
win = 4;

cases = {get('A_pace_0'), get('A_trot_0'), get('A_trot_60')};
% window start for each row
t0 = [cases{1}.R.t(end) - win, cases{2}.R.t(end) - win, NaN];
G3 = cases{3}.G;  k = find(abs(G3.lag - 225) < 6, 1);           % first stride where the lag is ~225 deg
if isempty(k), [~, k] = min(abs(G3.lag - 225)); end
t0(3) = G3.tl(k) - 0.3;
names = {'Pace', 'Trot', 'Diagonal sequence'};
subs  = {sprintf('model locks at %.0f deg', mod(cases{1}.G.lag_end + 180, 360) - 180), ...
         sprintf('model locks at %.0f deg (same motion, legs relabelled)', cases{2}.G.lag_end), ...
         sprintf('not sustained: lag %.0f deg at t = %.0f s, drifts to 180', G3.lag(k), G3.tl(k))};

f = figure('Position', [40 40 1250 560], 'Color', 'w');
% left: the paper's figure (axis 'image' scales it by width: 500 px box -> trial axes land at the y's below)
axL = axes('Position', [0.03 0.05 0.40 0.86]);
im = imread(fullfile(res, 'lanini2017_pair02_footfalls.png'));
image(axL, im); axis(axL, 'image', 'off');
annotation(f, 'textbox', [0.03 0.93 0.44 0.05], 'String', 'Humans: Lanini et al. 2017, Pair 02', 'EdgeColor', 'none', 'FontSize', 11);
annotation(f, 'textbox', [0.53 0.93 0.44 0.05], 'String', 'Model: two identical CPG walkers coupled by the object', 'EdgeColor', 'none', 'FontSize', 11);
% right: our footfalls, panels sized and placed like the three trials on the left
ypos = [0.66 0.40 0.15];  hgt = 0.19;
for r = 1:3
    c = cases{r};  R = c.R;
    ax = axes('Position', [0.53 ypos(r) 0.25 hgt]);  hold(ax, 'on');
    m = R.t >= t0(r) & R.t <= t0(r) + win;  t = R.t(m) - t0(r);
    for w = [2 1]                                                  % walker 2 (front) above walker 1 (back)
        on = R.legs(m, 2*(w - 1) + 1) > 0.5;                      % right foot (leg 1) in stance
        d = diff([0; on; 0]);  s0 = find(d == 1);  s1 = find(d == -1) - 1;
        y = 0.22 + 0.2*(w == 2);
        if w == 2, col = gold; else, col = black; end
        for q = 1:numel(s0)
            patch(ax, [t(s0(q)) t(s1(q)) t(s1(q)) t(s0(q))], y + 0.055*[-1 -1 1 1], col, 'EdgeColor', 'none');
        end
    end
    set(ax, 'YLim', [0 1], 'YTick', [], 'XLim', [0 win], 'XTick', 0:win, 'FontSize', 12, 'TickDir', 'out', 'LineWidth', 1.2, 'Box', 'off');
    ax.YAxis.Visible = 'on';  set(ax, 'YColor', [0.3 0.3 0.3]);
    if r == 3, xlabel(ax, 'Time (s)', 'FontSize', 12); end
    text(ax, 0.05, 0.97, names{r}, 'FontSize', 13, 'FontWeight', 'bold', 'Units', 'data', 'VerticalAlignment', 'top');
    text(ax, 0.05, 0.72, subs{r}, 'FontSize', 9, 'Units', 'data', 'VerticalAlignment', 'top', 'Color', [0.25 0.25 0.25]);
    if r == 1
        text(ax, win + 0.15, 0.42, 'Walker 2 / Front', 'Color', gold, 'FontSize', 10, 'FontWeight', 'bold');
        text(ax, win + 0.15, 0.22, 'Walker 1 / Back', 'Color', black, 'FontSize', 10, 'FontWeight', 'bold');
    end
end
drawnow;
print(f, '-dpng', '-r140', fullfile(res, 'fig_gaits_vs_lanini.png'));
set(f, 'Renderer', 'painters', 'PaperPositionMode', 'auto', 'PaperUnits', 'points', 'PaperSize', f.Position(3:4));
print(f, '-dsvg', '-painters', fullfile(res, 'fig_gaits_vs_lanini.svg'));
fprintf('wrote fig_gaits_vs_lanini.png / .svg  (diagonal-sequence window at t = %.1f s, lag %.0f deg)\n', t0(3), G3.lag(k));
