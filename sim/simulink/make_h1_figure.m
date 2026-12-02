%% make_h1_figure.m - Hypothesis H1 figure: does a CPG-timed push-off keep two coupled walkers walking?
%
% Two WALKING pair models, identical walkers, same start (stride lag h1_lag0, default 60 deg):
%   passive        Lanini 2017 pair: spring legs, no CPG, arm dampers drain energy
%   CPG push-off   leg damper + CPG push-off, phase reset at touchdown (the model as built, sigma = 0)
% (h1_runs.mat from the first run also holds a third model, the free-running CPG with sigma = 3; the
%  replot path keeps only the first two)
% Panels: (a) cumulative steps of walker 1 vs time (x = pair fell), (b) apex speed of walker 1,
%         (c) stride-to-stride return map of walker 1's apex speed (same stance leg) with the diagonal
%             (a fixed point on the diagonal = steady gait; the passive pair slides down it).
% Optionally (h1_poincare = true) computes the full return-map eigenvalues of the two CPG pairs
% at the in-step gait with sp_pair_poincare (~5 min) and prints them in panel (c).
% Output: ../results/h1/fig_h1_three_models.png, .pdf (vector, text kept as text; convert to SVG with
%         pdf_to_svg.py or open in Illustrator), h1_runs.mat

if ~exist('h1_lag0', 'var') || isempty(h1_lag0), h1_lag0 = 60; end
if ~exist('h1_tEnd', 'var') || isempty(h1_tEnd), h1_tEnd = 60; end
if ~exist('h1_poincare', 'var'), h1_poincare = true; end
here = fileparts(mfilename('fullpath'));  res = fullfile(here, '..', 'results', 'h1');
if ~exist(res, 'dir'), mkdir(res); end
if ~exist('h1_replot', 'var'), h1_replot = false; end     % true = only redraw from h1_runs.mat

cols = [0.45 0.45 0.45; 0.12 0.47 0.71];
if h1_replot
    load(fullfile(res, 'h1_runs.mat'), 'M', 'h1_lag0', 'h1_tEnd');  M = M(1:2);  M(2).name = 'CPG push-off';
else
models = { % name              preset         reset sigma
           'passive (Lanini)', 'stage1_pair',  1,    0;
           'CPG push-off',     'stage3_pair',  1,    0 };
M = struct('name', {}, 'R', {}, 'mp', {}, 'G', {}, 'tapex', {}, 'vapex', {}, 'nstep', {}, 'tstep', {}, 'lam', {});
for n = 1:size(models, 1)
    preset = models{n, 2};  legmodel = 'damper';  pairtype = 'identical';
    lag0 = h1_lag0;  stance0 = [1 1];  dE_set = 0;  reset_set = models{n, 3};  sigma_set = models{n, 4};
    clear dl_set phi0_set omega_ratio_set
    cpg_pair_params;
    R = sp_fixedstep_check(h1_tEnd, mp, ic);
    G = sp_gait_class(R, mp, h1_tEnd);
    m.name = models{n, 1};  m.R = sp_thin(R, 0.01);  m.mp = mp;  m.G = G;  m.lam = NaN;
    % apices of walker 1 (dz1 falls through 0): forward speed there
    dz = R.vel(:, 2);  k = find(dz(1:end-1) > 0 & dz(2:end) <= 0);
    a = dz(k)./(dz(k) - dz(k+1));
    m.tapex = (1 - a).*R.t(k) + a.*R.t(k+1);
    m.vapex = (1 - a).*R.vel(k, 1) + a.*R.vel(k+1, 1);
    % steps of walker 1 (any touchdown)
    m.tstep = R.td(R.td(:, 2) == 1, 1);  m.nstep = numel(m.tstep);
    M(n) = m;
    fprintf('%-18s: %s, %d steps, t_end %.1f s, speed end %.3f m/s\n', m.name, G.label, m.nstep, R.t_end, R.vel(end, 1));
end

% full return-map eigenvalues at the in-step gait for the two CPG models
if h1_poincare
    for n = 2:numel(M)
        preset = 'stage3_pair';  legmodel = 'damper';  pairtype = 'identical';
        lag0 = 0;  stance0 = [1 1];  dE_set = 0;  reset_set = models{n, 3};  sigma_set = models{n, 4};
        cpg_pair_params;
        R = sp_fixedstep_check(24, mp, ic);
        try
            P = sp_pair_poincare(mp, R, struct('dt', 2e-5, 'damp', 0.5, 'newton', 6));
            M(n).lam = max(abs(P.lam));  M(n).P = P;
            fprintf('%-18s: return map max|eig| = %.3f (residual %.1e)\n', M(n).name, M(n).lam, P.resid);
        catch ME
            fprintf('%-18s: return map failed: %s\n', M(n).name, ME.message);
        end
    end
end
save(fullfile(res, 'h1_runs.mat'), 'M', 'h1_lag0', 'h1_tEnd');
end

%% figure
f = figure('Position', [40 40 1500 460], 'Color', 'w');
% (a) cumulative steps
subplot(1, 3, 1); hold on; grid on;
for n = 1:numel(M)
    stairs([0; M(n).tstep], [0; (1:M(n).nstep).'], '-', 'Color', cols(n, :), 'LineWidth', 1.6, 'DisplayName', M(n).name);
    if M(n).G.fell, plot(M(n).R.t(end), M(n).nstep, 'x', 'Color', cols(n, :), 'MarkerSize', 12, 'LineWidth', 2, 'HandleVisibility', 'off'); end
end
xlabel('time [s]'); ylabel('steps taken by walker 1'); xlim([0 h1_tEnd]);
title(sprintf('(a) steps over time, pair started %g deg apart (x = pair fell)', h1_lag0), 'FontWeight', 'normal');
legend('Location', 'northwest');
% (b) apex speed
subplot(1, 3, 2); hold on; grid on;
for n = 1:numel(M)
    plot(M(n).tapex, M(n).vapex, '.-', 'Color', cols(n, :), 'LineWidth', 1.0, 'MarkerSize', 7, 'DisplayName', M(n).name);
    if M(n).G.fell, plot(M(n).R.t(end), M(n).vapex(end), 'x', 'Color', cols(n, :), 'MarkerSize', 12, 'LineWidth', 2, 'HandleVisibility', 'off'); end
end
xlabel('time [s]'); ylabel('speed of walker 1 at each apex [m/s]'); xlim([0 h1_tEnd]);
title('(b) speed at every apex', 'FontWeight', 'normal');
legend('Location', 'southwest');
% (c) stride-to-stride return map: points only, fixed points labelled
subplot(1, 3, 3); hold on; grid on;
vmin = Inf;  vmax = -Inf;  note = cell(1, numel(M));
for n = 1:numel(M)
    v = M(n).vapex(1:2:end);  if numel(v) < 3, continue; end          % same stance leg: one point per stride
    plot(v(1:end-1), v(2:end), '.', 'Color', cols(n, :), 'MarkerSize', 11, 'DisplayName', M(n).name);
    plot(v(1), v(2), 'o', 'Color', cols(n, :), 'MarkerFaceColor', 'w', 'MarkerSize', 8, 'LineWidth', 1.2, 'HandleVisibility', 'off');
    if M(n).G.fell
        plot(v(end-1), v(end), 'x', 'Color', cols(n, :), 'MarkerSize', 12, 'LineWidth', 2, 'HandleVisibility', 'off');
        note{n} = sprintf('%s: fell at %.1f s (x)', M(n).name, M(n).R.t(end));   %#ok<SAGROW>
    else
        plot(v(end-1), v(end), 's', 'Color', cols(n, :), 'MarkerFaceColor', cols(n, :), 'MarkerSize', 9, 'HandleVisibility', 'off');
        note{n} = sprintf('%s: steady gait %.2f m/s (filled square)', M(n).name, v(end));   %#ok<SAGROW>   (ASCII only: non-ASCII text makes the SVG export outline all text)
        if ~isnan(M(n).lam), note{n} = sprintf('%s, max |eigenvalue| = %.2f', note{n}, M(n).lam); end
    end
    vmin = min(vmin, min(v));  vmax = max(vmax, max(v));
end
d = [vmin - 0.02, vmax + 0.04];  plot(d, d, 'k--', 'LineWidth', 1, 'HandleVisibility', 'off'); xlim(d); ylim(d); axis square;
text(d(2) - 0.004, d(2) - 0.038, 'v(n+1) = v(n)', 'HorizontalAlignment', 'right', 'FontSize', 9, 'Color', [.3 .3 .3], 'Interpreter', 'none');
for n = 1:numel(M)
    text(0.03, 0.97 - 0.06*(n - 1), note{n}, 'Units', 'normalized', 'Color', cols(n, :), 'FontSize', 9, 'VerticalAlignment', 'top', 'Interpreter', 'none');
end
xlabel('apex speed at stride n [m/s]'); ylabel('apex speed at stride n+1 [m/s]');
title('(c) return map of speed: a steady gait is a point on the diagonal', 'FontWeight', 'normal');
legend('Location', 'southeast');
sgtitle('H1: a CPG-timed push-off keeps two load-coupled walkers walking (identical walkers, leg-damper legs, walking only)', 'Interpreter', 'none');
drawnow;
print(f, '-dpng', '-r140', fullfile(res, 'fig_h1_three_models.png'));
set(f, 'Renderer', 'painters', 'PaperPositionMode', 'auto', 'PaperUnits', 'points', 'PaperSize', f.Position(3:4));
print(f, '-dsvg', '-painters', fullfile(res, 'fig_h1_three_models.svg'));   % editable vector, text stays as <text>
try
    print(f, '-dpdf', '-painters', fullfile(res, 'fig_h1_three_models.pdf'));
catch ME                                                                      % a third print sometimes fails in -batch
    warning('pdf export failed (%s); the svg and png were written', ME.message);
end
fprintf('wrote %s\n', fullfile(res, 'fig_h1_three_models.png'));
