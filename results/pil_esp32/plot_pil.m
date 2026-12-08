% Processor-in-the-loop figure: MPC step time on ESP32 (float32), from pil_float.log
repo = 'C:/Users/domac/Desktop/SUPAERO RESEARCH/MPC_for_UAV_on_USV_landing_ISAE-SUPAERO2627';
here = 'C:/Users/domac/AppData/Local/Temp/claude/s/932345060923/scratchpad/esp';
outDir = fullfile(repo, 'results', 'pil_esp32'); if ~exist(outDir, 'dir'), mkdir(outDir); end

% ---- data -----------------------------------------------------------------
L = splitlines(fileread(fullfile(here, 'pil_float.log')));
L = L(startsWith(L, 'S,'));
D = cell2mat(cellfun(@(s) sscanf(s(3:end), '%d,')', L, 'UniformOutput', false)); % k t rep dt it na st
phases = {'APPROACH','CLOSEUP','LANDING','FLARE'};
labels = {'APPROACH','CLOSE-UP','LANDING','FLARE'};
col = double([0x25 0x7d 0xe0; 0xf4 0x72 0x30; 0x00 0xb8 0x94; 0xf2 0xa6 0x00])/255;  % same as postprocessResults
ink = [0.13 0.15 0.18]; ink2 = [0.42 0.45 0.50]; grid_ = [0.90 0.91 0.93];
Ts = 25;                                                   % [ms]
dblHz = [7 2 10 46];                                       % double-precision run (mean), same test set

S = load(fullfile(repo, 'results/postproc_20261206_231322/signals.mat')).S;
T = table();
for k = 1:4
    on = find(S.(['flag' phases{k}]) > 0.5); on = on(on > 1);
    idx = on(round(linspace(1, numel(on), min(60, numel(on)))));
    for t = 0:numel(idx)-1
        r = D(D(:,1) == k-1 & D(:,2) == t, :);
        T = [T; table(k, S.t(idx(t+1)), median(r(:,4))/1e3, max(r(:,4))/1e3, r(1,5), r(1,6), ...
            'VariableNames', {'phase','tSim','ms','msMax','iters','nActive'})]; %#ok<AGROW>
    end
end
writetable(T, fullfile(outDir, 'pil_esp32_samples.csv'));

% ---- figure ---------------------------------------------------------------
f = figure('Color', 'w', 'Position', [60 60 1600 900], 'Visible', 'off');
tl = tiledlayout(f, 2, 3, 'TileSpacing', 'loose', 'Padding', 'loose');
title(tl, 'Processor-in-the-loop: scheduled LMPC on an ESP32 (240 MHz, float32)', ...
    'FontSize', 18, 'FontWeight', 'bold', 'Color', ink);
subtitle(tl, sprintf(['Same QP as the MPC Toolbox (41 variables, 240-300 constraints, P = M = 10), dual active-set solver, cold start  |  ' ...
    '60 states per phase from the closed-loop simulation, median of 5 runs']), 'FontSize', 11, 'Color', ink2);
styl = @(ax) set(ax, 'FontSize', 11, 'XColor', ink2, 'YColor', ink2, 'GridColor', grid_, 'GridAlpha', 1, ...
    'Box', 'off', 'TickDir', 'out', 'LineWidth', 0.75, 'Layer', 'top');

% (a) step time along the landing
ax = nexttile(tl, [1 3]); hold(ax, 'on'); styl(ax); grid(ax, 'on'); ax.XGrid = 'off';
seq = [0 83.45 103.9 144.6 S.t(end)];                       % phase switch times
for k = 1:4
    xregion(ax, seq(k), seq(k+1), 'FaceColor', col(k,:), 'FaceAlpha', 0.07, 'EdgeColor', 'none');
    text(ax, mean(seq(k:k+1)), 33.5, labels{k}, 'HorizontalAlignment', 'center', 'FontWeight', 'bold', ...
        'FontSize', 11, 'Color', ink);
end
yline(ax, Ts, '--', 'LineWidth', 1.5, 'Color', ink, 'Label', 'T_s = 25 ms (40 Hz) - real-time budget', ...
    'LabelHorizontalAlignment', 'left', 'LabelVerticalAlignment', 'top', 'FontSize', 11);
for k = 1:4
    m = T.phase == k;
    scatter(ax, T.tSim(m), T.ms(m), 46, col(k,:), 'filled', 'MarkerEdgeColor', 'w', 'LineWidth', 1);
end
[mx, im] = max(T.ms);
text(ax, T.tSim(im) - 1.5, mx - 1.6,sprintf('worst %.1f ms (first step after the phase switch)', mx), 'HorizontalAlignment', 'right', 'FontSize', 11, 'Color', ink, 'VerticalAlignment', 'middle');
xlim(ax, [0 seq(end)]); ylim(ax, [0 36]);
xlabel(ax, 'simulation time [s]'); ylabel(ax, 'MPC step time [ms]');
title(ax, '(a)  Computation time along the landing', 'FontSize', 13, 'Color', ink, 'HorizontalAlignment', 'left', 'Units', 'normalized', 'Position', [0 1.02]);

% (b) distribution per phase
ax = nexttile(tl); hold(ax, 'on'); styl(ax); grid(ax, 'on'); ax.YGrid = 'off';
rng(1);
for k = 1:4
    m = T.ms(T.phase == k);
    scatter(ax, m, 5 - k + 0.22*(rand(size(m)) - 0.5), 22, col(k,:), 'filled', 'MarkerFaceAlpha', 0.55);
    plot(ax, median(m)*[1 1], 5 - k + [-0.25 0.25], 'Color', ink, 'LineWidth', 2.5);
    text(ax, 26.5, 5 - k, sprintf('%.0f Hz | %.0f Hz', 1e3/mean(m), 1e3/max(T.msMax(T.phase == k))), ...
        'FontSize', 10.5, 'Color', ink, 'HorizontalAlignment', 'left');
end
xline(ax, Ts, '--', 'LineWidth', 1.5, 'Color', ink);
text(ax, 26.5, 4.62, 'mean | worst', 'FontSize', 9.5, 'Color', ink2, 'HorizontalAlignment', 'left');
set(ax, 'YTick', 1:4, 'YTickLabel', flip(labels), 'YLim', [0.5 4.75], 'XLim', [0 36], 'XTick', 0:5:25);
xlabel(ax, 'MPC step time [ms]  (bar = median)');
title(ax, '(b)  Distribution per phase', 'FontSize', 13, 'Color', ink, 'HorizontalAlignment', 'left', 'Units', 'normalized', 'Position', [0 1.02]);

% (c) time vs active-set iterations
ax = nexttile(tl); hold(ax, 'on'); styl(ax); grid(ax, 'on');
for k = 1:4
    m = T.phase == k;
    scatter(ax, T.iters(m), T.ms(m), 30, col(k,:), 'filled', 'MarkerEdgeColor', 'w', 'LineWidth', 0.75);
end
ax.Layer = 'bottom';
c = polyfit(T.iters, T.ms, 1); xx = [0 max(T.iters) + 2];
plot(ax, xx, polyval(c, xx), '-', 'Color', ink2, 'LineWidth', 1.5);
text(ax, 50, 7, sprintf('linear fit:\n%.2f ms per iteration\n+ %.1f ms fixed', c(1), c(2)), ...
    'FontSize', 10.5, 'Color', ink, 'HorizontalAlignment', 'center', 'BackgroundColor', 'w');
yline(ax, Ts, '--', 'LineWidth', 1.5, 'Color', ink);
xlim(ax, xx); ylim(ax, [0 36]);
xlabel(ax, 'active-set iterations'); ylabel(ax, 'MPC step time [ms]');
legend(ax, labels, 'Location', 'northwest', 'Box', 'off', 'FontSize', 10, 'AutoUpdate', 'off');
title(ax, '(c)  Cost grows with the active constraints', 'FontSize', 13, 'Color', ink, 'HorizontalAlignment', 'left', 'Units', 'normalized', 'Position', [0 1.02]);

% (d) float vs double
ax = nexttile(tl); hold(ax, 'on'); styl(ax); grid(ax, 'on'); ax.YGrid = 'off';
fltHz = arrayfun(@(k) 1e3/mean(T.ms(T.phase == k)), 1:4);
y = 5 - (1:4);
barh(ax, y + 0.19, fltHz, 0.34, 'FaceColor', ink, 'EdgeColor', 'none');
barh(ax, y - 0.19, dblHz, 0.34, 'FaceColor', [0.72 0.74 0.78], 'EdgeColor', 'none');
for k = 1:4
    text(ax, fltHz(k)*1.12, y(k) + 0.19, sprintf('%.0f Hz', fltHz(k)), 'FontSize', 10, 'Color', ink);
    text(ax, dblHz(k)*1.12, y(k) - 0.19, sprintf('%.0f Hz', dblHz(k)), 'FontSize', 10, 'Color', ink2);
end
xline(ax, 40, '--', 'LineWidth', 1.5, 'Color', ink);
set(ax, 'XScale', 'log', 'XLim', [1 4000], 'YTick', 1:4, 'YTickLabel', flip(labels), 'YLim', [0.4 4.6]);
text(ax, 1.15, y(1) + 0.19, 'float32', 'FontSize', 9.5, 'Color', 'w', 'FontWeight', 'bold');
text(ax, 1.15, y(1) - 0.19, 'float64', 'FontSize', 9.5, 'Color', ink, 'FontWeight', 'bold');
xlabel(ax, {'mean MPC rate [Hz]  (log scale, dashed = 40 Hz)', 'float32 = hardware FPU, float64 = software emulation'});
title(ax, '(d)  Single precision is ~25x faster', 'FontSize', 13, 'Color', ink, 'HorizontalAlignment', 'left', 'Units', 'normalized', 'Position', [0 1.02]);

exportgraphics(f, fullfile(outDir, 'pil_esp32.png'), 'Resolution', 200);
set(f, 'Visible', 'on'); savefig(f, fullfile(outDir, 'pil_esp32.fig'));
fprintf('saved %s\n', fullfile(outDir, 'pil_esp32.png'));
