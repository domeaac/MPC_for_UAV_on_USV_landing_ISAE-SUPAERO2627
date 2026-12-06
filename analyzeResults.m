%% ANALYZERESULTS  Baseline analysis of the scheduled linear MPC (MPC Toolbox).
% Same setup as main.m. Switches on logging for the signals listed below
% (in memory only: the .slx is not saved and its logging is put back as it
% was), runs the simulation, then plots the results and prints metrics per phase.
% Touchdown / contact is left out on purpose (contact model still WIP).
%
% Logged signals (existing blocks, nothing is added to the model):
%   x, ref            [12] MPC state and reference: rel. pos, rel. vel, q vector part, body rates
%   u                 [4]  requested action [dT; tau_x; tau_y; tau_z] (sum of the 4 MPC outputs)
%   flag*             [1]  phase enable signals from the scheduler chart
%   schedDist         [1]  distance the chart uses to switch phase
%   dronePos, boatPos [3]  inertial positions
%   wCmd, w           [4]  rotor speeds: commanded (before saturation) and actual
%   wrench            [4]  actual [T; Mx; My; Mz] produced by the rotors

clear; close all; clc;
addpath(genpath(pwd))

% USER SETTINGS
model       = "model_LMPC_yawVarReallyRelative2";
StopTime    = 100;      % s
saveResults = true;     % png figures + csv metrics + mat signals in results/analysis_<date>

% SETUP (same as main.m)
settings    = setupSettings();
traj        = setupTargetTrajectory();
drone       = setupDrone();
boat        = setupBoat();
plane       = setupPlane();
environment = setupEnvironment();
scheduler   = setupScheduler();

scheduledControllersLin = setupScheduledLinearControllers(drone, environment);
mpcAPPROACH = scheduledControllersLin.APPROACH;
mpcCLOSEUP  = scheduledControllersLin.CLOSEUP;
mpcLANDING  = scheduledControllersLin.LANDING;
mpcFLARE    = scheduledControllersLin.FLARE;
params = [drone.mass; environment.g; drone.inertia_diagonalForm];

cfg    = setupMPCconfigs();
lim    = cfg.limitsScheduled;
Ts     = cfg.Ts;
phases = {'APPROACH', 'CLOSEUP', 'LANDING', 'FLARE'};
colors = [0.25 0.55 0.90; 0.95 0.65 0.15; 0.30 0.70 0.35; 0.85 0.30 0.30];


%% LOGGING (in memory only)
load_system(model);
set_param(model, 'StopTime', num2str(StopTime));
root = char(model);
ctrl = [root '/Drone Controller'];
act  = [root '/actuators mapping and modeling'];

logSpec = {
    gotoSource(ctrl, 'STATE'),    'x'
    gotoSource(ctrl, 'REF'),      'ref'
    gotoSource(ctrl, 'MV'),       'u'
    gotoSource(ctrl, 'APPRflag'), 'flagAPPROACH'
    gotoSource(ctrl, 'CLSflag'),  'flagCLOSEUP'
    gotoSource(ctrl, 'LDGflag'),  'flagLANDING'
    gotoSource(ctrl, 'FLRflag'),  'flagFLARE'
    outPort([ctrl '/Square Root']), 'schedDist'
    gotoSource(root, 'POS'),      'dronePos'
    gotoSource(root, 'A'),        'boatPos'
    outPort([act '/gravity feedforward + actuators mapping']), 'wCmd'
    outPort([act '/actuators modeling/Mux']),                  'w'
    outPort([act '/actuators modeling']),                      'wrench'
    };

wasDirty = get_param(model, 'Dirty');
oldModel = {get_param(model, 'SignalLogging'), get_param(model, 'SignalLoggingName')};
oldPorts = cell(size(logSpec, 1), 3);
for i = 1:size(logSpec, 1)
    ph = logSpec{i, 1};
    oldPorts(i, :) = {get_param(ph, 'DataLogging'), get_param(ph, 'DataLoggingNameMode'), get_param(ph, 'DataLoggingName')};
    set_param(ph, 'DataLogging', 'on', 'DataLoggingNameMode', 'Custom', 'DataLoggingName', logSpec{i, 2});
end
set_param(model, 'SignalLogging', 'on', 'SignalLoggingName', 'logsout');


%% RUN
simErr = [];
try
    out = sim(model);
catch simErr
end

% put the model logging back as it was
for i = 1:size(logSpec, 1)
    set_param(logSpec{i, 1}, 'DataLogging', oldPorts{i, 1}, 'DataLoggingNameMode', oldPorts{i, 2}, ...
        'DataLoggingName', oldPorts{i, 3});
end
set_param(model, 'SignalLogging', oldModel{1}, 'SignalLoggingName', oldModel{2});
set_param(model, 'Dirty', wasDirty);
if ~isempty(simErr), rethrow(simErr); end


%% SIGNALS on a common time grid (controller rate)
L    = out.logsout;
tEnd = L.getElement('x').Values.Time(end);
t    = (0:Ts:tEnd).';

x         = getSig(L, 'x',         t, 'linear');
ref       = getSig(L, 'ref',       t, 'linear');
u         = getSig(L, 'u',         t, 'previous');
schedDist = getSig(L, 'schedDist', t, 'linear');
dronePos  = getSig(L, 'dronePos',  t, 'linear');
boatPos   = getSig(L, 'boatPos',   t, 'linear');
wCmd      = getSig(L, 'wCmd',      t, 'previous');
w         = getSig(L, 'w',         t, 'linear');
uReal     = getSig(L, 'wrench',    t, 'linear') - [drone.mass*environment.g, 0, 0, 0];   % same deviation form as u

phase = zeros(size(t));                         % 0 = no MPC enabled
for k = 1:4
    phase(getSig(L, ['flag' phases{k}], t, 'previous') > 0.5) = k;
end

relPos  = x(:, 1:3);
relVel  = x(:, 4:6);
qv      = x(:, 7:9);
ratesD  = rad2deg(x(:, 10:12));
posErr  = vecnorm(relPos - ref(:, 1:3), 2, 2);
velErr  = vecnorm(relVel - ref(:, 4:6), 2, 2);
tiltDeg = acosd(max(-1, min(1, 1 - 2*(qv(:, 1).^2 + qv(:, 2).^2))));   % angle body z vs inertial z
relDist = vecnorm(dronePos - boatPos, 2, 2);


%% LIMITS of the active phase at each time step (NaN when no MPC is enabled)
P    = max(phase, 1);
on   = ones(size(t));  on(phase == 0) = NaN;
uLo  = [lim.thrust(P, 1), repmat(lim.torque(P, 1), 1, 3)] .* on;
uHi  = [lim.thrust(P, 2), repmat(lim.torque(P, 2), 1, 3)] .* on;
posLo   = lim.posMin(P, :) .* on;
posHi   = lim.posMax(P, :) .* on;
velLim  = lim.vel(P, :) .* on;
tiltLim = lim.tilt(P) .* on;                          % deg
qLim    = sind(min(tiltLim, 180)/2);                  % per-component bound the MPC puts on qx, qy
rateLim = rad2deg(lim.angRate(P, :)) .* on;           % deg/s

% saturation: MPC hard limits and rotor speed limits
tol      = 1e-3*(uHi - uLo);
mvSat    = any(u <= uLo + tol | u >= uHi - tol, 2);
rotorSat = any(wCmd < drone.actuators.w_min | wCmd > drone.actuators.w_max, 2);

% soft constraint violations (amount outside the limit, 0 if inside), same definition as the MPC
vPos  = max(max(max(posLo - relPos, relPos - posHi), [], 2), 0);                   % m
vVel  = max(max(abs(relVel) - velLim, [], 2), 0);                                  % m/s
vTilt = max(max(2*asind(min(abs(qv(:, 1:2)), 1)) - tiltLim, [], 2), 0);            % deg
vRate = max(max(abs(ratesD) - rateLim, [], 2), 0);                                 % deg/s


%% METRICS per phase
rowNames = [phases, {'ALL'}];
nR   = numel(rowNames);
rmsv = @(v) sqrt(mean(v.^2));
[tIn, dur, eRms, eMax, eExit, vRms, vExit, tiltMax, dTrms, tauRms, mvPct, rotPct, actT, actTau, ...
    pPct, pMax, vPct, vMax, tPct, tMax, rPct, rMax] = deal(nan(nR, 1));

for r = 1:nR
    if r <= 4, m = phase == r; else, m = phase > 0; end
    if ~any(m), continue; end
    iEnd = find(m, 1, 'last');

    tIn(r)     = t(find(m, 1));
    dur(r)     = nnz(m)*Ts;
    eRms(r)    = rmsv(posErr(m));
    eMax(r)    = max(posErr(m));
    eExit(r)   = posErr(iEnd);
    vRms(r)    = rmsv(velErr(m));
    vExit(r)   = velErr(iEnd);
    tiltMax(r) = max(tiltDeg(m));

    dTrms(r)  = rmsv(u(m, 1));
    tauRms(r) = rmsv(vecnorm(u(m, 2:4), 2, 2));
    mvPct(r)  = 100*mean(mvSat(m));
    rotPct(r) = 100*mean(rotorSat(m));
    actT(r)   = rmsv(u(m, 1) - uReal(m, 1));
    actTau(r) = rmsv(vecnorm(u(m, 2:4) - uReal(m, 2:4), 2, 2));

    pPct(r) = 100*mean(vPos(m) > 0);   pMax(r) = max(vPos(m));
    vPct(r) = 100*mean(vVel(m) > 0);   vMax(r) = max(vVel(m));
    tPct(r) = 100*mean(vTilt(m) > 0);  tMax(r) = max(vTilt(m));
    rPct(r) = 100*mean(vRate(m) > 0);  rMax(r) = max(vRate(m));
end

Ttrack = table(tIn, dur, eRms, eMax, eExit, vRms, vExit, tiltMax, 'RowNames', rowNames, 'VariableNames', ...
    {'tEntry_s', 'duration_s', 'posErrRMS_m', 'posErrMax_m', 'posErrExit_m', 'velErrRMS_ms', 'velErrExit_ms', 'tiltMax_deg'});
Teffort = table(dTrms, tauRms, mvPct, rotPct, actT, actTau, 'RowNames', rowNames, 'VariableNames', ...
    {'dT_RMS_N', 'tau_RMS_Nm', 'mvSat_pct', 'rotorSat_pct', 'thrustReqVsReal_RMS_N', 'torqueReqVsReal_RMS_Nm'});
Tviol = table(pPct, pMax, vPct, vMax, tPct, tMax, rPct, rMax, 'RowNames', rowNames, 'VariableNames', ...
    {'pos_pct', 'pos_max_m', 'vel_pct', 'vel_max_ms', 'tilt_pct', 'tilt_max_deg', 'rate_pct', 'rate_max_degs'});

seq   = phase([true; diff(phase) ~= 0]);
names = [{'NONE'}, phases];
fprintf('\n===== RUN SUMMARY =====\n');
fprintf('Simulated time       : %.2f s (StopTime %g s)\n', tEnd, StopTime);
fprintf('Phase sequence       : %s  (%d switches)\n', strjoin(names(seq + 1), ' > '), numel(seq) - 1);
fprintf('Final rel. pos error : %.3f m\n', posErr(end));
fprintf('Final rel. vel error : %.3f m/s\n', velErr(end));
fprintf('\n-- Tracking (error = MPC output - reference) --\n');                      disp(Ttrack)
fprintf('-- Control effort and saturation (ReqVsReal = MPC request vs rotors) --\n'); disp(Teffort)
fprintf('-- Soft constraint violations (%% of time outside, max amount) --\n');       disp(Tviol)


%% FIGURES
% 1) 3D trajectory, drone coloured by phase
newFig('trajectory');
ax = axes; hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on'); axis(ax, 'equal'); view(ax, 3);
for k = 1:4
    p = dronePos;  p(~(phase == k | [false; phase(1:end-1) == k]), :) = NaN;
    plot3(ax, p(:, 1), p(:, 2), p(:, 3), 'LineWidth', 2, 'Color', colors(k, :), 'DisplayName', phases{k});
end
plot3(ax, boatPos(:, 1), boatPos(:, 2), boatPos(:, 3), 'k--', 'LineWidth', 1.2, 'DisplayName', 'boat');
plot3(ax, dronePos(1, 1), dronePos(1, 2), dronePos(1, 3), 'ko', 'MarkerFaceColor', 'w', 'DisplayName', 'drone start');
plot3(ax, boatPos(1, 1), boatPos(1, 2), boatPos(1, 3), 'ks', 'MarkerFaceColor', 'k', 'DisplayName', 'boat start');
xlabel(ax, 'x [m]'); ylabel(ax, 'y [m]'); zlabel(ax, 'z [m]');
legend(ax, 'Location', 'bestoutside'); title(ax, 'Trajectory (drone coloured by phase)');

% 2) relative position + distances
tl = newFig('relative_position', 4, 1);
lbl = {'x_{rel} [m]', 'y_{rel} [m]', 'z_{rel} [m]'};
for i = 1:3
    ax = newTile(t, phase, colors, lbl{i});
    hi = [plot(ax, t, relPos(:, i), 'b', 'LineWidth', 1.3, 'DisplayName', 'MPC output'), ...
          plot(ax, t, ref(:, i), 'k:', 'LineWidth', 1.2, 'DisplayName', 'reference'), ...
          plot(ax, t, posLo(:, i), 'r--', 'DisplayName', 'soft limit')];
    plot(ax, t, posHi(:, i), 'r--', 'HandleVisibility', 'off');
    if i == 1, h = hi; end
end
ax = newTile(t, phase, colors, 'distance [m]');
plot(ax, t, relDist, 'b', 'LineWidth', 1.3, 'DisplayName', 'drone-boat distance');
plot(ax, t, schedDist, 'm-.', 'LineWidth', 1.3, 'DisplayName', 'distance used by scheduler');
yline(ax, [scheduler.radius1_in, scheduler.radius2_in, scheduler.radius3_in], 'k:', ...
    {'r_1', 'r_2', 'r_3'}, 'HandleVisibility', 'off');
legend(ax, 'Location', 'northeast');
finishFig(tl, h, colors, phases, 'Relative position (drone - boat)');

% 3) relative velocity
tl = newFig('relative_velocity', 3, 1);
lbl = {'v_{x,rel} [m/s]', 'v_{y,rel} [m/s]', 'v_{z,rel} [m/s]'};
for i = 1:3
    ax = newTile(t, phase, colors, lbl{i});
    hi = [plot(ax, t, relVel(:, i), 'b', 'LineWidth', 1.3, 'DisplayName', 'MPC output'), ...
          plot(ax, t, ref(:, 3 + i), 'k:', 'LineWidth', 1.2, 'DisplayName', 'reference'), ...
          plot(ax, t, velLim(:, i), 'r--', 'DisplayName', 'soft limit')];
    plot(ax, t, -velLim(:, i), 'r--', 'HandleVisibility', 'off');
    if i == 1, h = hi; end
end
finishFig(tl, h, colors, phases, 'Relative velocity');

% 4) attitude and body rates
tl = newFig('attitude_rates', 4, 2);
ax = newTile(t, phase, colors, 'tilt [deg]', [1 2]);
h = [plot(ax, t, tiltDeg, 'b', 'LineWidth', 1.3, 'DisplayName', 'MPC output'), ...
     plot(ax, NaN, NaN, 'k:', 'LineWidth', 1.2, 'DisplayName', 'reference'), ...
     plot(ax, t, tiltLim, 'r--', 'DisplayName', 'soft limit')];
lblQ = {'q_x', 'q_y', 'q_z'};
lblW = {'p [deg/s]', 'q [deg/s]', 'r [deg/s]'};
for i = 1:3
    ax = newTile(t, phase, colors, lblQ{i});
    plot(ax, t, qv(:, i), 'b', 'LineWidth', 1.3);
    plot(ax, t, ref(:, 6 + i), 'k:', 'LineWidth', 1.2);
    if i < 3
        plot(ax, t, qLim, 'r--');
        plot(ax, t, -qLim, 'r--');
    end
    ax = newTile(t, phase, colors, lblW{i});
    plot(ax, t, ratesD(:, i), 'b', 'LineWidth', 1.3);
    plot(ax, t, ref(:, 9 + i)*180/pi, 'k:', 'LineWidth', 1.2);
    plot(ax, t, rateLim(:, i), 'r--');
    plot(ax, t, -rateLim(:, i), 'r--');
end
finishFig(tl, h, colors, phases, 'Attitude (quaternion vector part, tilt) and body rates');

% 5) control action: MPC request vs what the rotors deliver
tl = newFig('control_action', 4, 1);
lbl = {'\DeltaT [N]', '\tau_x [N m]', '\tau_y [N m]', '\tau_z [N m]'};
for i = 1:4
    ax = newTile(t, phase, colors, lbl{i});
    hi = [plot(ax, t, u(:, i), 'b', 'LineWidth', 1.3, 'DisplayName', 'MPC request'), ...
          plot(ax, t, uReal(:, i), 'Color', [0.9 0.5 0], 'LineWidth', 1.0, 'DisplayName', 'rotors actual'), ...
          plot(ax, t, uHi(:, i), 'r--', 'DisplayName', 'hard limit')];
    plot(ax, t, uLo(:, i), 'r--', 'HandleVisibility', 'off');
    ylim(ax, 1.5*[min(uLo(:, i)), max(uHi(:, i))]);   % rotors start from 0 rad/s: the spin-up at t=0 (-m*g) is cut off
    if i == 1, h = hi; end
end
finishFig(tl, h, colors, phases, 'Control action (deviation from hover)');

% 6) rotor speeds
tl = newFig('rotors', 2, 2);
for i = 1:4
    ax = newTile(t, phase, colors, sprintf('\\omega_%d [rad/s]', i));
    hi = [plot(ax, t, w(:, i), 'b', 'LineWidth', 1.3, 'DisplayName', 'actual'), ...
          plot(ax, t, wCmd(:, i), 'k:', 'DisplayName', 'commanded (before saturation)')];
    yline(ax, [drone.actuators.w_min, drone.actuators.w_max], 'r--', 'HandleVisibility', 'off');
    if i == 1, h = hi; end
end
finishFig(tl, h, colors, phases, 'Rotor speeds (red: \omega_{min}, \omega_{max})');


%% SAVE
if saveResults
    outDir = fullfile(pwd, 'results', "analysis_" + string(datetime('now', 'Format', 'yyyyMMdd_HHmmss')));
    mkdir(outDir);
    for f = findobj('Type', 'figure', 'Tag', 'analysis')'
        exportgraphics(f, fullfile(outDir, f.Name + ".png"), 'Resolution', 200);
    end
    writetable(Ttrack,  fullfile(outDir, 'metrics_tracking.csv'),   'WriteRowNames', true);
    writetable(Teffort, fullfile(outDir, 'metrics_effort.csv'),     'WriteRowNames', true);
    writetable(Tviol,   fullfile(outDir, 'metrics_violations.csv'), 'WriteRowNames', true);
    save(fullfile(outDir, 'signals.mat'), 't', 'x', 'ref', 'u', 'uReal', 'w', 'wCmd', 'phase', ...
        'dronePos', 'boatPos', 'schedDist');
    fprintf('Results saved in %s\n', outDir);
end


%% LOCAL FUNCTIONS
function ph = gotoSource(sys, tag)
% output port that feeds the Goto block with this tag (searched only in sys)
g = find_system(sys, 'SearchDepth', 1, 'BlockType', 'Goto', 'GotoTag', tag);
if numel(g) ~= 1
    error('analyzeResults:goto', 'Expected one Goto "%s" in %s, found %d.', tag, sys, numel(g));
end
pc = get_param(g{1}, 'PortHandles');
ph = get_param(get_param(pc.Inport(1), 'Line'), 'SrcPortHandle');
end

function ph = outPort(blk)
pc = get_param(blk, 'PortHandles');
ph = pc.Outport(1);
end

function d = getSig(L, name, t, method)
% logged signal resampled on t, returned as [numel(t) x nChannels]
v  = L.getElement(name).Values;
tt = v.Time;
dd = double(v.Data);
n  = numel(tt);
if ~(ismatrix(dd) && size(dd, 1) == n)
    dd = reshape(dd, [], n).';          % time is the last dimension
end
[tt, ia] = unique(tt, 'last');           % variable-step logs can repeat time stamps
dd = dd(ia, :);
if isscalar(tt)
    d = repmat(dd, numel(t), 1);
    return
end
d = interp1(tt, dd, t, method);
d = fillmissing(d, 'nearest');
end

function tl = newFig(name, rows, cols)
figure('Name', name, 'Tag', 'analysis', 'Color', 'w', 'Position', [60 60 1100 800]);
if nargin > 1
    tl = tiledlayout(rows, cols, 'TileSpacing', 'compact', 'Padding', 'compact');
end
end

function ax = newTile(t, phase, colors, yLabel, span)
if nargin < 5, span = [1 1]; end
ax = nexttile(span);
hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
edges = [1; find(diff(phase) ~= 0) + 1; numel(t)];
for i = 1:numel(edges) - 1
    k = phase(edges(i));
    if k > 0
        xregion(ax, t(edges(i)), t(edges(i + 1)), 'FaceColor', colors(k, :), 'FaceAlpha', 0.12, ...
            'HandleVisibility', 'off');
    end
end
ylabel(ax, yLabel);
xlim(ax, [t(1) t(end)]);
end

function finishFig(tl, h, colors, phases, ttl)
% shared legend (lines h of the first tile + phase colours) and titles
ax = nexttile(tl, 1);
hp = gobjects(1, numel(phases));
for k = 1:numel(phases)
    hp(k) = patch(ax, NaN, NaN, colors(k, :), 'FaceAlpha', 0.3, 'EdgeColor', 'none', 'DisplayName', phases{k});
end
lg = legend(ax, [h, hp]);
lg.Layout.Tile = 'east';
xlabel(tl, 'time [s]');
title(tl, ttl);
end
