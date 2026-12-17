%% POSTPROCESSRESULTS  Plots and metrics for the scheduled linear MPC (MPC Toolbox)
%
% Analyses one closed-loop simulation of the scheduled MPC model: phase
% sequence, tracking, soft-constraint violations, actuator use.
%
% Two modes (USER SETTINGS):
%   runSim = true    same setup as main.m; switches on signal logging in memory
%                    only (the .slx is not saved and its logging settings are
%                    put back), runs the model, then analyses the run.
%   runSim = false   loads signals.mat from an earlier run and only redoes
%                    metrics and figures (no simulation).
%
% Everything is shown in one window: pick a plot or table from the drop-down
% menu at the top. Nothing is printed in the Command Window.
%
% Output, if saveOutputs = true: results/postproc_<yyyymmdd_HHMMSS>/
%   viewer.fig              the whole window (reopen it with openfig)
%   fig*.png                each plot as an image
%   metrics_per_phase.csv   metrics (rows = metrics, columns = phases)
%   config_per_phase.csv    MPC limits and weights actually used in the run
%   summary.txt             global results and run info
%   signals.mat             resampled signals (reload them with runSim = false)
%   animation.mp4           3D scene of drone and barge (if saveAnimation = true)
%
% Conventions: inertial frame with z up. MPC state x = [dp dv qv w], with
% dp = p_drone - p_target, dv = v_drone - v_target, qv = vector part of the
% drone quaternion (scalar last), w = body rates. MPC input u = [dT tx ty tz],
% dT = thrust on top of the m*g feedforward.
% All signals are resampled on the controller grid (step Ts): a phase that
% lasts less than one controller step does not show up.
% Needs MATLAB R2023a or later (xregion).

clear; close all; clc;
close all force
addpath(genpath(pwd))
oldVerbosity = mpcverbosity('off');   % no MPC Toolbox messages in the Command Window

%% USER SETTINGS
runSim        = true;
model         = "model_LMPC_yawVarReallyRelative2";
StopTime      = 250;          % s
signalsFile   = "";           % runSim = false: path to a signals.mat from an earlier run
saveOutputs   = false;
%saveOutputs   = true;
outRoot       = "results";
arrivalRadius = 0.10;         % m, |dp| below which the drone counts as on target
tPlotMax      = [];           % s, end of the time axis in the plots ([] = auto: settled + 15 s)
zoomWindow    = [];           % s, [t0 t1] of the input zoom plot ([] = auto: 1.5 s around the first torque saturation)
bargeSize     = [3 1.5 0.35 0.4];  % m, barge [length width depth rake] drawn in the 3D scene (see bargeMesh)
saveAnimation = true;         % with saveOutputs: also write animation.mp4 of the 3D scene
animStep      = 0.1;          % s, time between two frames of the video


%% RUN (or load)
phases      = {'APPROACH', 'CLOSEUP', 'LANDING', 'FLARE'};   % controller / flag names
phaseLabels = {'APPROACH', 'CLOSE-UP', 'LANDING', 'FLARE'};  % names shown in plots

if runSim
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
    cfg         = setupMPCconfigs();

    % LOGGING (in memory only)
    load_system(model);
    set_param(model, 'StopTime', num2str(StopTime));
    root = char(model);
    ctrl = [root '/Drone Controller'];
    act  = [root '/actuators mapping and modeling'];

    % {port, name, resampling method}
    logSpec = {
        gotoSource(ctrl, 'STATE'),    'x',              'linear'     % MPC state [12]
        gotoSource(ctrl, 'REF'),      'ref',            'linear'     % MPC reference [12]
        gotoSource(ctrl, 'MV'),       'u',              'previous'   % requested [dT tx ty tz]
        gotoSource(ctrl, 'APPRflag'), 'flagAPPROACH',   'previous'
        gotoSource(ctrl, 'CLSflag'),  'flagCLOSEUP',    'previous'
        gotoSource(ctrl, 'LDGflag'),  'flagLANDING',    'previous'
        gotoSource(ctrl, 'FLRflag'),  'flagFLARE',      'previous'
        gotoSource(root, 'POS'),      'dronePos',       'linear'
        gotoSource(root, 'A'),        'targetPos',      'linear'     % boat (deck centre) position
        animDcmSource(root, 2),       'boatDCM',        'linear'     % DCM entering the UAV Animation chain, UAV 2 (boat)
        animDcmSource(root, 1),       'droneDCM',       'linear'     % DCM entering the UAV Animation chain, UAV 1 (drone)
        outPort([act '/gravity feedforward + actuators mapping']), 'wCmd',   'previous'  % before saturation
        outPort([act '/actuators modeling/Mux']),                  'w',      'linear'    % actual rotor speeds
        outPort([act '/actuators modeling']),                      'wrench', 'linear'    % actual [T Mx My Mz]
        outPort([root '/Environment']),                            'env',    'linear'    % gravity + contact
        };

    wasDirty = get_param(model, 'Dirty');
    oldModel = {get_param(model, 'SignalLogging'), get_param(model, 'SignalLoggingName')};
    oldPorts = cell(size(logSpec, 1), 3);
    for i = 1:size(logSpec, 1)
        ph = logSpec{i, 1};
        oldPorts(i, :) = {get_param(ph, 'DataLogging'), get_param(ph, 'DataLoggingNameMode'), ...
            get_param(ph, 'DataLoggingName')};
        set_param(ph, 'DataLogging', 'on', 'DataLoggingNameMode', 'Custom', 'DataLoggingName', logSpec{i, 2});
    end
    set_param(model, 'SignalLogging', 'on', 'SignalLoggingName', 'logsout');

    simErr = [];
    tic;
    try
        out = sim(model);
    catch simErr
    end
    wallTime = toc;

    % put the model logging back as it was
    for i = 1:size(logSpec, 1)
        set_param(logSpec{i, 1}, 'DataLogging', oldPorts{i, 1}, 'DataLoggingNameMode', oldPorts{i, 2}, ...
            'DataLoggingName', oldPorts{i, 3});
    end
    set_param(model, 'SignalLogging', oldModel{1}, 'SignalLoggingName', oldModel{2});
    set_param(model, 'Dirty', wasDirty);
    if ~isempty(simErr), mpcverbosity(oldVerbosity); rethrow(simErr); end

    % SIGNALS on the controller time grid
    S = collectSignals(out.logsout, logSpec(:, 2:3), cfg.Ts);

    meta.model       = model;
    meta.commit      = gitCommit();
    meta.date        = datetime('now');
    meta.StopTime    = StopTime;
    meta.wallTime    = wallTime;
    meta.Ts          = cfg.Ts;
    meta.P           = cfg.P;
    meta.M           = cfg.M;
    meta.phases      = phases;
    meta.phaseLabels = phaseLabels;
    meta.mass        = drone.mass;
    meta.g           = environment.g;
    meta.wMin        = drone.actuators.w_min;
    meta.wMax        = drone.actuators.w_max;
    meta.wHover      = sqrt(drone.mass*environment.g/(4*drone.actuators.kf));
    meta.rotorPos    = drone.actuators.pos;     % [x y] of the rotors, body frame
    meta.scheduler   = scheduler;
    meta.lim         = readLimits(scheduledControllersLin, phases);
    outDir = fullfile(outRoot, "postproc_" + string(datetime('now', 'Format', 'yyyyMMdd_HHmmss')));
else
    load(signalsFile, 'S', 'meta');
    outDir = fullfile(outRoot, "postproc_" + string(datetime('now', 'Format', 'yyyyMMdd_HHmmss')) + "_replot");
end


%% METRICS
D = deriveSignals(S, meta);
[T, G] = computeMetrics(S, D, meta, arrivalRadius);
Tcfg   = configTable(meta);

if saveOutputs
    if ~isfolder(outDir), mkdir(outDir); end
    writetable(T,    fullfile(outDir, 'metrics_per_phase.csv'), 'WriteRowNames', true);
    writetable(Tcfg, fullfile(outDir, 'config_per_phase.csv'),  'WriteRowNames', true);
    fid = fopen(fullfile(outDir, 'summary.txt'), 'w');
    fprintf(fid, '%s\n', G.lines{:});
    fclose(fid);
    save(fullfile(outDir, 'signals.mat'), 'S', 'meta', 'T', 'G');
end


%% FIGURES
% Phase colours: first four slots of the reference categorical palette
% (blue, orange, aqua, yellow), always in this order.
C.phase = [37 125 224; 244 114 48; 0 184 148; 242 166 0] / 255;
C.ink   = [25 25 25] / 255;       % actual signals, text
C.ink2  = [102 102 102] / 255;    % references / commands (dashed)
C.bound = [150 150 150] / 255;    % MPC bounds (dotted)
C.grid  = [231 231 231] / 255;

if isempty(tPlotMax)
    if isfinite(G.tSettle), tPlotMax = min(S.t(end), G.tSettle + 15); else, tPlotMax = S.t(end); end
end

P.C      = C;
P.t      = S.t;
P.tMax   = tPlotMax;
P.segs   = phaseSegments(S.t, D.phase);
P.labels = meta.phaseLabels;
P.save   = saveOutputs;
P.outDir = outDir;
P.viewer = createViewer(outDir);   % one window, plots chosen from a drop-down menu

addTablePanels(P, G, T, Tcfg);

figTrajectory(P, S);
figDistance(P, D, meta, arrivalRadius);

plotChannels(P, 'fig03_relative_position', 'Relative position (drone - target)', ...
    D.dp, S.ref(:, 1:3), D.ovMin(:, 1:3), D.ovMax(:, 1:3), ...
    {'\Deltax [m]', '\Deltay [m]', '\Deltaz [m]'}, {'Actual', 'Reference', 'MPC bound'});

plotChannels(P, 'fig04_relative_velocity', 'Relative velocity (drone - target)', ...
    D.dv, S.ref(:, 4:6), D.ovMin(:, 4:6), D.ovMax(:, 4:6), ...
    {'\Deltav_x [m/s]', '\Deltav_y [m/s]', '\Deltav_z [m/s]'}, {'Actual', 'Reference', 'MPC bound'});

tiltMax = 2*asind(clampUnit(D.ovMax(:, 7:8)));
tiltMax(~isfinite(D.ovMax(:, 7:8))) = NaN;
noBound = NaN(size(D.eul, 1), 1);
plotChannels(P, 'fig05_attitude', 'Drone attitude (ZYX Euler angles from the MPC quaternion state)', ...
    D.eul, D.eulRef, [-tiltMax, noBound], [tiltMax, noBound], ...
    {'Roll [deg]', 'Pitch [deg]', 'Yaw [deg]'}, {'Actual', 'Reference', 'Tilt bound (on q_x, q_y)'});

plotChannels(P, 'fig06_body_rates', 'Body angular rates', ...
    D.rate, D.rateRef, rad2deg(D.ovMin(:, 10:12)), rad2deg(D.ovMax(:, 10:12)), ...
    {'p [deg/s]', 'q [deg/s]', 'r [deg/s]'}, {'Actual', 'Reference (boat)', 'MPC bound'});

inputLabels = {'\DeltaT [N]', '\tau_x [N m]', '\tau_y [N m]', '\tau_z [N m]'};
inputNames  = {'Exerted (rotors)', 'Requested (MPC, held)', 'MPC limit'};
plotChannels(P, 'fig07_inputs', 'MPC inputs: requested vs exerted by the rotors', ...
    D.uReal, S.u, D.mvMin, D.mvMax, inputLabels, inputNames, struct('refStairs', true));

if isempty(zoomWindow)
    iz = find(any(S.u(:, 2:3) >= D.mvMax(:, 2:3) - 1e-3 | S.u(:, 2:3) <= D.mvMin(:, 2:3) + 1e-3, 2), 1);
    if isempty(iz), iz = find(D.phase > 0, 1); end
    zoomWindow = S.t(iz) + [-0.25 1.25];
    zoomWindow = min(max(zoomWindow, S.t(1)), S.t(end));
end
plotChannels(P, 'fig07b_inputs_zoom', sprintf('MPC inputs, zoom on %.2f-%.2f s (one step = %g s)', ...
    zoomWindow, meta.Ts), D.uReal, S.u, D.mvMin, D.mvMax, inputLabels, inputNames, ...
    struct('refStairs', true, 'tLim', zoomWindow, 'markers', true));

figRotors(P, S, meta);
figConstraintSummary(P, T);

iFinal = find(D.phase >= 3, 1, 'first');      % from LANDING on
if ~isempty(iFinal)
    plotChannels(P, 'fig10_final_approach', 'Final approach: vertical channel', ...
        [D.dp(:, 3), D.dv(:, 3)], S.ref(:, [3 6]), D.ovMin(:, [3 6]), D.ovMax(:, [3 6]), ...
        {'\Deltaz [m]', '\Deltav_z [m/s]'}, {'Actual', 'Reference', 'MPC bound'}, ...
        struct('tLim', [S.t(iFinal), P.tMax]));
end

if isfield(S, 'boatDCM') && isfield(S, 'droneDCM')   % not in signals.mat files from older runs
    figScene3D(P, S, meta, G, bargeMesh(bargeSize(1), bargeSize(2), bargeSize(3), bargeSize(4)), ...
        saveAnimation, animStep);
end

% show the first page and save the whole viewer
P.viewer.Value = 1;
P.viewer.Callback(P.viewer, []);
if saveOutputs
    savefig(P.viewer.Parent, fullfile(outDir, 'viewer.fig'));
end
mpcverbosity(oldVerbosity);


%% ====================================================================== %%
%                              LOCAL FUNCTIONS                             %
%% ====================================================================== %%

function ph = gotoSource(sys, tag)
% Output port that feeds the (not commented) Goto block with this tag.
b = find_system(sys, 'SearchDepth', 1, 'BlockType', 'Goto', 'GotoTag', tag);
b = b(strcmp(get_param(b, 'Commented'), 'off'));
assert(isscalar(b), 'postprocess:goto', ...
    'Expected one active Goto "%s" in %s, found %d.', tag, sys, numel(b));
lh = get_param(b{1}, 'LineHandles');
ph = get_param(lh.Inport(1), 'SrcPortHandle');
end


function ph = animDcmSource(root, k)
% Output port of the DCM that, through Dcm2Quat, gives the rotation of UAV k
% in the UAV Animation block (k = input order of the concatenation feeding
% its rotation port). Walks upstream from the animation block, so it follows
% the wiring of the model instead of a fixed Goto tag. A From block is
% resolved to the signal feeding its Goto (DataLogging needs a real source).
anim = find_system(root, 'SearchDepth', 1, 'ReferenceBlock', 'uavutilslib/UAV Animation');
anim = anim(strcmp(get_param(anim, 'Commented'), 'off'));
assert(isscalar(anim), 'postprocess:anim', 'Expected one active UAV Animation block in %s, found %d.', ...
    root, numel(anim));

ph  = srcPort(anim{1}, 2);                   % rotation input (quaternions of all UAVs)
blk = get_param(ph, 'Parent');
assert(strcmp(get_param(blk, 'BlockType'), 'Concatenate'), 'postprocess:anim', ...
    'Rotation input of UAV Animation is not fed by a Concatenate block (%s).', blk);
ph  = srcPort(blk, k);

for hop = 1:10                               % Reshape / Signal Conversion ... up to Dcm2Quat
    blk = get_param(ph, 'Parent');
    if strcmp(get_param(blk, 'BlockType'), 'Dcm2Quat'), break; end
    assert(hop < 10, 'postprocess:anim', 'No Dcm2Quat found upstream of UAV %d of UAV Animation.', k);
    ph = srcPort(blk, 1);
end
ph  = srcPort(blk, 1);                       % the DCM entering Dcm2Quat

blk = get_param(ph, 'Parent');
if strcmp(get_param(blk, 'BlockType'), 'From')
    ph = gotoSource(get_param(blk, 'Parent'), get_param(blk, 'GotoTag'));
end
end


function ph = srcPort(blk, i)
% Output port driving input port i of blk.
lh = get_param(blk, 'LineHandles');
assert(lh.Inport(i) > 0, 'postprocess:line', 'Input %d of %s is not connected.', i, blk);
ph = get_param(lh.Inport(i), 'SrcPortHandle');
end


function ph = outPort(blk, k)
if nargin < 2, k = 1; end
p  = get_param(blk, 'PortHandles');
ph = p.Outport(k);
end


function S = collectSignals(L, spec, dt)
% Resamples every logged signal on one time grid with step dt.
% spec: {name, method} with method 'linear' (continuous) or 'previous' (held).
tEnd = inf;
for i = 1:size(spec, 1)
    tEnd = min(tEnd, L.getElement(spec{i, 1}).Values.Time(end));
end
S.t = (0:dt:tEnd).';
for i = 1:size(spec, 1)
    S.(spec{i, 1}) = resampleSig(L.getElement(spec{i, 1}).Values, S.t, spec{i, 2});
end
end


function y = resampleSig(ts, t, method)
time = ts.Time(:);
Dt   = ts.Data;
n    = numel(time);
if ndims(Dt) == 3                 % [a x b x N]
    Dt = reshape(Dt, [], n).';
elseif size(Dt, 1) ~= n           % [m x N]
    Dt = Dt.';
end
[time, ia] = unique(time, 'last');
y = interp1(time, double(Dt(ia, :)), t, method, 'extrap');
end


function lim = readLimits(ctrls, phases)
% Bounds and weights read back from the MPC objects used in the run.
nP = numel(phases);
lim.mvMin = -inf(nP, 4);   lim.mvMax = inf(nP, 4);
lim.ovMin = -inf(nP, 12);  lim.ovMax = inf(nP, 12);
lim.wOut  = zeros(nP, 12); lim.wRate = zeros(nP, 4);
for k = 1:nP
    c = ctrls.(phases{k});
    for i = 1:4
        lim.mvMin(k, i) = c.MV(i).Min(1);
        lim.mvMax(k, i) = c.MV(i).Max(1);
    end
    for j = 1:12
        lim.ovMin(k, j) = c.OV(j).Min(1);
        lim.ovMax(k, j) = c.OV(j).Max(1);
    end
    lim.wOut(k, :)  = c.Weights.OutputVariables(1, :);
    lim.wRate(k, :) = c.Weights.ManipulatedVariablesRate(1, :);
end
end


function c = gitCommit()
c = 'n/a';
try
    [st, h] = system('git rev-parse --short HEAD');
    if st == 0
        c = strtrim(h);
        [~, d] = system('git status --porcelain --untracked-files=no');
        if ~isempty(strtrim(d)), c = [c ' (with uncommitted changes)']; end
    end
catch
end
end


function D = deriveSignals(S, meta)
N  = numel(S.t);
nP = numel(meta.phases);
mg = meta.mass*meta.g;

D.phase = zeros(N, 1);                 % 0 = no MPC enabled
for k = 1:nP
    D.phase(S.(['flag' meta.phases{k}]) > 0.5) = k;
end

D.dp      = S.x(:, 1:3);
D.dv      = S.x(:, 4:6);
D.dist    = vecnorm(D.dp, 2, 2);
D.eul     = quatVecToEulerDeg(S.x(:, 7:9));
D.eulRef  = quatVecToEulerDeg(S.ref(:, 7:9));
D.tilt    = acosd(clampUnit(1 - 2*sum(S.x(:, 7:8).^2, 2)));   % angle between body z and vertical
D.rate    = rad2deg(S.x(:, 10:12));
D.rateRef = rad2deg(S.ref(:, 10:12));
D.uReal   = S.wrench - [mg 0 0 0];                            % same deviation form as u
D.contact = S.env(:, 1:3) - [0 0 -mg];                        % environment force without gravity

% bounds of the active controller, sample by sample (NaN when no MPC is active)
D.ovMin = NaN(N, 12);  D.ovMax = NaN(N, 12);
D.mvMin = NaN(N, 4);   D.mvMax = NaN(N, 4);
for k = 1:nP
    m = D.phase == k;
    D.ovMin(m, :) = repmat(meta.lim.ovMin(k, :), nnz(m), 1);
    D.ovMax(m, :) = repmat(meta.lim.ovMax(k, :), nnz(m), 1);
    D.mvMin(m, :) = repmat(meta.lim.mvMin(k, :), nnz(m), 1);
    D.mvMax(m, :) = repmat(meta.lim.mvMax(k, :), nnz(m), 1);
end
end


function e = quatVecToEulerDeg(qv)
% ZYX Euler angles [roll pitch yaw] in deg from the quaternion vector part
% (scalar last, scalar >= 0 as in DCM2quat).
qx = qv(:, 1); qy = qv(:, 2); qz = qv(:, 3);
qw = sqrt(max(0, 1 - qx.^2 - qy.^2 - qz.^2));
roll  = atan2(2*(qw.*qx + qy.*qz), 1 - 2*(qx.^2 + qy.^2));
pitch = asin(clampUnit(2*(qw.*qy - qz.*qx)));
yaw   = atan2(2*(qw.*qz + qx.*qy), 1 - 2*(qy.^2 + qz.^2));
e = rad2deg([roll pitch yaw]);
end


function v = clampUnit(v)
v = min(1, max(-1, v));
end


function r = reversalsPerSecond(u, Ts, tol)
% Sign changes of the input increment per second: about 1/Ts when the input
% flips direction at every controller step (chattering). Increments smaller
% than tol (1% of the input range) are ignored.
du = diff(u);
s  = sign(du(abs(du) > tol));
r  = nnz(diff(s) ~= 0) / (numel(u)*Ts);
end


function [T, G] = computeMetrics(S, D, meta, arrivalRadius)
t   = S.t;
N   = numel(t);
nP  = numel(meta.phases);
tolPos = 1e-3; tolVel = 1e-3; tolAng = 1e-2; tolRate = 1e-2;   % m, m/s, deg, deg/s
rmsv = @(v) sqrt(mean(v.^2));
pct  = @(b) 100*mean(b);
mx   = @(v) max([v(:); 0]);

% soft-bound violations of the active controller, sample by sample
% (violations below the tolerances above are numerical noise and are ignored)
x    = S.x;
viol = max(0, x - D.ovMax) + max(0, D.ovMin - x);
viol(isnan(viol)) = 0;
violPos = viol(:, 1:3);   violPos(violPos < tolPos) = 0;
violVel = viol(:, 4:6);   violVel(violVel < tolVel) = 0;
ang     = 2*asind(clampUnit(x(:, 7:8)));                 % the tilt bound is on qx, qy
violAng = max(0, ang - 2*asind(clampUnit(D.ovMax(:, 7:8)))) + ...
          max(0, 2*asind(clampUnit(D.ovMin(:, 7:8))) - ang);
violAng(isnan(violAng) | violAng < tolAng) = 0;
violRate = rad2deg(viol(:, 10:12));  violRate(violRate < tolRate) = 0;

tolMV = 1e-3*(D.mvMax - D.mvMin);
tolMV(~isfinite(tolMV)) = 1e-6;
satMV    = (S.u >= D.mvMax - tolMV) | (S.u <= D.mvMin + tolMV);
rotorSat = any(S.wCmd > meta.wMax | S.wCmd < meta.wMin, 2);
% rotor tracking: the wrench at t_k comes from the command held during [t_k-1, t_k)
uPrev    = [S.u(1, :); S.u(1:end-1, :)];
misT     = D.uReal(:, 1) - uPrev(:, 1);
misTau   = vecnorm(D.uReal(:, 2:4) - uPrev(:, 2:4), 2, 2);
dvNorm   = vecnorm(D.dv, 2, 2);
rateNorm = vecnorm(D.rate, 2, 2);
tauNorm  = vecnorm(S.u(:, 2:4), 2, 2);

names = {
    'Start time [s]'
    'Duration [s]'
    'RMS |dp| [m]'
    'Max |dp| [m]'
    '|dp| at phase end [m]'
    'RMS |dv| [m/s]'
    'Max |dv| [m/s]'
    'Max tilt [deg]'
    'Max |w| [deg/s]'
    'Pos. bound violated [% time]'
    'Max pos. violation [m]'
    'Vel. bound violated [% time]'
    'Max vel. violation [m/s]'
    'Tilt bound violated [% time]'
    'Max tilt violation [deg]'
    'Rate bound violated [% time]'
    'Max rate violation [deg/s]'
    'dT at limit [% time]'
    'tau_x at limit [% time]'
    'tau_y at limit [% time]'
    'tau_z at limit [% time]'
    'Rotor cmd saturated [% time]'
    'dT reversals [1/s]'
    'tau_x reversals [1/s]'
    'tau_y reversals [1/s]'
    'tau_z reversals [1/s]'
    'RMS dT requested [N]'
    'RMS |tau| requested [N m]'
    'RMS dT rotor tracking error [N]'
    'RMS |tau| rotor tracking error [N m]'
    };
uRange = meta.lim.mvMax - meta.lim.mvMin;           % [phases x 4]
uRange(~isfinite(uRange)) = NaN;
M = NaN(numel(names), nP + 1);
for c = 1:nP + 1
    if c <= nP, m = D.phase == c; tolRev = 1e-2*uRange(c, :);
    else,       m = D.phase > 0;  tolRev = 1e-2*min(uRange, [], 1, 'omitnan');
    end
    tolRev(isnan(tolRev)) = 1e-6;
    if ~any(m), continue; end
    i0 = find(m, 1, 'first');
    i1 = find(m, 1, 'last');
    M(:, c) = [
        t(i0)
        nnz(m)*meta.Ts
        rmsv(D.dist(m))
        max(D.dist(m))
        D.dist(i1)
        rmsv(dvNorm(m))
        max(dvNorm(m))
        max(D.tilt(m))
        max(rateNorm(m))
        pct(any(violPos(m, :) > 0, 2))
        mx(violPos(m, :))
        pct(any(violVel(m, :) > 0, 2))
        mx(violVel(m, :))
        pct(any(violAng(m, :) > 0, 2))
        mx(violAng(m, :))
        pct(any(violRate(m, :) > 0, 2))
        mx(violRate(m, :))
        pct(satMV(m, 1))
        pct(satMV(m, 2))
        pct(satMV(m, 3))
        pct(satMV(m, 4))
        pct(rotorSat(m))
        reversalsPerSecond(S.u(m, 1), meta.Ts, tolRev(1))
        reversalsPerSecond(S.u(m, 2), meta.Ts, tolRev(2))
        reversalsPerSecond(S.u(m, 3), meta.Ts, tolRev(3))
        reversalsPerSecond(S.u(m, 4), meta.Ts, tolRev(4))
        rmsv(S.u(m, 1))
        rmsv(tauNorm(m))
        rmsv(misT(m))
        rmsv(misTau(m))
        ];
end
T = array2table(M, 'RowNames', names, 'VariableNames', [meta.phaseLabels, {'ALL'}]);

% ---- global results ----
segs   = phaseSegments(t, D.phase);
active = segs(segs(:, 1) > 0, :);
seq    = strjoin(arrayfun(@(k) sprintf('%s @ %.3f s', meta.phaseLabels{active(k, 1)}, active(k, 2)), ...
    1:size(active, 1), 'UniformOutput', false), '  ->  ');
nBack  = sum(diff(active(:, 1)) < 0);
never  = meta.phaseLabels(~ismember(1:nP, active(:, 1)));

iFirst = find(D.dist <= arrivalRadius, 1, 'first');
iOut   = find(D.dist > arrivalRadius, 1, 'last');
if isempty(iOut), tSettle = t(1); elseif iOut == N, tSettle = NaN; else, tSettle = t(iOut + 1); end
mFinal = D.phase >= 3;

L = {};
L{end+1} = 'RUN';
L{end+1} = sprintf('  model              %s', meta.model);
L{end+1} = sprintf('  git commit         %s', meta.commit);
L{end+1} = sprintf('  date               %s', char(meta.date));
L{end+1} = sprintf('  MPC                Ts = %g s, prediction P = %d (%.2f s), control M = %d', ...
    meta.Ts, meta.P, meta.P*meta.Ts, meta.M);
L{end+1} = sprintf('  simulated          %.2f s of %.2f s (wall time %.1f s, %.2fx real time)', ...
    t(end), meta.StopTime, meta.wallTime, t(end)/meta.wallTime);
L{end+1} = '';
L{end+1} = 'SCHEDULER';
L{end+1} = sprintf('  radii in/out       r1 = %g/%g m, r2 = %g/%g m, r3 = %g/%g m', ...
    meta.scheduler.radius1_in, meta.scheduler.radius1_out, meta.scheduler.radius2_in, ...
    meta.scheduler.radius2_out, meta.scheduler.radius3_in, meta.scheduler.radius3_out);
L{end+1} = sprintf('  initial |dp|       %.3f m', D.dist(1));
L{end+1} = sprintf('  sequence           %s', seq);
if ~isempty(never)
    L{end+1} = sprintf('  never active       %s (for at least one controller step)', strjoin(never, ', '));
end
L{end+1} = sprintf('  phase switches     %d (of which %d back to an earlier phase)', size(active, 1) - 1, nBack);
L{end+1} = sprintf('  no MPC active      %.3f s', nnz(D.phase == 0)*meta.Ts);
L{end+1} = '';
L{end+1} = sprintf('ARRIVAL (|dp| <= %.2f m)', arrivalRadius);
if isempty(iFirst)
    L{end+1} = '  first reached      never';
else
    L{end+1} = sprintf('  first reached      %.3f s, |dv| = %.3f m/s, dv_z = %.3f m/s', ...
        t(iFirst), vecnorm(D.dv(iFirst, :)), D.dv(iFirst, 3));
end
L{end+1} = sprintf('  stays within from  %.3f s', tSettle);
L{end+1} = sprintf('  final |dp|         %.4f m   dp = [%.4f %.4f %.4f] m', D.dist(end), D.dp(end, :));
L{end+1} = sprintf('  final dv           [%.4f %.4f %.4f] m/s', D.dv(end, :));
L{end+1} = '';
L{end+1} = 'DECK AND CONTACT';
if any(mFinal)
    L{end+1} = sprintf('  min dp_z (LANDING+FLARE)   %.4f m (negative = below the deck)', min(D.dp(mFinal, 3)));
    L{end+1} = sprintf('  time with dp_z < -1 mm     %.3f s', nnz(mFinal & D.dp(:, 3) < -tolPos)*meta.Ts);
else
    L{end+1} = '  LANDING never reached';
end
L{end+1} = sprintf('  max contact force          %.2f N', max(vecnorm(D.contact, 2, 2)));
L{end+1} = '';
L{end+1} = 'ACTUATORS';
L{end+1} = sprintf('  max tilt           %.2f deg', max(D.tilt));
L{end+1} = sprintf('  rotor speed        %.0f .. %.0f rad/s (limits %g .. %g, hover %.0f)', ...
    min(S.w, [], 'all'), max(S.w, [], 'all'), meta.wMin, meta.wMax, meta.wHover);
L{end+1} = sprintf('  rotor cmd saturated %.2f %% of the active time', T{'Rotor cmd saturated [% time]', 'ALL'});

G.lines    = L;
G.tSettle  = tSettle;
G.tFirst   = NaN;
if ~isempty(iFirst), G.tFirst = t(iFirst); end
G.sequence = seq;
end


function T = configTable(meta)
L = meta.lim;
rows2str = @(W) string(arrayfun(@(k) mat2str(W(k, :), 3), (1:size(W, 1))', 'UniformOutput', false));
T = table(L.mvMin(:, 1), L.mvMax(:, 1), L.mvMax(:, 2), L.mvMax(:, 4), ...
    2*asind(clampUnit(L.ovMax(:, 7))), L.ovMax(:, 4), L.ovMax(:, 6), ...
    L.ovMin(:, 1), L.ovMax(:, 1), L.ovMin(:, 3), L.ovMax(:, 3), rad2deg(L.ovMax(:, 10)), ...
    rows2str(L.wOut), rows2str(L.wRate), ...
    'RowNames', meta.phaseLabels, ...
    'VariableNames', {'dT_min_N', 'dT_max_N', 'tau_x_max_Nm', 'tau_z_max_Nm', 'tilt_max_deg', ...
    'vx_max_mps', 'vz_max_mps', 'dpx_min_m', 'dpx_max_m', 'dpz_min_m', 'dpz_max_m', ...
    'rate_max_degps', 'weights_out', 'weights_rate'});
end


function seg = phaseSegments(t, phase)
% Rows [phase, tStart, tEnd] of the contiguous stretches with the same phase.
starts = [1; find(diff(phase) ~= 0) + 1];
seg = [phase(starts), t(starts), [t(starts(2:end)); t(end)]];
end


% ------------------------------- figures ------------------------------- %

function pop = createViewer(outDir)
% One window: a drop-down menu on top, one panel per plot/table below.
% The callback is self-contained, so it still works when viewer.fig is reopened.
fig = figure('Name', 'MPC results', 'NumberTitle', 'off', 'Color', 'w', ...
    'Units', 'pixels', 'Position', [40 40 1250 900]);
uicontrol(fig, 'Style', 'text', 'Units', 'normalized', 'Position', [0.01 0.958 0.05 0.03], ...
    'String', 'Show:', 'BackgroundColor', 'w', 'HorizontalAlignment', 'right', 'FontSize', 10);
pop = uicontrol(fig, 'Style', 'popupmenu', 'Units', 'normalized', 'Position', [0.065 0.958 0.40 0.035], ...
    'String', {' '}, 'FontSize', 10, 'Callback', @(s, ~) set(s.UserData, {'Visible'}, ...
    num2cell(matlab.lang.OnOffSwitchState((1:numel(s.UserData))' == s.Value))));
uicontrol(fig, 'Style', 'text', 'Units', 'normalized', 'Position', [0.48 0.958 0.51 0.03], ...
    'String', char(outDir), 'BackgroundColor', 'w', 'HorizontalAlignment', 'right', ...
    'ForegroundColor', [0.4 0.4 0.4], 'FontSize', 9);
end


function pan = newPanel(P, name)
% New panel in the viewer, registered in the drop-down menu.
% Plot names 'figNN_some_name' are listed as 'NN some name'.
pop = P.viewer;
pan = uipanel(pop.Parent, 'Units', 'normalized', 'Position', [0 0 1 0.95], ...
    'BorderType', 'none', 'BackgroundColor', 'w', 'Visible', 'on');
label = strrep(regexprep(name, '^fig', ''), '_', ' ');
if isempty(pop.UserData)
    pop.String = {label};
else
    pop.String = [cellstr(pop.String); {label}];
end
pop.UserData = [pop.UserData; pan];
end


function addTablePanels(P, G, T, Tcfg)
% Text summary and the two tables as viewer pages (they replace the prints).
pan = newPanel(P, 'Summary');
uicontrol(pan, 'Style', 'listbox', 'Units', 'normalized', 'Position', [0.01 0.01 0.98 0.98], ...
    'String', G.lines, 'FontName', 'Consolas', 'FontSize', 10, 'BackgroundColor', 'w', 'Max', 2, 'Value', []);
pan.Visible = 'off';

pan = newPanel(P, 'Metrics per phase');
vals = num2cell(round(T{:, :}, 4, 'significant'));
uitable(pan, 'Units', 'normalized', 'Position', [0.01 0.01 0.98 0.98], ...
    'Data', [T.Properties.RowNames, vals], 'ColumnName', [{'Metric'}, T.Properties.VariableNames], ...
    'RowName', [], 'ColumnWidth', [{300}, repmat({110}, 1, width(T))], 'FontSize', 10);
pan.Visible = 'off';

pan = newPanel(P, 'MPC configuration per phase');
data = table2cell(Tcfg);
data(cellfun(@isstring, data)) = cellfun(@char, data(cellfun(@isstring, data)), 'UniformOutput', false);
uitable(pan, 'Units', 'normalized', 'Position', [0.01 0.01 0.98 0.98], 'Data', data, ...
    'ColumnName', Tcfg.Properties.VariableNames, 'RowName', Tcfg.Properties.RowNames, 'FontSize', 10);
pan.Visible = 'off';
end


function styleAxes(ax, C)
set(ax, 'Box', 'off', 'TickDir', 'out', 'FontSize', 10, 'LineWidth', 0.75, ...
    'XColor', C.ink2, 'YColor', C.ink2, 'ZColor', C.ink2, 'GridColor', C.grid, 'GridAlpha', 1);
grid(ax, 'on');
end


function shadePhases(ax, P)
hold(ax, 'on');
for k = 1:size(P.C.phase, 1)
    s = P.segs(P.segs(:, 1) == k, :);
    if isempty(s), continue; end
    xregion(ax, s(:, 2), s(:, 3), 'FaceColor', P.C.phase(k, :), 'FaceAlpha', 0.12, ...
        'EdgeColor', 'none', 'HandleVisibility', 'off');
end
end


function h = phaseLegendHandles(ax, P)
% Invisible patches, only for the legend (one per phase that occurred).
h = gobjects(0);
for k = 1:numel(P.labels)
    if any(P.segs(:, 1) == k)
        h(end+1) = patch(ax, NaN, NaN, P.C.phase(k, :), 'FaceAlpha', 0.35, ...
            'EdgeColor', 'none', 'DisplayName', P.labels{k}); %#ok<AGROW>
    end
end
end


function addLegend(h)
lg = legend(h, 'Orientation', 'horizontal', 'Box', 'off', 'FontSize', 10);
lg.Layout.Tile = 'north';
end


function saveFigure(tl, pan, fname, P)
% Exports the plot as png while its panel is visible, then hides the panel.
if P.save
    exportgraphics(tl, fullfile(P.outDir, [fname '.png']), 'Resolution', 200);
end
pan.Visible = 'off';
end


function v = finiteOrNaN(v)
v(~isfinite(v)) = NaN;
end


function plotChannels(P, fname, ttl, Y, Yref, Bmin, Bmax, ylabs, names, opts)
% One tile per channel: actual (solid), reference/command (dashed),
% bound of the active MPC (dotted), phases shaded in the background.
% opts.tLim      [t0 t1] time window (default [0 P.tMax])
% opts.refStairs draw the reference as a held (staircase) signal
% opts.markers   mark the samples of the reference (useful in zooms)
if nargin < 10, opts = struct(); end
if ~isfield(opts, 'tLim'),      opts.tLim = [P.t(1) P.tMax]; end
if ~isfield(opts, 'refStairs'), opts.refStairs = false;      end
if ~isfield(opts, 'markers'),   opts.markers = false;        end
mk = 'none'; if opts.markers, mk = '.'; end

n   = size(Y, 2);
pan = newPanel(P, fname);
tl  = tiledlayout(pan, n, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, ttl, 'FontSize', 13, 'Color', P.C.ink);
inWin = P.t >= opts.tLim(1) & P.t <= opts.tLim(2);
axs = gobjects(n, 1);
for i = 1:n
    ax = nexttile(tl);  axs(i) = ax;  hold(ax, 'on');
    hA = plot(ax, P.t, Y(:, i), '-', 'Color', P.C.ink, 'LineWidth', 1.5, 'DisplayName', names{1});
    if opts.refStairs
        hR = stairs(ax, P.t, Yref(:, i), '--', 'Color', P.C.ink2, 'LineWidth', 1.2, ...
            'Marker', mk, 'MarkerSize', 10, 'DisplayName', names{2});
    else
        hR = plot(ax, P.t, Yref(:, i), '--', 'Color', P.C.ink2, 'LineWidth', 1.2, ...
            'Marker', mk, 'MarkerSize', 10, 'DisplayName', names{2});
    end
    hB = plot(ax, P.t, finiteOrNaN(Bmax(:, i)), ':', 'Color', P.C.bound, 'LineWidth', 1.5, ...
        'DisplayName', names{3});
    plot(ax, P.t, finiteOrNaN(Bmin(:, i)), ':', 'Color', P.C.bound, 'LineWidth', 1.5, ...
        'HandleVisibility', 'off');
    ylabel(ax, ylabs{i}, 'Color', P.C.ink);
    styleAxes(ax, P.C);
    vals = [Y(inWin, i); Yref(inWin, i); finiteOrNaN(Bmax(inWin, i)); finiteOrNaN(Bmin(inWin, i))];
    vals = vals(isfinite(vals));
    if ~isempty(vals)
        lo = min(vals); hi = max(vals); pad = max(0.08*(hi - lo), 1e-3);
        ylim(ax, [lo - pad, hi + pad]);
    end
    shadePhases(ax, P);
    if i < n, ax.XTickLabel = []; end
    if i == 1
        hLeg = [hA, hR];
        if any(isfinite(Bmax(:, i))) || any(isfinite(Bmin(:, i))), hLeg = [hLeg, hB]; end
        hLeg = [hLeg, phaseLegendHandles(ax, P)];
    end
end
xlabel(axs(end), 'Time [s]', 'Color', P.C.ink);
linkaxes(axs, 'x');
xlim(axs(end), opts.tLim);
addLegend(hLeg);
saveFigure(tl, pan, fname, P);
end


function figTrajectory(P, S)
fname = 'fig01_trajectory';
pan = newPanel(P, fname);
tl  = tiledlayout(pan, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, 'Drone trajectory in the inertial frame (left: 3D, right: top view), coloured by phase', ...
    'FontSize', 13, 'Color', P.C.ink);
pos = S.dronePos;
tgt = S.targetPos(end, :);
for view3 = [true false]
    ax = nexttile(tl);  hold(ax, 'on');
    hPh = gobjects(0);
    for k = 1:numel(P.labels)
        s = P.segs(P.segs(:, 1) == k, :);
        for r = 1:size(s, 1)
            m = P.t >= s(r, 2) & P.t <= s(r, 3);
            if view3
                hh = plot3(ax, pos(m, 1), pos(m, 2), pos(m, 3), '-', 'Color', P.C.phase(k, :), 'LineWidth', 2);
            else
                hh = plot(ax, pos(m, 1), pos(m, 2), '-', 'Color', P.C.phase(k, :), 'LineWidth', 2);
            end
            if r == 1, hh.DisplayName = P.labels{k}; hPh(end+1) = hh; else, hh.HandleVisibility = 'off'; end %#ok<AGROW>
        end
    end
    if view3
        hS = plot3(ax, pos(1, 1), pos(1, 2), pos(1, 3), 'o', 'MarkerSize', 8, 'LineWidth', 1.5, ...
            'MarkerEdgeColor', P.C.ink, 'MarkerFaceColor', 'w', 'DisplayName', 'Start');
        hT = plot3(ax, tgt(1), tgt(2), tgt(3), 's', 'MarkerSize', 10, 'LineWidth', 1.5, ...
            'MarkerEdgeColor', P.C.ink, 'MarkerFaceColor', P.C.ink2, 'DisplayName', 'Target (deck)');
        view(ax, -35, 25);  zlabel(ax, 'z [m]', 'Color', P.C.ink);
    else
        plot(ax, pos(1, 1), pos(1, 2), 'o', 'MarkerSize', 8, 'LineWidth', 1.5, ...
            'MarkerEdgeColor', P.C.ink, 'MarkerFaceColor', 'w', 'HandleVisibility', 'off');
        plot(ax, tgt(1), tgt(2), 's', 'MarkerSize', 10, 'LineWidth', 1.5, ...
            'MarkerEdgeColor', P.C.ink, 'MarkerFaceColor', P.C.ink2, 'HandleVisibility', 'off');
    end
    xlabel(ax, 'x [m]', 'Color', P.C.ink);  ylabel(ax, 'y [m]', 'Color', P.C.ink);
    axis(ax, 'equal');
    styleAxes(ax, P.C);
    if view3, hLeg = [hPh, hS, hT]; end
end
addLegend(hLeg);
saveFigure(tl, pan, fname, P);
end


function figDistance(P, D, meta, arrivalRadius)
fname = 'fig02_distance_phases';
pan = newPanel(P, fname);
tl  = tiledlayout(pan, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, 'Distance to the target and scheduler phases', 'FontSize', 13, 'Color', P.C.ink);
sch    = meta.scheduler;
radii  = [sch.radius1_in, sch.radius2_in, sch.radius3_in];
rNames = {'r_1', 'r_2', 'r_3'};
floorLog = 1e-6;

ax1 = nexttile(tl);  hold(ax1, 'on');
hD = plot(ax1, P.t, D.dist, '-', 'Color', P.C.ink, 'LineWidth', 1.5, 'DisplayName', '|\Deltap|');
for i = 1:3
    yline(ax1, radii(i), ':', sprintf('%s = %g m', rNames{i}, radii(i)), 'Color', P.C.ink2, ...
        'LineWidth', 1.2, 'LabelHorizontalAlignment', 'right', 'FontSize', 9, 'HandleVisibility', 'off');
end
ylabel(ax1, '|\Deltap| [m]', 'Color', P.C.ink);
ylim(ax1, [0, max([D.dist; radii(1)])*1.05]);
styleAxes(ax1, P.C);
shadePhases(ax1, P);
ax1.XTickLabel = [];

ax2 = nexttile(tl);  hold(ax2, 'on');
plot(ax2, P.t, max(D.dist, floorLog), '-', 'Color', P.C.ink, 'LineWidth', 1.5, 'HandleVisibility', 'off');
set(ax2, 'YScale', 'log');
yline(ax2, arrivalRadius, ':', sprintf('arrival radius %.2f m', arrivalRadius), 'Color', P.C.ink2, ...
    'LineWidth', 1.2, 'LabelHorizontalAlignment', 'right', 'FontSize', 9, 'HandleVisibility', 'off');
ylabel(ax2, '|\Deltap| [m], log scale', 'Color', P.C.ink);
xlabel(ax2, 'Time [s]', 'Color', P.C.ink);
styleAxes(ax2, P.C);
ax2.YMinorGrid = 'off';
inWin = P.t <= P.tMax;
ylim(ax2, [max(floorLog, 0.5*min(D.dist(inWin))), 2*max(D.dist)]);
shadePhases(ax2, P);

linkaxes([ax1 ax2], 'x');
xlim(ax2, [P.t(1) P.tMax]);
addLegend([hD, phaseLegendHandles(ax1, P)]);
saveFigure(tl, pan, fname, P);
end


function figRotors(P, S, meta)
fname = 'fig08_rotor_speeds';
pan = newPanel(P, fname);
tl  = tiledlayout(pan, 2, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, 'Rotor speeds: commanded (before saturation) vs actual', 'FontSize', 13, 'Color', P.C.ink);
axs = gobjects(4, 1);
for i = 1:4
    ax = nexttile(tl);  axs(i) = ax;  hold(ax, 'on');
    hA = plot(ax, P.t, S.w(:, i), '-', 'Color', P.C.ink, 'LineWidth', 1.5, 'DisplayName', 'Actual');
    hC = stairs(ax, P.t, S.wCmd(:, i), '--', 'Color', P.C.ink2, 'LineWidth', 1.2, 'DisplayName', 'Commanded');
    yline(ax, [meta.wMin meta.wMax], ':', 'Color', P.C.bound, 'LineWidth', 1.5, 'HandleVisibility', 'off');
    yline(ax, meta.wHover, '-.', 'Color', P.C.bound, 'LineWidth', 1, 'HandleVisibility', 'off');
    title(ax, sprintf('Rotor %d', i), 'FontWeight', 'normal', 'Color', P.C.ink);
    ylabel(ax, '\omega [rad/s]', 'Color', P.C.ink);
    if i > 2, xlabel(ax, 'Time [s]', 'Color', P.C.ink); else, ax.XTickLabel = []; end
    styleAxes(ax, P.C);
    shadePhases(ax, P);
    if i == 1
        hB = plot(ax, NaN, NaN, ':', 'Color', P.C.bound, 'LineWidth', 1.5, 'DisplayName', '\omega_{min}, \omega_{max}');
        hH = plot(ax, NaN, NaN, '-.', 'Color', P.C.bound, 'LineWidth', 1, 'DisplayName', 'hover');
        hLeg = [hA, hC, hB, hH, phaseLegendHandles(ax, P)];
    end
end
linkaxes(axs, 'xy');
xlim(axs(1), [P.t(1) P.tMax]);
ylim(axs(1), [0, 1.08*max([S.w(:); S.wCmd(:); meta.wMax])]);
addLegend(hLeg);
saveFigure(tl, pan, fname, P);
end


function figConstraintSummary(P, T)
fname = 'fig09_constraints_actuators';
pan = newPanel(P, fname);
tl  = tiledlayout(pan, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, 'Share of each phase spent outside a soft bound / at an actuator limit', ...
    'FontSize', 13, 'Color', P.C.ink);
nP = numel(P.labels);
occurred = arrayfun(@(k) any(P.segs(:, 1) == k), 1:nP);
groups = {
    {'Pos. bound violated [% time]', 'Vel. bound violated [% time]', ...
     'Tilt bound violated [% time]', 'Rate bound violated [% time]'}, ...
    {'position', 'velocity', 'tilt', 'body rate'}, 'Soft output bounds violated'
    {'dT at limit [% time]', 'tau_x at limit [% time]', 'tau_y at limit [% time]', ...
     'tau_z at limit [% time]', 'Rotor cmd saturated [% time]'}, ...
    {'\DeltaT', '\tau_x', '\tau_y', '\tau_z', 'rotor cmd'}, 'Inputs at their limit'
    };
for g = 1:2
    ax = nexttile(tl);  hold(ax, 'on');
    rows = groups{g, 1};
    V = T{rows, 1:nP};                         % [groups x phases]
    Vplot = V;  Vplot(Vplot == 0) = NaN;       % zero-height bars would hide the axis line
    b = bar(ax, 1:numel(rows), Vplot, 0.85, 'grouped', 'EdgeColor', 'w', 'LineWidth', 1);
    for k = 1:nP
        b(k).FaceColor   = P.C.phase(k, :);
        b(k).DisplayName = P.labels{k};
        if ~occurred(k), continue; end
        for j = 1:numel(rows)
            text(ax, b(k).XEndPoints(j), max(V(j, k), 0), sprintf('%.0f', V(j, k)), ...
                'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', ...
                'FontSize', 8, 'Color', P.C.ink);
        end
    end
    set(ax, 'XTick', 1:numel(rows), 'XTickLabel', groups{g, 2});
    ylabel(ax, '% of phase time', 'Color', P.C.ink);
    ylim(ax, [0, max(10, 1.15*max(V(:), [], 'omitnan'))]);
    title(ax, groups{g, 3}, 'FontWeight', 'normal', 'Color', P.C.ink);
    styleAxes(ax, P.C);
    ax.XGrid = 'off';
    if g == 1, hLeg = b(occurred); end
end
addLegend(hLeg);
saveFigure(tl, pan, fname, P);
end


function M = poseMatrices(pos, dcm)
% 4x4 body-to-inertial transforms, one per sample. dcm rows are the logged
% DCMs stored column-wise; they go through Dcm2Quat into UAV Animation,
% which means the body-to-inertial rotation is the transpose of the DCM.
% Linear resampling slightly breaks orthonormality: restored with an SVD.
N = size(pos, 1);
M = repmat(eye(4), 1, 1, N);
for k = 1:N
    [U, ~, V] = svd(reshape(dcm(k, :), 3, 3));
    M(1:3, 1:3, k) = (U*V')';
    M(1:3, 4, k)   = pos(k, :)';
end
end


function figScene3D(P, S, meta, G, mesh, saveAnim, animStep)
% 3D scene: barge and drone with their attitude, trajectories, and a slider
% to move in time. The slider callback uses built-ins only, so it still
% works when viewer.fig is reopened. Optionally writes animation.mp4.
fname = 'fig11_scene_3d';
C   = P.C;
pan = newPanel(P, fname);
tl  = tiledlayout(pan, 1, 1, 'Padding', 'compact');
tl.OuterPosition = [0 0.06 1 0.94];
title(tl, 'Drone and barge in the inertial frame (move in time with the slider)', ...
    'FontSize', 13, 'Color', C.ink);
ax = nexttile(tl);  hold(ax, 'on');

kWin = find(P.t <= P.tMax);
t    = P.t(kWin);
Mb   = poseMatrices(S.targetPos(kWin, :), S.boatDCM(kWin, :));
Md   = poseMatrices(S.dronePos(kWin, :),  S.droneDCM(kWin, :));

% trajectories
hTd = plot3(ax, S.dronePos(kWin, 1), S.dronePos(kWin, 2), S.dronePos(kWin, 3), '-', ...
    'Color', C.ink, 'LineWidth', 1.2, 'DisplayName', 'Drone trajectory');
hTb = plot3(ax, S.targetPos(kWin, 1), S.targetPos(kWin, 2), S.targetPos(kWin, 3), '--', ...
    'Color', C.ink2, 'LineWidth', 1.2, 'DisplayName', 'Deck centre trajectory');

% barge
hb = hgtransform(ax);
patch('Parent', hb, 'Faces', mesh.F(~mesh.isDeck, :), 'Vertices', mesh.V, 'FaceColor', [0.33 0.40 0.48], ...
    'EdgeColor', [0.2 0.2 0.2], 'FaceLighting', 'flat');
patch('Parent', hb, 'Faces', mesh.F(mesh.isDeck, :), 'Vertices', mesh.V, 'FaceColor', [0.80 0.80 0.78], ...
    'EdgeColor', [0.2 0.2 0.2], 'FaceLighting', 'flat');
deckL = max(mesh.V(:, 1)) - min(mesh.V(:, 1));
deckW = max(mesh.V(:, 2)) - min(mesh.V(:, 2));
rPad  = 0.3*min(deckL, deckW);
th    = linspace(0, 2*pi, 73);
zPad  = 0.005;                                   % just above the deck, so it is not hidden
line(rPad*cos(th), rPad*sin(th), zPad*ones(size(th)), 'Color', C.phase(4, :), 'LineWidth', 2, 'Parent', hb);
line([-1 1 NaN 0 0]*0.4*rPad, [0 0 NaN -1 1]*0.4*rPad, zPad*ones(1, 5), ...
    'Color', C.phase(4, :), 'LineWidth', 2, 'Parent', hb);

% drone: X frame and rotor discs (rotor positions from setupDrone, body frame)
hd = hgtransform(ax);
rp = meta.rotorPos;
for i = [1 3]                                    % rotors 1-2 and 3-4 are on the same arm
    line(rp([i i+1], 1), rp([i i+1], 2), [0 0], 'Color', C.ink, 'LineWidth', 2.5, 'Parent', hd);
end
rRot = 0.45*min(vecnorm(rp, 2, 2));
for i = 1:size(rp, 1)
    patch(rp(i, 1) + rRot*cos(th), rp(i, 2) + rRot*sin(th), zeros(size(th)), C.phase(1, :), ...
        'FaceAlpha', 0.5, 'EdgeColor', C.phase(1, :), 'FaceLighting', 'none', 'Parent', hd);
end
line([0 2*rRot], [0 0], [0 0], 'Color', C.phase(2, :), 'LineWidth', 2, 'Parent', hd);   % body x (nose)

% axes: fixed limits that hold both vehicles over the whole window
reach = 0.5*hypot(deckL, deckW) + 0.2;
allP  = [S.dronePos(kWin, :); S.targetPos(kWin, :)];
lo = min(allP, [], 1) - reach;  hi = max(allP, [], 1) + reach;
lo(3) = min(lo(3), min(S.targetPos(kWin, 3)) - max(abs(mesh.V(:, 3))) - 0.2);
axis(ax, 'equal');
axis(ax, [lo(1) hi(1) lo(2) hi(2) lo(3) hi(3)]);
view(ax, -35, 25);
light(ax, 'Style', 'infinite', 'Position', [1 -1 2]);
xlabel(ax, 'x [m]', 'Color', C.ink);  ylabel(ax, 'y [m]', 'Color', C.ink);  zlabel(ax, 'z [m]', 'Color', C.ink);
styleAxes(ax, C);
hTime = text(ax, 0.02, 0.96, '', 'Units', 'normalized', 'FontSize', 11, 'Color', C.ink, ...
    'FontName', 'Consolas');

% start on the first arrival on target (or the end of the window)
k0 = numel(t);
if isfinite(G.tFirst) && G.tFirst <= t(end), k0 = find(t >= G.tFirst, 1); end

n  = numel(t);
sl = uicontrol(pan, 'Style', 'slider', 'Units', 'normalized', 'Position', [0.08 0.015 0.84 0.03], ...
    'Min', 1, 'Max', max(n, 2), 'Value', k0, 'SliderStep', [1 10]/max(n - 1, 1));
sl.UserData = struct('h', {{hb, hd, hTime}}, 'Mb', Mb, 'Md', Md, 't', t);
sl.Callback = @(s, ~) cellfun(@(h, p, v) set(h, p, v), s.UserData.h, {'Matrix', 'Matrix', 'String'}, ...
    {s.UserData.Mb(:, :, round(s.Value)), s.UserData.Md(:, :, round(s.Value)), ...
    sprintf('t = %7.2f s', s.UserData.t(round(s.Value)))});
try   % follow the slider while dragging (this session only, not stored in viewer.fig)
    addlistener(sl, 'ContinuousValueChange', @(s, e) s.Callback(s, e));
catch
end
sl.Callback(sl, []);

legend(ax, [hTd, hTb], 'Location', 'northeast', 'Box', 'off', 'FontSize', 10);

if P.save && saveAnim
    stepK = max(1, round(animStep/meta.Ts));
    vw = VideoWriter(fullfile(P.outDir, 'animation.mp4'), 'MPEG-4');
    vw.FrameRate = 1/(stepK*meta.Ts);           % real time
    open(vw);
    fig = ancestor(pan, 'figure');
    for k = 1:stepK:n
        sl.Value = k;
        sl.Callback(sl, []);
        drawnow;
        fr = getframe(fig);                         % whole window, then drop the menu bar on top
        if k == 1
            top = ceil((1 - pan.Position(4))*size(fr.cdata, 1)) + 1;
            sz  = size(fr.cdata, [1 2]);           % every frame must have the same size
        end
        fr.cdata = fr.cdata(top:sz(1), 1:sz(2), :);
        writeVideo(vw, fr);
    end
    close(vw);
    sl.Value = k0;
    sl.Callback(sl, []);
end
saveFigure(tl, pan, fname, P);
end
