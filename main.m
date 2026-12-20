clear; close all; clc;

% INIT
addpath(genpath(pwd))
model = "model_LMPC_yawVarReallyRelative2";
StopTime = 150; % s

% SETUP SCRIPTS
settings = setupSettings();
traj = setupTargetTrajectory();
drone = setupDrone();
boat = setupBoat();
plane = setupPlane();
environment = setupEnvironment();
scheduler = setupScheduler();
 
%controller = setupController(); % NLMPC
%controllerLin = setupLinearController(drone, environment); % LINEAR MPC
scheduledControllersLin = setupScheduledLinearControllers(drone,environment); % SCHEDULED LINEAR MPCS
mpcAPPROACH = scheduledControllersLin.APPROACH;
mpcCLOSEUP  = scheduledControllersLin.CLOSEUP;
mpcLANDING  = scheduledControllersLin.LANDING;
mpcFLARE    = scheduledControllersLin.FLARE;

%% RUN
load_system(model);
params = [drone.mass; environment.g; drone.inertia_diagonalForm];
%createParameterBus(controller, strcat(model, '/Drone Controller/Nonlinear MPC Controller'), 'paramsBus', {params});
set_param(model, 'StopTime', num2str(StopTime));
out = sim(model);
%close_system(model, 0);
