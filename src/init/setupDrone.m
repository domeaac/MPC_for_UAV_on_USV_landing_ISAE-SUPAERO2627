function out = setupDrone()
% Xcell 500 data setup

drone.mass = 2.0643; % kg
drone.m = drone.mass;  

drone.inertia = [2.3839, 0, 0;
    0, 2.3942, 0;
    0, 0, 4.4]*1e-2; % kg/m^2

drone.inertia_diagonalForm = diag(drone.inertia); % kg/m^2

drone.initialDCM = [1, 0, 0;
    0, 1, 0;
    0, 0, 1]; % []


% Actuators modeling

act.kf      = 8.54858e-6;   % N/(rad/s)^2
act.km      = 0.016;        % m
act.tau_up  = 0.0125;       % s
act.tau_dn  = 0.025;        % s
act.w_min   = 150;          % rad/s
act.w_max   = 1000;         % rad/s
act.pos     = [ 0.174 -0.174; -0.174 0.174; 0.174 0.174; -0.174 -0.174]; % [x y], FLU
act.dir     = [ 1 1 -1 -1 ];  % +1 = CCW
act.B = [ones(1,4); act.pos(:,2)'; -act.pos(:,1)'; act.km*act.dir];
drone.actuators = act;

% SIM initialisation 

drone.x0 = [15; 10; 5]; % m
%drone.x0 = [15; 15; 15]; % m
drone.v0 = [0; 0; 0]; % m/s
drone.w0 = [0; 0; 0]; % rad/s




out = drone;

end





