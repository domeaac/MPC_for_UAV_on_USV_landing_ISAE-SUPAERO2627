function out = setupDrone()

% Xcell 500

drone.mass = 2.0643; % kg
drone.m = drone.mass;  

drone.x0 = [0; 0; 0]; % m

drone.v0 = [0; 0; 0]; % m/s

drone.w0 = [0; 0; 0]; % rad/s

% With I = 1 and torque +-1 N m the angular acceleration (1 rad/s^2) is too slow
% for the 0.5 s MPC horizon: the drone cannot un-tilt in time and flips.
drone.inertia = [2.3839, 0, 0;
    0, 2.3942, 0;
    0, 0, 4.4]*1e-2; % kg/m^2

drone.inertia_diagonalForm = diag(drone.inertia); % kg/m^2

drone.initialDCM = [1, 0, 0;
    0, 1, 0;
    0, 0, 1]; % []

out = drone;

end





