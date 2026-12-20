function [u, info] = myLMPC(model, state, reference, tP, weights, limits)
% Reference: S. H. Zak, "An Introduction to Model-based Predictive Control (MPC)", pp. 4-8.
%
%   [u, info] = myLMPC(model, state, reference, tP, weights, limits)
%
% INPUTS
%   model       discrete-time ss model:  x(k+1) = A x(k) + B u(k),  y(k) = C x(k)
%   state       struct
%                 .x        current state x(k)                 (n x 1)
%                 .x_prev   previous state x(k-1)              (n x 1), not used (dx from the model)
%                 .u_prev   input applied at the last step     (m x 1)
%   reference   p x 1        one target, held over the whole horizon
%               (p*tP) x 1   full trajectory [r(k+1); ...; r(k+tP)]
%   tP          prediction horizon [steps] (control horizon = tP)
%   weights     struct, same meaning as in the MPC Toolbox (weights are squared in the cost)
%                 .OutputVariables            (1 x p)
%                 .ManipulatedVariablesRate   (1 x m), must be > 0
%                 .ECR                        slack weight (scalar), toolbox default 1e5
%   limits      struct (use -Inf / Inf for "no limit")
%                 .uMin,  .uMax               hard bounds on u     (m x 1)
%                 .duMin, .duMax              hard bounds on du    (m x 1)
%                 .yMin,  .yMax               soft bounds on y     (p x 1), optional
%                 .ecr                        ECR of each output   (p x 1), 0 = hard
%
% OUTPUTS
%   u           input to apply now:  u(k) = u(k-1) + du(k)     (m x 1)
%   info        struct with quadprog's exitflag, the whole dU and the cost value

Phi   = model.A;
Gamma = model.B;
C     = model.C;

m = size(Gamma, 2);   % number of inputs
p = size(C, 1);       % number of outputs

% W, Z, S depend only on the model and tP: built once and kept between calls,
% rebuilt only if the model or tP change. Same for the solver options.
persistent cache opts zPrev
if isempty(cache) || ~isequal(cache.key, {Phi, Gamma, C, tP})
    cache = buildPrediction(Phi, Gamma, C, tP);
end
if isempty(opts)
    % active-set, like the toolbox: interior-point finds the same point but with a large
    % slack (ECR weight 1e5) it often fails to certify it (exitflag 0)
    opts = optimoptions('quadprog', 'Algorithm', 'active-set', 'Display', 'off');
end
W = cache.W;
Z = cache.Z;
S = cache.S;


% dx(k) from the model, not from the measured x_prev: x(k-1) = A \ (x(k) - B*u_prev).
% This is the toolbox formulation (u_prev keeps acting in the prediction).
% With the measured x_prev the unmodelled motor lag makes dx too small, the
% controller over-reacts and the torques chatter between their limits.
% state.x_prev is no longer used.
xa = [state.x - Phi \ (state.x - Gamma*state.u_prev(:));   % dx(k)
      C * state.x];                   % y(k)

Rp = reference(:);
if max(size(Rp)) == p                     
    Rp = repmat(Rp, tP, 1);
end

wy  = weights.OutputVariables(:);             % p x 1
wdu = weights.ManipulatedVariablesRate(:);    % m x 1

% Q = kron(eye(tP), diag(wy.^2)) and R = kron(eye(tP), diag(wdu.^2)) are diagonal:
% Z'*Q is a column scaling of Z', no need to build Q
q   = repmat(wy.^2,  tP, 1);
r   = repmat(wdu.^2, tP, 1);
ZtQ = Z' .* q';

E = Rp - W*xa;
H = 2 * (ZtQ*Z + diag(r));
H = (H + H') / 2;
f = -2 * ZtQ*E;

Uprev = repmat(state.u_prev(:), tP, 1);   % u_prev repeated at every step
Umin  = repmat(limits.uMin(:),  tP, 1);   % same limit at every step
Umax  = repmat(limits.uMax(:),  tP, 1);

% Umin <= Uprev + S*dU <= Umax   becomes   A*dU <= b
A = [ S; -S];
b = [ Umax - Uprev; Uprev - Umin];

ok = isfinite(b);                     % droppa row senza constraints
A  = A(ok, :);
b  = b(ok);

% duMin <= dU <= duMax
lb = repmat(limits.duMin(:), tP, 1);
ub = repmat(limits.duMax(:), tP, 1);

% Output constraints, soft as in the MPC Toolbox: one slack eps >= 0 for the whole horizon
%   Ymin - eps*V <= Y <= Ymax + eps*V,   cost += ECR * eps^2   (V = ecr, 0 = hard)
% Optimisation variable becomes [dU; eps].
if isfield(limits, 'yMin')
    Ymin = repmat(limits.yMin(:), tP, 1);
    Ymax = repmat(limits.yMax(:), tP, 1);
    V    = repmat(limits.ecr(:),  tP, 1);
    Y0   = W*xa;                      % Y = Y0 + Z*dU

    Ay = [ Z, -V;
          -Z, -V];
    by = [ Ymax - Y0;
           Y0 - Ymin];
    ok = isfinite(by);                % droppa row senza constraints

    A  = [A, zeros(size(A, 1), 1);
          Ay(ok, :)];
    b  = [b; by(ok)];
    H  = blkdiag(H, 2*weights.ECR);
    f  = [f; 0];
    lb = [lb; 0];
    ub = [ub; Inf];
end

% Warm start from the last solution (active-set needs fewer iterations from there)
z0 = zeros(numel(f), 1);
if numel(zPrev) == numel(f)
    z0 = zPrev;
end
[z, J, exitflag] = quadprog(H, f, A, b, [], [], lb, ub, z0, opts);

if exitflag <= 0                      % se ho no solution allora keep the previous input
    z = zeros(numel(f), 1);
    J = NaN;                          % quadprog may return [] here; keep info fixed-size for Simulink
end
zPrev = z;
dU = z(1:m*tP);

u = state.u_prev(:) + dU(1:m);

info.exitflag = exitflag;
info.dU       = dU;
info.cost     = J;

end


function cache = buildPrediction(Phi, Gamma, C, tP)
% Prediction matrices of the augmented (velocity-form) model.
n = size(Phi, 1);     % number of states
m = size(Gamma, 2);   % number of inputs
p = size(C, 1);       % number of outputs

Phi_a   = [Phi,      zeros(n, p);
           C*Phi,    eye(p)    ];
Gamma_a = [Gamma;
           C*Gamma];
C_a     = [zeros(p, n), eye(p)];

%   Y  = [y(k+1); y(k+2); ...; y(k+tP)]      (p*tP x 1)
%   dU = [du(k); du(k+1); ...; du(k+tP-1)]   (m*tP x 1)
W = zeros(p*tP, n + p);
Z = zeros(p*tP, m*tP);

for i = 1:tP                          % prediction step y(k+i)
    rows = (i-1)*p + (1:p);
    W(rows, :) = C_a * Phi_a^i;       % effect of the current state
    for j = 1:i                       % move du(k+j-1) affects y(k+i) only if j <= i
        cols = (j-1)*m + (1:m);
        Z(rows, cols) = C_a * Phi_a^(i-j) * Gamma_a;
    end
end

% The inputs are not optimisation variables, the moves du are:
%   u(k)   = u_prev + du(k)
%   u(k+1) = u_prev + du(k) + du(k+1)
%   u(k+2) = u_prev + du(k) + du(k+1) + du(k+2)    ...and so on
%
% In matrix form:   U = Uprev + S*dU
% S has an identity block wherever a move is summed, e.g. with tP = 3:
%   S = [ I 0 0
%         I I 0
%         I I I ]
S = zeros(m*tP, m*tP);
for i = 1:tP                          % row block: u(k+i-1)
    rows = (i-1)*m + (1:m);
    for j = 1:i                       % moves du(k), ..., du(k+i-1)
        cols = (j-1)*m + (1:m);
        S(rows, cols) = eye(m);
    end
end

cache.key = {Phi, Gamma, C, tP};
cache.W   = W;
cache.Z   = Z;
cache.S   = S;
end
