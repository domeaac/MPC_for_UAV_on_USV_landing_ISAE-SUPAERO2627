function [u, exitflag, cost] = myLMPC_block(x, x_prev, u_prev, r, wy, wdu, uMin, uMax, duMin, duMax, yMin, yMax, ecr, wecr, P)
% Simulink wrapper around myLMPC, for use inside a MATLAB Function block.
%
% The block body is just:
%     function [u, exitflag, cost] = fcn(x, x_prev, u_prev, r, wy, wdu, uMin, uMax, duMin, duMax, yMin, yMax, ecr, wecr, P)
%     [u, exitflag, cost] = myLMPC_block(x, x_prev, u_prev, r, wy, wdu, uMin, uMax, duMin, duMax, yMin, yMax, ecr, wecr, P);
%
% P is a block *Parameter* (Ports and Data Manager -> Scope: Parameter, Tunable off),
% built in the workspace by setupCustomLMPC: only the structure (A, B, C, Ts, tP).
% Set the block sample time to P.Ts.
%
% Signals (inports):
%   x      STATE (n x 1), as the MPC block's x[k|k] inport
%   x_prev STATE through a Delay with sample time P.Ts
%   u_prev the applied MV through a Delay with sample time P.Ts
%   r      reference, as the MPC block's ref inport (1 x p is fine, myLMPC uses r(:))
%   wy     output weights            (1 x p)   like the MPC block's ywt inport
%   wdu    input-rate weights        (1 x m)   like duwt, must be > 0
%   uMin, uMax    input bounds       (m x 1)   hard, -Inf / Inf for "no limit"
%   duMin, duMax  input-rate bounds  (m x 1)   hard, -Inf / Inf for "no limit"
%   yMin, yMax    output bounds      (p x 1)   soft, -Inf / Inf for "no limit"
%   ecr           ECR of each output (p x 1)   0 = hard
%   wecr          slack weight       (1 x 1)   like Weights.ECR
% Fix each inport size in Ports and Data Manager: it must not change during the run.
%
% This file is compiled by Simulink; myLMPC is not: coder.extrinsic sends that call
% to the MATLAB interpreter at every step, so quadprog can be used.

coder.extrinsic('myLMPC');

model.A = P.A;
model.B = P.B;
model.C = P.C;

state.x      = x;
state.x_prev = x_prev;
state.u_prev = u_prev;

weights.OutputVariables          = wy;
weights.ManipulatedVariablesRate = wdu;
weights.ECR                      = wecr;

limits.uMin  = uMin;
limits.uMax  = uMax;
limits.duMin = duMin;
limits.duMax = duMax;
limits.yMin  = yMin;
limits.yMax  = yMax;
limits.ecr   = ecr;

m = size(P.B, 2);

% Extrinsic outputs are opaque mxArrays: pre-declare them with the exact
% type and size, so the result is converted on assignment.
u    = zeros(m, 1);                                             %#ok<PREALL>
info = struct('exitflag', 0, 'dU', zeros(m*P.tP, 1), 'cost', 0);

[u, info] = myLMPC(model, state, r, P.tP, weights, limits);

exitflag = info.exitflag;
cost     = info.cost;
end
