function P = setupCustomLMPC(sys, Ts, tP)
% Builds the parameter struct for myLMPC_block: only the structure of the problem.
% Weights and constraints are NOT here: they enter the block as signals.
%
%   P = setupCustomLMPC(sys, Ts, tP);   % then use P as the block parameter P
%
%   sys   plant as an ss model, continuous (discretised here with c2d, ZOH)
%         or already discrete (its sample time must equal Ts)
%   Ts    controller sample time [s]
%   tP    prediction horizon [steps] (myLMPC uses control horizon = tP)
%
% To reuse a toolbox MPC object's plant:  P = setupCustomLMPC(mpcobj.Model.Plant, mpcobj.Ts, mpcobj.PredictionHorizon);

sys = ss(sys);

if sys.Ts == 0
    sysd = c2d(sys, Ts);
elseif abs(sys.Ts - Ts) < 1e-12
    sysd = sys;
else
    error('setupCustomLMPC:Ts', 'sys is discrete with Ts = %g, but Ts = %g was requested.', sys.Ts, Ts);
end

P.Ts = Ts;
P.tP = tP;
P.A  = sysd.A;
P.B  = sysd.B;
P.C  = sysd.C;
end
