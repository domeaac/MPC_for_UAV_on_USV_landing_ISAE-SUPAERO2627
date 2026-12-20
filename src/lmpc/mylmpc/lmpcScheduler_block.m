function [wy, wdu, uMin, uMax, duMin, duMax, phase] = lmpcScheduler_block(approach, closeup, landing, flare)
% Weight and constraint scheduling for myLMPC_block, for use inside a MATLAB Function block.
% Replaces the 4 Enabled MPCs + Switches. Values come from the same config files as
% the scheduled toolbox MPCs (scheduledWeightsConfig, scheduledLimitsConfig), so a
% change there reaches both.
%
% The block body is just:
%     function [wy, wdu, uMin, uMax, duMin, duMax, phase] = fcn(approach, closeup, landing, flare)
%     [wy, wdu, uMin, uMax, duMin, duMax, phase] = lmpcScheduler_block(approach, closeup, landing, flare);
%
% Inputs: From APPRflag, CLSflag, LDGflag, FLRflag (the Chart flags).
% Outputs go straight to the same-named inports of myLMPC_block.
%   phase   1..4 = APPROACH, CLOSEUP, LANDING, FLARE;  0 = none (Shadowmode).
%           With phase = 0 the APPROACH values are sent: zero myLMPC's u with a
%           Switch on phase > 0, as the current Switches do.
% MV order [thrust tau_x tau_y tau_z], as in setLimits. Rates are not limited there.

flags = double([approach, closeup, landing, flare]);

phase = 0;
for k = 1:numel(flags)
    if flags(k) > 0                   % the Chart keeps them exclusive: take the first
        phase = k;
        break
    end
end
row = max(phase, 1);

w   = scheduledWeightsConfig();
lim = scheduledLimitsConfig();

wy  = w.out(row, :);
wdu = w.rate(row, :);

uMin = [lim.thrust(row, 1); lim.torque(row, 1); lim.torque(row, 1); lim.yaw(row, 1)];
uMax = [lim.thrust(row, 2); lim.torque(row, 2); lim.torque(row, 2); lim.yaw(row, 2)];

duMin = -Inf(4, 1);
duMax =  Inf(4, 1);
end
