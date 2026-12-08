function out = gyroscopeConfig(sampleT, DARW, DRRW, staticBias, errAngles, errAnglesNO,nonLinSF, nonLinRange, range, resolution,sfAccuracy)
    
    % gyroscopeConfig.m Create a gyroscope struct variable
    %
    % PROTOTYPE:
    %  out = gyroscopeConfig(sampleT, sigmaARW, sigmaRRW, staticBias, errAngles)
    %
    % INPUT:
    %  sampleT     [1x1] Sample time of the gyroscope [s]
    %  DARW        [1x1] Standard deviation of the Angle Random Walk [deg/h^(1/2)]
    %  DRRW        [1x1] Standard deviation of the Rate Random Walk [deg/h^(3/2)]
    %  staticBias  [1x1] Static bias [deg/h]
    %  errAngles   [3x1] Angles of alignment error [rad]
    %  errAnglesNO [3x1] Angles of non orthogonality error [rad]
    %  nonLinSf    [3x1] Non linearity scale factor [ppm]
    %  nonLinRange [1x1] Non linearity range [deg/s]
    %  range       [1x1] Range [deg/s]
    %  resolution  [1x1] Resolution [deg/h]
    %  sfAccuracy  [1x1] Accuracy scale factor [ppm]
    %
    % OUTPUT:
    %  out        [1x1] Gyroscope struct variable with fields:
    %                    .Ts              [1x1] Sample time [s]
    %                    .DARW            [1x1] Angle Random Walk std deviation [rad/s^(1/2)]
    %                    .DRRW            [1x1] Rate Random Walk std deviation [rad/s^(3/2)]
    %                    .staticBias      [1x1] Static bias [rad]
    %                    .Amis            [3x3] Misalignment matrix (Small angle approx) [rad]
    %                    .AnonOrth        [3x3] Non orthogonality matrix (Small angle approx) [rad]
    %                    .nonLinSf        [1x1] Non linearity scale factor [-]
    %                    .nonLinRange     [1x1] Non linearity range [rad/s]
    %                    .range           [1x1] Range [rad/s]
    %                    .resolution      [1x1] Resultion [rad/s]
    %                    .sfAccuracy      [1x1] Scale factor Accuracy [rad/s]
    %                    .seed            [1x1] Seed for random number generation



    % TODO:
    % understand how the sample time works for the gyroscope
    out.Ts = sampleT;

    out.DARW = DARW*pi/180/60;

    out.DRRW = DRRW*pi/180/(3600^(3/2));

    out.staticBias = staticBias*pi/180/3600;

    % TODO:
    % valuate to use directly here the randn function or outside for the
    % misalignment
    out.Amis = eye(3) - skewMatrix(errAngles);
    out.AnonOrth = eye(3) - skewMatrix(errAnglesNO);
    
    % TODO:
    % better moddeling of the G(omega) is needed, for now is hardcoded but
    % should be a function of omega

    out.nonLinSF = nonLinSF * 1e-6;
    out.nonLinRange = deg2rad(nonLinRange);
    out.range = deg2rad(range);
    out.resolution = deg2rad(resolution)/3600;
    out.sfAccuracy = sfAccuracy * 1e-6;
    out.seed = randi(1e6);
end

