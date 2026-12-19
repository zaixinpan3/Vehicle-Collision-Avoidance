function [command,predictedInput,prediction,controllerState] = ...
        collisionAvoidanceController(block,targetEstimate,reference,cfg,previousState)
%collisionAvoidanceController Compute a command from a complete raw sensor block.
%
% For the scheduled observer with fixed injection gain and current-frame PCBF, pass a single
% in-range admission sample, previousState=[], and block.ellipsoidPrior.
% Its fields s,a,b,q are complex relative velocity, target acceleration,
% world ego velocity and heading phasor. rs,ra,rb,rq are positive covering
% radii in SI units. Positions initialize from the compensated raw fixes.
% prior.contract supplies the following fields for the full encounter.
%   observer         nrmmContinuousDesign(nrmmEllipsoidConfig(h))
% Prepare nrmmEllipsoidConfig(h) with covering motion and sensor bounds,
% and lookahead lambda in seconds. For representative plans pass rows
% from predictiveSafetyGeometry.radarRows to nrmmContinuousDesign.
%   steps            integer number of holds (zero permits only direct transfer)
%   parameterRadius  4x1 fractional tire stiffness and friction radii
%   terminalDomain   4x2 lower/upper [yaw;vx;vy;r] at prefix handoff
%   normal           2x1 terminal direction in the decision frame
%   directionalHandoff  [L R0 P phi delta]. Certify total forward
%                    travel <= L and lateral travel plus corner radius
%                    <= R0 in meters. P bounds separation at transfer in
%                    meters. Yaw stays in phi +/- delta radians forever.
%                    The target follows its fixed curvature at positive speed.
%                    The normal selects the signed lateral direction.
%                    Every contract must allow neutral input after transfer.
%
% For the continuous observer the controller prepares one joint tube,
% then solves the peak LP, shortfall LP and cruise QP via CasADi/IPOPT.
% Optional prior.contract.tube fields (SI units)
%   gains             2x6xsteps, acting on measured minus nominal
%                     [px py sx sy ax ay] in the original plan frame.
%                     The first gain must vanish. The default uses lookahead.
%   fraction          retained fraction of strict gap in (0,1], default .75
%   stateWidth        four positive half widths [yaw;vx;vy;r] about
%                     the one planner reference, default [.04;.45;.12;.08]
%   inputWidth        half widths [steering;ratio], default [.01;.05]
% The widths describe a trial region. All commands and the entire physical
% tube must fit inside it. Supply bounds covering the reconstructed readings
% and any integration error. Terminal entry uses the existing neutral law.
% PredictedInput contains only the known prefix. The stored plan retains
% the nominal commands, response columns, gains, original frame and timing.
% shortfall stores one value in meters per pre-handoff control node.
% first selects the active suffix. shortfallSum, peak and pcbfValue are
% in meters. nodeSeparationCertified requires peak < clearanceMeters.
% nodeClearanceCertified requires zero peak. Contact between nodes is
% possible even when both tests pass. Handoff has no clearance slack.
% Yaw in terminalDomain is relative to the decision frame.
% Inputs are held exactly. Use one persistent target with configured
% dimensions. Later blocks omit the prior, span one command hold and use
% successive IMU readings for the intervals ending at their timestamps.
% Include holding and persistent bias errors in the sensor bounds. Supply
% the synchronized endpoint radar and GNSS fixes. The planner requires
% CasADi/IPOPT and the estimator directory on the MATLAB path.
    persistent lastState
    callTimer=tic;
    if nargin<2,targetEstimate=[];end
    if nargin<3,reference=[];end
    if nargin<4,cfg=[];end
    if nargin<=3 && (ischar(block) || isstring(block))
        assert(isequal(string(block),"resetNominalTrajectory"), ...
            'collisionAvoidanceController:invalidAction','Use resetNominalTrajectory.');
        lastState=[];command=[];predictedInput=[];prediction=[];controllerState=[];return;
    end
    assert(isstruct(block) && isscalar(block) && isfield(block,'kind') && ...
        isequal(string(block.kind),"jointSensorBlock-v1"), ...
        'collisionAvoidanceController:invalidSensorBlock','Expected a jointSensorBlock-v1 raw sensor block.');
    assert(isempty(targetEstimate),'collisionAvoidanceController:independentEstimate', ...
        'The raw-sensor interface does not accept an independent target estimate.');
    if nargin<5,previousState=lastState;end
    request=struct('operation',"step",'block',block,'cfg',cfg,'reference',reference, ...
        'previousState',previousState,'callTimer',callTimer);
    result=solvePredictiveControl("outputFeedback",request);
    command=result.command;predictedInput=result.inputs;
    prediction=result.prediction;controllerState=result.state;lastState=controllerState;
end
