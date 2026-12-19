function [command,predictedInput,prediction,controllerState] = ...
        collisionAvoidanceController(block,targetEstimate,reference,cfg,previousState)
%collisionAvoidanceController Compute a command from a complete raw sensor block.
% Pass [] as previousState to initialize. Omit it to use the retained state.
% The initial block may supply initialEgoState = [pX;pY;yaw;vX;vY;yawRate]
% as an exact prior. Subsequent blocks contain the current sensor readings.
%
% For the scheduled observer with fixed injection gain and current-frame PCBF, pass a single
% in-range admission sample, previousState=[], and block.ellipsoidPrior.
% Its fields s,a,b,q are complex relative velocity, target acceleration,
% world ego velocity and heading phasor. rs,ra,rb,rq are positive covering
% radii in SI units. Positions initialize from the compensated raw fixes.
% prior.contract supplies the following fields for the full encounter.
%   observer         nrmmContinuousDesign(nrmmEllipsoidConfig(h))
% Prepare nrmmEllipsoidConfig(h) with covering motion and sensor bounds,
% lambda and eta for the offline reference. Optionally pass clearance rows
% from predictiveSafetyGeometry.radarRows to nrmmContinuousDesign.
% An explicitly prepared nrmmInvariantDesign table selects the sampled
% comparator. Never reuse a reach map across these two realizations.
%   steps            integer number of holds (zero permits only direct transfer)
%   parameterRadius  4x1 fractional tire stiffness and friction radii
%   terminalDomain   4x2 lower/upper [yaw;vx;vy;r] at prefix handoff
%   normal           2x1 terminal direction in the decision frame
%   arcHandoff       optional [R P] in meters replaces the projection contract.
%                    Assume all future neutral ego corners remain within R
%                    of the ego handoff point. Target speed stays positive
%                    on the same curvature after transfer. The hard rows
%                    require entry |px|+|py| <= P and lateral separation.
%   directionalHandoff  alternative [L R0 P phi delta]. Certify total
%                    forward travel <= L, lateral travel plus corner radius
%                    <= R0 (meters), and lifted yaw in phi +/- delta radians
%                    forever. Same range P and target law as arcHandoff.
%   egoSupport       neutral projection intercept in meters for a plane
%   egoSlope         optional nonnegative neutral projection slope (default 0)
%   egoTransient     optional positive [R in m, decay rate in 1/s] for the
%                    continuous tube. Requires a stronger neutral contract.
% For a plane assume admissible dynamics and ego footprint projection
% <= egoSupport + egoSlope*t from the handoff center for the entire domain
% and tire family. With egoTransient subtract R*exp(-decay*t) from that
% envelope, including at t=0. Positive slopes require straight outgoing targets.
%
% For the continuous observer the controller prepares one joint tube,
% then solves the peak LP, area LP and cruise QP via CasADi/IPOPT.
% Optional prior.contract.tube fields (SI units)
%   gains             2x6xsteps, acting on measured minus nominal
%                     [px py sx sy ax ay] in the original plan frame.
%                     The first gain must vanish. The default uses lookahead.
%   fraction          retained fraction of strict gap in (0,1], default .75
%   refineSupports    logical, default false. Use the joint velocity bound
%                     and shared plant and radar errors at sensed knots.
%                     Requires a valid continuous readout error equation.
%   linkDepth         positive integer, default 2 completed links
%   arcPartitions     subdivisions per ratio axis, default 0 (disabled).
%                     Positive values bound a single moving target arc.
%                     Either refinement tests joint yaw and position on replay.
%   stateWidth        four positive half widths [yaw;vx;vy;r] about
%                     the one planner reference, default [.04;.45;.12;.08]
%   inputWidth        half widths [steering;ratio], default [.01;.05]
% The widths describe a trial region. All commands and the entire physical
% tube must fit inside it. Supply bounds covering the reconstructed readings
% and any integration error. Terminal entry uses the existing neutral law.
% PredictedInput contains only the known prefix. The stored plan retains
% the nominal commands, response columns, gains, original frame and timing.
% Density stores remaining LP node shortfalls. For the barrier, sharp
% stores original signed rows, curvature and analytic scores indexed by
% first. Reported area (m s) and peak (m) use the positive quadratic pieces.
% The optional sampled comparator retains its own terminal policy contract.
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
        switch string(block)
            case "warmUp"
                solvePredictiveControl("outputFeedback",struct('operation',"warmUp", ...
                    'cfg',targetEstimate,'reference',reference));
            case "resetNominalTrajectory"
            otherwise
                error('collisionAvoidanceController:invalidAction','Use resetNominalTrajectory or warmUp.');
        end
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
