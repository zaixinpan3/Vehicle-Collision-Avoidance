function [command,predictedInput,prediction,controllerState] = ...
        collisionAvoidanceController(block,targetEstimate,reference,cfg,previousState)
%collisionAvoidanceController Compute a command from a complete raw sensor block.
%
% For the scheduled observer with fixed injection gain and current-frame PCBF, pass a single
% in-range admission sample, previousState=[], and block.ellipsoidPrior.
% Its fields s,a,b,q are complex relative velocity, target acceleration,
% world ego velocity and heading phasor. rs,ra,rb,rq are positive covering
% radii in SI units. Positions initialize from the compensated raw fixes.
% Alternatively, replace b,q,rb,rq with prior.preparation. Supply
% startTime, time (s), startPosition, position, relativePosition (2x1 m),
% durations (1xN s), acceleration (2xN m/s^2) and yawRate (1xN rad/s).
% s,a,rs,ra apply at the preparation endpoint. Optional prior.history
% contains subsequent complete ellipsoidStep frames through admission.
% The final fix must match the admission sample. Wide sets can prevent admission.
% prior.contract supplies the following fields for the full encounter.
%   observer         nrmmContinuousDesign(nrmmEllipsoidConfig(h))
% Prepare nrmmEllipsoidConfig(h) with covering motion and sensor bounds,
% and lookahead lambda in seconds. For representative plans pass rows
% from predictiveSafetyGeometry.radarRows to nrmmContinuousDesign.
%   steps            integer number of holds (zero permits only direct transfer)
%   parameterRadius  4x1 fractional tire stiffness and friction radii
%   terminalDomain   4x2 lower/upper [yaw;vx;vy;r] at prefix handoff
%   normal           2x1 fallback separation normal in the decision frame
%   terminalAnchor   optional zero-based turn anchor, 0 through steps.
%                    Default compares the first and last nodes. A straight
%                    ray always uses the last node.
% The terminal collision cone covers the entire zero-input coast.
% terminal.roll.travelSeconds times entry vx (m/s) bounds forward travel
% in meters. The target keeps curvature and sideslip from the selected
% anchor at any positive speed. No forecast time limit applies to the coast.
% terminal.anchor is the zero-based node in the original frame. Each
% terminal.slack (m) must be nonnegative, including at direct transfer.
%
% cfg.outputFeedback.clearanceMeters is the hard floor (m). The target
% adds clearanceReserveMeters (m, default zero). Admission with a reserve
% minimizes one concession (LP), then projects the requested command (QP).
% Without a reserve use the QP alone. The concession decreases to zero
% over the original horizon. Fresh trials never reset the deadline.
% Each hold uses two endpoint rows with one normal and separate weights.
% Optional block.proposedInput is [steering angle (rad);force ratio].
% By default the proposal is the first cruise command.
% Optional prior.contract.tube fields (SI units)
%   stateWidth        four positive half widths [yaw;vx;vy;r] about
%                     the one planner reference, default [.04;.45;.12;.08]
%   inputWidth        half widths [steering;ratio], default [.01;.05]
% The widths describe a trial region. All commands and the entire physical
% tube must fit inside it. Supply bounds covering the reconstructed readings
% and any integration error. Terminal entry uses the existing neutral law.
% predictedInput returns one 2-by-1 command. The remaining nominal inputs
% need future measured feedback. Keep controllerState for every update.
% Start a new admission after upgrading to tubePcbf-v9. In storedPlan.tube.steps,
% estimation bounds radar storage. clearanceMargin (m) gives both endpoint
% deductions. interpolation (m) bounds the additional loss within the hold.
% slewMargin bounds changes of the feedback correction in rad and force ratio.
% first selects the active suffix. prediction.deadlineSteps counts holds
% to the original deadline. prediction.pcbfValue is the selected policy's
% verified scalar concession (m), an upper bound on the optimal value.
% peak and shortfallSum use the individual target deficits (m). usedPrior
% in each step marks endpoint bounds tightened by the preceding forecast.
% A returned command certifies the hard floor. targetClearanceCertified
% means zero concession. All certificates depend on model, sensing,
% timing and terminal coverage. Roundoff is unverified.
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
