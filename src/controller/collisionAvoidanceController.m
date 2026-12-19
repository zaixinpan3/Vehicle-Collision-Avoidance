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
% lambda and eta as in feedback. Pass it to nrmmContinuousDesign.
% An explicitly prepared nrmmInvariantDesign table selects the sampled
% comparator. Never reuse a reach map across these two realizations.
%   steps            integer proposal length in controller holds
%   parameterRadius  4x1 fractional tire stiffness and friction radii
%   terminalDomain   4x2 lower/upper [yaw;vx;vy;r] at prefix handoff
%   normal           2x1 terminal direction in the decision frame
%   egoSupport       neutral projection intercept for direct or ranked handoff
%   egoSlope         optional nonnegative neutral projection slope (default 0)
% At neutral entry assume admissible dynamics and ego footprint projection
% <= egoSupport + egoSlope*t from the handoff center for the entire domain
% and tire family. Positive slopes require straight outgoing targets.
% For a feedback policy supply
% contract.feedback with lambda (s), eta, accelerationBound (m/s^2),
% actions (2xN), cells (12x2xN or 13x2xN) and enclose(ctx,j). Each cell contains
% lower and upper bounds on the following directionalSummary entries
%   1:3    lower position, lower safety coordinate, allowed ego moment
%   4:7    estimated vx, estimated vy, velocity error radius, gyro rate
%   8:10   body normal x and y, initial axis chord bound
%   11:12  last applied steering angle and longitudinal ratio
%   13     optional certified target acceleration floor in m/s^2
% Row 13 uses the continuous observer. Bound it on every successor
% family, including heading error. For each such cell accelerationBound
% caps the allowed relative deceleration. Both the entry and moment
% tests use the action-specific threshold. Row 3 still subtracts
% (1-eta)*law.threshold before the action-specific adjustment.
% A continuous branching root always uses its actual signed floor.
% By default the normal is frozen in inertial axes at the root.
% With feedback.resetBodyAxis=true, normal is chosen in current ego
% axes at every node. Rows 8:10 then contain the unit body normal and
% zero. Recompute all entry tests on each successor in its own axes,
% including yaw change inside the hold and heading error in velocity.
% The separate neutral terminal test keeps its own frame and certificate.
% ctx contains prefix, law,
% configuration and parameterRadius. For indefinite feedback use the first
% matching cell. enclose(ctx,0) must return a covering
% union of matching boxes for ALL prefix-end summaries. For j>0 cover ALL
% next summaries from cell j under actions(:,j), including the next
% observer update. For law.continuous include zE, u, cPsi, sPsi, tau,
% heading cue validity, local supply, drift, fixes and the uninjected
% center over the completed window. Bound the upcoming model and signed
% acceleration across the cell. For sampled tables cover phase, scales and chord over
% all histories in each cell. Return [] for unknown. Last-input rows must equal
% the applied command. Joint coverage, continued sensor availability and
% validity of all physical bounds are external premises. No single
% nominal observer rollout can establish them. A failed closure check
% rejects the policy. A violated transition at execution raises an error.
%
% For finite feedback additionally set feedback.neutral(ctx,j). Return
% [] if unknown, or a scalar struct covering every physical successor
% after action j, before any new measurement. Supply ego (nrmmSet),
% tube (target fields as in ellipsoidForecast), center (complex relative
% center) and radius in the frozen decision axes. feedback.windows is an
% optional Nx2 array of closed intervals in [-1,1] on the normalized
% radar innovation projected onto the estimated body normal. Cover all
% hidden states in each assigned cell and window. ctx.windows includes
% defaults. In this mode enclose returns [] or a struct array with
% .box (matching cell size) and optional .rows (3x4). Each row bounds a summary entry
% 1:3 by [cLower,aLower,aUpper,sigmaUpper] as in innovationIntervals.
% For law.continuous use terminalSafeSet.continuousInnovationRows
% with the uninjected center, cfg.flow.radar, design window, common
% axis, complex rows, offsets, windowBudget and schedule.center.
% Use the completed generator for the matched projection, enclosing
% its variation across histories. Use the upcoming model for the row
% and its loss. Include the axis penalty. One valid row suffices for
% a lower test. Bound every alternative for the upper face of the
% maximum in directionalSummary. futureGuardBounds supplies a uniform
% fallback for each fixed row over reachable states. For sampled tables
% use the scheduled M, noise, local prior scale from the runtime action
% ellipsoidBudget (or enclosing [lower upper] for a fixed phase) and
% innovationFloor in terminalSafeSet.innovationRows. The projection
% uses nu/sqrt(S*budget). Enclose these coefficients over each family.
% Include heading loss in cLower and subtract model loss and threshold
% terms in row 3. Certify the entire innovation disk for every family.
% Dispatch by observed summary and projection at decreasing rank.
% Set feedback.maxLoss (nonnegative meters) to apply these selectors
% from the first future fix. steps then counts the current hold and all
% later holds before handoff. Optional feedback.terminalSteps (default 0)
% allows that many certified zero-loss holds between handoff and neutral
% entry, independently of steps. The optimizer proposes one
% command. enclose(ctx,0) covers its immediate successors. Keep the same
% table, bounds and actions when comparing depths. Row 3 still uses the
% unshifted threshold. Each cell is charged its local required loss.
% prediction.lossByDepth, when present, bounds the best loss found for
% each budget among fresh roots. Inf means no witness at that depth.
% prediction.peak and area refer to the selected policy. predictedInput
% contains only the current command when later commands are contingent.
% Omit maxLoss for the original prefix followed by zero-loss feedback.
% After the final ranked action only kind, time and heldInput are needed
% to continue in neutral mode. The observer then retains its last fix.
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
