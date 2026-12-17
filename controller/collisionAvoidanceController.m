function [command,predictedInput,prediction,controllerState] = ...
        collisionAvoidanceController(block,targetEstimate,reference,cfg,previousState)
%collisionAvoidanceController Compute a command from a complete raw sensor block.
% Pass [] as previousState to initialize. Omit it to use the retained state.
% The initial block may supply initialEgoState = [pX;pY;yaw;vX;vY;yawRate]
% as an exact prior. Subsequent blocks contain the current sensor readings.
%
% For the recursive observer and current-frame PCBF, pass a single
% in-range admission sample, previousState=[], and block.ellipsoidPrior.
% Its fields s,a,b,q are complex relative velocity, target acceleration,
% world ego velocity and heading phasor. rs,ra,rb,rq are positive covering
% radii in SI units. Positions initialize from the compensated raw fixes.
% prior.contract supplies the following fields for the full encounter.
%   observer         nrmmEllipsoidConfig with validated error and motion limits
%   steps            integer proposal length in controller holds
%   parameterRadius  4x1 fractional tire stiffness and friction radii
%   terminalDomain   4x2 lower/upper [yaw;vx;vy;r] at prefix handoff
%   normal           2x1 terminal direction in the decision frame
%   egoSupport       all-time neutral projection if feedback is absent
% Without feedback assume admissible neutral dynamics and the stated
% projection for the entire domain and tire family. Otherwise supply
% contract.feedback with lambda (s), eta, accelerationBound (m/s^2),
% actions (2xN), cells (12x2xN) and enclose(ctx,j). Each cell contains
% lower and upper bounds on the following directionalSummary entries
%   1:3    lower position, lower safety coordinate, allowed ego moment
%   4:7    estimated vx, estimated vy, velocity error radius, gyro rate
%   8:10   estimated body normal x and y, heading chord error bound
%   11:12  last applied steering angle and longitudinal ratio
% The selector uses the first matching cell. The normal is frozen in
% inertial axes using the root heading estimate. ctx contains prefix, law,
% configuration and parameterRadius. enclose(ctx,0) must return a covering
% union of 12x2 boxes for ALL prefix-end summaries. For j>0 cover ALL
% next summaries from cell j under actions(:,j), including the next
% observer update. Return [] for unknown. Last-input rows must equal
% the applied command. Joint coverage, continued sensor availability and
% validity of all physical bounds are external premises. No single
% nominal observer rollout can establish them. A failed closure check
% rejects the policy. A violated transition at execution raises an error.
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
