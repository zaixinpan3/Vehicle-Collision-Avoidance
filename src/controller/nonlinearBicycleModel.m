classdef nonlinearBicycleModel
    %nonlinearBicycleModel Nominal held-input prediction, tangents and lane trims.
    % RK4 and its variational equations define the numerical prediction model.
    methods (Static)
        function [lower,upper] = inputBounds(cfg,linearizationPoint)
            % Physical saturation includes +/-1. Only tangent seeds need an
            % interior point because the Fiala input slope is singular there.
            if nargin<2,linearizationPoint=false;end
            reserve=0;
            if linearizationPoint,reserve=10*cfg.solver.constraintTolerance;end
            lower=[-Inf;max(-1+reserve,cfg.actuation.brakingRatioMinimum)];
            upper=[Inf;min(1-reserve,cfg.actuation.brakingRatioMaximum)];
        end

        function dx = derivative(x,u,cfg,curvature)
            % The declared model: the Fiala bicycle above
            % model.kinematicSpeedRange, a kinematic bicycle below it, and a
            % smooth blend between (localBody); position and heading follow
            % the body velocities in all three. Above the range it is the
            % Fiala bicycle exactly. Braking ends at rest (exactly at the end of
            % a hold, in sample).
            if nargin<4,curvature=[];end
            if x(4)<-cfg.model.brakeHoldSpeed || abs(u(2))>1
                error('collisionAvoidanceController:nonlinearDomain', ...
                    'The declared model requires forward travel and |b|<=1.');
            end
            v=x(4);
            dx=[v*cos(x(3))-x(5)*sin(x(3));v*sin(x(3))+x(5)*cos(x(3));x(6);localBody(x,u,cfg)];
            if ~isempty(curvature)
                denominator=1-curvature*x(2);
                if denominator<=0,error('collisionAvoidanceController:nonlinearDomain','Invalid Frenet chart.');end
                dx(1)=dx(1)/denominator;dx(3)=dx(3)-curvature*dx(1);
            end
        end

        function dx = fialaDerivative(x,u,cfg)
            % The PCBF plant in frozen axes, including neutral rolling at u=0.
            yaw = x(3);
            dx = [cos(yaw)*x(4)-sin(yaw)*x(5);sin(yaw)*x(4)+cos(yaw)*x(5); ...
                x(6);localFialaBody(x,u,cfg)];
        end

        function next = fialaSample(x,u,cfg,duration)
            % Numerical guide only. The hold certificate uses nrmmJointEnclosure.
            if nargin<4,duration=cfg.controller.sampleTime;end
            next = localIntegrate(x,u,cfg,[],duration,false,true);
        end

        function count = meshCount(cfg)
            % RK4 steps per hold: one when integrationStep covers the hold,
            % otherwise an even number so that the midpoint is a mesh node.
            h=cfg.controller.sampleTime;count=1;
            if cfg.nonlinear.integrationStep<h,count=2*max(1,ceil(h/(2*cfg.nonlinear.integrationStep)));end
        end

        function [next,a,b] = sample(x,u,cfg,curvature,duration)
            if nargin<4,curvature=[];end
            if nargin<5,duration=cfg.controller.sampleTime;end
            variational=nargout>1;
            y=localIntegrate(x,u,cfg,curvature,duration,variational);
            next=y(1:6);
            if variational,a=reshape(y(7:42),6,6);b=reshape(y(43:54),6,2);end
        end

        function [next,stopped] = sampleEndState(x,u,cfg)
            % Common discrete rest transition after prediction or plant replay.
            % Continuous integration precedes this reset. Position and heading
            % retain their integrated values; driving inputs do not trigger it.
            next=x;stopped=u(2)<=0 && x(4)<.2*cfg.model.brakeHoldSpeed;
            if stopped,next(4:6)=0;end
        end

        function [middle,am,bm,next,a,b] = hold(x,u,cfg)
            % One hold and its midpoint with their tangents. A one-step mesh
            % has no midpoint node; its midpoint is the linear interpolant
            % that the interval certificate also uses between mesh nodes.
            half=cfg.controller.sampleTime/2;
            if nonlinearBicycleModel.meshCount(cfg)==1
                if nargout>1,[next,a,b]=nonlinearBicycleModel.sample(x,u,cfg);am=(eye(6)+a)/2;bm=b/2;
                else,next=nonlinearBicycleModel.sample(x,u,cfg);
                end
                middle=(x+next)/2;
            elseif nargout>1
                [middle,am,bm]=nonlinearBicycleModel.sample(x,u,cfg,[],half);
                [next,an,bn]=nonlinearBicycleModel.sample(middle,u,cfg,[],half);
                a=an*am;b=an*bm+bn;
            else
                middle=nonlinearBicycleModel.sample(x,u,cfg,[],half);
                next=nonlinearBicycleModel.sample(middle,u,cfg,[],half);
            end
        end

        function [error,jacobian] = errorLinearization(x,lane,reference)
            [error,projection]=nonlinearBicycleModel.error(x,lane,reference);
            tangent=[cos(projection.heading);sin(projection.heading)];
            jacobian=zeros(5,6);jacobian(1,1:2)=[-tangent(2),tangent(1)];
            jacobian(2,3)=1;
            jacobian(2,1:2)=-reference.curvature*tangent.'/(1-reference.curvature*projection.lateralPosition);
            jacobian(3:5,4:6)=eye(3);
        end

        function [rate,inputGradient,value] = nominalDerivative(x,u,lane,reference,cfg)
            % Exact continuous-time derivative of V=e'Pe at the current
            % state. Only its dependence on the actual Fiala inputs is
            % used for local prediction; the error chart is differentiated exactly.
            [e,jacobian]=nonlinearBicycleModel.errorLinearization(x,lane,reference);
            gradient=2*e.'*reference.matrix*jacobian;
            rate=gradient*nonlinearBicycleModel.derivative(x,u,cfg);
            if nargout>1
                [~,b]=nonlinearBicycleModel.jacobian(x,u,cfg);
                inputGradient=gradient*b;
            end
            if nargout>2,value=sum((reference.factor*e).^2);end
        end

        function [a,b] = jacobian(x,u,cfg,curvature)
            % Analytic derivatives of derivative: combined-slip tire and
            % body forces above the kinematic speed range, the kinematic
            % bicycle below it, and between them the blend with the slope of
            % its weight.
            if nargin<4,curvature=[];end
            [weight,slope]=localBlend(x(4),cfg);
            if weight==1
                [a,b]=localFialaJacobian(x,u,cfg);
            else
                [a,b]=localKinematicJacobian(x,u,cfg);
                if weight>0
                    [af,bf]=localFialaJacobian(x,u,cfg);
                    a(4:6,:)=weight*af(4:6,:)+(1-weight)*a(4:6,:);
                    b(4:6,:)=weight*bf(4:6,:)+(1-weight)*b(4:6,:);
                    a(4:6,4)=a(4:6,4)+slope*(localFialaBody(x,u,cfg)-localKinematicBody(x,u,cfg));
                end
            end
            if ~isempty(curvature)
                cp=cos(x(3));sp=sin(x(3));
                denominator=1-curvature*x(2);
                forward=x(4)*cp-x(5)*sp;
                a(1,:)=a(1,:)/denominator;
                a(1,2)=a(1,2)+curvature*forward/denominator^2;
                a(3,:)=a(3,:)-curvature*a(1,:);
            end
        end

        function gradient = parameterJacobian(x,u,cfg)
            % Fractional tire-parameter tangent of the SAME blended plant.
            % Order: C_f,C_r,mu_f,mu_r. No additional tire constraint is used.
            weight=localBlend(x(4),cfg);gradient=zeros(6,4);
            scale=nonlinearBicycleModel.tireParameters(cfg).longitudinalForceScale;
            longitudinal=[zeros(2),diag(u(2)*scale)];
            c=cos(u(1));s=sin(u(1));body=zeros(3,4);
            if weight>0
                slip=atan2([x(5)+cfg.vehicle.lf*x(6);x(5)-cfg.vehicle.lr*x(6)],x(4))-[u(1);0];
                lateral=nonlinearBicycleModel.tireParameterJacobian(slip,u(2),cfg);
                frontX=c*longitudinal(1,:)-s*lateral(1,:);
                frontY=s*longitudinal(1,:)+c*lateral(1,:);
                body=weight*[(frontX+longitudinal(2,:))/cfg.vehicle.m; ...
                    (frontY+lateral(2,:))/cfg.vehicle.m; ...
                    (cfg.vehicle.lf*frontY-cfg.vehicle.lr*lateral(2,:))/cfg.vehicle.Iz];
            end
            if weight<1
                gain=max(u(2),0)+min(u(2),0)*tanh(x(4)/cfg.model.brakeHoldSpeed);
                body(1,3:4)=body(1,3:4)+(1-weight)*gain*[c*scale(1),scale(2)]/cfg.vehicle.m;
            end
            gradient(4:6,:)=body;
        end

        function [force, slope, components] = roadLoad(speed, cfg)
        %nonlinearBicycleModel.roadLoad Signed passive road load and its speed derivative.
        % Flat road, still air, and a quasi-static equivalent rolling force are
        % assumed. Positive force opposes forward travel. The smooth rolling sign
        % preserves rest without applying a constant backward force at zero speed.
        % Polynomial rolling coefficients have units 1, s/m, and (s/m)^4.
        % Wheel slip, wheel inertia, camber, and dynamic normal-load effects are
        % residual dynamics, not reproduced by this reduced road-load model.

            roadLoad = cfg.roadLoad;
            magnitude = abs(speed);
            direction = tanh(speed/roadLoad.rollingTransitionSpeed);
            rollingCoefficient = roadLoad.rollingCoefficient ...
                + roadLoad.rollingSpeedCoefficient*magnitude ...
                + roadLoad.rollingQuarticCoefficient*magnitude.^4;
            aerodynamicFactor = 0.5*roadLoad.airDensity ...
                * roadLoad.dragCoefficient*roadLoad.frontalArea;
            aerodynamic = aerodynamicFactor*speed.*magnitude;
            rollingScale = cfg.vehicle.m*cfg.vehicle.gravity;
            rolling = rollingScale*rollingCoefficient.*direction;
            force = aerodynamic+rolling;
            if nargout > 1
                slope = 2*aerodynamicFactor*magnitude ...
                    + rollingScale*((roadLoad.rollingSpeedCoefficient ...
                        + 4*roadLoad.rollingQuarticCoefficient*magnitude.^3) ...
                        .*sign(speed).*direction ...
                        + rollingCoefficient.*(1-direction.^2)/roadLoad.rollingTransitionSpeed);
            end
            if nargout > 2
                components = struct("aerodynamicForce", aerodynamic, ...
                    "rollingResistanceForce", rolling);
            end
        end

        function reference = cruise(cfg,curvature)
            % Trim, continuous CLF matrix P and sampled cruise certificate. P is
            % never computed here: it is read from src/config/clfMatrices.json,
            % which scripts/synthesizeClfMatrices.m writes before experiments.
            persistent savedKeys savedReferences
            if isempty(savedKeys),savedKeys={};savedReferences={};end
            % Character keys: strcmp does not match string objects in a cell,
            % so a string key never hit this cache and every call re-solved
            % the trim.
            key=char(nonlinearBicycleModel.clfKey(cfg,curvature));
            index=find(strcmp(savedKeys,key),1);
            if ~isempty(index),reference=savedReferences{index};return;end
            point=nonlinearBicycleModel.operatingPoint(cfg,curvature);
            entry=localClfEntry(key);
            p=reshape(entry.matrix,5,5);p=(p+p.')/2;
            % The cruise controller's gain and its nonlinear certificate
            % (certified level, hold factor) are synthesized with P.
            reference=struct('state',point.state,'input',point.input,'curvature',curvature, ...
                'matrix',p,'factor',chol(p),'contraction',exp(-2*cfg.controller.sampleTime/cfg.clf.convergenceTimeConstantSeconds), ...
                'decayRate',2/cfg.clf.convergenceTimeConstantSeconds, ...
                'continuousLinearDecayRate',entry.continuousLinearDecayRate, ...
                'certifiedContraction',entry.certifiedContraction, ...
                'gain',reshape(entry.gain,2,5),'certifiedLevel',entry.certifiedLevel,'holdFactor',entry.holdFactor, ...
                'nominalA',reshape(entry.nominalA,5,5),'nominalB',reshape(entry.nominalB,5,2), ...
                'continuousA',point.continuousA,'continuousB',point.continuousB);
            savedKeys=[{key},savedKeys(1:min(end,15))];savedReferences=[{reference},savedReferences(1:min(end,15))];
        end

        function point = operatingPoint(cfg,curvature)
            % Constant-speed, constant-curvature trim and its sampled
            % transverse model e+ = A e + B (u - u_ref).
            speed=cfg.referenceSpeed;
            % Newton's method on [sideslip; steering; braking ratio] with the
            % analytic tangent (no Optimization Toolbox start-up in the
            % controller's first sample); fsolve only if it does not converge.
            [solution,residual,flag]=localTrimNewton([0;atan(cfg.vehicle.wheelbase*curvature);.02],speed,curvature,cfg);
            if flag<=0
                objective=@(p)localTrimResidual(p,speed,curvature,cfg);
                options=optimoptions('fsolve','Display','off','FunctionTolerance',1e-12, ...
                    'StepTolerance',1e-12,'OptimalityTolerance',1e-12);
                [solution,residual,flag]=fsolve(objective,[0;atan(cfg.vehicle.wheelbase*curvature);.02],options);
            end
            if flag<=0 || norm(residual,inf)>1e-8
                error('collisionAvoidanceController:unrealizableReference','No positive-speed constant-curvature trim was found.');
            end
            [~,x,u]=localTrimResidual(solution,speed,curvature,cfg);
            [a,b]=nonlinearBicycleModel.jacobian(x,u,cfg,curvature);
            transition=expm([a(2:6,2:6),b(2:6,:);zeros(2,7)]*cfg.controller.sampleTime);
            point=struct('state',x,'input',u,'a',transition(1:5,1:5),'b',transition(1:5,6:7), ...
                'continuousA',a(2:6,2:6),'continuousB',b(2:6,:));
        end

        function key = clfKey(cfg,curvature)
            % Everything the synthesized P depends on, as one canonical text.
            % The controller's state limits (cfg.model) do not enter P.
            data=struct('vehicle',cfg.vehicle,'tire',cfg.tire,'roadLoad',cfg.roadLoad, ...
                'referenceSpeed',cfg.referenceSpeed,'sampleTime',cfg.controller.sampleTime, ...
                'integrationStep',cfg.nonlinear.integrationStep,'clf',cfg.clf,'curvature',curvature);
            key=string(jsonencode(data));
        end

        function [error,projection] = error(x,lane,reference)
            projection=predictiveSafetyGeometry.project(x(1:2),lane);
            angle=atan2(sin(x(3)-projection.heading-reference.state(3)), ...
                cos(x(3)-projection.heading-reference.state(3)));
            error=[projection.lateralPosition;angle;x(4:6)-reference.state(4:6)];
        end

        function u = nominalFeedback(x,previous,lane,reference,cfg,terminal)
            % Path guidance used only to construct an initialization.
            % Course guidance chi_d=-atan(e_y/D) toward the path, a course loop to a
            % yaw-rate demand within the lateral-friction limit, the front slip angle
            % from the inverse Fiala curve below its force peak, and a speed loop on
            % the braking ratio. terminal.steeringOffset makes the trim an exact
            % equilibrium (the inverse neglects the front longitudinal force).
            p=cfg.nominalClf;projection=predictiveSafetyGeometry.project(x(1:2),lane);
            lateral=projection.lateralPosition;curvature=reference.curvature;
            speed=hypot(x(4),x(5));course=localWrap(x(3)+atan2(x(5),x(4))-projection.heading);
            lookahead=max(p.minimumLookaheadMeters,p.lookaheadSeconds*hypot(reference.state(4),reference.state(5)));
            desired=-atan(lateral/lookahead);desiredRate=-lookahead/(lookahead^2+lateral^2)*speed*sin(course);
            yawRate=curvature*speed*cos(course)/max(1-curvature*lateral,.1)+desiredRate ...
                -p.courseGain*localWrap(course-desired);
            tire=nonlinearBicycleModel.tireParameters(cfg);
            limit=p.lateralAccelerationFraction*min(tire.frictionCoefficient)*cfg.vehicle.gravity/max(speed,1);
            yawRate=min(limit,max(-limit,yawRate));
            b=reference.input(2)+p.speedGain*(reference.state(4)-x(4));
            b=min(p.brakingRatioLimit,max(-p.brakingRatioLimit,b));
            rate=cfg.model.brakingRatioRateMaximum*cfg.controller.sampleTime;
            if isfinite(rate),b=min(previous(2)+rate,max(previous(2)-rate,b));end
            [lower,upper]=nonlinearBicycleModel.inputBounds(cfg,true);
            b=min(upper(2),max(lower(2),b));
            rear=nonlinearBicycleModel.tireForces([0;atan2(x(5)-cfg.vehicle.lr*x(6),x(4))],b,cfg);
            front=(cfg.vehicle.Iz*p.yawRateGain*(yawRate-x(6))+cfg.vehicle.lr*rear(2))/cfg.vehicle.lf;
            capacity=tire.longitudinalForceScale(1)*sqrt(1-b^2);
            fraction=min(abs(front)/capacity,p.frontForceFraction);
            slip=-sign(front)*atan(3*capacity*(1-(1-fraction)^(1/3))/tire.corneringStiffness(1));
            u=[atan2(x(5)+cfg.vehicle.lf*x(6),x(4))-slip+terminal.steeringOffset;b];
        end

        function u = accelerationGuidance(x,acceleration,previous,cfg)
            speed=hypot(x(4),x(5));course=x(3)+atan2(x(5),x(4));
            forward=[cos(course);sin(course)];lateral=[-forward(2);forward(1)];
            tire=nonlinearBicycleModel.tireParameters(cfg);p=cfg.nominalClf;
            desiredYaw=(lateral.'*acceleration)/max(speed,1);
            limit=cfg.planner.lateralAccelerationFraction*min(tire.frictionCoefficient)*cfg.vehicle.gravity/max(speed,1);
            % Slow turns must remain reachable in the same sideslip domain as
            % the bicycle model; a friction-only yaw demand grows as speed falls.
            betaLimit=atan(cfg.vehicle.lr/(cfg.vehicle.lf+cfg.vehicle.lr)*tan(cfg.outputFeedback.steeringMaximum));
            kinematicLimit=sin(betaLimit)*speed/cfg.vehicle.lr;
            limit=min(limit,kinematicLimit);
            desiredYaw=min(limit,max(-limit,desiredYaw));
            longitudinal=(forward.'*acceleration);
            b=(longitudinal+nonlinearBicycleModel.roadLoad(x(4),cfg)/cfg.vehicle.m)/tire.brakingRatioAccelerationGain;
            % Allocate braking and lateral force together. The cruise seed's
            % brakingRatioLimit is not an avoidance actuator bound. Reserve
            % the lateral fraction requested by the yaw loop at BOTH axles,
            % then use the remaining Fiala capacity for longitudinal demand.
            rearSlip=atan2(x(5)-cfg.vehicle.lr*x(6),max(x(4),cfg.model.scheduleSpeedFloor));
            rearFree=nonlinearBicycleModel.tireForces([0;rearSlip],0,cfg);
            frontFree=(cfg.vehicle.Iz*p.yawRateGain*(desiredYaw-x(6))+cfg.vehicle.lr*rearFree(2))/cfg.vehicle.lf;
            utilization=min(p.frontForceFraction,max(abs([frontFree;rearFree(2)])./tire.longitudinalForceScale));
            brakingCapacity=sqrt(1-utilization^2);
            b=min(brakingCapacity,max(-brakingCapacity,b));
            rate=cfg.model.brakingRatioRateMaximum*cfg.controller.sampleTime;
            b=min(previous(2)+rate,max(previous(2)-rate,b));
            [lower,upper]=nonlinearBicycleModel.inputBounds(cfg,true);b=min(upper(2),max(lower(2),b));
            rear=nonlinearBicycleModel.tireForces([0;rearSlip],b,cfg);
            front=(cfg.vehicle.Iz*p.yawRateGain*(desiredYaw-x(6))+cfg.vehicle.lr*rear(2))/cfg.vehicle.lf;
            capacity=tire.longitudinalForceScale(1)*sqrt(1-b^2);
            fraction=min(abs(front)/capacity,p.frontForceFraction);
            stiffness=tire.corneringStiffness(1);
            remaining=(1-fraction)^(1/3);
            slipTangent=-sign(front)*3*capacity*(1-remaining)/stiffness;
            frontCourse=atan2(x(5)+cfg.vehicle.lf*x(6),max(x(4),cfg.model.scheduleSpeedFloor));
            steering=frontCourse-atan(slipTangent);
            % The inverse Fiala solution gives both the front force and
            % its steering derivative at this initial steering angle.
            force=sign(front)*fraction*capacity;
            steerSlope=stiffness*remaining^2*(1+slipTangent^2);
            fx=b*tire.longitudinalForceScale(1);
            limit=atan(3*capacity*(1-(1-p.frontForceFraction)^(1/3))/stiffness);
            for correction=1:2
                c=cos(steering);s=sin(steering);
                slope=(fx+steerSlope)*c-force*s;
                if slope<=eps,break;end
                update=(front-fx*s-force*c)/slope;
                corrected=min(frontCourse+limit,max(frontCourse-limit,steering+update));
                change=corrected-steering;
                steering=corrected;
                % Resolve larger seed corrections once more (radians).
                if abs(change)<=1e-3 || correction==2,break;end
                [fy,slipSlope]=nonlinearBicycleModel.tireForces([frontCourse-steering;rearSlip],b,cfg);
                force=fy(1);steerSlope=-slipSlope(1);
            end
            % The declared plant blends to a kinematic bicycle at low speed;
            % invert that branch too instead of applying a tire-force inverse
            % whose steering authority vanishes near rest.
            beta=asin(min(1,max(-1,cfg.vehicle.lr*desiredYaw/max(speed,eps))));
            kinematicSteering=atan((cfg.vehicle.lf+cfg.vehicle.lr)/cfg.vehicle.lr*tan(beta));
            weight=localBlend(x(4),cfg);
            u=[weight*steering+(1-weight)*kinematicSteering;b];
        end

        function parameters = nominalGuidanceParameters(cfg,curvature)
            % Trim correction for the initialization guidance, not a CLF or command.
            persistent savedKey saved
            key={cfg.vehicle,cfg.tire,cfg.roadLoad,cfg.model,cfg.actuation,cfg.referenceSpeed, ...
                cfg.controller.sampleTime,cfg.clf,cfg.nominalClf,curvature};
            if isequaln(key,savedKey),parameters=saved;return;end
            reference=nonlinearBicycleModel.cruise(cfg,curvature);
            lane=struct('referenceCurve',struct('origin',[0;0],'heading',0,'curvature',curvature,'length',200));
            trim=[0;0;reference.state(3:6)];
            raw=nonlinearBicycleModel.nominalFeedback(trim,reference.input,lane,reference,cfg,struct('steeringOffset',0));
            parameters=struct('steeringOffset',reference.input(1)-raw(1));
            savedKey=key;saved=parameters;
        end

        function value = nominalValue(x,lane,reference)
            % The only controller CLF: analytic transverse error at the path trim.
            e=nonlinearBicycleModel.error(x,lane,reference);
            value=sum((reference.factor*e).^2);
        end
        function model = tireAffineModel(state,input,cfg)
        % Joint tire tangent at the current slip and signed braking ratio.
            speed = max(state(4),cfg.model.scheduleSpeedFloor);
            lever = [cfg.vehicle.lf;-cfg.vehicle.lr];
            lateral = state(5)+lever*state(6);
            slip = atan2(lateral,speed)-[input(1);0];
            denominator = speed^2+lateral.^2;
            slipState = zeros(2,6);
            slipState(:,4) = -lateral./denominator*double(state(4)>cfg.model.scheduleSpeedFloor);
            slipState(:,5) = speed./denominator;
            slipState(:,6) = speed*lever./denominator;
            slipInput = [-1,0;0,0];
            ratio = min(max(input(2),-1+sqrt(eps)),1-sqrt(eps));
            point = [input(1);ratio];
            [force,slope,ratioSlope] = nonlinearBicycleModel.tireForces(slip,ratio,cfg);
            forceState = slope.*slipState;
            forceInput = slope.*slipInput+[zeros(2,1),ratioSlope];
            model = struct("state",forceState,"input",forceInput, ...
                "constant",force-forceState*state-forceInput*point, ...
                "force",force,"operatingInput",point,"operatingState",state);
        end
        function parameters = tireParameters(cfg)
            if ~coder.target('MATLAB')
                % Generated code evaluates the constants of a validated configuration.
                normalLoad = cfg.vehicle.m*cfg.vehicle.gravity/(cfg.vehicle.lf+cfg.vehicle.lr) ...
                    *[cfg.vehicle.lr;cfg.vehicle.lf];
                forceScale = cfg.tire.frictionCoefficient.*normalLoad;
                parameters = struct("corneringStiffness", cfg.tire.corneringStiffness, ...
                    "frictionCoefficient", cfg.tire.frictionCoefficient, ...
                    "staticNormalLoad", normalLoad,"longitudinalForceScale", forceScale, ...
                    "brakingRatioAccelerationGain", sum(forceScale)/cfg.vehicle.m);
                return;
            end
            persistent priorKey priorParameters
            key = [cfg.vehicle.m;cfg.vehicle.gravity;cfg.vehicle.lf;cfg.vehicle.lr; ...
                cfg.tire.corneringStiffness(:);cfg.tire.frictionCoefficient(:)];
            if isequal(key,priorKey),parameters=priorParameters;return;end
            mass = localPositiveScalar(cfg.vehicle.m, "vehicle.m");
            gravity = localPositiveScalar(cfg.vehicle.gravity, "vehicle.gravity");
            lf = localPositiveScalar(cfg.vehicle.lf, "vehicle.lf");
            lr = localPositiveScalar(cfg.vehicle.lr, "vehicle.lr");
            cornering = localAxleVector(cfg.tire.corneringStiffness, "tire.corneringStiffness");
            friction = localAxleVector(cfg.tire.frictionCoefficient, "tire.frictionCoefficient");
            normalLoad = mass*gravity/(lf+lr)*[lr; lf];
            forceScale = friction.*normalLoad;
            parameters = struct("corneringStiffness", cornering, ...
                "frictionCoefficient", friction, "staticNormalLoad", normalLoad, ...
                "longitudinalForceScale", forceScale, ...
                "brakingRatioAccelerationGain", sum(forceScale)/mass);
            priorKey=key;priorParameters=parameters;
        end

        function gain = tireAccelerationGain(cfg)
            parameters = nonlinearBicycleModel.tireParameters(cfg);
            gain = parameters.brakingRatioAccelerationGain;
        end

        function force = tireLongitudinalForce(brakingRatio, cfg)
            arguments
                brakingRatio (1,1) double {mustBeReal, mustBeFinite}
                cfg (1,1) struct
            end
            parameters = nonlinearBicycleModel.tireParameters(cfg);
            force = brakingRatio*parameters.longitudinalForceScale;
        end

        function gradient = tireParameterJacobian(slipAngle,brakingRatio,cfg)
            % Derivatives with respect to fractional C_f,C_r,mu_f,mu_r at
            % this physical parameter value. The saturated branch is included.
            nonlinearBicycleModel.tireForces(slipAngle,brakingRatio,cfg);
            parameters=nonlinearBicycleModel.tireParameters(cfg);
            cornering=parameters.corneringStiffness;
            scale=parameters.longitudinalForceScale*sqrt(1-brakingRatio^2);
            tangent=tan(slipAngle);adhesion=scale>0 & abs(tangent)<3*scale./cornering;
            stiffness=zeros(2,1);friction=-scale.*sign(slipAngle);
            q=cornering(adhesion).*abs(tangent(adhesion))./(3*scale(adhesion));
            stiffness(adhesion)=-cornering(adhesion).*tangent(adhesion).*(1-q).^2;
            friction(adhesion)=-cornering(adhesion).*tangent(adhesion).*q.*(1-2*q/3);
            gradient=[diag(stiffness),diag(friction)];
        end

        function [force, slipSlope, ratioSlope, intercept] = tireForces(slipAngle, brakingRatio, cfg)
        %evaluate Force [N], dFy/dAlpha [N/rad], dFy/dBeta [N], intercept [N].
        % Use the symmetric |alpha| branch and Eq. (13), eta=sqrt(1-beta^2).
        % Force is defined at beta=+/-1, but no finite joint tangent exists
        % there. Derivative requests require an interior operating point.
            arguments
                slipAngle (2,1) double {mustBeReal, mustBeFinite}
                brakingRatio (1,1) double {mustBeReal, mustBeFinite}
                cfg (1,1) struct
            end
            if any(abs(slipAngle) >= pi/2) || abs(brakingRatio) > 1.0
                error("collisionAvoidanceController:invalidTireOperatingPoint", ...
                    "Fiala force requires abs(alpha)<pi/2 and abs(beta)<=1.");
            end
            if nargout > 1 && abs(brakingRatio) == 1.0
                error("collisionAvoidanceController:singularTireLinearization", ...
                    "A Fiala tangent requires abs(beta)<1; the endpoint force is still defined.");
            end
            parameters = nonlinearBicycleModel.tireParameters(cfg);
            cornering = parameters.corneringStiffness;
            capacity = parameters.longitudinalForceScale;
            eta = sqrt(1.0-brakingRatio^2);
            lateralScale = capacity*eta;
            tangent = tan(slipAngle);
            force = -lateralScale.*sign(slipAngle);
            slipSlope = zeros(2, 1);
            ratioSlope = zeros(2, 1);
            adhesion = lateralScale > 0.0 & abs(tangent) < 3*lateralScale./cornering;
            q = cornering(adhesion).*abs(tangent(adhesion))./(3*lateralScale(adhesion));
            force(adhesion) = -cornering(adhesion).*tangent(adhesion) ...
                .* (1.0-q+q.^2/3.0);
            if nargout > 1
                slipSlope(adhesion) = -cornering(adhesion).*(1.0-q).^2 ...
                    .* (1.0+tangent(adhesion).^2);
                ratioSlope = capacity*(brakingRatio/eta).*sign(slipAngle);
                ratioSlope(adhesion) = cornering(adhesion).*tangent(adhesion) ...
                    .*q.*(1.0-2.0*q/3.0)*(brakingRatio/eta^2);
            end
            intercept = force-slipSlope.*slipAngle-ratioSlope*brakingRatio;
        end
    end
end

function value = localPositiveScalar(value, name)
    if ~isnumeric(value) || ~isreal(value) || ~isscalar(value) ...
            || ~isfinite(value) || value <= 0.0
        error("collisionAvoidanceController:invalidConfiguration", ...
            "%s must be a positive finite scalar.", name);
    end
    value = double(value);
end

function value = localAxleVector(value, name)
    if ~isnumeric(value) || ~isreal(value) || ~isvector(value) ...
            || ~ismember(numel(value), [1, 2]) ...
            || any(~isfinite(value), "all") || any(value <= 0.0, "all")
        error("collisionAvoidanceController:invalidConfiguration", ...
            "%s must be positive and scalar or contain [front; rear] values.", name);
    end
    value = double(value(:));
    if isscalar(value)
        value = repmat(value, 2, 1);

    end
end

function a=localWrap(a)
    a=atan2(sin(a),cos(a));
end

function [weight,slope]=localBlend(speed,cfg)
    % Weight of the Fiala bicycle: 0 below model.kinematicSpeedRange, 1
    % above it, a cubic smoothstep between; and its derivative in speed.
    range=cfg.model.kinematicSpeedRange;
    s=min(1,max(0,(speed-range(1))/(range(2)-range(1))));
    weight=s^2*(3-2*s);slope=6*s*(1-s)/(range(2)-range(1));
end

function body=localBody(x,u,cfg)
    % Body accelerations [v_x'; v_y'; r'] of the declared model.
    weight=localBlend(x(4),cfg);body=zeros(3,1);
    if weight>0,body=weight*localFialaBody(x,u,cfg);end
    if weight<1,body=body+(1-weight)*localKinematicBody(x,u,cfg);end
end

function body=localFialaBody(x,u,cfg)
    % The Fiala bicycle's body accelerations (Fahmy et al., 2018).
    if ~(x(4)>0)
        error('collisionAvoidanceController:nonlinearDomain','Fiala dynamics require vx > 0.');
    end
    tire=nonlinearBicycleModel.tireParameters(cfg);
    slip=atan2([x(5)+cfg.vehicle.lf*x(6);x(5)-cfg.vehicle.lr*x(6)],x(4))-[u(1);0];
    fy=nonlinearBicycleModel.tireForces(slip,u(2),cfg);
    fx=u(2)*tire.longitudinalForceScale;
    c=cos(u(1));s=sin(u(1));frontX=fx(1)*c-fy(1)*s;frontY=fx(1)*s+fy(1)*c;
    v=x(4);load=nonlinearBicycleModel.roadLoad(v,cfg);
    body=[(frontX+fx(2)-load)/cfg.vehicle.m+x(5)*x(6); ...
        (frontY+fy(2))/cfg.vehicle.m-v*x(6); ...
        (cfg.vehicle.lf*frontY-cfg.vehicle.lr*fy(2))/cfg.vehicle.Iz];
end

function body=localKinematicBody(x,u,cfg)
    % The kinematic bicycle: the yaw rate relaxes with
    % model.kinematicLagSeconds to v_x tan(delta)/L and the lateral velocity
    % to l_r times it (no slip at the rear axle); the longitudinal force is
    % the braking ratio times the axles' force scales (no lateral tire
    % force), and braking fades below model.brakeHoldSpeed, so that it ends
    % at rest. Forward invariance additionally requires compatible lateral
    % motion: at vx=0 the longitudinal derivative is vy*r, which can be
    % negative. The joint backup certificate explicitly requires vy*r>=0.
    scale=nonlinearBicycleModel.tireParameters(cfg).longitudinalForceScale;
    wheelbase=cfg.vehicle.lf+cfg.vehicle.lr;lag=cfg.model.kinematicLagSeconds;
    hold=tanh(x(4)/cfg.model.brakeHoldSpeed);
    force=(max(u(2),0)+min(u(2),0)*hold)*(scale(1)*cos(u(1))+scale(2));
    rate=x(4)*tan(u(1))/wheelbase;
    body=[(force-nonlinearBicycleModel.roadLoad(x(4),cfg))/cfg.vehicle.m+x(5)*x(6); ...
        (cfg.vehicle.lr*rate-x(5))/lag;(rate-x(6))/lag];
end

function [a,b]=localFialaJacobian(x,u,cfg)
    % Analytic combined-slip tire and body-force derivatives.
    tire=nonlinearBicycleModel.tireAffineModel(x,u,cfg);
    scale=nonlinearBicycleModel.tireParameters(cfg).longitudinalForceScale;
    fx=u(2)*scale;c=cos(u(1));s=sin(u(1));
    frontX=fx(1)*c-tire.force(1)*s;frontY=fx(1)*s+tire.force(1)*c;
    forceX=-s*tire.state(1,:);
    forceY=c*tire.state(1,:);
    inputX=-s*tire.input(1,:)+[-frontY,c*scale(1)];
    inputY=c*tire.input(1,:)+[frontX,s*scale(1)];
    [~,loadSlope]=nonlinearBicycleModel.roadLoad(x(4),cfg);
    a=zeros(6);b=zeros(6,2);cp=cos(x(3));sp=sin(x(3));
    a(1,3)=-x(4)*sp-x(5)*cp;a(1,4:5)=[cp,-sp];
    a(2,3)=x(4)*cp-x(5)*sp;a(2,4:5)=[sp,cp];a(3,6)=1;
    a(4,:)=forceX/cfg.vehicle.m;a(4,4)=a(4,4)-loadSlope/cfg.vehicle.m;
    a(4,5:6)=a(4,5:6)+[x(6),x(5)];
    a(5,:)=(forceY+tire.state(2,:))/cfg.vehicle.m;
    a(5,[4,6])=a(5,[4,6])-[x(6),x(4)];
    a(6,:)=(cfg.vehicle.lf*forceY-cfg.vehicle.lr*tire.state(2,:))/cfg.vehicle.Iz;
    b(4,:)=(inputX+[0,scale(2)])/cfg.vehicle.m;
    b(5,:)=(inputY+tire.input(2,:))/cfg.vehicle.m;
    b(6,:)=(cfg.vehicle.lf*inputY-cfg.vehicle.lr*tire.input(2,:))/cfg.vehicle.Iz;
end

function [a,b]=localKinematicJacobian(x,u,cfg)
    % Derivatives of localKinematicBody with the position rows. At b = 0 the
    % braking-ratio derivative is that of braking.
    scale=nonlinearBicycleModel.tireParameters(cfg).longitudinalForceScale;
    wheelbase=cfg.vehicle.lf+cfg.vehicle.lr;lag=cfg.model.kinematicLagSeconds;
    holdSpeed=cfg.model.brakeHoldSpeed;hold=tanh(x(4)/holdSpeed);
    traction=scale(1)*cos(u(1))+scale(2);gain=max(u(2),0)+min(u(2),0)*hold;
    [~,loadSlope]=nonlinearBicycleModel.roadLoad(x(4),cfg);
    t=tan(u(1));m=cfg.vehicle.m;
    a=zeros(6);b=zeros(6,2);cp=cos(x(3));sp=sin(x(3));
    a(1,3)=-x(4)*sp-x(5)*cp;a(1,4:5)=[cp,-sp];
    a(2,3)=x(4)*cp-x(5)*sp;a(2,4:5)=[sp,cp];a(3,6)=1;
    a(4,4)=(min(u(2),0)*traction*(1-hold^2)/holdSpeed-loadSlope)/m;a(4,5:6)=[x(6),x(5)];
    a(5,4)=cfg.vehicle.lr*t/(wheelbase*lag);a(5,5)=-1/lag;
    a(6,4)=t/(wheelbase*lag);a(6,6)=-1/lag;
    b(4,1)=-gain*scale(1)*sin(u(1))/m;
    if u(2)>0,b(4,2)=traction/m;else,b(4,2)=hold*traction/m;end
    b(5,1)=cfg.vehicle.lr*x(4)*(1+t^2)/(wheelbase*lag);
    b(6,1)=x(4)*(1+t^2)/(wheelbase*lag);
end

function y=localIntegrate(x,u,cfg,curvature,duration,variational,fialaOnly)
    if nargin<7,fialaOnly=false;end
    % One even integration mesh for full holds and their midpoints.
    count=max(1,round(nonlinearBicycleModel.meshCount(cfg)*duration/cfg.controller.sampleTime));
    h=duration/count;
    if variational,y=[x;reshape(eye(6),[],1);zeros(12,1)];else,y=x;end
    for index=1:count
        k1=localDerivative(y,u,cfg,curvature,variational,fialaOnly);
        k2=localDerivative(y+h*k1/2,u,cfg,curvature,variational,fialaOnly);
        k3=localDerivative(y+h*k2/2,u,cfg,curvature,variational,fialaOnly);
        k4=localDerivative(y+h*k3,u,cfg,curvature,variational,fialaOnly);
        y=y+h*(k1+2*k2+2*k3+k4)/6;
    end
    % A braked vehicle slower than a fifth of brakeHoldSpeed (5 cm/s) at the
    % end of the integration is at rest: its body velocities and their
    % sensitivities are exact zeros, not the vanishing tail of the fading
    % brake, whose coefficients of 1e-4 to 1e-7 left the convex problem
    % ill-conditioned while the vehicle crept to a stop. Under light braking
    % the tail would still cover about 1.5 cm.
    next=y(1:6);stopped=false;
    if ~fialaOnly,[next,stopped]=nonlinearBicycleModel.sampleEndState(next,u,cfg);end
    y(1:6)=next;
    if stopped
        if variational
            a=reshape(y(7:42),6,6);b=reshape(y(43:54),6,2);a(4:6,:)=0;b(4:6,:)=0;
            y(7:42)=a(:);y(43:54)=b(:);
        end
    end
end

function dy=localDerivative(y,u,cfg,curvature,variational,fialaOnly)
    if fialaOnly
        dy = nonlinearBicycleModel.fialaDerivative(y,u,cfg);
        return
    end
    dx=nonlinearBicycleModel.derivative(y(1:6),u,cfg,curvature);
    if ~variational,dy=dx;return;end
    [a,b]=nonlinearBicycleModel.jacobian(y(1:6),u,cfg,curvature);
    dy=[dx;reshape(a*reshape(y(7:42),6,6),[],1); ...
        reshape(a*reshape(y(43:54),6,2)+b,[],1)];
end

function entry=localClfEntry(key)
    % Precomputed CLF matrices, read again only when the file changes.
    persistent table stamp
    file=fullfile(fileparts(fileparts(mfilename('fullpath'))),'config','clfMatrices.json');
    current=-1;if isfile(file),listing=dir(file);current=listing.datenum;end
    if isempty(table) || ~isequal(stamp,current)
        table=containers.Map('KeyType','char','ValueType','any');stamp=current;
        if isfile(file)
            entries=jsondecode(fileread(file));
            if ~iscell(entries),entries=num2cell(entries);end
            for index=1:numel(entries),table(char(entries{index}.key))=entries{index};end
        end
    end
    if ~isKey(table,char(key))
        error('collisionAvoidanceController:missingClfMatrix', ...
            ['No precomputed CLF matrix for this operating point (speed, curvature, vehicle and CLF settings). ' ...
            'Run scripts/synthesizeClfMatrices before the experiment.']);
    end
    entry=table(char(key));
    for name=["gain","certifiedLevel","holdFactor","nominalA","nominalB","continuousLinearDecayRate"]
        if ~isfield(entry,name)
            error('collisionAvoidanceController:staleClfMatrix', ...
                ['The CLF entry lacks a required continuous or sampled certificate field (%s). ' ...
                'Run scripts/synthesizeClfMatrices before the experiment.'],name);
        end
    end
end

function [point,residual,flag]=localTrimNewton(point,speed,curvature,cfg)
    % Damped Newton iterations on the trim residual with its analytic
    % tangent; flag 1 when the residual is below 1e-12, else 0.
    flag=0;residual=localTrimResidual(point,speed,curvature,cfg);
    for iteration=1:40
        if norm(residual,inf)<=1e-12,flag=1;return;end
        beta=point(1);[~,x,u]=localTrimResidual(point,speed,curvature,cfg);
        try
            [a,b]=nonlinearBicycleModel.jacobian(x,u,cfg,curvature);
        catch exception
            if ~startsWith(exception.identifier,'collisionAvoidanceController:'),rethrow(exception);end
            return;
        end
        tangent=[a(4:6,:)*[0;0;-1;-speed*sin(beta);speed*cos(beta);0],b(4:6,:)];
        step=-tangent\residual;
        if any(~isfinite(step)),return;end
        for halving=0:20
            trial=point+2^-halving*step;candidate=localTrimResidual(trial,speed,curvature,cfg);
            if norm(candidate)<norm(residual),break;end
        end
        point=trial;residual=candidate;
    end
    flag=double(norm(residual,inf)<=1e-12);
end

function [residual,x,u]=localTrimResidual(point,speed,curvature,cfg)
    beta=point(1);x=[0;0;-beta;speed*cos(beta);speed*sin(beta);speed*curvature];u=point(2:3);
    try
        dx=nonlinearBicycleModel.derivative(x,u,cfg,curvature);residual=dx(4:6);
    catch exception
        if ~startsWith(exception.identifier,'collisionAvoidanceController:'),rethrow(exception);end
        residual=1e3*ones(3,1)+point;
    end
end
