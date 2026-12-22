classdef predictiveSafetyGeometry
    %predictiveSafetyGeometry Target prediction, uncertainty tubes and polygon geometry.
    methods (Static)
        function [knots,active] = certificateEnvelope(lines)
            % Lines are paired endpoint bounds on the same hold and normal.
            % In increasing slope order each surviving line starts once.
            assert(size(lines,2)==2 && ~isempty(lines) && all(isfinite(lines),'all'), ...
                'retainedPcbf:lines','Require finite endpoint pairs.');
            [sorted,index] = sortrows([lines(:,2)-lines(:,1) -lines(:,1)]);
            [slope,first] = unique(sorted(:,1),'stable');
            lines = lines(index(first),:);
            stack = zeros(size(slope));
            start = -Inf(size(slope));
            count = 0;
            for j=1:numel(slope)
                while count>0
                    i = stack(count);
                    crossing = (lines(i,1)-lines(j,1))/(slope(j)-slope(i));
                    if crossing>start(count),break;end
                    count = count-1;
                end
                count = count+1;
                stack(count) = j;
                if count>1,start(count) = crossing;end
            end
            start = start(1:count);
            keep = start<1 & [start(2:end);Inf]>0;
            active = lines(stack(keep),:);
            lambda = [0;start(start>0 & start<1);1];
            knots = [lambda max([1-lambda lambda]*active.',[],2)];
        end


        function tube = fixedTube(c)
            % One straight trim, fixed inertial frame, known tire parameters.
            cfg = c.cfg;
            v = c.speed;
            input = [0;nonlinearBicycleModel.roadLoad(v,cfg)/sum( ...
                nonlinearBicycleModel.tireParameters(cfg).longitudinalForceScale)];
            center = [0;v;0;0];
            span = [c.stateWidth;c.inputWidth];
            symbols = diag(span);
            x = nrmmSet(center,symbols(1:4,:));
            u = nrmmSet(input,symbols(5:6,:));
            cosine = cos(x(1));
            sine = sin(x(1));
            vx = cosine*x(2)+sine*x(3);
            vy = -sine*x(2)+cosine*x(3);
            [body,acc] = nrmmJointEnclosure([0;0;x(1);vx;vy;x(4)],u,nrmmSet(zeros(4,1)),cfg);
            f = [x(2);x(3);x(4);cosine*acc(1)-sine*acc(2); ...
                sine*acc(1)+cosine*acc(2);body(6)];
            [lo,hi] = bounds([x(1);vx;vy;x(4)]);
            domain = [lo hi];
            roll = terminalSafeSet.rollingBounds(domain,zeros(4,1),cfg);
            assert(~isempty(roll) && norm(abs(acc.center)+radius(acc))<=c.egoAcceleration && ...
                abs(input(1))+span(5)<=cfg.outputFeedback.steeringMaximum && ...
                abs(input(2))+span(6)<=1 && c.h*c.steps<=c.gyroWindowSeconds, ...
                'retainedPcbf:domain','Check acceleration, inputs, alignment and entry domain.');
            % Exact ZOH of the affine field and a comparison system for
            % its residual box. Also enclose motion between mesh points.
            map = f.generator./span.';
            a = [zeros(6,2) map(:,1:4)];
            field = [a map(:,5:6) f.center-map*[center;input];zeros(3,9)];
            comparison = abs(a)-diag(abs(diag(a)))+diag(diag(a));
            dt = c.h/c.mesh;
            flow = expm(dt*field);
            growth = expm(dt*[comparison f.remainder;zeros(1,7)]);
            full = flow^c.mesh;
            bound = growth^c.mesh;
            phi = full(1:6,1:6);
            gamma = full(1:6,7:8);
            disturbance = bound(1:6,7);
            [~,p] = dlqr(phi,gamma,diag([1 1 2 .3 .3 .3].^2),.04*eye(2));
            gain = -(gamma.'*p*gamma)\(gamma.'*p*phi);
            closed = phi+gamma*gain;
            factor = chol(p);
            contraction = norm(factor*closed/factor);
            assert(contraction<1,'retainedPcbf:metric','The tracking map must contract.');
            % E = intersection of |F^j e| <= r - sum_{a<j} support(F^a D).
            % The first p-1 inclusions telescope. Verify the last one directly.
            rows = zeros(6*c.tubeDepth,6);
            loss = zeros(size(rows,1),1);
            power = eye(6);
            total = zeros(6,1);
            radiusNeeded = c.readout;
            for j=1:c.tubeDepth
                idx = 6*(j-1)+(1:6);
                rows(idx,:) = power;
                loss(idx) = total;
                total = total+abs(power*gamma*gain)*c.readout+abs(power)*disturbance;
                power = power*closed;
                radiusNeeded = max(radiusNeeded,total+abs(power)*c.readout);
            end
            excess = max(0,total+abs(power)*radiusNeeded-radiusNeeded)+1e-10;
            r = radiusNeeded+(eye(6)-abs(power))\excess;
            room = repmat(r,c.tubeDepth,1)-loss;
            assert(all(abs(rows)*c.readout<=room) && all(total+abs(power)*r<=r), ...
                'retainedPcbf:tube','Readout or robust invariance test failed.');
            % Pre-tightened local state faces at every mesh point.
            guard = zeros(4*c.mesh,9);
            limit = zeros(4*c.mesh,1);
            transition = eye(9);
            errorMap = eye(7);
            rate = abs(f.center)+radius(f);
            for j=1:c.mesh
                idx = 4*(j-1)+(1:4);
                g = transition(3:6,:);
                guard(idx,:) = g;
                guard(idx,9) = g(:,9)-center;
                margin = abs(g(:,1:6)+g(:,7:8)*gain)*r+abs(g(:,7:8)*gain)*c.readout;
                limit(idx) = c.stateWidth-margin-errorMap(3:6,7)-dt*rate(3:6)-c.resolution;
                transition = flow*transition;
                errorMap = growth*errorMap;
            end
            correction = abs(gain)*(r+c.readout);
            assert(all(limit>0) && all(correction<c.inputWidth) && all(r(3:6)<c.stateWidth), ...
                'retainedPcbf:tube','The fixed tube consumes the operating region.');
            tube = struct('map',full(1:6,:),'gain',gain,'metric',p,'contraction',contraction, ...
                'faces',[rows;-rows],'room',[room;room],'radius',r,'disturbance',disturbance, ...
                'guard',guard,'limit',limit,'correction',correction,'input',input, ...
                'roll',roll,'center',center,'acceleration',rate(4:5),'domain',domain);
        end


        function margin = tubeSupport(rows,widths)
            % Ordinary blocks are unit balls. In a feedback tube each
            % four-column block is a pair of planar radar projections.
            joint = isstruct(widths);
            if joint
                correlation = widths.correlation;
                widths = widths.sizes;
            end
            assert(all(widths>=1 & widths==fix(widths)) && sum(widths)==size(rows,2), ...
                'tubePcbf:blocks','Every error column must belong to one block.');
            if isempty(widths)
                margin = zeros(size(rows,1),1);
                return
            end
            group = repelem(1:numel(widths),widths);
            incidence = sparse(1:numel(group),group,1,numel(group),numel(widths));
            squared = (rows.^2)*incidence;
            if joint && any(widths==4)
                pairs = find(widths==4);
                start = cumsum(widths);
                first = start(pairs)-3;
                x = hypot(rows(:,first),rows(:,first+1));
                y = hypot(rows(:,first+2),rows(:,first+3));
                squared(:,pairs) = squared(:,pairs)+2*correlation*(x.*y);
            end
            margin = sum(sqrt(squared),2);
        end

        function margin = adverseSupport(rows,widths,state)
            % Signed clearance rows may use an asymmetric velocity bound.
            % The first block is the initial body velocity disk.
            margin = predictiveSafetyGeometry.tubeSupport(rows,widths);
            if isempty(state) || state.velocityRadius==0,return;end
            lever = state.zE(2);
            c = state.cPsi;
            s = abs(c);
            budget = min(state.egoTau,state.egoBound);
            p = state.cfg.flow.ego.p(2,2);
            q = state.z(3);
            theta = 2*asin(state.headingRadius/2);
            % Support of Re(y*a) for y=conj(qTrue) on the paired heading arc.
            arc = @(a) abs(a).*cos(max(0,abs(angle(conj(q)*a))-theta));
            coeff = complex(rows(:,1),-rows(:,2));
            disk = abs(coeff);
            a = exp(1i*angle(coeff))*lever;
            center = real(conj(q)*a);
            bound = sqrt(state.translationScale*p)+arc(a)-center;
            % Each positive multiplier gives a valid joint storage bound.
            t = .5*sqrt(p/budget);
            if s>0
                t = [t .5*sqrt((p+abs(lever)^2/s)/budget)];
            end
            joint = t*(budget-2*s)+p./(4*t)+arc(a+2*c*t)-center;
            bound = max(0,min(bound,min(joint,[],2)));
            margin = max(0,margin-disk.*max(0,1-bound/state.velocityRadius));
        end

        function [total,peak,remaining] = planCost(plan)
            % M pre-handoff interval shortfalls in meters, indexed in the original frame.
            active = plan.shortfall(plan.first:end);
            remaining = numel(active);
            total = sum(active);
            peak = max([0;active(:)]);
        end

        function weights = deadlineWeights(count,remaining)
            % Columns are holds, rows are left and right endpoint weights.
            nodes = [0:count-1;1:count];
            weights = max(remaining-nodes,0)/max(remaining,1);
        end

        function score = planScore(plan)
            % Least initial concession (m) for the remaining affine chords.
            deficits = plan.endpointShortfall(:,plan.first:end);
            w = predictiveSafetyGeometry.deadlineWeights(size(deficits,2),plan.deadlineSteps);
            if any(deficits(w==0)>0)
                score = Inf;
                return
            end
            active = w>0;
            score = max([0;reshape(deficits(active)./w(active),[],1)]);
        end

        function [gain,metric,rho] = incrementalFeedback(phi,gamma,next,q,r)
            % Finite-horizon quadratic incremental CLF for the held affine pair.
            gain = -(r+gamma'*next*gamma)\(gamma'*next*phi);
            closed = phi+gamma*gain;
            metric = q+gain'*r*gain+closed'*next*closed;
            metric = (metric+metric')/2;
            rho = norm(chol(next)*closed/chol(metric),2);
            assert(isfinite(rho) && rho<1,'tubePcbf:contraction', ...
                'No verified contraction for this held model.');
        end

        function rows = radarRows(plan,tau)
            % Offline design samples. All nodes project the same initial error.
            steps = plan.tube.steps;
            validateattributes(tau,{'double'},{'real','positive','finite','scalar'});
            rows = cell(2*numel(steps),1);
            for i = 1:numel(steps)
                n = steps(i).normal.';
                for j = 1:2
                    l = steps(i).kernel(:,j).';
                    rows{2*i-2+j} = -sqrt(tau)*(kron(real(l),n)+kron(imag(l),[n(2) -n(1)]));
                end
            end
        end

        function [axis,gap] = commonNormal(ego,target,shapes)
            % Maximize the smaller nominal projection at two endpoint poses.
            % The nearest feature of the convex hull is an edge or a vertex.
            points = zeros(2,32);
            for j = 1:2
                e = localCorners(ego(:,j),shapes(:,1));
                t = localCorners(target(:,j),shapes(:,2));
                points(:,16*(j-1)+(1:16)) = repelem(t,1,4)-repmat(e,1,4);
            end
            k = convhull(points(1,:),points(2,:));
            edge = diff(points(:,k),1,2);
            normals = [points(:,k(1:end-1)) [-edge(2,:);edge(1,:)]];
            normals = normals(:,vecnorm(normals)>0);
            normals = normals./vecnorm(normals);
            [gap,index] = max(min(points.'*normals,[],1));
            axis = normals(:,index);
        end

        function values = cornerIntercept(shape,n,yaw,slope)
            % Maximize each projected corner minus slope*yaw on a lifted
            % interval. Only the first or last stationary maximum can win.
            corners = shape(3:4)+shape(1:2).*[-1 1 1 -1;-1 -1 1 1];
            a = n*corners;
            b = n*[-corners(2,:);corners(1,:)];
            f = @(t) a.*cos(t)+b.*sin(t)-slope*t;
            values = max(f(yaw(1)),f(yaw(2)));
            radius = hypot(a,b);
            valid = radius>abs(slope);
            phase = atan2(b,a);
            phase(valid) = phase(valid)-asin(slope./radius(valid));
            if slope>=0
                theta = phase+2*pi*ceil((yaw(1)-phase)/(2*pi));
            else
                theta = phase+2*pi*floor((yaw(2)-phase)/(2*pi));
            end
            valid = valid & theta>=yaw(1) & theta<=yaw(2);
            candidate = f(theta);
            values(valid) = max(values(valid),candidate(valid));
        end

        function [padding,slope,intercept] = nodePadding(row,turn,yaw,shape,n,referenceYaw,widths,state)
            % Choose one affine ego support at the reference. The solver
            % and replay use this same slope and the same adverse row.
            if yaw(1)==yaw(2)
                slope = 0;
                ego = predictiveSafetyGeometry.rotationSupport(shape,yaw(1),0,n);
                intercept = ego;
                padding = ego+predictiveSafetyGeometry.adverseSupport(row,widths,state);
                return
            end
            center = mean(yaw);
            [~,~,corners] = predictiveSafetyGeometry.rotationSupport(shape,center,0,n);
            [~,~,derivative] = predictiveSafetyGeometry.rotationSupport(shape,center,0,[n(2) -n(1)]);
            [~,active] = max(corners);
            cancel = -dot(row,turn)/max(realmin,dot(turn,turn));
            slopes = [0;cancel;derivative(active)];
            rows = row+slopes.*turn;
            bounds = predictiveSafetyGeometry.adverseSupport(rows,widths,state);
            offsets = zeros(size(slopes));
            for j = 1:numel(slopes)
                offsets(j) = max(predictiveSafetyGeometry.cornerIntercept(shape,n,yaw,slopes(j)));
            end
            [~,index] = min(bounds+offsets+slopes*referenceYaw);
            slope = slopes(index);
            intercept = offsets(index);
            padding = bounds(index)+intercept;
        end

        function [center,radius,kernel,initial,speed,speedRadius,loss] = arcDisk(o,time)
            % Position beyond the ego tangent and absolute target velocity.
            [coef,error,velocity,velocityError] = nrmmTargetParameters.moment(o.parameterBox,time,0);
            kernel = [ones(size(time));time;coef];
            center = o.x.'*kernel;
            root = chol(o.p);
            initial = vecnorm(root*kernel);
            loss = error*(abs(o.x(3))+o.rx(3));
            radius = initial+loss;
            if nargout>4
                derivative = [zeros(size(time));ones(size(time));velocity];
                speed = o.v+o.x.'*derivative;
                speedRadius = o.rv+vecnorm(root*derivative)+velocityError*(abs(o.x(3))+o.rx(3));
            end
        end

        function prior = transportForecast(previous,increment,time)
            % Previous relative chain projected along the new common tangent.
            % Remove the measured moments together, with weight h-u+t.
            cfg = previous.cfg;
            h = cfg.sampleTime;
            elapsed = h+time;
            kernel = [ones(size(time));elapsed;elapsed.^2/2];
            center = previous.x.'*kernel-increment.displacementMeters-time*increment.velocityMps;
            prior.center = exp(-1i*increment.yawRadians)*center;
            prior.angleRadius = h*cfg.yawRateError;
            motion = cfg.accelerationError*(h^2/2+h*time) ...
                +(cfg.imuAccelerationMax+cfg.accelerationError)*cfg.yawRateError*(h^3/6+h^2*time/2);
            prior.radius = vecnorm(chol(previous.p)*kernel)+cfg.flow.jerk*elapsed.^3/6+motion;
        end

        function tube = ellipsoidForecast(state,time)
            % Target center minus initial ego tangent in current decision axes.
            % Subtract the ego acceleration integral and add its error separately.
            validateattributes(time,{'double'},{'real','row','finite','nonnegative','nonempty'});
            o = onlineNrmmTrackingRuntime("ellipsoidOutput",state);
            cfg = state.cfg;
            a = cfg.targetAccelerationMax;
            k = cfg.curvatureMax;
            v = min(cfg.targetSpeedMax,o.speed+o.rw);
            vmax = v+a*time;
            % The midpoint kernel is accompanied by an operator radius
            % over the complete initial ratio box, including z = 0.
            box = o.parameterBox;
            if o.resolved && all(isfinite(box),'all') && all(1+box(1,1)*time>0)
                [tube.center,tube.radius,tube.kernel,tube.observerRadius, ...
                    tube.velocity,tube.velocityRadius,tube.kernelLoss] = ...
                    predictiveSafetyGeometry.arcDisk(o,time);
            else
                % Diagnostic cover only. The planner checks forward motion.
                tube.kernel = [ones(size(time));time;zeros(size(time))];
                tube.center = o.x.'*tube.kernel;
                tube.observerRadius = vecnorm(chol(o.p)*tube.kernel);
                tube.radius = tube.observerRadius+hypot(a,k*vmax.^2).*time.^2/2;
            end
            tube.yaw = zeros(size(time));
            tube.yawRadius = pi*ones(size(time));
            tube.speed = [zeros(size(time));vmax];
            tube.acceleration = [-a a];
            tube.curvature = [-k k];
            tube.course = zeros(size(time));
            tube.courseRadius = pi*ones(size(time));
            if ~o.resolved,return;end
            acceleration = [max(-a,o.tangential-o.tangentialRadius), ...
                min(a,o.tangential+o.tangentialRadius)];
            curvature = [max(-k,o.curvature-o.curvatureRadius), ...
                min(k,o.curvature+o.curvatureRadius)];
            if o.speedLower > v || acceleration(1) > acceleration(2)
                error("nrmmEllipsoid:motion","Inconsistent speed or acceleration bounds.");
            end
            tube.acceleration = acceleration;
            tube.curvature = curvature;
            speeds = [o.speedLower;v];
            tube.speed = max(0,speeds+acceleration(:)*time);
            arc = zeros(2,numel(time));
            for i = 1:2
                arc(i,:) = localForwardTravel(speeds(i),acceleration(i),time);
            end
            turns = [curvature(1)*arc;curvature(2)*arc];
            tube.course = o.course+(min(turns)+max(turns))/2;
            tube.courseRadius = min(pi,o.courseError+(max(turns)-min(turns))/2);
            tube.yaw = tube.course-mean(o.sideslip);
            tube.yawRadius = min(pi,tube.courseRadius+diff(o.sideslip)/2);
        end

        function acceleration=routeAcceleration(x,projection,model)
            % A course field converges to the path without prescribing waypoints or
            % an avoidance/return schedule. The existing initialization gains set its
            % lookahead, course response and speed recovery; no CLF row is introduced.
            cfg=model.cfg;p=cfg.nominalClf;speed=hypot(x(4),x(5));
            course=x(3)+atan2(x(5),x(4));
            error=atan2(sin(course-projection.heading),cos(course-projection.heading));
            lateral=projection.lateralPosition;
            referenceSpeed=hypot(model.nominalReference.state(4),model.nominalReference.state(5));
            lookahead=max(p.minimumLookaheadMeters,p.lookaheadSeconds*referenceSpeed);
            desired=-atan(lateral/lookahead);
            desiredRate=-lookahead/(lookahead^2+lateral^2)*speed*sin(error);
            courseError=atan2(sin(error-desired),cos(error-desired));
            curvature=model.nominalReference.curvature;
            courseRate=curvature*speed*cos(error)/max(1-curvature*lateral,.1) ...
                +desiredRate-p.courseGain*courseError;
            forward=[cos(course);sin(course)];normal=[-forward(2);forward(1)];
            acceleration=p.speedGain*(referenceSpeed-speed)*forward+speed*courseRate*normal;
        end

        function [acceleration,active,info] = roadBoundaryGuidance(x,preferred,model)
            % Local signed distance to the observed road boundary UNION.
            % A chain's left side is only a local orientation, not a global
            % halfspace containing every drivable component. Query the
            % nearest boundary at the footprint points instead of requiring
            % membership on the left of every chain (separate carriageways
            % and islands otherwise impose contradictory conditions).
            % Range-cut ends retain their tangent continuation. No unobserved
            % map geometry or hard controller road constraint is introduced.
            acceleration=preferred;active=false;
            info=struct('normal',zeros(0,2),'lower',zeros(0,1),'distance',zeros(0,1), ...
                'compatible',true,'maximumDeficit',0);
            if ~isfield(model.road,'boundaryObservation'),return;end
            chains=model.road.boundaryObservation.chains;
            if isempty(chains),return;end
            rows=zeros(5*numel(chains),2);lower=zeros(size(rows,1),1);
            distances=zeros(size(lower));count=0;
            rotation=[cos(x(3)),-sin(x(3));sin(x(3)),cos(x(3))];velocity=rotation*x(4:5);
            cfg=model.cfg;shape=cfg.vehicle.rectangleOffset+[cfg.vehicle.length/2;cfg.vehicle.width/2].*[1,1,-1,-1;1,-1,1,-1];
            vertices=rotation*shape;rate=cfg.planner.wallRate;
            queries=x(1:2)+[zeros(2,1),vertices];
            for point=1:size(queries,2)
                values=zeros(numel(chains),1);normals=zeros(2,numel(chains));hessians=zeros(2,2,numel(chains));
                for j=1:numel(chains)
                    [values(j),normals(:,j),hessians(:,:,j)]=localBoundaryDistance(queries(:,point),chains(j));
                end
                nearest=min(abs(values));
                % Retain all ties at medial axes; no arbitrary side choice.
                selected=find(abs(values)<=nearest+1e-9*max(1,nearest));
                for j=selected.'
                    normal=normals(:,j);hessian=hessians(:,:,j);
                    count=count+1;rows(count,:)=normal.';distances(count)=values(j);
                    lower(count)=-velocity.'*hessian*velocity-2*rate*(normal.'*velocity)-rate^2*values(j);
                end
            end
            rows=rows(1:count,:);lower=lower(1:count);distances=distances(1:count);
            [acceleration,compatible]=localAccelerationProjection(preferred,rows,lower);
            active=norm(acceleration-preferred)>1e-10;
            info.normal=rows;info.lower=lower;info.distance=distances;
            info.compatible=compatible;info.maximumDeficit=max([0;lower-rows*acceleration]);
        end

        function [input,next,active] = boundaryReferenceInput(x,input,previous,model)
            % Modify a warm/nominal seed only, never an optimized command.
            active=false;cfg=model.cfg;
            if isfield(model.road,'boundaryObservation')
                derivative=nonlinearBicycleModel.derivative(x,input,cfg);
                rotation=[cos(x(3)),-sin(x(3));sin(x(3)),cos(x(3))];
                preferred=rotation*[derivative(4)-x(6)*x(5);derivative(5)+x(6)*x(4)];
                [acceleration,active]=predictiveSafetyGeometry.roadBoundaryGuidance(x,preferred,model);
                if active,input=nonlinearBicycleModel.accelerationGuidance(x,acceleration,previous,cfg);end
            end
            if nargout>1,next=nonlinearBicycleModel.sample(x,input,cfg);end
        end

        function [acceleration,field] = velocityObstacleField(x,target,cfg,preferred,inflation,velocityOffsets)
            % Nearest relative velocity outside the frozen footprint cone.
            tau=cfg.planner.velocityResponseSeconds;
            E=[cos(x(3)),-sin(x(3));sin(x(3)),cos(x(3))];
            T=[cos(target(3)),-sin(target(3));sin(target(3)),cos(target(3))];
            J=[0,-1;1,0];
            armE=E*cfg.vehicle.rectangleOffset;armT=T*target(10:11);
            w=E*x(4:5)+x(6)*J*armE-target(4)*predictiveSafetyGeometry.direction(target(3)+target(6)) ...
                -target(4)*sin(target(6))/target(7)*J*armT;
            desired=w+tau*preferred;
            center=x(1:2)+armE-target(1:2)-armT;
            half=[cfg.vehicle.length;cfg.vehicle.width]/2;
            margin=cfg.outputFeedback.clearanceMeters+inflation;
            signs=[1,1,-1,-1;1,-1,1,-1];
            e=E*(half.*signs);t=T*(target(8:9).*signs);
            if isempty(velocityOffsets) && target(4)*sin(target(6))~=0
                velocityOffsets=(target(4)*sin(target(6))/target(7))*J*t;
            end
            chosen=desired;interior=false;
            axes=[E,T];
            support=half.'*abs(E.'*axes)+target(8:9).'*abs(T.'*axes);
            if max(abs(center.'*axes)-support)<=margin
                [gap,n]=localSignedNormal(center,half,target(8:9),x(3),target(3));
                if gap<=margin
                    interior=true;
                    chosen=desired+max(0,(margin-gap)/tau-n.'*desired)*n;
                end
            end
            if ~interior && (any(desired) || ~isempty(velocityOffsets))
                rays=reshape(reshape(t,2,4,1)-reshape(e,2,1,4),2,16)-center;
                axis=atan2(-center(2),-center(1));
                angles=atan2(rays(2,:),rays(1,:))-axis;
                angles=atan2(sin(angles),cos(angles));
                spread=asin(min(1,margin./max(realmin,vecnorm(rays))));
                lo=axis+min(angles-spread);hi=axis+max(angles+spread);
                normals=[sin(lo),-sin(hi);-cos(lo),cos(hi)];
                if ~isempty(velocityOffsets)
                    edges=velocityOffsets(:,[2,3])-velocityOffsets(:,1);
                    caps=[-edges(2,:);edges(1,:)];
                    caps=[caps,-caps];lengths=vecnorm(caps);
                    caps=caps(:,lengths>eps)./lengths(lengths>eps);
                    tangent=[cos([lo,hi]);sin([lo,hi])];
                    normals=[normals,caps(:,all(tangent.'*caps<=16*eps,1))];
                    bounds=max(normals.'*velocityOffsets,[],2);
                else
                    bounds=zeros(size(normals,2),1);
                end
                correction=bounds-normals.'*desired;
                [smallest,k]=min(correction);
                if smallest>0
                    chosen=desired+smallest*normals(:,k);
                    tied=abs(correction-smallest)<=16*eps(max(1,norm(desired)));
                    if any(normals(:,k).'*normals(:,tied)<1-32*eps)
                        % The bisector of the two extreme tied normals also
                        % belongs to the polar cone. Its opening half-plane
                        % gives a reflection-equivariant command at a tie.
                        tiedNormals=normals(:,tied);
                        angle=atan2(tiedNormals(2,:),tiedNormals(1,:))-axis-pi;
                        angle=atan2(sin(angle),cos(angle));
                        middle=axis+pi+(min(angle)+max(angle))/2;
                        n=[cos(middle);sin(middle)];bound=0;
                        if ~isempty(velocityOffsets),bound=max(n.'*velocityOffsets);end
                        chosen=desired+max(0,bound-n.'*desired)*n;
                    end
                end
            end
            acceleration=preferred+(chosen-desired)/tau;
            if nargout>1
                field=struct('active',any(chosen~=desired),'relativeVelocity',w,'desired',desired, ...
                    'projected',chosen,'relativeCenter',center);
            end
        end

        function [gap,normal]=congruentClearance(delta,angleE,angleT,half)
            % Fold the centered Minkowski difference into its first quadrant.
            angle=mod(angleE-angleT+pi/2,pi)-pi/2;
            theta=angleT+angle/2;R=[cos(theta),-sin(theta);sin(theta),cos(theta)];
            local=R.'*delta;point=abs(local);c=cos(angle/2);s=abs(sin(angle/2));
            Q=2*c*half;P=[Q(1)+2*half(2)*s;0];S=[0;Q(2)+2*half(1)*s];
            [d1,z1]=localPointSegment(point,P,Q);[d2,z2]=localPointSegment(point,Q,S);
            if d1<=d2,dist=d1;z=z1;face=[c;s];else,dist=d2;z=z2;face=[s;c];end
            side=1;if max([c,s;s,c]*(point-Q))<0,side=-1;end
            gap=side*dist;
            if nargout>1
                if dist>0,face=side*(point-z)/dist;end
                parity=sign(local);parity(parity==0)=1;
                normal=R*(parity.*face);
            end
        end

        function [support,inflation,byCorner] = rotationSupport(shape,yaw,yawRadius,normal)
            % Exact directional support of a rectangle over a yaw interval.
            % Each offset vertex contributes a*cos(delta)+b*sin(delta).
            % Its maximum is at an endpoint or its interior angular maximum.
            % Includes reference-point offsets, wrapped angles and full yaw
            % uncertainty; normal rows need not be normalized.
            rotation=[cos(yaw),-sin(yaw);sin(yaw),cos(yaw)];
            vertices=rotation*(shape(3:4)+shape(1:2).*[-1,1,1,-1;-1,-1,1,1]);
            a=normal*vertices;nominal=max(a,[],2);
            radius=min(pi,yawRadius);
            if radius==0,support=nominal;inflation=zeros(size(nominal));byCorner=a;return;end
            b=normal*[-vertices(2,:);vertices(1,:)];
            values=a*cos(radius)+abs(b)*sin(radius);
            interior=abs(atan2(b,a))<=radius;
            magnitude=hypot(a,b);values(interior)=magnitude(interior);
            byCorner=max(a,values);
            support=max(byCorner,[],2);
            inflation=max(0,support-nominal);
        end

        function q = target(observation,raw,~)
            % q = [X;Y;psi;V;A;beta;lr;halfLength;halfWidth;offsetX;offsetY].
            % V is signed tangential velocity; A and beta remain constant.
            q=zeros(11,0);if isempty(observation),return;end
            headingKnown=false;
            for name=["targetYawInertial","targetHeadingInertial","targetYawRelative", ...
                    "targetYawAngle","targetYaw","yawAngle","yaw","heading","relativeYaw","relativeHeading"]
                headingKnown=headingKnown || (isfield(raw,name) && ~isempty(raw.(name)));
            end
            if ~headingKnown
                error('collisionAvoidanceController:missingBodyHeading', ...
                    'A rotating target rectangle requires an explicit body heading, separate from its velocity course.');
            end
            speed=norm(observation.velocity);beta=0;
            if speed>0,beta=atan2(sin(atan2(observation.velocity(2),observation.velocity(1))-observation.yaw), ...
                    cos(atan2(observation.velocity(2),observation.velocity(1))-observation.yaw));end
            if abs(beta)>pi/2,beta=beta-sign(beta)*pi;end
            offset=zeros(2,1);
            if isfield(raw,'targetRectangleOffset'),offset=raw.targetRectangleOffset;end
            validateattributes(offset,{'double'},{'size',[2,1],'real','finite'});
            if isfield(raw,'targetSideslip') && ~isempty(raw.targetSideslip)
                beta=raw.targetSideslip;
            end
            validateattributes(beta,{'double'},{'scalar','real','finite','>',-pi/2,'<',pi/2});
            tangent=predictiveSafetyGeometry.direction(observation.yaw+beta);
            speed=tangent.'*observation.velocity;
            if norm(observation.velocity-speed*tangent)>1e-10*max(1,abs(speed))
                error('collisionAvoidanceController:inconsistentTargetMotion','Velocity direction and supplied sideslip disagree.');
            end
            acceleration=observation.tangentialAcceleration;
            if isempty(acceleration),acceleration=tangent.'*observation.acceleration;end
            q=[observation.position;observation.yaw;speed;acceleration;beta;observation.rearAxleDistance; ...
                observation.length/2;observation.width/2;offset];
        end

        function next = predictTarget(q,time)
            % Sharma NRMM (2026), Eq. (17), in inertial coordinates:
            % Vdot=A, betadot=0, psidot=V*sin(beta)/lr, with braking that
            % ends at rest (targetArc): a speed that reaches zero stays zero
            % and the state's A becomes 0 there. Constant curvature makes
            % the position integral elementary even when A is nonzero.
            if isempty(q),next=q;return;end
            time=reshape(time,1,[]);[arc,speed,rest]=predictiveSafetyGeometry.targetArc(q,time);
            curvature=sin(q(6))/q(7);a=curvature*arc/2;scale=ones(size(a));
            nonzero=a~=0;scale(nonzero)=sin(a(nonzero))./a(nonzero);
            next=repmat(q,1,numel(time));
            next(1:2,:)=q(1:2)+(arc.*scale).*predictiveSafetyGeometry.direction(q(3)+q(6)+a);
            next(3,:)=q(3)+curvature*arc;next(4,:)=speed;next(5,rest)=0;
        end

        function [arc,speed,rest] = targetArc(q,time)
            % Signed arc length and speed of the targets q (one column, or one
            % per time) after 'time'. The speed is V + A t until it reaches
            % zero and zero from then on: braking ends at rest and never turns
            % the target back. A target at rest moves off only forward
            % (A > 0). For V >= 0 the speed is max(0, V + A t), so the arc
            % length is 1-Lipschitz in (V, A) per unit of (t, t^2/2) among
            % forward targets. rest marks the times at rest after a stop.
            % Negative times run the motion backward and may not pass
            % through rest (a stop is not reversible).
            V=q(4,:);A=q(5,:);
            speed=V+A.*time;arc=V.*time+.5*A.*time.^2;
            if any(time<0 & ((V>=0 & speed<0) | (V<0 & speed>0)))
                error('collisionAvoidanceController:irreversibleTargetStop', ...
                    'A target forecast cannot be run backward through rest.');
            end
            braking=V.*A<0;stopped=V==0 & A<=0;
            rest=time>0 & ((braking & time>=-V./A) | stopped);
            restArc=zeros(size(V));restArc(braking)=-V(braking).^2./(2*A(braking));
            restArc=restArc+zeros(size(time));
            arc(rest)=restArc(rest);speed(rest)=0;
        end

        function tangent = direction(angle)
            % Exact cardinal directions avoid a fictitious transverse drift
            % over an infinite horizon. Nearby physical angles remain nonzero.
            tangent=[cospi(angle/pi);sinpi(angle/pi)];
        end

        function [gaps,gradient,activeProjection] = rectangleAxisGaps(poseE,shapeE,poseT,shapeT,smoothing)
            % Signed projection gaps on both rectangles' edge normals.
            % A positive maximum is a lower bound on Euclidean clearance.
            % Positive smoothing lowers the center projection and increases
            % support radii, so each returned gap remains conservative.
            if nargin<5,smoothing=0;end
            ce=cos(poseE(3,:));se=sin(poseE(3,:));ct=cos(poseT(3,:));st=sin(poseT(3,:));
            delta=poseE(1:2,:)-poseT(1:2,:) ...
                +[ce.*shapeE(3,:)-se.*shapeE(4,:);se.*shapeE(3,:)+ce.*shapeE(4,:)] ...
                -[ct.*shapeT(3,:)-st.*shapeT(4,:);st.*shapeT(3,:)+ct.*shapeT(4,:)];
            projection=[ce.*delta(1,:)+se.*delta(2,:);-se.*delta(1,:)+ce.*delta(2,:); ...
                ct.*delta(1,:)+st.*delta(2,:);-st.*delta(1,:)+ct.*delta(2,:)];
            angle=poseE(3,:)-poseT(3,:);
            c=sqrt(cos(angle).^2+smoothing^2);s=sqrt(sin(angle).^2+smoothing^2);
            support=[shapeE(1,:)+shapeT(1,:).*c+shapeT(2,:).*s; ...
                shapeE(2,:)+shapeT(1,:).*s+shapeT(2,:).*c; ...
                shapeT(1,:)+shapeE(1,:).*c+shapeE(2,:).*s; ...
                shapeT(2,:)+shapeE(1,:).*s+shapeE(2,:).*c];
            gaps=sqrt(projection.^2+smoothing^2)-smoothing-support;
            if nargout>1
                % One signed, attaining facet of the penetration distance.
                % At a centered projection either sign attains the same gap.
                [~,facet]=max(gaps,[],1);
                index=sub2ind(size(gaps),facet,1:numel(facet));
                batch=zeros(size(facet));
                ce=ce+batch;se=se+batch;ct=ct+batch;st=st+batch;
                nx=[ce;-se;ct;-st];ny=[se;ce;st;ct];
                activeProjection=projection(index);
                if smoothing==0
                    side=ones(size(facet));side(activeProjection<0)=-1;
                    dc=-sin(angle).*sign(cos(angle));ds=cos(angle).*sign(sin(angle));
                else
                    side=activeProjection./hypot(activeProjection,smoothing);
                    product=sin(angle).*cos(angle);dc=-product./c;ds=product./s;
                end
                normal=side.*[nx(index);ny(index)];
                offsetYaw=[-se.*shapeE(3,:)-ce.*shapeE(4,:);ce.*shapeE(3,:)-se.*shapeE(4,:)];
                % Ego axes rotate with yaw; axes belonging to the target stay fixed.
                projectionYaw=sum(normal.*offsetYaw,1)+(facet<=2).*(normal(1,:).*delta(2,:)-normal(2,:).*delta(1,:));
                dc=dc+batch;ds=ds+batch;
                supportYaw=[shapeT(1,:).*dc+shapeT(2,:).*ds;shapeT(1,:).*ds+shapeT(2,:).*dc; ...
                    shapeE(1,:).*dc+shapeE(2,:).*ds;shapeE(1,:).*ds+shapeE(2,:).*dc];
                gradient=[normal;projectionYaw-supportYaw(index)];
            end
        end

        function [clearance,gradient] = rectangleClearance(states,targets,shape)
            % Batched closest-feature evaluation of the rectangle distance dual.
            if nargout>1
                [clearance,gradient]=predictiveSafetyGeometry.rectangleClearanceNumeric(states,targets,shape);
            else
                clearance=predictiveSafetyGeometry.rectangleClearanceNumeric(states,targets,shape);
            end
        end

        function [clearance,gradient] = rectangleClearanceNumeric(states,targets,shape)
            ce=cos(states(3,:));se=sin(states(3,:));ct=cos(targets(3,:));st=sin(targets(3,:));
            signs=[-1,1,1,-1;-1,-1,1,1];ego=cell(1,4);target=cell(1,4);
            for j=1:4
                e=shape(3:4)+shape(1:2).*signs(:,j);
                t=targets(10:11,:)+targets(8:9,:).*signs(:,j);
                ego{j}=states(1:2,:)+[ce*e(1)-se*e(2);se*e(1)+ce*e(2)];
                target{j}=targets(1:2,:)+[ct.*t(1,:)-st.*t(2,:);st.*t(1,:)+ct.*t(2,:)];
            end
            if nargout<2
                % For disjoint rectangles at least one closest pair contains
                % a vertex. Project all eight vertices onto the opposite box.
                % For overlap the signed dual attains a face normal.
                penetration=max(predictiveSafetyGeometry.rectangleAxisGaps(states(1:3,:),shape,targets(1:3,:),targets(8:11,:)),[],1);
                clearance=penetration;
                if ~any(penetration>0),return;end
                squared=Inf(size(clearance));
                for j=1:4
                    d=ego{j}-targets(1:2,:);
                    u=max(0,abs(ct.*d(1,:)+st.*d(2,:)-targets(10,:))-targets(8,:));
                    v=max(0,abs(-st.*d(1,:)+ct.*d(2,:)-targets(11,:))-targets(9,:));
                    squared=min(squared,u.^2+v.^2);
                    d=target{j}-states(1:2,:);
                    u=max(0,abs(ce.*d(1,:)+se.*d(2,:)-shape(3))-shape(1));
                    v=max(0,abs(-se.*d(1,:)+ce.*d(2,:)-shape(4))-shape(2));
                    squared=min(squared,u.^2+v.^2);
                end
                outside=penetration>0;clearance(outside)=sqrt(squared(outside));return
            end
            square=Inf(1,size(states,2));closest=zeros(2,size(states,2));difference=closest;
            for j=1:4
                for k=1:4
                    next=mod(k,4)+1;
                    edge=target{next}-target{k};offset=ego{j}-target{k};
                    t=max(0,min(1,sum(offset.*edge,1)./sum(edge.^2,1)));
                    delta=offset-edge.*t;distance=sum(delta.^2,1);selected=distance<square;
                    square(selected)=distance(selected);
                    if nargout>1,closest(:,selected)=ego{j}(:,selected);difference(:,selected)=delta(:,selected);end
                    edge=ego{next}-ego{k};offset=target{j}-ego{k};
                    t=max(0,min(1,sum(offset.*edge,1)./sum(edge.^2,1)));
                    delta=edge.*t-offset;distance=sum(delta.^2,1);selected=distance<square;
                    square(selected)=distance(selected);
                    if nargout>1
                        point=ego{k}+edge.*t;closest(:,selected)=point(:,selected);difference(:,selected)=delta(:,selected);
                    end
                end
            end
            clearance=sqrt(square);
            [gaps,facetGradient,projection]=predictiveSafetyGeometry.rectangleAxisGaps(states(1:3,:),shape,targets(1:3,:),targets(8:11,:));
            gap=max(gaps,[],1);
            overlap=gap<=0;clearance(overlap)=gap(overlap);
            if nargout>1
                normal=difference./max(sqrt(square),eps);arm=closest-states(1:2,:);
                gradient=[normal;normal(2,:).*arm(1,:)-normal(1,:).*arm(2,:)];
                % A centered difference across |projection| can cancel the two
                % separating normals. Differentiate one attaining facet in that stencil.
                step=1e-5;
                crossesZero=overlap & abs(projection)<=step;
                gradient(:,crossesZero)=facetGradient(:,crossesZero);
                regular=overlap & ~crossesZero;
                if any(regular)
                    x=states(1:3,regular);q=targets(:,regular);
                    for j=1:3
                        plus=x;minus=x;plus(j,:)=plus(j,:)+step;minus(j,:)=minus(j,:)-step;
                        a=max(predictiveSafetyGeometry.rectangleAxisGaps(plus,shape,q(1:3,:),q(8:11,:)),[],1);
                        b=max(predictiveSafetyGeometry.rectangleAxisGaps(minus,shape,q(1:3,:),q(8:11,:)),[],1);
                        gradient(j,regular)=(a-b)/(2*step);
                    end
                end
            end
        end

        function [distance,certificate] = rectangle(poseE,shapeE,poseT,shapeT)
            if isequal(shapeE(1:2),shapeT(1:2))
                E=[cos(poseE(3)),-sin(poseE(3));sin(poseE(3)),cos(poseE(3))];
                T=[cos(poseT(3)),-sin(poseT(3));sin(poseT(3)),cos(poseT(3))];
                delta=poseE(1:2)+E*shapeE(3:4)-poseT(1:2)-T*shapeT(3:4);
                [distance,normal]=predictiveSafetyGeometry.congruentClearance(delta,poseE(3),poseT(3),shapeE(1:2));
                if distance<=0,distance=0;normal=zeros(2,1);end
            else
                [distance,normal]=predictiveSafetyGeometry.rectangleNumeric(poseE,shapeE,poseT,shapeT);
            end
            if nargout>1
                re=[cos(poseE(3)),-sin(poseE(3));sin(poseE(3)),cos(poseE(3))];
                rt=[cos(poseT(3)),-sin(poseT(3));sin(poseT(3)),cos(poseT(3))];
                sE=-re.'*normal;sT=rt.'*normal;
                mu=[max(sE,0);max(-sE,0)];lambda=[max(sT,0);max(-sT,0)];
                hE=[shapeE(1:2)+shapeE(3:4);shapeE(1:2)-shapeE(3:4)];
                hT=[shapeT(1:2)+shapeT(3:4);shapeT(1:2)-shapeT(3:4)];
                certificate=struct('normal',normal,'mu',mu,'lambda',lambda, ...
                    'value',normal.'*(poseE(1:2)-poseT(1:2))-hE.'*mu-hT.'*lambda, ...
                    'normalConvention',"targetToEgo");
            end
        end

        function [distance,normal] = rectangleNumeric(poseE,shapeE,poseT,shapeT)
            % Distance and target-to-ego witness normal.
            re=[cos(poseE(3)),-sin(poseE(3));sin(poseE(3)),cos(poseE(3))];
            rt=[cos(poseT(3)),-sin(poseT(3));sin(poseT(3)),cos(poseT(3))];
            signs=[-1,1,1,-1;-1,-1,1,1];
            e=poseE(1:2)+re*(shapeE(3:4)+shapeE(1:2).*signs);
            t=poseT(1:2)+rt*(shapeT(3:4)+shapeT(1:2).*signs);
            axes=[re,rt];separated=false;
            for j=1:4
                pe=axes(:,j).'*e;pt=axes(:,j).'*t;
                separated=separated || min(pe)>max(pt) || min(pt)>max(pe);
            end
            distance=0;normal=zeros(2,1);
            if separated
                distance=Inf;
                for j=1:4
                    for k=1:4
                        [d,p]=localPointSegment(e(:,j),t(:,k),t(:,mod(k,4)+1));
                        if d<distance,distance=d;normal=(e(:,j)-p)/d;end
                        [d,p]=localPointSegment(t(:,j),e(:,k),e(:,mod(k,4)+1));
                        if d<distance,distance=d;normal=(p-t(:,j))/d;end
                    end
                end
            end
        end

        function frame = roadFrame(lane,~)
            if isfield(lane,'referenceCurve')
                curve=lane.referenceCurve;origin=curve.origin;heading=curve.heading;k=curve.curvature;
            else
                if any(abs(lane.segmentCurvature)>1e-12)
                    error('collisionAvoidanceController:unsupportedReference','Polyline corners cannot define a smooth lane reference.');
                end
                origin=lane.segmentStart(1,:).';heading=atan2(lane.tangent(1,2),lane.tangent(1,1));k=0;
            end
            % Only the given path enters control; optional road widths are metadata.
            frame=[origin;heading;k];
        end

        function curve = validateReferenceCurve(curve)
            required = ["origin", "heading", "curvature", "length"];
            if ~isstruct(curve) || ~isscalar(curve) || ~all(isfield(curve, required))
                error("collisionAvoidanceController:invalidReferenceCurve", ...
                    "A reference curve needs origin, heading, curvature and length.");
            end
            validateattributes(curve.origin, {'double'}, {'real','finite','numel',2});
            validateattributes(curve.heading, {'double'}, {'real','finite','scalar'});
            validateattributes(curve.curvature, {'double'}, {'real','finite','scalar'});
            validateattributes(curve.length, {'double'}, {'real','finite','scalar','positive'});
            if isfield(curve,'curvatureProfile') && ~isempty(curve.curvatureProfile)
                error('collisionAvoidanceController:unsupportedReference','Use a straight or constant-curvature reference.');
            end
            if abs(curve.curvature)*curve.length >= 2*pi
                error("collisionAvoidanceController:invalidReferenceCurve", ...
                    "The finite arc must have less than one complete revolution.");
            end
            curve.origin = curve.origin(:);
        end

        function [position, heading] = referencePose(station, lateral, curve)
            heading = curve.heading+curve.curvature*station;
            if curve.curvature == 0
                position = curve.origin+[cos(curve.heading);sin(curve.heading)]*station;
            else
                position = curve.origin+[sin(heading)-sin(curve.heading); ...
                    cos(curve.heading)-cos(heading)]/curve.curvature;
            end
            position = position+[-sin(heading);cos(heading)].*lateral;
        end

        function projection = projectReferenceCurve(position, curve, stationHint)
            if nargin<3,stationHint=[];end
            if curve.curvature == 0
                station = [cos(curve.heading),sin(curve.heading)]*(position-curve.origin);
            else
                center = curve.origin+[-sin(curve.heading);cos(curve.heading)]/curve.curvature;
                radial = position-center;
                heading = atan2(curve.curvature*radial(1,:),-curve.curvature*radial(2,:));
                middle = curve.heading+curve.curvature*curve.length/2;
                station = curve.length/2+atan2(sin(heading-middle),cos(heading-middle))/curve.curvature;
                if ~isempty(stationHint)
                    period=2*pi/abs(curve.curvature);
                    station=station+period*round((stationHint-station)/period);
                end
            end
            % The analytic reference continues beyond the display arc. On a
            % circle the optional station hint unwraps the projected coordinate.
            [point,heading] = predictiveSafetyGeometry.referencePose(station,0,curve);
            lateral = sum([-sin(heading);cos(heading)].*(position-point),1);
            projection = struct("point",point,"heading",heading, ...
                "station",station,"lateralPosition",lateral);
        end

        function projection = project(position, lane, stationHint)
            if nargin<3,stationHint=[];end
        % predictiveSafetyGeometry.project Project one point or columns of points onto a lane polyline.
        %
        % lane is the parsed centerline structure (segment starts, segments,
        % lengths, unit tangents, per-segment curvature and the cumulative
        % station of every segment start). Returns the closest polyline point
        % with the path heading there, the STATION s of the projection along
        % the centerline, and the signed left-positive lateral offset d - the
        % path coordinates (s, d) of the point.

            if isfield(lane, "referenceCurve")
                projection = predictiveSafetyGeometry.projectReferenceCurve(reshape(position,2,[]),lane.referenceCurve,stationHint);
                return;
            end
            if all(abs(lane.tangent-lane.tangent(1,:))<1e-12,'all')
                tangent=lane.tangent(1,:).';lateral=[-tangent(2);tangent(1)];
                station=tangent.'*(reshape(position,2,[])-lane.segmentStart(1,:).');
                point=lane.segmentStart(1,:).'+tangent*station;
                projection=struct('point',point,'heading',atan2(tangent(2),tangent(1))+zeros(size(station)), ...
                    'station',station,'lateralPosition',lateral.'*(reshape(position,2,[])-point));
                return;
            end
            position=reshape(position,2,[]);values=zeros(5,size(position,2));
            for pointIdx=1:size(position,2)
                values(:,pointIdx)=localProjection(position(:,pointIdx),lane);
            end
            projection = struct("point", values(1:2, :), "heading", values(3, :), ...
                "station", values(4, :), "lateralPosition", values(5, :));
        end



    end
end

function points = localCorners(pose,shape)
    a = pose(3);
    signs = [-1 1 1 -1;-1 -1 1 1];
    points = pose(1:2)+[cos(a) -sin(a);sin(a) cos(a)]*(shape(3:4)+shape(1:2).*signs);
end

function [distance,normal,hessian]=localBoundaryDistance(position,chain)
    points=chain.points;starts=points(1:end-1,:);segments=diff(points);lengths=vecnorm(segments,2,2);
    tangent=segments./lengths;projection=sum((position.'-starts).*tangent,2);
    low=zeros(size(lengths));high=lengths;
    if chain.extendStart,low(1)=-Inf;end
    if chain.extendEnd,high(end)=Inf;end
    along=min(high,max(low,projection));
    nearest=starts+along.*tangent;delta=position.'-nearest;
    [squared,index]=min(sum(delta.^2,2));magnitude=sqrt(squared);
    inward=[-tangent(index,2);tangent(index,1)];
    endpoint=abs(along(index))<1e-10 || abs(along(index)-lengths(index))<1e-10;
    vertex=[];
    if abs(along(index))<1e-10,vertex=index;
    elseif abs(along(index)-lengths(index))<1e-10,vertex=index+1;end
    adjacent=[];
    if ~isempty(vertex) && vertex>1 && vertex<size(points,1)
        adjacent=vertex-1:vertex;
    elseif ~isempty(vertex) && norm(points(1,:)-points(end,:))<1e-10
        adjacent=[size(tangent,1),1];
    end
    if ~isempty(adjacent)
        inward=[-sum(tangent(adjacent,2));sum(tangent(adjacent,1))];
        if norm(inward)>1e-10,inward=inward/norm(inward);else,inward=[-tangent(index,2);tangent(index,1)];end
    end
    signDistance=sign(delta(index,:)*inward);if signDistance==0,signDistance=1;end
    distance=signDistance*magnitude;normal=inward;hessian=zeros(2);
    if endpoint && magnitude>1e-8
        radial=delta(index,:).'/magnitude;normal=signDistance*radial;
        hessian=signDistance*(eye(2)-radial*radial.')/magnitude;
    end
end

function [best,compatible]=localAccelerationProjection(preferred,normal,lower)
    % Exact Euclidean projection onto compatible 2-D halfplanes. Enumerate
    % zero, one or two active lines, not trajectory candidates or an NLP.
    best=preferred;compatible=all(normal*preferred>=lower-1e-9);
    if compatible,return;end
    bestCost=Inf;leastDeficit=max([0;lower-normal*preferred]);least=preferred;
    count=size(normal,1);
    for i=1:count
        candidate=preferred+(lower(i)-normal(i,:)*preferred)*normal(i,:).';
        consider(candidate,true);
        for j=i+1:count
            pair=normal([i,j],:);
            if abs(det(pair))>1e-6,consider(pair\lower([i,j]),false);end
        end
    end
    compatible=isfinite(bestCost);if ~compatible,best=least;end
    function consider(candidate,individual)
        deficit=max([0;lower-normal*candidate]);cost=sum((candidate-preferred).^2);
        % An intersection of nearly parallel incompatible lines can be
        % arbitrarily far away. Such a pair is useful only when it actually
        % satisfies ALL rows; it cannot become an infeasible fallback.
        if individual && deficit<leastDeficit,leastDeficit=deficit;least=candidate;end
        if deficit<=1e-8 && cost<bestCost,best=candidate;bestCost=cost;end
    end
end

function [distance,point]=localPointSegment(vertex,first,last)
    edge=last-first;alpha=min(1,max(0,(vertex-first).'*edge/(edge.'*edge)));
    point=first+alpha*edge;distance=norm(vertex-point);
end

function [gap,n]=localSignedNormal(delta,half,other,angleE,angleT)
    if isequal(half,other)
        [gap,n]=predictiveSafetyGeometry.congruentClearance(delta,angleE,angleT,half);
    else
        q=zeros(11,1);q(3)=angleT;q(8:9)=other;
        [gap,g]=predictiveSafetyGeometry.rectangleClearance([delta;angleE],q,[half;0;0]);
        n=g(1:2);
    end
end

function values = localProjection(position, lane)
    offset = position(:).'-lane.segmentStart;
    fraction = sum(offset.*lane.segment, 2)./lane.segmentLength.^2;
    fraction = min(max(fraction, 0.0), 1.0);
    projectedPoint = lane.segmentStart+fraction.*lane.segment;
    delta = position(:).'-projectedPoint;
    distanceSquared = sum(delta.^2, 2);
    [~, segmentIdx] = min(distanceSquared);
    tangent = lane.tangent(segmentIdx, :);
    selectedDelta = delta(segmentIdx, :);
    values = [projectedPoint(segmentIdx, :).'; atan2(tangent(2), tangent(1)); ...
        lane.segmentStation(segmentIdx)+fraction(segmentIdx)*lane.segmentLength(segmentIdx); ...
        tangent(1)*selectedDelta(2)-tangent(2)*selectedDelta(1)];
end

function distance = localForwardTravel(speed,acceleration,time)
    if acceleration < 0
        time = min(time,-speed/acceleration);
    end
    distance = time.*(speed+acceleration*time/2);
end
