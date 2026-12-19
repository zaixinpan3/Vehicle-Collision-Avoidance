classdef predictiveSafetyGeometry
    %predictiveSafetyGeometry Target prediction, uncertainty tubes and polygon geometry.
    methods (Static)
        function margin = tubeSupport(rows,widths,link)
            % Support of each row on a product of unit Euclidean balls.
            assert(all(widths>=1 & widths==fix(widths)) && sum(widths)==size(rows,2), ...
                'tubePcbf:blocks','Every error column must belong to one block.');
            group = repelem(1:numel(widths),widths);
            incidence = sparse(1:numel(group),group,1,numel(group),numel(widths));
            margin = sum(sqrt((rows.^2)*incidence),2);
            if nargin<3 || isempty(link),return;end
            % Eliminate completed readouts using their shared plant residual.
            paired = rows;
            jointCost = 0;
            pairNorm = @(a) hypot(a(:,1:2:end),a(:,2:2:end));
            while ~isempty(link)
                cols = 1:size(link.joint.difference,2);
                % In coordinates [target response, measured response] the
                % common residual enters only the first chain. The difference
                % g-lambda is taken BEFORE forming any disk support.
                data = link.joint;
                lambda = paired(:,link.columns)/link.factor;
                paired(:,cols) = paired(:,cols)-lambda*data.difference;
                [paired,g,other] = predictiveSafetyGeometry.extractPlant(paired,data);
                jointCost = jointCost+other+pairNorm(lambda)*data.radius ...
                    +pairNorm([g-lambda lambda])*data.shared;
                margin = min(margin,sum(sqrt((paired.^2)*incidence),2)+jointCost);
                link = link.previous;
            end
        end

        function radius = sharedResponse(gain,drift,h,mismatch)
            % Planar norm comparison for [X_F, y] due to d_C alone.
            % Imaginary diagonal terms rotate each pair without work.
            a = [0 1 0;0 0 1;0 0 real(drift)];
            injection = gain*[1 0 0];
            f = a-injection;
            comparison = [a zeros(3);abs(injection) abs(f)-diag(abs(diag(f)))+diag(diag(f))];
            flow = expm(h*[comparison [0;0;mismatch;0;0;0];zeros(1,7)]);
            radius = max(0,flow(1:6,end));
        end

        function [rows,g,other] = extractPlant(rows,data)
            % Recover the signed coefficient of the integrated residual.
            % A zero-width coordinate has identically zero contribution.
            g = zeros(size(rows,1),6);
            active = data.error>0;
            g(:,active) = rows(:,data.columns(active))./data.error(active).';
            rows(:,data.columns) = 0;
            other = abs(g)*data.other;
        end

        function margin = adverseSupport(rows,widths,link,state)
            % Signed clearance rows may use an asymmetric velocity bound.
            % The radar link has no coefficient in velocity columns 7:8.
            if nargin<3,link = [];end
            margin = predictiveSafetyGeometry.tubeSupport(rows,widths,link);
            if nargin<4 || isempty(state) || state.velocityRadius==0,return;end
            lever = state.zE(2);
            c = state.cPsi;
            s = abs(c);
            budget = min(state.egoTau,state.egoBound);
            p = state.cfg.flow.ego.p(2,2);
            q = state.z(3);
            theta = 2*asin(state.headingRadius/2);
            % Support of Re(y*a) for y=conj(qTrue) on the paired heading arc.
            arc = @(a) abs(a).*cos(max(0,abs(angle(conj(q)*a))-theta));
            coeff = complex(rows(:,7),-rows(:,8));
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

        function [blend,weights] = tubeNodes()
            % Breakpoints of min(s,1/4,1-s) and exact chord integrals.
            s = [0;.25;.75;1];
            blend = [1-s s];
            weights = [1;3;3;1]/8;
        end

        function averages = shortfallMean(density)
            [~,weights] = predictiveSafetyGeometry.tubeNodes();
            averages = density*weights;
        end

        function faces = tubeAreaRows(deficit)
            % One set of 16 affine faces per hold. Column one is the offset.
            [~,weights] = predictiveSafetyGeometry.tubeNodes();
            subsets = (dec2bin(0:15,4)-'0').*weights.';
            faces = kron(speye(size(deficit,1)/4),sparse(subsets))*deficit;
        end

        function sharp = quadraticShortfall(signed,bend)
            % Each row stores the four UNCLIPPED deficits and c=A^+ h^2/2.
            % Integrate in normalized time. At a clipped maximum the two
            % tails have the form peak - slope*x - c*x^2 with slope >= 0.
            validateattributes(signed,{'double'},{'real','finite','ncols',4});
            validateattributes(bend,{'double'},{'real','finite','nonnegative','size',[size(signed,1) 1]});
            nodes = [0 .25 .75 1];
            span = diff(nodes);
            tangent = [0 .5 1];
            slope = diff(signed,1,2)./span;
            a = nodes(1:3);
            b = nodes(2:4);
            denom = 2*bend;
            denom(bend==0) = 1;
            x = min(b,max(a,tangent+slope./denom));
            linear = bend==0;
            x(linear,:) = a+span.*(slope(linear,:)>0);
            fraction = (x-a)./span;
            peak = (1-fraction).*signed(:,1:3)+fraction.*signed(:,2:4)-bend.*(x-tangent).^2;
            derivative = slope-2*bend.*(x-tangent);
            value = max(0,peak);
            area = tail(x-a,max(0,derivative))+tail(b-x,max(0,-derivative));
            sharp = struct('signed',signed,'bend',bend,'maximum',max(peak,[],2),'average',sum(area,2));

            function integral = tail(lengths,rate)
                % Rationalized positive root, also valid for a descending line.
                divisor = rate/2+hypot(rate/2,sqrt(bend).*sqrt(value));
                cut = divisor>0;
                lengths(cut) = min(lengths(cut),value(cut)./divisor(cut));
                lengths(value==0) = 0;
                endpoint = max(0,value-lengths.*(rate+bend.*lengths));
                integral = lengths.*((value+endpoint)/2+bend.*lengths.^2/6);
            end
        end

        function [area,peak] = planCost(plan)
            % Keep the original certificate and advance the stored knot index.
            remaining = plan.first:numel(plan.sharp.average);
            area = sum(plan.sharp.average(remaining));
            peak = max([0;reshape(plan.sharp.maximum(remaining),[],1)]);
        end

        function rows = radarRows(plan,tau)
            % Offline only. Rebuild raw radar maps in the original plan frame.
            % One cell per node, one scaled six-column row per radar block.
            steps = plan.tube.steps;
            m = numel(steps);
            validateattributes(tau,{'double'},{'real','positive','finite','vector','numel',m});
            weights = repelem(sqrt(tau(:).'),6);
            response = [eye(6);zeros(4,6)];
            rows = cell(4*m,1);
            for i = 1:m
                step = steps(i);
                readout = response(1:6,:);
                if i>1
                    readout = [readout eye(6)]; %#ok<AGROW>
                    response(:,end+1:end+6) = 0;
                end
                next = step.phi*response+step.gamma*plan.gains(:,:,i)*readout;
                pair = -[step.normal.'*response(1:2,:);step.normal.'*next(1:2,:)];
                nodes = plan.tube.blend*pair.*weights(1:6*i);
                for j = 1:4
                    rows{4*i-4+j} = reshape(nodes(j,:),6,[]).';
                end
                response = next;
            end
        end

        function gap = scalarHoldGap(g0,g1,c)
            % Sharp scalar certificate for a common normal, c = A^+ h^2/2.
            validateattributes(c,{'double'},{'scalar','real','nonnegative','finite'});
            gap = min(g0,g1);
            if c>0
                gap = gap-max(0,c-abs(g1-g0)).^2/(4*c);
            end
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

        function padding = jointPadding(rows,turn,yaw,shape,n,target,c,widths,link,state,arc)
            % Each column of the result is a complete bound at one slope
            % pair. The nominal yaw contribution is added on candidate replay.
            blend = predictiveSafetyGeometry.tubeNodes();
            scale = sum(turn.^2,2);
            cancel = -sum(rows.*turn,2)./max(realmin,scale);
            slope = zeros(2,1);
            for j = 1:2
                center = mean(yaw(j,:));
                [~,~,corners] = predictiveSafetyGeometry.rotationSupport(shape,center,0,n);
                [~,~,derivative] = predictiveSafetyGeometry.rotationSupport(shape,center,0,[n(2) -n(1)]);
                [~,active] = max(corners);
                slope(j) = derivative(active);
            end
            slopes = [zeros(2,1) cancel slope];
            base = max(blend*target,[],2)+c*[0;.25;.25;0];
            bounds = zeros(4,size(slopes,2));
            for k = 1:size(slopes,2)
                intercept = zeros(2,4);
                for j = 1:2
                    intercept(j,:) = predictiveSafetyGeometry.cornerIntercept(shape,n,yaw(j,:),slopes(j,k));
                end
                row = blend*(rows+slopes(:,k).*turn);
                support = predictiveSafetyGeometry.adverseSupport(row,widths,link,state);
                if ~isempty(arc)
                    support = min(support,predictiveSafetyGeometry.arcSupport(row,widths,arc));
                end
                bounds(:,k) = base+max(blend*intercept,[],2)+support;
            end
            padding = struct('slopes',slopes,'bounds',bounds);
        end

        function [map,error] = arcMap(t,z,half)
            % Complex coefficients of target displacement, velocity and
            % acceleration per unit initial velocity. One ratio box per column.
            u = 1+t*real(z);
            distance = t*(1+t*real(z)/2);
            phase = imag(z).*distance;
            spin = exp(1i*phase);
            factor = ones(size(z));
            active = phase~=0;
            factor(active) = expm1(1i*phase(active))./(1i*phase(active));
            acc = real(z)+1i*imag(z).*u.^2;
            map = [distance.*factor;u.*spin;acc.*spin];
            du = t*half(1);
            ds = t*du/2;
            angleWidth = half(2)*(abs(distance)+ds)+abs(imag(z))*ds;
            upper = abs(u)+du;
            error = [ds+abs(distance).*min(2,angleWidth/2); ...
                du+abs(u).*min(2,angleWidth); ...
                half(1)+half(2)*upper.^2+abs(imag(z))*du.*(upper+abs(u)) + ...
                abs(acc).*min(2,angleWidth)];
        end

        function margin = arcSupport(rows,widths,arc)
            % The exact defect on hold i is (R_{i+1}-Phi_i R_i)w_0.
            % Accumulate signed coefficients at common knots first.
            count = numel(arc.plants);
            coeff = zeros(size(rows,1),6*(count+1));
            cost = 0;
            for i = 1:count
                plant = arc.plants{i};
                [rows,g,other] = predictiveSafetyGeometry.extractPlant(rows,plant);
                cost = cost+other;
                j = 6*(i-1)+(1:6);
                coeff(:,j) = coeff(:,j)-g*plant.phi;
                coeff(:,j+6) = coeff(:,j+6)+g;
            end
            coeff = complex(coeff(:,1:2:end),-coeff(:,2:2:end));
            target = coeff*arc.map;
            remainder = abs(coeff)*arc.error;
            velocity = arc.initial(3:4,:)+arc.initial(8:9,:);
            acceleration = arc.initial(5:6,:);
            margin = -Inf(size(rows,1),1);
            for k = 1:numel(arc.z)
                z = arc.z(k);
                map = [real(target(:,k)) -imag(target(:,k))];
                lifted = rows;
                lifted(:,1:9) = lifted(:,1:9)+map*velocity;
                value = predictiveSafetyGeometry.tubeSupport(lifted,widths);
                % Second multiplier cancels the two fresh acceleration columns.
                mu = lifted(:,5:6)/acceleration(:,5:6);
                residual = acceleration-[real(z) -imag(z);imag(z) real(z)]*velocity;
                lifted(:,1:9) = lifted(:,1:9)-mu*residual;
                offset = z*arc.w-arc.a;
                alternate = predictiveSafetyGeometry.tubeSupport(lifted,widths) ...
                    +mu*[real(offset);imag(offset)]+arc.vmax*norm(arc.half)*vecnorm(mu,2,2);
                value = min(value,alternate)+real(target(:,k)*arc.w)+arc.vmax*remainder(:,k);
                margin = max(margin,value);
            end
            margin = margin+cost;
        end

        function padding = tubeClearance(rows,widths,ego,target,c,link,state)
            % Two adverse projection rows in the same padded error columns.
            % Each column of a 2-by-4 support array names one physical corner.
            if nargin<6,link = [];end
            if nargin<7,state = [];end
            blend = predictiveSafetyGeometry.tubeNodes();
            projection = predictiveSafetyGeometry.adverseSupport(blend*rows,widths,link,state);
            penalty = c*min([blend,.25*ones(4,1)],[],2);
            padding = projection+max(blend*ego,[],2)+max(blend*target,[],2)+penalty;
        end

        function [ceiling,spin] = targetAccelerationCeiling(tube,i,axis)
            % The unwrapped course is monotone on each constant-curvature
            % arc. Enclose the rotating [A;kappa*V^2] over this entire hold.
            k = max(abs(tube.curvature));
            a = max(abs(tube.acceleration));
            high = max(tube.speed(2,i:i+1));
            low = min(tube.speed(1,i:i+1));
            spin = k*a+(k*high)^2;
            ceiling = hypot(a,k*high^2);
            if low<=0,return;end
            course = tube.course(i:i+1);
            spread = tube.courseRadius(i:i+1);
            angles = [min(course-spread),max(course+spread)];
            lateral = tube.curvature(:)*[low^2 high^2];
            box = [tube.acceleration;min(lateral,[],'all') max(lateral,[],'all')];
            shape = [diff(box,1,2)/2;mean(box,2)];
            ceiling = min(ceiling,predictiveSafetyGeometry.rotationSupport( ...
                shape,mean(angles),diff(angles)/2,axis.'));
        end

        function plan = tubeReadout(plan,x)
            % Evaluate only the prefix known now. Keep the original knot,
            % frame, nominal centers, gains and all error columns.
            j = plan.first;
            m = size(plan.originalInputs,2);
            if j>m
                plan.inputs = zeros(2,0);
                return
            end
            measurement = exp(1i*plan.gyroAngle)*x;
            realPairs = reshape([real(measurement).';imag(measurement).'],[],1);
            update = plan.gains(:,:,j)*(realPairs-plan.nominal(1:6,j));
            last = j;
            while last<m && ~any(plan.gains(:,:,last+1),'all')
                last = last+1;
            end
            plan.inputs = plan.originalInputs(:,j:last);
            plan.inputs(:,1) = plan.inputs(:,1)+update;
        end

        function better = ellipsoidBetter(left,right,nominal,cfg)
            margin = cfg.outputFeedback.clearanceMeters;
            a = key(left);
            b = key(right);
            index = find(a~=b,1);
            better = ~isempty(index) && a(index)<b(index);
            function value = key(plan)
                % Zero padding is only for comparing prefixes on a common
                % cruise grid. A terminal policy uses future measurements.
                u = zeros(size(nominal));
                u(:,1:size(plan.inputs,2)) = plan.inputs;
                tracking = (u-nominal)./[cfg.outputFeedback.steeringMaximum;1];
                [area,peak] = predictiveSafetyGeometry.planCost(plan);
                value = [peak>=margin,area,sum(tracking.^2,'all')];
            end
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
            [coef,loss] = nrmmTargetParameters.prediction(o,cfg,time,0);
            root = chol(state.p);
            tube.observerRadius = zeros(size(time));
            tube.center = zeros(size(time));
            tube.radius = inf(size(time));
            for j = 1:size(coef,1)
                l = [ones(size(time));time;coef(j,:)];
                support = vecnorm(root*l);
                radius = support+loss(j,:);
                use = radius<tube.radius;
                tube.observerRadius(use) = support(use);
                tube.center(use) = state.x.'*l(:,use);
                tube.radius(use) = radius(use);
            end
            tube.yaw = zeros(size(time));
            tube.yawRadius = pi*ones(size(time));
            tube.speed = [zeros(size(time));vmax];
            tube.acceleration = [-a a];
            tube.curvature = [-k k];
            tube.course = zeros(size(time));
            tube.courseRadius = pi*ones(size(time));
            if ~o.resolved
                return
            end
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

            % Bound the common arc by the course chord, then add unmatched travel.
            nominal = localForwardTravel(o.speed,o.tangential,time);
            halfTurn = o.curvature*nominal/2;
            factor = ones(size(time));
            nz = halfTurn~=0;
            factor(nz) = sin(halfTurn(nz))./halfTurn(nz);
            arcCenter = state.x(1)-time*o.v+nominal.*factor.*exp(1i*(o.course+halfTurn));
            shared = min(nominal,arc(2,:));
            linear = shared;
            if o.curvatureRadius > 0
                linear = min(shared,(2-o.courseError)/o.curvatureRadius);
            end
            mismatch = linear.*(o.courseError+o.curvatureRadius*linear/2)+2*(shared-linear);
            arcRadius = o.rx(1)+time*o.rv+max(abs(arc-nominal),[],1)+mismatch;
            useArc = arcRadius < tube.radius;
            tube.center(useArc) = arcCenter(useArc);
            tube.radius(useArc) = arcRadius(useArc);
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
