classdef terminalSafeSet
%terminalSafeSet Collision-free terminal continuation and shared CLF and geometry utilities.
    methods (Static)
        function [roll,travel] = rollingBounds(domain,radius,cfg)
            % Invariant energy cone of the neutral dynamic bicycle. SI units.
            % Optional rows give energy speed E (m/s) and remaining W(E) (m).
            roll = [];
            travel = [];
            v = cfg.vehicle;
            dc = sqrt(v.Iz/v.m);
            lower = domain(2,1);
            peak = max(abs(domain),[],2);
            y = hypot(peak(3),dc*peak(4));
            speed = hypot(domain(2,2),y);
            if lower<=0 || speed>cfg.model.speedMaximum || y>cfg.model.lateralVelocityMaximum || ...
                    y>dc*cfg.model.yawRateMaximum || y>lower*tan(cfg.model.sideslipMaximum)
                return
            end
            cone = y/lower;
            b = [1 1;v.lf/dc -v.lr/dc];
            tire = nonlinearBicycleModel.tireParameters(cfg);
            capacity = tire.longitudinalForceScale.*(1-radius(3:4));
            stiffness = tire.corneringStiffness.*(1-radius(1:2));
            slip = cone*vecnorm(b).';
            % The minimum Fiala secant uses both lower tire parameters.
            % Evaluate the unsaturated quotient without cancellation at zero.
            u = stiffness.*slip./(3*capacity);
            secant = stiffness.*(1-u+u.^2/3);
            full = u>=1;
            secant(full) = capacity(full)./slip(full);
            a = b*diag(secant/v.m)*b.';
            j = [0 1;1 0]/(2*dc);
            a = (a+a.')/2;
            lambda = min([eig(a);eig(a+speed^2*j)])/speed;

            % tanh(v/s)/v decreases. The polynomial and aero terms increase.
            % Enclose the ratio on whole speed intervals, including v -> 0.
            road = cfg.roadLoad;
            aero = road.airDensity*road.dragCoefficient*road.frontalArea/(2*v.m);
            nodes = linspace(0,speed,33);
            rolling = @(x) v.gravity*(road.rollingCoefficient+road.rollingSpeedCoefficient*x ...
                +road.rollingQuarticCoefficient*x.^4);
            ratio = [1/road.rollingTransitionSpeed, ...
                tanh(nodes(2:end)/road.rollingTransitionSpeed)./nodes(2:end)];
            % E in [a,b] implies vx in [a/stretch,b]. Both road load
            % and lateral dissipation give E' <= -drag*E on that bin.
            stretch = hypot(1,cone);
            low = nodes(1:end-1)/stretch;
            drag = aero*low+rolling(low).*ratio(2:end);
            ceiling = max(aero*nodes(2:end)+rolling(nodes(2:end)).*ratio(1:end-1));
            if ~(all(isfinite([lambda drag ceiling])) && lambda>0 && lambda>=ceiling),return;end
            % A nonincreasing rate makes the integral of 1/rate convex.
            travel = [nodes;0 cumsum(diff(nodes)./cummin(drag))];
            travelSeconds = stretch*travel(2,end)/speed;
            roll = struct('cone',cone,'speed',speed,'lateral',y,'decay',lambda, ...
                'dragRates',[min(drag) ceiling],'yaw',domain(1,:)+[-1 1]*y/(dc*lambda), ...
                'travelSeconds',travelSeconds);
        end

        function [offset,gamma] = rollingSupport(roll,shape,faces)
            % Add the support of a truncated motion cone and a lateral error disk.
            yaw = mean(roll.yaw);
            spread = diff(roll.yaw)/2;
            offset = predictiveSafetyGeometry.rotationSupport(shape,yaw,spread,faces) ...
                +roll.lateral/roll.decay;
            chi = predictiveSafetyGeometry.rotationSupport([0;0;1;0],yaw,spread,faces);
            gamma = zeros(size(chi));
            active = chi>0;
            gamma(active) = chi(active)*roll.travelSeconds;
        end

        function normals = coneNormals(p,yaw,travel)
            % Candidate separating normals of p minus a truncated motion
            % cone. The closest feature is the apex, a flank or an end.
            % Complex entries of p are guide positions in the frozen axes.
            ends = exp(1i*yaw);
            % Bias tangent candidates into the polar cone to avoid a
            % spurious forward projection when travel is unbounded.
            flank = angle(ends)+[-1 1]*(pi/2+1e-12);
            normals = [angle(p(:)).' flank];
            if isfinite(travel)
                normals = [normals reshape(angle(p(:)-travel*ends),1,[])];
            end
        end

        function regions = collisionCone(t,i,slip,shape,clearance,entry,roll,speed)
            % x = target anchor minus a point of the swept ego body (m).
            % A side of the turn is safe when (|a+K*x|-1)/K >= c
            % for every x. At K=0 the left side is a'*x.
            regions = {};
            course = t.course(i);
            spread = t.courseRadius(i);
            curvature = t.curvature;
            if any(~isfinite([course spread curvature slip(:).'])) || ...
                    curvature(1)>curvature(2) || spread<0 || slip(1)>slip(2)
                return
            end
            p = complex(entry(1),entry(2));
            travel = roll.travelSeconds*max(speed,0);
            if all(curvature==0)
                if i~=numel(t.course) || spread>=pi/2,return;end
                % The dual of the target's forward cone clips both flanks.
                span = (pi/2-spread)*(1-1e-12);
                alpha = terminalSafeSet.coneNormals(p,roll.yaw,travel)-course;
                alpha = unique(course+[-span span max(-span,min(span,angle(exp(1i*alpha))))]);
                faces = [cos(alpha(:)) sin(alpha(:))];
                width = predictiveSafetyGeometry.rotationSupport(shape,t.yaw(i),t.yawRadius(i),-faces);
                add(faces,clearance+width,"ray",0)
                return
            end
            corners = shape(3:4)+shape(1:2).*[-1 1 1 -1;-1 -1 1 1];
            for side = [1 -1]
                lower = min(side*curvature);
                upper = max([0 side*curvature]);
                % Signed radial distance increases with signed curvature.
                % Evaluate the target corners in course coordinates.
                [~,~,projection] = predictiveSafetyGeometry.rotationSupport( ...
                    shape,-mean(slip),diff(slip)/2,[0 -side]);
                numerator = 2*projection+upper*sum(corners.^2,1);
                distance = numerator./(1+sqrt(max(0,1+upper*numerator)));
                c = clearance+max([0 distance]);
                center = course+side*pi/2;
                axis = [cos(center) sin(center)];
                if lower>0
                    % Translate to the turn center in scaled coordinates.
                    % The worst course is an endpoint or opposite the normal.
                    centers = exp(1i*(center+[-spread 0 spread]))+lower*p;
                    alpha = terminalSafeSet.coneNormals([centers lower*p],roll.yaw,lower*travel);
                    alpha = unique([center alpha]).';
                    delta = abs(angle(exp(1i*(alpha-center))));
                    loss = 2*sin(min(pi,delta+spread)/2).^2/lower;
                    add([cos(alpha) sin(alpha)],c+loss,"exterior",side)
                elseif spread<pi/2
                    if lower==0
                        ends = unique(center+[-spread;spread]);
                        add([cos(ends) sin(ends)],c*ones(size(ends)),"line",side)
                    elseif sin(spread)<1+lower*c && isfinite(travel)
                        transverse = [-axis(2) axis(1)];
                        add([transverse;-transverse;axis;-axis],[],"disk",side)
                        regions{end}.disk = [-lower c spread];
                    end
                end
            end

            function add(faces,bound,kind,side)
                regions{end+1} = struct('faces',faces,'bound',bound,'kind',kind, ...
                    'side',side,'anchor',i-1,'course',[course spread],'curvature',curvature);
            end
        end

        function [faces,bound] = coneChords(disk,basis,projection)
            % In transverse/axial coordinates (z,y) the common lens is
            % (k*abs(z)+sin(eta))^2+(k*y-cos(eta))^2 <= (1-k*c)^2.
            % Join its two axial tips to the ends of each transverse cut.
            k = disk(1);
            c = disk(2);
            eta = disk(3);
            s = sin(eta);
            a = cos(eta);
            radius = 1-k*c;
            limit = (radius-s)/k;
            % Balance the guide's transverse and axial reserves in metres.
            required = max(0,-projection(1:2));
            axial = max(a-k*projection(3),-a-k*projection(4));
            transverse = s+k*required;
            room = max(0,radius^2-axial^2-transverse.^2);
            total = axial+transverse;
            width = required+room./(k*(total+sqrt(total.^2+2*room)));
            width(~(width>0 & width<limit)) = limit/2;
            edge = s+k*width;
            tip = sqrt((radius-s)*(radius+s));
            root = sqrt(max(0,(radius-edge).*(radius+edge)));
            % Rationalize differences of nearly equal radii as k -> 0.
            slope = (2*s+k*width)./(tip+root);
            near = (2*c-k*c^2)/(a+tip);
            far = (a+tip)/k;
            faces = [basis(1:2,:);basis(3,:)+slope.*basis(1:2,:);basis(4,:)+slope.*basis(1:2,:)];
            scale = vecnorm(faces,2,2);
            faces = faces./scale;
            bound = [-width;near;near;-far;-far]./scale;
        end

        function [rows,lower] = continuousInnovationRows(center,design,h,normal,l,offset,budget,generator)
            % Common matched projection for all physical rows of a branch.
            % Use the completed hold, even when the next drift differs.
            validateattributes(center,{'double'},{'size',[3 1],'finite'});
            validateattributes(normal,{'double'},{'scalar','finite','nonzero'});
            validateattributes(l,{'double'},{'2d','ncols',3,'finite'});
            validateattributes(offset,{'double'},{'size',[size(l,1) 1],'real','finite'});
            validateattributes(budget,{'double'},{'row','real','finite','>',0,'nonempty'});
            assert(isequal(h,design.duration) && numel(budget)<=2 && budget(1)<=budget(end), ...
                'ellipsoidPcbf:innovation','Require the design window and ordered budget bounds.');
            [gram,s0] = nrmmContinuousObserver.innovationWindow(design,generator);
            slope = real(l*gram*design.reference')/s0;
            % Evaluate the orthogonal residual separately to retain the
            % full physical support even for a nearly matched row.
            orthogonal = real(sum((l*gram).*conj(l),2))-slope.^2;
            width = sqrt(budget(end)*(real(sum((l*design.p).*conj(l),2))+max(0,orthogonal)));
            c = real(conj(normal/abs(normal))*(l*center))-offset;
            a = slope*sqrt(budget);
            rows = [c min(a,[],2) max(a,[],2) width];
            lower = c-hypot(a(:,end),width);
        end

        function ok = admissibleSlab(lo,hi,cfg)
            maximum = max(abs(lo),abs(hi));
            ok = lo(4)>0 && hi(4)<=cfg.model.speedMaximum && ...
                maximum(5)<=min(cfg.model.lateralVelocityMaximum,lo(4)*tan(cfg.model.sideslipMaximum)) && ...
                maximum(6)<=cfg.model.yawRateMaximum;
        end

        function [middle,next] = holdStates(x,u,cfg)
            % The hold's midpoint and endpoint exactly as nonlinearBicycleModel.hold
            % forms them, without tangents.
            half=cfg.controller.sampleTime/2;
            if nonlinearBicycleModel.meshCount(cfg)==1
                next=nonlinearBicycleModel.sample(x,u,cfg);middle=(x+next)/2;
            else
                middle=nonlinearBicycleModel.sample(x,u,cfg,[],half);
                next=nonlinearBicycleModel.sample(middle,u,cfg,[],half);
            end
        end

        function level = stateLevel(reference,cfg)
            % Largest c with {e : e'Pe <= c} inside the linear state rows g'e <= b:
            % c = min b^2/(g' inv(P) g). Part of the cruise controller's certificate.
            x=reference.state;tire=nonlinearBicycleModel.tireParameters(cfg);
            k=3*tire.longitudinalForceScale(2)/tire.corneringStiffness(2);
            t=tan(cfg.model.sideslipMaximum);lr=cfg.vehicle.lr;
            low=max(cfg.model.speedMinimum,cfg.model.scheduleSpeedFloor+1e-4);
            braking=min(1,abs(reference.input(2))+cfg.clf.certificationBrakingRatio);
            adhesion=k*sqrt(1-braking^2);
            % e = [lateral; heading; vx-vx*; vy-vy*; r-r*]
            g=[0,0,1,0,0;0,0,-1,0,0;0,0,0,1,0;0,0,0,-1,0;0,0,0,0,1;0,0,0,0,-1; ...
                0,0,-t,1,0;0,0,-t,-1,0;0,0,-adhesion,1,-lr;0,0,-adhesion,-1,lr];
            w=x(5)-lr*x(6);
            b=[cfg.model.speedMaximum-x(4);x(4)-low;cfg.model.lateralVelocityMaximum-x(5); ...
                cfg.model.lateralVelocityMaximum+x(5);cfg.model.yawRateMaximum-x(6);cfg.model.yawRateMaximum+x(6); ...
                t*x(4)-x(5);t*x(4)+x(5);adhesion*x(4)-w;adhesion*x(4)+w];
            spread=sum((g/reference.matrix).*g,2);
            level=min(max(b,0).^2./spread);
        end

        function [a,b,plus] = jacobians(reference,cfg,errors,inputs,duration)
            % Jacobians of the sampled error map at the states x(e) on the
            % trim's own lane: for the columns e of errors and du of inputs,
            % e(s) = g(e, du) over the first 'duration' seconds of a hold with
            % the input u* + du, a = dg/de (5x5xn) and b = dg/ddu (5x2xn), from
            % the RK4 variational equations and the error chart, and plus =
            % g(e, du) itself (5xn); NaN where the model's domain is left.
            % scripts/synthesizeClfMatrices encloses their ray averages
            % (rayJacobians) over the certified set.
            if nargin<5,duration=cfg.controller.sampleTime;end
            curve=struct('origin',[0;0],'heading',0,'curvature',reference.curvature,'length',200);
            lane=struct('referenceCurve',curve);
            [~,heading]=predictiveSafetyGeometry.referencePose(50,0,curve);
            chart=[[-sin(heading);cos(heading)],zeros(2,4);zeros(4,1),eye(4)];
            n=size(errors,2);a=nan(5,5,n);b=nan(5,2,n);plus=nan(5,n);
            for j=1:n
                e=errors(:,j);
                [position,yaw]=predictiveSafetyGeometry.referencePose(50,e(1),curve);
                x=[position;yaw+reference.state(3)+e(2);reference.state(4:6)+e(3:5)];
                try
                    [next,ax,bx]=nonlinearBicycleModel.sample(x,reference.input+inputs(:,j),cfg,[],duration);
                catch exception
                    if startsWith(string(exception.identifier),"collisionAvoidanceController:"),continue;end
                    rethrow(exception);
                end
                [plus(:,j),jacobian]=nonlinearBicycleModel.errorLinearization(next,lane,reference);
                a(:,:,j)=jacobian*ax*chart;b(:,:,j)=jacobian*bx;
            end
        end

        function [a,b,gap] = rayJacobians(reference,cfg,errors,inputs,duration,nodes)
            % Ray-averaged Jacobians of the sampled error map,
            %   Gbar(e, du) = integral_0^1 G(t e, t du) dt,
            % by Gauss-Legendre quadrature with 'nodes' nodes (a = 5x5xn,
            % b = 5x2xn), and gap = g(e, du) - Gbar [e; du] (5xn), the
            % residual of the exact identity g(e, du) = Gbar [e; du] (the trim
            % is a fixed point of the map) that the quadrature leaves. For
            % the saturating tire the ray averages spread like the secants of
            % its curve, not like its tangents, which is why the certificate
            % encloses them. NaN where the model's domain is
            % left.
            if nargin<5 || isempty(duration),duration=cfg.controller.sampleTime;end
            if nargin<6,nodes=8;end
            beta=.5./sqrt(1-(2*(1:nodes-1)).^(-2));tridiagonal=diag(beta,1)+diag(beta,-1);
            [vectors,values]=eig(tridiagonal);[points,order]=sort(diag(values));
            weights=vectors(1,order).^2;points=(points.'+1)/2;
            n=size(errors,2);a=zeros(5,5,n);b=zeros(5,2,n);
            for q=1:nodes
                [aq,bq]=terminalSafeSet.jacobians(reference,cfg,points(q)*errors,points(q)*inputs,duration);
                a=a+weights(q)*aq;b=b+weights(q)*bq;
            end
            [~,~,plus]=terminalSafeSet.jacobians(reference,cfg,errors,inputs,duration);
            gap=nan(5,n);
            for j=1:n,gap(:,j)=plus(:,j)-a(:,:,j)*errors(:,j)-b(:,:,j)*inputs(:,j);end
        end

        function result = certificate(reference,cfg,errors,subdivisions)
            % Sampled check of the cruise controller on the trim's own lane.
            % For each column e of errors (transverse errors), one hold from
            % x(e) under u = u* + K e gives
            %   contraction  V(x+) / V(x);
            %   remainder    ||F (e(x+) - (A0 + B0 K) e)|| / ||F e||, F = chol(P),
            %                the departure from the trim's Jacobian in CLF units;
            %   holdFactor   max over s in (0, h] of exp(s/T) sqrt(V(x(s)) / V(x)),
            %                the excess of the CLF radius inside the hold;
            %   rows         state and handling rows at the hold's midpoint and
            %                endpoint;
            % NaN where the model's domain is left. The certificate itself is
            % the robust LMI of scripts/synthesizeClfMatrices over the enclosure
            % of the Jacobians; these samples test it
            % independently.
            if nargin<4,subdivisions=10;end
            curve=struct('origin',[0;0],'heading',0,'curvature',reference.curvature,'length',200);
            lane=struct('referenceCurve',curve);
            f=reference.factor;closed=reference.nominalA+reference.nominalB*reference.gain;
            h=cfg.controller.sampleTime;T=cfg.clf.convergenceTimeConstantSeconds;
            n=size(errors,2);
            result=struct('contraction',nan(1,n),'remainder',nan(1,n),'holdFactor',nan(1,n), ...
                'rows',false(1,n),'input',nan(2,n));
            for j=1:n
                e=errors(:,j);value=sum((f*e).^2);
                [position,heading]=predictiveSafetyGeometry.referencePose(50,e(1),curve);
                x=[position;heading+reference.state(3)+e(2);reference.state(4:6)+e(3:5)];
                u=reference.input+reference.gain*e;result.input(:,j)=u;
                try
                    [middle,next]=terminalSafeSet.holdStates(x,u,cfg);
                    factor=0;
                    for s=h*(1:subdivisions)/subdivisions
                        y=nonlinearBicycleModel.sample(x,u,cfg,[],s);
                        factor=max(factor,exp(s/T)*sqrt(nonlinearBicycleModel.nominalValue(y,lane,reference)/value));
                    end
                catch exception
                    if startsWith(string(exception.identifier),"collisionAvoidanceController:"),continue;end
                    rethrow(exception);
                end
                plus=nonlinearBicycleModel.error(next,lane,reference);
                result.contraction(j)=sum((f*plus).^2)/value;
                result.remainder(j)=norm(f*(plus-closed*e))/sqrt(value);
                result.holdFactor(j)=factor;
                result.rows(j)=terminalSafeSet.stateRows(next,cfg) && terminalSafeSet.stateRows(middle,cfg) ...
                    && terminalSafeSet.handlingRows(x,u,cfg) && terminalSafeSet.handlingRows(next,u,cfg);
            end
        end

        function ok = stateRows(x,cfg)
            % State limits of each column of x.
            low=[cfg.model.speedMinimum;-cfg.model.lateralVelocityMaximum;-cfg.model.yawRateMaximum];
            high=[cfg.model.speedMaximum;cfg.model.lateralVelocityMaximum;cfg.model.yawRateMaximum];
            ok=all(x(4:6,:)>=low-1e-9 & x(4:6,:)<=high+1e-9,1);
        end

        function ok = handlingRows(x,u,cfg)
            % Shared observer sideslip domain and physical input magnitude.
            % Fiala dynamics already account for saturation at either axle.
            ok=abs(u(2,:))<=1+1e-9 ...
                & (x(4,:)<=cfg.model.brakeHoldSpeed | abs(x(5,:))<=tan(cfg.model.sideslipMaximum)*x(4,:)*(1+1e-9));
        end
    end
end
