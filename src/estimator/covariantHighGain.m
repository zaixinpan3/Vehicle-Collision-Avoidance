classdef covariantHighGain
    % One conditional high-gain cascade, used by both sampled interfaces.
    % The ego chain drives the target chain through velocity and yaw rate.
    % Each stage shares its filter states across all admissible rotations.
    methods (Static)
        function design=parameters(cfg)
        % Gains, physical priors and exact transport weights for the joint observer.
            g=cfg.highGain;
            validateattributes([g.egoPole,g.targetPole,g.headingGain,g.alignmentScale], ...
                {'double'},{'real','finite','positive','numel',4});
            validateattributes(g.pointIterations,{'double'},{'scalar','positive','integer','finite'});
            design.highGain=g;
            d=cfg.target.domain;
            turn=d.speedMaximum*sin(d.sideslipMaximum)/d.rearAxleDistance;
            if isfield(d,'yawRateMaximum'),turn=min(turn,d.yawRateMaximum);end
            d.yawRateMaximum=turn;
            acc=hypot(d.scalarAccelerationMaximum,d.speedMaximum*turn);
            if isfield(d,'accelerationNormBound'),acc=min(acc,d.accelerationNormBound);end
            d.accelerationNormBound=acc;
            lambda=g.targetPole;
            m=4; % Four equal-pole stages retain the turn-rate sensitivity.
            design.highGain.turnLimit=sin(d.sideslipMaximum)/d.rearAxleDistance ...
                *hypot(d.speedMaximum/lambda,d.scalarAccelerationMaximum/lambda^2);
            dt=cfg.runtime.samplePeriod;
            [F,right,W]=covariantHighGain.stepMatrices(lambda,m,dt);
            design.target=struct('domain',d,'bandwidth',lambda,'order',m,'poles',repmat(lambda,1,m), ...
                'lambda',lambda,'samplePeriod',dt,'F',F,'right',right,'W',W,'iterations',g.pointIterations, ...
                'turnLimit',design.highGain.turnLimit, ...
                'modelJerkMaximum',hypot(cfg.target.model.scalarAccelerationRateMaximum, ...
                d.speedMaximum^2*cfg.target.model.curvatureRateMaximum));
            design.yaw.courseModel=cfg.ego.yaw;
            design.operatingDomain=struct('egoSpeedMaximum',cfg.ego.domain.speedMaximum, ...
                'egoYawRateMaximum',cfg.ego.domain.yawRateMaximum);
            design.sensors=struct('positionNoiseMaximum',cfg.measurement.gps.positionNoiseMaximum, ...
                'gyroscopeNoiseMaximum',cfg.measurement.gyroscope.noiseMaximum);
        end

        function x=integrate(x,accel,rate,lateral,g,tracked,h,count)
            % The synchronized runtime and the C export share this hold.
            step=h/count;
            for j=1:count
                k1=covariantHighGain.jointFlow(x,accel,rate,lateral,g,tracked);
                k2=covariantHighGain.jointFlow(x+step*k1/2,accel,rate,lateral,g,tracked);
                k3=covariantHighGain.jointFlow(x+step*k2/2,accel,rate,lateral,g,tracked);
                k4=covariantHighGain.jointFlow(x+step*k3,accel,rate,lateral,g,tracked);
                x=x+step*(k1+2*k2+2*k3+k4)/6;
            end
        end

        function dx=cascade(x,input,pole)
            % Covariant derivative. Apply the frame rotation once below.
            dx=pole*([input;x(1:end-1)]-x);
        end

        function dx=jointFlow(x,accel,rate,lateral,g,tracked)
            % Preserve the exported [b;m;yaw;B;Q;GNSS;radar] coordinates.
            % The same first-order stage runs twice on each ego input and
            % four times on radar. Center positions before differencing.
            le=g.egoPole;lt=g.targetPole;
            heading=exp(1i*real(x(5)));
            world=le*(x(2)+heading*x(4));
            body=conj(heading)*world;
            gps=covariantHighGain.cascade(-[1;2]*x(2),x(10)-x(1),le);
            imu=covariantHighGain.cascade([x(4)-x(3);x(3)],accel/le^2,le);
            correction=covariantHighGain.innovation(x(1:2),x(3:4),real(x(5)),x(10),lateral,g);
            dx=complex(zeros(11,1));
            dx(1:5)=[2*gps(1)-gps(2);gps(1)-gps(2);imu(2);sum(imu);rate+correction];
            dx(10)=world;
            if tracked
                delta=covariantHighGain.differences(x(6:9));
                z=delta(2)-2*delta(1)-[0;cumsum(delta)];
                radar=covariantHighGain.cascade(z,x(11)-x(6),lt)-body;
                dx(6:9)=covariantHighGain.companion(radar);
                [~,q]=covariantHighGain.readout(x(6),delta,lt,g.turnLimit,g.pointIterations);
                dx(11)=q-body;
            end
            rotating=[3,4,6:9,11];
            dx(rotating)=dx(rotating)-1i*rate*x(rotating);
        end
    end

    % Conditional order-two observer. b is in world axes, m in body axes.
    % Evaluate b+s*m at the current heading without rotating past GNSS fixes.
    methods (Static)
        function s=initializeEgo(p,yaw,v,pRadius,angleRadius,vRadius,cfg)
            pole=cfg.highGain.egoPole;
            w=covariantHighGain.rotate(yaw,v);
            b=[complex(p(1),p(2));complex(w(1),w(2))/pole];
            scaledVelocity=(vRadius+2*norm(v)*sin(min(pi,angleRadius)/2))/pole;
            s=struct('p',p,'v',v,'w',w,'yaw',yaw,'b',b,'m',complex(zeros(2,1)), ...
                'chainRadius',[pRadius;pRadius+scaledVelocity], ...
                'reachableVelocity',v,'reachableRadius',vRadius, ...
                'previousFix',p,'positionRadius',pRadius,'angleRadius',angleRadius, ...
                'velocityRadius',vRadius,'gyroYaw',yaw,'gyroRadius',angleRadius);
        end

        function correction=innovation(b,m,yaw,fix,lateral,g)
            % The two pairs share the same rotation. A missing or ambiguous
            % lateral cue contributes neither a vector nor a weight.
            alignment=conj(m(1))*(fix-b(1));
            weight=abs(m(1))^2+g.alignmentScale^2;
            if isfinite(lateral)
                y=lateral/g.egoPole-imag(m(2));
                lever=sqrt(max(0,abs(b(2))^2-y^2))+1i*y;
                alignment=alignment+conj(lever)*b(2);
                weight=weight+abs(lever)^2;
            end
            correction=g.headingGain*imag(exp(-1i*yaw)*alignment)/weight;
        end

        function s=advanceEgo(s,p,a,h,turn,turnRadius,limits,cfg,proxy,proxyRadius)
            % Exact two-stage flow in the b,m readout basis for a
            % linear GNSS chord and constant gyro increment rate and IMU.
            g=cfg.highGain;
            pole=g.egoPole;
            z=pole*h;
            transition=exp(-z)*[1-z,z;-z,1+z];
            fix=complex(p(1),p(2));
            start=complex(s.previousFix(1),s.previousFix(2));
            slope=(fix-start)/z;
            s.b=[fix;slope]+transition*(s.b-[start;slope]);
            ratio=1i*turn/z;
            equilibrium=complex(a(1),a(2))/pole^2*[1;2+ratio]/(1+ratio)^2;
            priorM=s.m;
            s.m=equilibrium+exp(-1i*turn)*transition*(s.m-equilibrium);

            % Independent deterministic endpoint enclosures, recentered
            % about the conditional estimate. No convergence assumption.
            vmax=cfg.ego.domain.speedMaximum;
            angularChord=2*sin(min(pi,turnRadius)/2);
            % Integrate the same rotating IMU input in the endpoint axes.
            % The yaw chord differs from the true angle by its endpoint
            % error plus the linear interpolation remainder.
            rotation=h*cfg.ego.domain.yawRateMaximum+abs(turn);
            if isfield(limits,'yawAcceleration')
                rotation=min(rotation,turnRadius+h^2*limits.yawAcceleration/8);
            end
            imuError=min(limits.acceleration+norm(a),cfg.measurement.imu.noiseMaximum ...
                +h*limits.bodyAccelerationRate+2*norm(a)*sin(min(pi,rotation)/2));
            impulse=complex(a(1),a(2))*h;
            if turn~=0,impulse=impulse*expm1(-1i*turn)/(-1i*turn);end
            % Carry the reachable disk in its own coordinates. Feeding a
            % recentered radius back at every sample counts the same point
            % offset repeatedly, even when the sensor error is zero.
            if s.velocityRadius<s.reachableRadius
                s.reachableVelocity=s.v;s.reachableRadius=s.velocityRadius;
            end
            if nargin>=10 && proxyRadius<s.reachableRadius
                s.reachableVelocity=proxy;s.reachableRadius=proxyRadius;
            end
            center=covariantHighGain.rotate(-turn,s.reachableVelocity)+[real(impulse);imag(impulse)];
            radius=s.reachableRadius+angularChord*norm(s.reachableVelocity)+h*imuError;
            % Use the velocity at the end of the same hold as m. The
            % lateral cue requires a resolved forward branch.
            lateral=NaN;
            if nargin>=10 && center(1)-radius>pole*real(s.m(2))
                lateral=center(2);
            end
            predicted=s.yaw+turn;
            correction=h*covariantHighGain.innovation(s.b,s.m,predicted,fix,lateral,g);
            s.gyroYaw=s.gyroYaw+turn;
            s.gyroRadius=min(pi,s.gyroRadius+turnRadius);
            offset=angle(exp(1i*(predicted+correction-s.gyroYaw)));
            s.yaw=s.gyroYaw+max(-s.gyroRadius,min(s.gyroRadius,offset));
            s.angleRadius=min(pi,s.gyroRadius+abs(s.yaw-s.gyroYaw));
            heading=exp(1i*s.yaw);
            world=s.b+heading*s.m;
            v=pole*conj(heading)*world(2);
            point=[real(v);imag(v)];
            % Propagate the two rows of T2*e = [e1; e2-e1] at the true
            % heading. Its transition and input integrals are nonnegative.
            % The measured turn rotates the old m and the held IMU input.
            mass=-expm1(-z);
            flow=exp(-z)*[1,z;0,1];
            integral=[mass,mass-z*exp(-z);0,mass];
            gps=cfg.measurement.gps.positionNoiseMaximum;
            chordError=gps+limits.acceleration*h^2/8;
            prior=s.chainRadius+angularChord*abs([priorM(1);priorM(2)-priorM(1)]);
            s.chainRadius=flow*prior+integral*[2*chordError;chordError+imuError/pole^2];
            yawChord=2*sin(s.angleRadius/2);
            conditional=pole*(sum(s.chainRadius)+yawChord*abs(s.b(2)));

            % Project the high-gain point onto the reachable disk. Its
            % center can be a midpoint of a one-sided speed interval, so
            % it supplies a constraint and no extra velocity observation.
            s.reachableVelocity=center;s.reachableRadius=radius;
            delta=point-center;
            s.v=point;
            distance=norm(delta);
            if distance>radius
                s.v=center+(radius/distance)*delta;
            end
            % Projection cannot increase the distance to any velocity
            % inside the disk. The conditional error bound still applies.
            s.velocityRadius=min([vmax+norm(s.v),radius+norm(s.v-center),conditional]);
            s.w=covariantHighGain.rotate(s.yaw,s.v);
            s.p=[real(world(1));imag(world(1))];
            s.positionRadius=min(gps+norm(s.p-p),s.chainRadius(1)+yawChord*abs(s.m(1)));
            s.previousFix=p;
        end

        function y=rotate(theta,x)
            y=[cos(theta),-sin(theta);sin(theta),cos(theta)]*x;
        end
    end

    % Third-order conditional high-gain chain with one shared sensitivity Q.
    % The transported gauge stores [B;Q] in unit-mass coordinates z. The
    % change of basis is exact and does not add another observer state.
    % The controller transports it through the measured rigid ego increment,
    % then integrates the current target-position interpolant in frozen axes.
    % With F=exp(A*h), the radar Gramian is the integral of E*b*b'*E'/mu
    % for E=exp((A+mu*I/2)*t), 0<=t<=h. A true target under bounded
    % acceleration differs from its endpoint chord by at most aMax*h^2/8.
    % The translation and yaw impulse shapes enter before this radar step.
    % These are deterministic outer sums. Statistical independence is unused.
    methods (Static)
        function x=companion(z)
            % Only B1 translates under a change of origin.
            x=[3,-3,1,0;3,-5,2,0;1,-2,1,0;0,0,1,-1]*z;
        end

        function delta=differences(x)
            % z_j-z_(j+1) from [B;Q]. No position or angle is needed.
            delta=[x(2)-2*x(3);x(2)-3*x(3);x(4)];
        end

        function rows=historyRows(z,g,ell)
            % Column pair for Y_j(k) = rows(j,1) + k*rows(j,2).
            j=(1:3).';
            rows=[[0;z(1:2)]-z(1:3),-1i*(g*z(1:3)-ell*j.*z(2:4))];
        end

        function next=advancePairRadius(previous,pole,seconds,omegaMax,velocityGain, ...
                radarError,velocityError,yawError,readoutBound)
            % Moving branch. Supply suprema over the entire incoming cell
            % and step, including velocityGain >= sqrt(1+k^2*(h1^2+h2^2)).
            arguments
                previous (1,1) double {mustBeReal,mustBeFinite,mustBeNonnegative}
                pole (1,1) double {mustBeReal,mustBeFinite,mustBePositive}
                seconds (1,1) double {mustBeReal,mustBeFinite,mustBeNonnegative}
                omegaMax (1,1) double {mustBeReal,mustBeFinite,mustBeNonnegative}
                velocityGain (1,1) double {mustBeReal,mustBeFinite,mustBeGreaterThanOrEqual(velocityGain,1)}
                radarError (1,1) double {mustBeReal,mustBeFinite,mustBeNonnegative}
                velocityError (1,1) double {mustBeReal,mustBeFinite,mustBeNonnegative}
                yawError (1,1) double {mustBeReal,mustBeFinite,mustBeNonnegative}
                readoutBound (1,1) double {mustBeReal,mustBeFinite,mustBeNonnegative}
            end
            rate=pole/2;
            forcing=pole*hypot(sqrt(2),omegaMax)*radarError+velocityGain*velocityError+yawError*readoutBound;
            next=exp(-rate*seconds)*previous-expm1(-rate*seconds)*forcing/rate;
        end

        function [center,squaredRadius]=pairPosition(moments,phi,k,motion,radius)
            % Exact moving section of the first two rows at W=L*d.
            arguments
                moments (4,1) double {mustBeFinite}
                phi (1,1) double {mustBeReal,mustBeFinite}
                k (1,1) double {mustBeReal,mustBeFinite}
                motion (1,1) double {mustBeFinite}
                radius (1,1) double {mustBeReal,mustBeFinite,mustBeNonnegative}
            end
            assert(abs(phi)<pi/2,'The moving chart requires positive speed.');
            g=cos(phi);ell=sin(phi);h=g-ell*[1;2];
            rows=covariantHighGain.historyRows(moments,g,ell);
            c=rows(1:2,:)*[1;k]-h*motion;
            a=[1;0]+1i*k*h;
            m=real(a'*a);
            center=-(a'*c)/m;
            % A negative budget is an empty section. Avoid subtracting two
            % large squared positions when the residual is small.
            squaredRadius=(radius^2-norm(c+a*center)^2)/m;
        end

        function interval=radarTurns(moments,phi,prior,radius,fix,fixRadius,pairRadius)
            % Outer interval for a common T3 radius on a moving angle slice.
            % Complex coordinates encode the four shared planar filter states.
            arguments
                moments (4,1) double {mustBeFinite}
                phi (1,1) double {mustBeReal,mustBeFinite}
                prior (2,1) double {mustBeReal,mustBeFinite}
                radius (1,1) double {mustBeReal,mustBeFinite,mustBeNonnegative}
                fix (1,1) double {mustBeFinite}
                fixRadius (1,1) double {mustBeReal,mustBeFinite,mustBeNonnegative}
                pairRadius (1,1) double {mustBeReal,mustBeNonnegative} = Inf
            end
            assert(abs(phi)<pi/2 && prior(1)<=prior(2),'Invalid moving slice.');
            g=cos(phi);ell=sin(phi);
            a=g^2+(g-ell)^2;
            nu=a+(g-2*ell)^2;
            rows=covariantHighGain.historyRows(moments,g,ell);
            h=g-ell*(1:3).';
            residual=h(3)*rows(2,:)-h(2)*rows(3,:);
            position=[-1 2 -1]*rows-[fix,0];
            offset=position-(g-2*ell)/nu*residual;
            interval=prior;
            scale=1+radius+fixRadius+abs(fix)+(1+max(abs(prior)))*sum(abs(moments));
            pad=256*eps*scale^2;
            if isfinite(pairRadius)
                r=h(2)*(rows(1,:)+[fix,0])-h(1)*rows(2,:);
                limit=norm(h(1:2))*pairRadius+abs(h(2))*fixRadius;
                interval=jordanMomentConsistency.quadraticHull(abs(r(2))^2, ...
                    2*real(conj(r(1))*r(2)),abs(r(1))^2-limit^2-pad,prior(1),prior(2));
                if interval(1)>interval(2),return;end
            end
            % Each tangent underestimates the convex cost. Unfinished cuts
            % still contain the entire sublevel set, including tangencies.
            for iteration=1:24
                before=interval;
                for k=before.'
                    r=residual(1)+k*residual(2);
                    d=offset(1)+k*offset(2);
                    excess=max(0,abs(d)-fixRadius);
                    cost=abs(r)^2/nu+(nu/a)*excess^2;
                    if cost<=radius^2+pad,continue;end
                    slope=2*real(conj(r)*residual(2)/nu+ ...
                        (nu/a)*(excess/max(realmin,abs(d)))*conj(d)*offset(2));
                    if slope==0
                        interval=[Inf;-Inf];
                        return
                    end
                    bound=k+(radius^2+pad-cost)/slope;
                    if slope>0
                        interval(2)=min(interval(2),bound);
                    else
                        interval(1)=max(interval(1),bound);
                    end
                end
                if interval(1)>interval(2) || all(interval==before),return;end
            end
        end

        function disk=weightedSection(z,phi,k,radius,scaledTime)
            % Moving branch of the companion bound in Section IV. Each
            % complex entry of z is a planar conditional readout Z_j.
            % scaledTime is lambda*h. Supply a valid T3 radius for this
            % branch, independently of the four-moment runtime enclosure.
            arguments
                z (3,1) double {mustBeFinite}
                phi (1,1) double {mustBeReal,mustBeFinite}
                k (1,1) double {mustBeReal,mustBeFinite}
                radius (1,1) double {mustBeReal,mustBeFinite,mustBeNonnegative}
                scaledTime (1,1) double {mustBeReal,mustBeFinite,mustBeNonnegative}
            end
            assert(abs(phi)<pi/2,'The moving chart requires positive speed.');
            g=cos(phi);
            ell=sin(phi);
            % Fit (rho,P) before applying the turn shear W=P+i*k*rho.
            a=g^2+(g-ell)^2;
            nu=a+(g-2*ell)^2;
            alpha=(3*g-ell)/a;
            m=6+k^2*a;
            residual=g*z(3)-ell*z(2);
            budget=radius^2-abs(residual)^2/nu;
            disk=struct('budget',budget,'motionCenter',NaN,'motionRadius',NaN, ...
                'positionCenter',NaN,'positionSlope',a*(alpha-1i*k)/m,'positionWeight',m, ...
                'futureCenter',NaN,'futureRadius',NaN);
            if budget<0
                return
            end
            offset=(g-2*ell)*residual/nu;
            disk.positionCenter=z(1)-offset;
            p=(g*z(2)+(ell-g)*(z(3)-z(2)))/a-alpha*offset;
            disk.motionCenter=p+1i*k*disk.positionCenter;
            disk.motionRadius=sqrt(budget*m/nu);
            % At fixed W add positionSlope*(W-motionCenter) to positionCenter.
            time=scaledTime;
            if ell<0
                time=min(time,-g/ell);
            end
            travel=time*(g+0.5*ell*time);
            halfAngle=k*travel/2;
            displacement=travel;
            if halfAngle~=0
                displacement=travel*(sin(halfAngle)/halfAngle)*exp(1i*halfAngle);
            end
            disk.futureCenter=disk.positionCenter+displacement*disk.motionCenter;
            positionMap=exp(2i*halfAngle)+alpha*displacement;
            disk.futureRadius=hypot(sqrt(a*budget/nu)*abs(positionMap),sqrt(budget/a)*abs(displacement));
        end

        function [rho,q,a,residual]=point(x,pole,turnLimit,iterations)
            [rho,q,a,residual]=covariantHighGain.readout(x(1), ...
                covariantHighGain.differences(x),pole,turnLimit,iterations);
        end

        function [rho,q,a,residual]=readout(origin,delta,pole,turnLimit,iterations)
            [n,k]=jordanMomentConsistency.residualBasis(delta);
            [g,h,turn,residual]=covariantHighGain.fitMotion(n,k,turnLimit,iterations);
            % Reconstruct the four moments relative to B1. Only the
            % position readout needs the common translation restored.
            z1=delta(2)-2*delta(1);
            z=[z1;z1-cumsum(delta)];
            rows=covariantHighGain.historyRows(z,g,h);
            y=rows(:,1)+turn*rows(:,2);
            estimate=[-1 2 -1;0 3 -2;0 1 -1]*y;
            rho=origin+estimate(1);
            w=g*estimate(2)+h*estimate(3)+1i*turn*estimate(1);
            q=pole*g*w;
            a=pole^2*(h+1i*g^2*turn)*w;
        end

        function [g,h,turn,residual]=fitMotion(n,k,limit,iterations)
            % For each angle project N onto the segment i*[-limit,limit]*K.
            % Take a scalar Gauss-Newton step in the remaining direction.
            % Only the nominal point uses this local fit. The set uses
            % every compatible parameter cell, including singular ones.
            phi=0;g=1;h=0;turn=0;residual=n(1);
            for j=1:iterations
                u=cos(phi);v=sin(phi);
                N=u*n(1)+v*n(2);
                K=u^2*k(1)+u*v*k(2)+v^2*k(3);
                scale=abs(K)^2;
                t=0;
                if scale>0
                    t=max(-limit,min(limit,imag(conj(K)*N)/scale));
                end
                r=N-1i*t*K;
                if j>1 && abs(r)>=abs(residual),break;end
                g=u;h=v;turn=t;residual=r;
                tangent=u*n(2)-v*n(1)-1i*t*((u^2-v^2)*k(2)+2*u*v*(k(3)-k(1)));
                if scale>0 && abs(t)<limit
                    tangent=K*(real(conj(K)*tangent)/scale);
                end
                if abs(tangent)<=eps*max(abs(n)),break;end
                next=max(-pi/2,min(pi/2,phi-real(r/tangent)));
                if abs(next-phi)<=8*eps,break;end
                phi=next;
            end
        end

        function [course,travel]=chordBounds(prior,bearing,lengths,curvature,maxTurn)
            % Course and bearing are [center;half-width] in the same axes.
            % A chord of length L turns through 2*h, with sin(h)=kappa*L/2.
            % Both the final tangent and the distance use this same h.
            course=prior;
            travel=[0;Inf];
            if maxTurn>pi || lengths(1)>lengths(2),return;end
            products=curvature*lengths.'/2;
            pad=64*eps(max(1,max(abs(products(:)))));
            lower=max(-1,min(products(:))-pad);
            upper=min( 1,max(products(:))+pad);
            if lower>upper,return;end
            angles=[max(-maxTurn/2,asin(lower));min(maxTurn/2,asin(upper))];
            if angles(1)>angles(2),return;end
            if nargout>1
                % sinc decreases with |h| on the principal branch.
                extreme=[max([0,angles(1),-angles(2)]);max(abs(angles))];
                factor=ones(2,1);
                nonzero=extreme>0;
                factor(nonzero)=sin(extreme(nonzero))./extreme(nonzero);
                travel=lengths./factor;
            end
            if lengths(1)<=0 || bearing(2)>=pi,return;end
            center=bearing(1)+mean(angles);
            width=min(pi,bearing(2)+diff(angles)/2+64*eps(pi));
            delta=center-prior(1);
            delta=atan2(sin(delta),cos(delta));
            if abs(delta)+prior(2)+width<2*pi
                lo=max(-prior(2),delta-width);
                hi=min( prior(2),delta+width);
                if lo<=hi,course=[prior(1)+(lo+hi)/2;(hi-lo)/2];end
            elseif width<prior(2)
                % The intersection may have two components. Keep both.
                course=[center;width];
            end
        end

        function state=initializeTarget(position,radius,d)
            j=(1:d.order).';l=d.bandwidth;
            travel=d.domain.speedMaximum*j/l+d.domain.scalarAccelerationMaximum*j.*(j+1)/(2*l^2);
            % One common admission error and an outer product of travel disks.
            P=2*(radius^2*ones(d.order)+d.order*diag(travel.^2));
            state=struct('z',repmat(position,1,d.order),'P',complex(P), ...
                'fix',position,'fixRadius',radius,'latentSpeed',[-Inf;d.domain.speedMaximum], ...
                'signedSpeed',0,'fresh',true,'channelRadius',radius+travel, ...
                'transportTravel',0,'transportYaw',complex(zeros(d.order)));
        end

        function s=transport(s,R,shift,origin,travel,chord)
            % All moments have unit translation mass. The yaw error multiplies
            % a known complex stack by one common scalar of bounded modulus.
            lever=s.z-origin;
            s.transportTravel=travel;
            lever=complex(lever(1,:),lever(2,:)).';
            s.transportYaw=chord^2*(lever*lever');
            s.fixRadius=s.fixRadius+travel+chord*norm(s.fix-origin);
            s.z=R*s.z+shift;s.fix=R*s.fix+shift;
        end

        function [F,right,W]=stepMatrices(l,m,h)
            % Exact Jordan flow, affine-input weight and the finite integral
            % of the radar shape. exp(mu*h/2) is included in the Gramian.
            j=(0:m-1).';u=l*h;
            g=real(exp(-u)*u.^j./factorial(j));
            F=zeros(m);
            for column=1:m,F(column:end,column)=g(1:m-column+1);end
            mass=gammainc(u,j+1,'lower');
            right=real(mass-(j+1).*gammainc(u,j+2,'lower')/u);
            % Split a total Young rate lambda equally over radar and transport.
            % Radar substep rate is lambda/2; transport uses the other half.
            rate=1.5*l;n=j+j.';
            W=2*l*(l./rate).^n.*factorial(n)./(factorial(j)*factorial(j).') ...
                .*real(gammainc(rate*h,n+1,'lower'))/rate;
        end

        function s=advanceTarget(s,position,radius,h,d)
            if isempty(position)
                position=s.fix;radius=s.fixRadius+h*d.domain.speedMaximum;
            end
            if h>0
                if h==d.samplePeriod
                    F=d.F;right=d.right;W=d.W;
                else
                    [F,right,W]=covariantHighGain.stepMatrices(d.bandwidth,d.order,h);
                end
                mu=d.bandwidth/2;
                factor=exp(mu*h);
                loss=-expm1(-mu*h);
                % Minkowski outer sum for the common translation disk and
                % common rotation error impulse on this measured increment.
                P=s.P;
                if s.transportTravel>0 || any(s.transportYaw(:))
                    P=factor*P+2*(s.transportTravel^2*ones(d.order)+s.transportYaw)/loss;
                end
                mass=1-F*ones(d.order,1);left=mass-right;
                s.z=s.z*F.'+s.fix*left.'+position*right.';
                er=max(radius,s.fixRadius)+d.domain.accelerationNormBound*h^2/8;
                % The positive Jordan weights split unit mass between
                % transported history and the entire noisy radar chord.
                impulse=s.transportTravel+sqrt(max(0,real(diag(s.transportYaw))));
                s.channelRadius=F*(s.channelRadius+impulse)+max(0,mass)*er;
                s.P=factor*(F*P*F.')+er^2*W;
                s.P=(s.P+s.P')/2;
                s.latentSpeed=s.latentSpeed+h*d.domain.scalarAccelerationMaximum*[-1;1];
                s.latentSpeed(2)=min(s.latentSpeed(2),d.domain.speedMaximum);
                s.fresh=false;
            end
            s.fix=position;s.fixRadius=radius;s.transportTravel=0;s.transportYaw(:)=0;
        end

        function [point,fit,certificate]=decode(s,d,limits,restPossible)
            if coder.target('MATLAB') && exist('nrmmHighGainDecodeMex','file')==3
                domain=d.domain;
                parameters=[domain.speedMaximum;domain.scalarAccelerationMaximum;domain.sideslipMaximum; ...
                    domain.rearAxleDistance;domain.yawRateMaximum;domain.accelerationNormBound];
                [point,fit,certificate]=nrmmHighGainDecodeMex(s.z,complex(s.P),s.fix,s.fixRadius, ...
                    [d.turnLimit;d.iterations],d.bandwidth,limits,logical(restPossible),parameters,s.channelRadius);
            else
                [point,fit,certificate]=covariantHighGain.decodeMoments(s,d,limits,restPossible);
            end
        end

        function [point,fit,certificate]=decodeMoments(s,d,limits,restPossible)
            % The point and the set use the same four states. The support
            % bounds are independent of convergence of the point iteration.
            l=d.bandwidth;m=4;n=3;j=(1:n).';t=j/l;
            D=complex(s.z(1,:)-s.fix(1),s.z(2,:)-s.fix(2)).';
            differences=l*([D(1);diff(D(1:n))]);
            omegaMax=d.domain.yawRateMaximum;
            chiMax=d.domain.scalarAccelerationMaximum*sin(d.domain.sideslipMaximum)/d.domain.rearAxleDistance;
            I=eye(m);L=I(1:n,:)-[zeros(1,m);I(1:n-1,:)];
            rad=s.fixRadius;
            support=@(Q) min(sqrt(max(0,real(sum((Q*s.P).*conj(Q),2)))),abs(Q)*s.channelRadius);
            % Support of a signed row in the joint moment ellipsoid.
            dO=support(I(1:n,:))+rad;
            moments=complex(s.z(1,:),s.z(2,:)).';
            delta=-diff(moments);
            origin=moments(1)+2*delta(1)-delta(2);
            % k = curvature*hypot(speed/l,acceleration/l^2). Use the current
            % motion box before fitting, including during radar acquisition.
            bound=max(abs(limits),[],1);
            cap=min(d.turnLimit,bound(3)*hypot(bound(1)/l,bound(2)/l^2));
            [position,w,total,residual]=covariantHighGain.readout(origin,delta,l,cap,d.iterations);
            a=complex(0);omega=0;
            if abs(w)>0
                direction=w/abs(w);
                rotated=conj(direction)*total;
                a=real(rotated)*direction;
                omega=imag(rotated)/abs(w);
            end
            gap=D(2)-D(1);gapError=support(I(2,:)-I(1,:));
            constant=all(limits(:,2)==0);
            intrinsic=limits;
            fix=complex(s.fix(1),s.fix(2));
            diskCenter=complex(0);diskRadius=Inf;
            turnRange=[-omegaMax;omegaMax];
            data=jordanMomentConsistency.coefficients(s.z,s.P);
            [bPrior,oPrior]=jordanMomentConsistency.prior(l,limits,omegaMax);
            [br,orr,cells,cellCount]=jordanMomentConsistency.project(data,bPrior,oPrior,s);
            if br(1)<=br(2) && orr(1)<=orr(2)
                turnRange=l*orr;
                zr=jordanMomentConsistency.product(br,orr);
                zr=[max(-chiMax/l^2,zr(1));min(chiMax/l^2,zr(2))];
                if zr(1)<=zr(2)
                    % First two moving rows give W=w/lambda at fixed o,z=b*o.
                    q0=I(2,:)-3*I(1,:);qo=I(2,:)-2*I(1,:);qz=2*(I(3,:)-I(2,:));
                    oc=mean(orr);zc=mean(zr);
                    diskCenter=l*((q0+1i*(oc*qo-zc*qz))*D);
                    diskRadius=l*(support(q0+1i*(oc*qo-zc*qz))+hypot(2,oc)*rad ...
                        +diff(orr)/2*(abs(qo*D)+support(qo)+rad) ...
                        +diff(zr)/2*(abs(qz*D)+support(qz)));
                    speeds=[abs(diskCenter)-diskRadius;abs(diskCenter)+diskRadius];
                    intrinsic(:,1)=jordanMomentConsistency.intersect(limits(:,1),speeds);
                    acc=l*jordanMomentConsistency.product(br,intrinsic(:,1));
                    intrinsic(:,2)=jordanMomentConsistency.intersect(limits(:,2),acc);
                    if intrinsic(1,1)>0
                        k=jordanMomentConsistency.product(turnRange,1./flipud(intrinsic(:,1)));
                        intrinsic(:,3)=jordanMomentConsistency.intersect(limits(:,3),k);
                    end
                end
            end
            % A parked target has coincident moments. The common gauge can
            % still have considerable translation uncertainty at admission.
            % The moving-state certificate below still covers slow motion.
            if restPossible && limits(1,1)<=0 && max(abs(D-D(1)))<=2*rad && abs(D(1))<=dO(1)
                w=complex(0);a=complex(0);omega=0;position=fix;
            end
            direction=exp(1i*angle(w));speed=min(limits(2,1),max(max(0,limits(1,1)),abs(w)));
            along=max(limits(1,2),min(limits(2,2),real(conj(direction)*a)));
            curvature=0;
            if speed>0
                turnLimit=min(omegaMax,sqrt(max(0,d.domain.accelerationNormBound^2-along^2))/speed);
                curvature=min(limits(2,3),max(limits(1,3),omega/speed));
                curvature=min(turnLimit/speed,max(-turnLimit/speed,curvature));
            end
            omega=curvature*speed;w=speed*direction;a=along*direction;
            f=(a+1i*omega*w)*(speed>0);
            fit=[speed,along,curvature];
            point=[real(position);imag(position);real(w);imag(w);real(f);imag(f)];
            positionRadius=rad+abs(position-fix);
            res=abs(residual);
            dv=min(d.domain.speedMaximum+speed,abs(w-diskCenter)+diskRadius);
            da=d.domain.scalarAccelerationMaximum+abs(a);
            turnError=max(abs(turnRange-omega));
            % The two signed affine rows also bound the Cartesian outputs.
            weights=[-2,1;-l,l];
            rows=weights*L(1:2,:);qO=weights*I(1:2,:);qC=(weights.*t(1:2).')*I(2:3,:);
            base=weights*differences(1:2);
            disk=l*(support(rows)+abs(weights(:,1))*rad) ...
                +omegaMax*(abs(qO*D)+support(qO)+abs(sum(qO,2))*rad) ...
                +chiMax*(abs(qC*D)+support(qC)+abs(sum(qC,2))*rad);
            dv=min(dv,abs(w-base(1))+disk(1));da=min(da,abs(a-base(2))+disk(2));
            if constant && abs(gap)>gapError
                ratio=D(1)/gap;
                domega=l*(dO(1)+abs(ratio)*gapError)/(abs(gap)-gapError);
                turn=l*imag(ratio);
                turnError=min(turnError,abs(omega-turn)+domega);
                dv=min(dv,abs(w+(l+1i*turn)*D(1))+hypot(l,omegaMax)*dO(1)+abs(D(1))*domega);
            end
            if cellCount>0
                % Union across retained parameter cells, keeping each speed
                % interval paired with its acceleration and turn rate.
                velocityUnion=0;positionUnion=0;
                lower=Inf(1,3);upper=-Inf(1,3);
                for index=1:cellCount
                    box=cells(:,index);b=box(1:2);o=box(3:4);
                    speedBox=intrinsic(:,1);
                    minB=max([0,b(1),-b(2)]);
                    if minB>0
                        speedBox=jordanMomentConsistency.intersect(speedBox, ...
                            [0;max(abs(limits(:,2)))/(l*minB)]);
                    end
                    wRadius=speed+speedBox(2);pRadius=positionRadius;
                    if all(isfinite(b))
                        midpoint=[mean(b);mean(o)];halfWidth=[diff(b);diff(o)]/2;
                        [centers,radii]=jordanMomentConsistency.cellDisks( ...
                            moments,s.P(1:4,1:4),midpoint,halfWidth);
                        if all(isfinite(centers)) && all(isfinite(radii))
                            cellW=l*centers(2);cellRadius=l*radii(2);
                            wRadius=min(wRadius,abs(w-cellW)+cellRadius);
                            pRadius=min(pRadius,abs(position-centers(1))+radii(1));
                            speedBox=jordanMomentConsistency.intersect(speedBox, ...
                                [abs(cellW)-cellRadius;abs(cellW)+cellRadius]);
                        end
                    end
                    velocityUnion=max(velocityUnion,wRadius);
                    positionUnion=max(positionUnion,pRadius);
                    acc=jordanMomentConsistency.intersect(intrinsic(:,2), ...
                        l*jordanMomentConsistency.product(b,speedBox));
                    curvatureBox=intrinsic(:,3);
                    if speedBox(1)>0
                        curvatureBox=jordanMomentConsistency.intersect(curvatureBox, ...
                            l*jordanMomentConsistency.product(o,1./flipud(speedBox)));
                    end
                    local=[speedBox,acc,curvatureBox];
                    lower=min(lower,local(1,:));upper=max(upper,local(2,:));
                end
                dv=min(dv,velocityUnion);positionRadius=min(positionRadius,positionUnion);
                intrinsic=[lower;upper];
            end
            % At an absorbing stop the retained parameter A can be nonzero
            % although the physical acceleration of the representative is zero.
            chartShift=abs((a+1i*omega*w)-f);
            df=min(abs(f)+d.domain.accelerationNormBound,chartShift+da+omegaMax*dv+abs(w)*turnError);
            intrinsic(:,1)=jordanMomentConsistency.intersect(intrinsic(:,1),[speed-dv;speed+dv]);
            movingBounds=intrinsic;
            courseRadius=pi;
            if diskRadius<abs(diskCenter) && speed>0
                offset=abs(angle(diskCenter*conj(direction)));
                courseRadius=min(pi,offset+asin(diskRadius/abs(diskCenter)));
            end
            if dv<speed,courseRadius=min(courseRadius,asin(dv/speed));end
            if restPossible
                positionRadius=rad+abs(position-fix);
                dv=max(dv,abs(w));df=max(df,abs(f));
                intrinsic(1,1)=0;courseRadius=pi;
                intrinsic(:,2:3)=limits(:,2:3); % Include latent stopped parameters.
            end
            certificate=struct('radii',[positionRadius;dv;df],'residual',res, ...
                'intrinsicBounds',intrinsic,'movingBounds',movingBounds,'courseRadius',courseRadius, ...
                'usedMomentIdentity',true,'usedFullRegression',false);
        end
    end
end
