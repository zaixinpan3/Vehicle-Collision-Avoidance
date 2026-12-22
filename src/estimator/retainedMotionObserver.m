classdef retainedMotionObserver
%retainedMotionObserver Continuous relative observer and optional ego refinement.
% Planar signals are complex. The inertial origin is fixed through handoff.
    methods (Static)
        function observer = design(b,bE,sigma)
            validateattributes(sigma,{'double'},{'scalar','positive','finite'});
            observer = struct('relative',chain(3,b),'ego',chain(2,bE),'sigma',sigma);
            function value = chain(order,bandwidth)
                validateattributes(bandwidth,{'double'},{'scalar','positive','finite'});
                n = diag(ones(order-1,1),1);
                h = eye(order,1);
                w = lyap(-n.'-bandwidth/2*eye(order),h*h.');
                value = struct('chain',n,'w',w,'p',w\eye(order), ...
                    'gain',w\h,'alpha',bandwidth/2);
            end
        end

        function state = initialize(p,rho,velocity,velocityError,c)
            % Use the position fixes, a bounded inertial velocity and no heading prior.
            r = [c.noise(4);c.relativeSpeed;c.targetAcceleration];
            state = [rho;0;0;r.'*abs(c.observer.relative.w)*r];
            if c.useEgo
                r = [c.noise(1);velocityError];
                level = r.'*abs(c.observer.ego.w)*r+c.observer.sigma;
                state = [state;p;velocity;0;0;0;level];
            end
        end

        function rate = derivative(state,p,rho,acceleration,gyro,c)
            % Inputs are GNSS position (m), radar position (m), body IMU
            % acceleration (m/s^2) and yaw rate (rad/s) at the same instant.
            r = c.observer.relative;
            x = state(1:3);
            innovation = rho-x(1);
            error = [0;c.noise(2);-c.jerk];
            supply = c.noise(3)*sqrt(real(x'*r.w*x))+sqrt(error'*r.w*error);
            rate = [r.chain*x-1i*gyro*x-[0;acceleration;0]+r.gain*innovation; ...
                -r.alpha*state(4)+c.noise(4)^2+supply^2/r.alpha-abs(innovation)^2];
            if ~c.useEgo,return;end
            e = c.observer.ego;
            sigma = c.observer.sigma;
            z = state(5:6);
            u = state(7:8);
            q = state(9);
            innovation = p-z(1)-u(1)*q;
            supply = c.noise(3)*sqrt(real(u'*e.w*u))+c.noise(2)*sqrt(e.w(2,2));
            decay = min(e.alpha,abs(u(1))^2/sigma);
            rate = [rate;e.chain*z+e.gain*(p-z(1)); ...
                e.chain*u-e.gain*u(1)+[0;acceleration]-1i*gyro*u; ...
                1i*gyro*q+conj(u(1))*innovation/sigma; ...
                -decay*state(10)+c.noise(1)^2+supply^2/e.alpha+ ...
                2*sigma*c.noise(3)*abs(q)-abs(innovation)^2];
        end

        function f = project(state,readout,n,t,c)
            % Absolute target lower projections by direction and lead time.
            % Use the same latent ego tangent for each endpoint of a forecast.
            assert(isreal(t) && isrow(t) && all(t>=0) && all(isfinite(state)) && ...
                state(4)>=0 && (~c.useEgo || state(10)>=0),'retainedPcbf:coverage', ...
                'Require nonnegative observer levels and forecast times.');
            n = n(:);
            assert(all(abs(abs(n)-1)<1e-10),'retainedPcbf:normal','Require unit normals.');
            x = state(1:3);
            p = state(4)*c.observer.relative.p;
            pos = complex(readout(1),readout(2));
            vel = complex(readout(4),readout(5));
            theta = readout(3);
            epsYaw = c.readout(3);
            projectCenter = @(z) real(conj(n)*z);
            arc = @(z) abs(z).*cos(min(pi,abs(angle(conj(n)*(exp(1i*theta)*z)))+epsYaw));
            width = @(l) sqrt(real(sum((l*p).*l,2))).';
            l = [ones(numel(t),1),t.',t.'.^2/2];
            dl = [zeros(numel(t),1),ones(numel(t),1),t.'];
            target = x.'*l.';
            speed = x.'*dl.';
            radius = width(l)+c.jerk*t.^3/6;
            rate = width(dl)+c.jerk*t.^2/2;
            f.direct = projectCenter(pos+vel*t)+arc(target)-c.readout(1)-t*c.readout(4)-radius;
            f.position = f.direct;
            f.velocity = projectCenter(vel)+arc(speed)-c.readout(4)-rate;
            f.acceleration = -arc(-x(3));
            f.curvature = sqrt(p(3,3)/3)+c.jerk*t;
            f.speedCenter = vel+exp(1i*theta)*speed;
            f.speedRadius = c.readout(4)+rate+2*sin(epsYaw/2)*abs(speed);
            if ~c.useEgo,return;end
            % Ego estimates are expressed relative to the same fixed origin.
            g = l(:,1:2);
            dg = dl(:,1:2);
            q = state(9);
            tau = real(state(10));
            sigma = c.observer.sigma;
            bound = @(v,d) sqrt(tau*(real(sum((v*c.observer.ego.p).*v,2)).'+abs(d).^2/sigma));
            d = state(7:8).'*g.'+target;
            dv = state(8)+speed;
            f.ego = projectCenter(state(5:6).'*g.'+q*d)-bound(g,d)-radius;
            f.position = max(f.position,f.ego);
            f.velocity = max(f.velocity,projectCenter(state(6)+q*dv)-bound(dg,dv)-rate);
            f.acceleration = min(f.acceleration,projectCenter(q*x(3))+abs(x(3))*sqrt(tau/sigma));
        end
    end
end
