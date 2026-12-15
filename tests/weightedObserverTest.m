classdef weightedObserverTest < matlab.unittest.TestCase
    methods (TestClassSetup)
        function useEstimator(test)
            root=fileparts(fileparts(mfilename('fullpath')));
            test.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'estimator')));
        end
    end

    methods (Test)
        function straightProjectionPreservesTheRadarCut(test)
            disk=covariantHighGain.weightedSection([3;5;0],0,0,1,0);
            test.verifyEqual(disk.futureCenter,3,AbsTol=1e-14);
            test.verifyEqual(disk.futureRadius,sqrt(2/3),AbsTol=1e-14);
            % A radar disk of radius 0.1 and a motion prior of radius 3.
            % Maximize along one direction by completing the square in W.
            x=linspace(0,0.1,1001);
            relaxed=norm([1 0 0;2 1 0;1 1 1],2);
            v=1.5*x+sqrt((1-1.5*x.^2)/2);
            test.verifyEqual(max(x+min(3,sqrt(relaxed^2-x.^2))),2.904,AbsTol=5e-4);
            test.verifyEqual(max(x+min(3,v)),0.25+sqrt(0.985/2),AbsTol=1e-14);
            cost=disk.positionWeight*abs(x-disk.positionSlope*v).^2+(v/disk.motionRadius).^2;
            test.verifyEqual(cost,ones(size(cost)),AbsTol=1e-14);
        end

        function residualDistinguishesEmptyAndTangentSections(test)
            z=[0;0;3];
            empty=covariantHighGain.weightedSection(z,0,0,1,1);
            test.verifyLessThan(empty.budget,0);
            test.verifyTrue(isnan(empty.futureRadius));
            tangent=covariantHighGain.weightedSection([0;0;0],0,0,0,1);
            test.verifyEqual([tangent.motionRadius,tangent.futureRadius],[0,0]);
        end

        function turnIntervalMatchesTheSharedFilterResidual(test)
            phi=0.3;
            g=cos(phi);
            ell=sin(phi);
            nu=(g-2*ell)^2+(g-ell)^2+g^2;
            delta=[1+2i;0.5-1i;2-1i];
            [n,basis]=jordanMomentConsistency.residualBasis(delta);
            normal=[g ell]*n;
            direction=[g^2 g*ell ell^2]*basis;
            k0=imag(conj(direction)*normal)/abs(direction)^2;
            perpendicular=real(conj(direction)*normal)/abs(direction);
            radius=3;
            width=sqrt(nu*radius^2-perpendicular^2)/abs(direction);
            for factor=[-1.01,-1,-0.99,0,0.99,1,1.01]
                k=k0+factor*width;
                u1=delta(1)-1i*k*g*delta(2);
                u2=delta(2)-3i*k*ell*delta(3);
                % The common origin and the last filter value cancel.
                z=[0;3*u1-2*u2;u1-u2];
                disk=covariantHighGain.weightedSection(z,phi,k,radius,0);
                expected=(1-factor^2)*(radius^2-perpendicular^2/nu);
                test.verifyEqual(disk.budget,expected,AbsTol=1e-13);
            end
        end

        function radarResolvesATurnInvisibleToTheResidual(test)
            % g=1, Delta2=0. The residual is 1 for every k while the
            % marginal position center moves along 8/3 + i*k.
            z=[1;0;0;0];
            prior=[-2;2];
            range=covariantHighGain.radarTurns(z,0,prior,1,8/3+0.4i,0.1);
            test.verifyEqual(range,0.4+[-1;1]*(0.1+2/3),AbsTol=1e-10);
            range=covariantHighGain.radarTurns(z,0,prior,1,6,0.1);
            test.verifyGreaterThan(range(1),range(2));
            range=covariantHighGain.radarTurns(zeros(4,1),0,prior,0,0,0);
            test.verifyEqual(range,prior);
        end

        function radarTurnsRetainTangenciesAndMatchConstrainedFits(test)
            stream=RandStream('mt19937ar','Seed',20261216);
            t=[1 0 0;-2 1 0;1 -1 1];
            worst=0;
            for j=1:10000
                z=randn(stream,4,1)+1i*randn(stream,4,1);
                d=-diff(z);
                phi=pi*(rand(stream)-0.5);
                k=4*rand(stream)-2;
                g=cos(phi);ell=sin(phi);
                omega=k*g;xi=k*ell;
                u=d(1)-1i*omega*d(2);
                v=d(2)-3i*xi*d(3);
                readout=[z(1)+2*d(1)-d(2)+1i*omega*(d(1)-d(2))+1i*xi*(3*d(3)-d(2)); ...
                    3*u-2*v-1i*omega*z(3);u-v-1i*xi*z(3)];
                fix=randn(stream)+1i*randn(stream);
                rad=2*rand(stream);
                % Solve in (rho,P), project rho onto the fix, refit P.
                h=t*[1 0;0 g;0 ell];
                y=t*readout;
                fit=h\y;
                delta=fit(1)-fix;
                rho=fix+delta*min(1,rad/max(abs(delta),realmin));
                p=h(:,2)\(y-h(:,1)*rho);
                radius=norm(y-h*[rho;p]);
                interval=covariantHighGain.radarTurns(z,phi,[-2;2],radius,fix,rad);
                worst=max([worst,interval(1)-k,k-interval(2)]);
                if mod(j,100)==0
                    small=covariantHighGain.radarTurns(z,phi,[k;k],0.99*radius,fix,rad);
                    test.verifyGreaterThan(small(1),small(2));
                end
            end
            test.verifyEqual(worst,0);
        end

        function radarTightensTheCorrelatedForecastAndKeepsTheTruth(test)
            cell=struct('pair',[0;0],'width',[0;0],'center',[0;0], ...
                'shape',100*eye(2),'extra',[0;0],'physical',[0;0], ...
                'gram',[1 2;2 5],'resolved',true);
            model=struct('origin',0,'fix',0.2i,'fixRadius',0.1,'bandwidth',1, ...
                'speed',10,'acceleration',0,'rest',false,'unresolved',false, ...
                'tailSpeed',0,'cells',cell);
            time=[0 1 2];
            nominal=0.2i*(1+2*time);
            r=jordanMomentConsistency.forecastRadius(model,time,nominal);
            test.verifyEqual(r,0.1*(1+2*time)+time,AbsTol=1e-10);
            rho=0.3i;
            w=2*rho+1i*sqrt(1-abs(rho)^2);
            test.verifyGreaterThanOrEqual(r,abs(rho+time*w-nominal));
            model.cells.gram=zeros(2);
            model.fix=0;
            r=jordanMomentConsistency.forecastRadius(model,time,zeros(size(time)));
            test.verifyLessThan(max(r),1e-10);
        end

        function forecastFreezesAtTheBrakingStop(test)
            z=[1+2i;3;4i];
            atStop=covariantHighGain.weightedSection(z,-pi/4,0.4,10,1);
            later=covariantHighGain.weightedSection(z,-pi/4,0.4,10,20);
            test.verifyEqual([later.futureCenter,later.futureRadius], ...
                [atStop.futureCenter,atStop.futureRadius],AbsTol=1e-13);
        end

        function weightedDisksMatchDirectLeastSquares(test)
            stream=RandStream('mt19937ar','Seed',20261215);
            t=[1 0 0;-2 1 0;1 -1 1];
            worst=zeros(1,5);
            for j=1:10000
                phi=pi*(rand(stream)-0.5);
                g=cos(phi);
                ell=sin(phi);
                k=4*rand(stream)-2;
                z=randn(stream,3,1)+1i*randn(stream,3,1);
                time=4*rand(stream);
                radius=norm(t*z)+0.1;
                disk=covariantHighGain.weightedSection(z,phi,k,radius,time);

                % Independent QR projection of T3*(Z-X) in (rho,W).
                h=t*[1 0;-1i*k*g g;-1i*k*ell ell];
                [q,r]=qr(h,0);
                center=r\(q'*(t*z));
                remaining=radius^2-norm(t*z-h*center)^2;
                if ell<0
                    time=min(time,-g/ell);
                end
                travel=g*time+ell*time^2/2;
                map=[1,travel];
                if k~=0
                    map(2)=expm1(1i*k*travel)/(1i*k);
                end
                motion=randn(stream)+1i*randn(stream);
                position=randn(stream)+1i*randn(stream);
                direct=norm(t*z-h*[position;motion])^2;
                offset=motion-disk.motionCenter;
                conditional=disk.positionCenter+disk.positionSlope*offset;
                split=radius^2-disk.budget+disk.budget*(abs(offset)/disk.motionRadius)^2 ...
                    +disk.positionWeight*abs(position-conditional)^2;
                errors=[abs(direct-split)/(1+direct),abs(disk.motionCenter-center(2)), ...
                    abs(disk.motionRadius-sqrt(remaining)*norm([0 1]/r)), ...
                    abs(disk.futureCenter-map*center), ...
                    abs(disk.futureRadius-sqrt(remaining)*norm(map/r))];
                worst=max(worst,errors,'includemissing');
            end
            test.log(1,sprintf('Maximum errors (identity, motion, future): %s',mat2str(worst,4)));
            test.verifyLessThan(max(worst),1e-10);
        end
    end
end
