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
