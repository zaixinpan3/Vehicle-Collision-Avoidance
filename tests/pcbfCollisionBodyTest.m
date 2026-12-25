classdef pcbfCollisionBodyTest < matlab.unittest.TestCase
    % Geometry of the relative information set and the retained hold cover.
    methods (TestClassSetup)
        function setupPaths(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            for folder = ["scripts","src/config","src/controller"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,folder)));
            end
            for folder = ["YALMIP","sedumi"]
                location = fullfile(root,"solver",folder);
                if isfolder(location)
                    testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                        location,'IncludingSubfolders',true));
                end
            end
        end
    end

    methods (Test)
        function complexDiskHasAnAttainingLift(testCase)
            shape = [4,1,-1;1,3,0;-1,0,2];
            leadS = 0.8;
            row = exp(0.7i)*[1,leadS,leadS^2/2];
            level = 0.025;
            variance = real(row*shape*row');
            fraction = [0,0.3,1]';
            diskM = sqrt(level*variance)*fraction.*exp(1i*linspace(-pi,pi,129));
            lift = (shape*row'/variance)*diskM(:).';
            testCase.verifyEqual(row*lift,diskM(:).','AbsTol',1e-14);
            energy = real(sum(conj(lift).*(shape\lift),1));
            expected = level*fraction.^2.*ones(size(diskM));
            testCase.verifyEqual(energy,expected(:).','AbsTol',1e-14);
        end

        function arcThresholdDependsOnTheTrackedPoint(testCase)
            n = exp(1i*linspace(0,2*pi,257));
            [gateM,~,centerRad] = pcbfFootprintSupport(n,2,1,0,0,pi/2,0.1);
            testCase.verifyEqual(centerRad,atan2(2,1),'AbsTol',1e-14);
            testCase.verifyEqual(gateM,(sqrt(5)+0.1)*ones(size(n)),'AbsTol',1e-14);
            [halfM,~,offsetRad] = pcbfFootprintSupport(-1,2,1,0.5,0,pi/2);
            testCase.verifyEqual(offsetRad,pi-atan2(1,2.5),'AbsTol',1e-14);
            fullM = pcbfFootprintSupport(n,2,1,0.5,0,offsetRad);
            testCase.verifyEqual(fullM,hypot(2.5,1)*ones(size(n)),'AbsTol',1e-14);
            testCase.verifyLessThan(halfM,fullM(1));
            belowM = pcbfFootprintSupport(-1,2,1,0.5,0,offsetRad-0.01);
            testCase.verifyLessThan(belowM,fullM(1));
            [~,~,oneCornerRad] = pcbfFootprintSupport(n,2,1,2+1i,0,0);
            testCase.verifyEqual(oneCornerRad,pi,'AbsTol',1e-14);
        end

        function supportAgreesWithRotatedRectanglesAcrossTheCut(testCase)
            n = exp(1i*linspace(-pi,pi,83)');
            anglesRad = linspace(2.7,3.7,4097);
            u = n.*exp(-1i*anglesRad);
            offsetM = 0.4-0.2i;
            samplesM = 2*abs(real(u))+abs(imag(u))+real(conj(u)*offsetM)+0.12;
            [boundM,pointM] = pcbfFootprintSupport(n,2,1,offsetM,3.2,0.5,0.12);
            testCase.verifyEqual(real(conj(n).*pointM),boundM,'AbsTol',1e-14);
            gapM = boundM-max(samplesM,[],2);
            testCase.verifyGreaterThanOrEqual(min(gapM),-1e-14);
            testCase.verifyLessThan(max(gapM),3e-8);
        end

        function sharedBudgetAndConditioningPreserveEverySampledDirection(testCase)
            c = innovationTubeConfig(true);
            data = verifyInnovationTube(c);
            o = data.observer;
            n = exp(1i*(0:255)'*pi/128);
            a = [real(n),imag(n),zeros(numel(n),4)];
            step = data.stages(2);
            closed = @(s) s.A+s.G*s.K;
            variance = o.P(1,1)*ones(size(n));
            k1 = vecnorm(a*closed(step)*chol(step.shape,'lower'),2,2)/sqrt(c.contraction);
            k2 = step.support(a)/sqrt(c.supply);
            k3 = sqrt((o.gram(1,1)+variance)/c.gamma);
            parts = [k1,k2,k3];
            weights = parts./vecnorm(parts,2,2);
            boundM = step.coefficient(a,variance);
            testCase.verifyEqual(sum(weights.*parts,2),boundM,'AbsTol',1e-13);
            % Spend half of the first budget and retain the nominal suffix.
            e0 = -data.first.z(:,1);
            level = (o.decay*c.level+o.source)/2;
            e1 = closed(data.stages(1))*e0+o.correction(:,1)*sqrt(level);
            [row0,loss0] = innovationPathProjection(data.stages,o,c.level,a,variance);
            [row1,loss1] = innovationPathProjection(step,o,level,a,variance);
            tubeM = data.first.radius(3)*boundM;
            pathM = row0*e0+loss0;
            testCase.verifyLessThanOrEqual(max(pathM-tubeM),1e-10);
            testCase.verifyLessThanOrEqual(max(row1*e1+loss1-pathM),1e-12);
        end

        function continuousSupportMatchesTheQuadraticMinimum(testCase)
            stream = RandStream('mt19937ar','Seed',197);
            n = exp(2i*pi*rand(stream,2048,1));
            [egoM,egoPointM] = pcbfFootprintSupport(n,2,1,0.3,0.2,0.1);
            [targetM,targetPointM] = pcbfFootprintSupport(-n,2,1,-0.4,2.9,0.4);
            startM = 7+1i-0.2*n;
            endM = 7.12+1.1i-0.17*n;
            accelMps2 = 3*n+0.5i;
            h = 0.25;
            [supportM,pointM,s] = pcbfCollisionSupport(n,egoPointM-targetPointM, ...
                startM,endM,accelMps2,h);
            leftM = real(conj(n).*startM);
            rightM = real(conj(n).*endM);
            curvatureM = (h^2/2)*real(conj(n).*accelMps2);
            expectedM = arrayfun(@pcbfHoldClearance,leftM,rightM,egoM+targetM,curvatureM);
            testCase.verifyEqual(-supportM,expectedM,'AbsTol',1e-13);
            testCase.verifyEqual(real(conj(n).*pointM),supportM,'AbsTol',1e-13);
            testCase.verifyTrue(any(s==0) && any(s==1) && any(s>0 & s<1));
            % A smaller disk at each endpoint shrinks the retained body.
            smallerM = pcbfCollisionSupport(n,egoPointM-targetPointM, ...
                startM+0.07*n,endM+0.03*n,accelMps2,h);
            testCase.verifyLessThanOrEqual(max(smallerM-supportM),-0.03+1e-13);
        end

        function timeMixturesRemainInTheInterpolatedSet(testCase)
            stream = RandStream('mt19937ar','Seed',72);
            t = rand(stream,1024,2);
            u = rand(stream,1024,1);
            blend = @(p) (1-u).*p(:,1)+u.*p(:,2);
            % A shifted acceleration disk contains zero on its boundary.
            accelMps2 = 1+exp(2i*pi*rand(stream,size(t)));
            alphaS2 = @(s) (0.4^2/2)*s.*(1-s);
            mixedS = blend(t);
            mixedM = blend(3+2i*t-alphaS2(t).*accelMps2);
            effectiveMps2 = (3+2i*mixedS-mixedM)./alphaS2(mixedS);
            testCase.verifyLessThanOrEqual(max(abs(effectiveMps2-1)),1+1e-11);
        end

        function nearestPointGivesTheOptimalCommonNormal(testCase)
            % A fixed pose with unknown target heading and a position disk.
            pM = 6+4i;
            offsetM = 0.5;
            deltaM = pM-offsetM-(2+1i);
            best = deltaM/abs(deltaM);
            n = [best,exp(1i*linspace(-pi,pi,513))];
            [~,egoM] = pcbfFootprintSupport(n,2,1,offsetM,0,0);
            [~,targetM] = pcbfFootprintSupport(-n,2,1,0,0,pi,0.2);
            [supportM,xM] = pcbfCollisionSupport(n,egoM-targetM,pM,pM,0,0.1);
            distanceM = abs(deltaM)-sqrt(5)-0.2;
            testCase.verifyEqual(max(-supportM),distanceM,'AbsTol',1e-13);
            testCase.verifyEqual(xM(1),-best*distanceM,'AbsTol',1e-13);
            testCase.verifyEqual(pcbfCollisionSupport(1,2,3,1,0,0.1),1);
        end

        function invalidSupportDataAreRejected(testCase)
            testCase.verifyError(@() pcbfCollisionSupport(1,0,0,0,-1,0.1), ...
                'pcbfCollisionSupport:Acceleration');
            testCase.verifyError(@() pcbfCollisionSupport([1,1],[1;1],0,0,0,0.1), ...
                'pcbfCollisionSupport:Size');
        end
    end
end
