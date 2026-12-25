classdef conditionalPcbfTest < matlab.unittest.TestCase
    % Geometric slack, conditioning in a retained frame and coast distance.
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
        function weightsPreserveTheZeroSetAndRate(testCase)
            stream = RandStream('mt19937ar','Seed',61);
            for n = [1,2,3,10,40]
                [w,q] = pcbfSlackWeights(n);
                linear = 1-(0:n-1)'/n;
                testCase.verifyEqual(w(1),1);
                testCase.verifyEqual(w(2:end),q*w(1:end-1),'AbsTol',1e-15);
                testCase.verifyGreaterThanOrEqual(min(w-linear),-1e-14);
                % Include zero slack, signed shortfalls and a late violation.
                c = [zeros(n,1),-ones(n,1),randn(stream,n,500),double((1:n)'==n)];
                value = max(max(c,0)./w,[],1);
                old = max(max(c,0)./linear,[],1);
                shifted = [c(2:end,:);zeros(1,size(c,2))];
                next = max(max(shifted,0)./w,[],1);
                testCase.verifyEqual(value==0,old==0);
                testCase.verifyLessThanOrEqual(max(value-old),1e-12);
                testCase.verifyLessThanOrEqual(max(next-q*value),1e-12);
                if n>=3
                    testCase.verifyLessThan(value(end),old(end));
                end
            end
        end

        function physicalDecayRateIsIndependentOfHorizon(testCase)
            ratePerS = 1.5;
            stepS = 0.05;
            q = exp(-ratePerS*stepS);
            short = pcbfSlackWeights(7,q);
            long = pcbfSlackWeights(25,q);
            testCase.verifyEqual(long(1:7),short);
            testCase.verifyEqual(long,exp(-ratePerS*stepS*(0:24)'),'AbsTol',1e-14);
            testCase.verifyEqual(pcbfSlackWeights(1),1);
            testCase.verifyError(@() pcbfSlackWeights(2,0),'pcbfSlackWeights:zeroWeight');
        end

        function predictedCentersAndBothChangesOfBound(testCase)
            report = verifyInnovationTube();
            o = report.observer;
            c = innovationTubeConfig();
            plan = report.first;
            step = report.stages(1);
            f = step.A+step.G*step.K;
            testCase.verifyEqual(plan.firstCenter,plan.z(:,2)-f*plan.z(:,1),'AbsTol',1e-8);
            variance = repelem(diag(o.P(1:2,1:2)),2);
            innovation = diag(o.projection*o.gram*o.projection');
            budget = o.decay*c.level+o.source;
            expected = step.support(eye(4,6))+sqrt(budget*(innovation(1:4)+variance));
            testCase.verifyEqual(plan.firstLoss,expected,'AbsTol',1e-12);
            t = report.checks;
            testCase.verifyGreaterThan(min(t.positionGainM),0);
            testCase.verifyGreaterThan(min(t.speedGainMps),0);
            testCase.verifyGreaterThan(min(t.positionReserveM),0);
            testCase.verifyGreaterThan(min(t.speedReserveMps),0);
            testCase.verifyLessThanOrEqual(t.slackM(t.stage==2),plan.slackM/2+1e-7);
        end

        function integratedApproachAndTail(testCase)
            energyMps = 7;
            chi = 0.8;
            decayPerS = 0.2;
            for floorMps = [0,1,3,5.59999,chi*energyMps,9]
                bound = @(e) coastApproachBound(e,chi,floorMps,decayPerS);
                speed = @(s) energyMps*exp(-decayPerS*s);
                closing = @(s) max(0,chi*speed(s)-floorMps);
                stopS = Inf;
                if floorMps>0
                    stopS = max(0,log(chi*energyMps/floorMps)/decayPerS);
                end
                total = integral(closing,0,stopS,'AbsTol',1e-13,'RelTol',1e-12);
                testCase.verifyEqual(bound(energyMps),total,'AbsTol',1e-11);
                for s = [0.1,2,15]
                    spent = integral(closing,0,min(s,stopS));
                    testCase.verifyEqual(spent+bound(speed(s)),total,'AbsTol',1e-10);
                    testCase.verifyLessThanOrEqual(spent+bound(0.9*speed(s)),total+1e-10);
                end
            end
        end

        function passiveLoadNeedsAProjectionGuarantee(testCase)
            testCase.verifyEqual(coastApproachBound(5,1,0,0),Inf);
            testCase.verifyEqual(coastApproachBound(5,1,4,0),Inf);
            testCase.verifyEqual(coastApproachBound(5,1,5,0),0);
            testCase.verifyEqual(coastApproachBound(5,0,0,0),0);
            testCase.verifyEqual(coastApproachBound(0,1,0,0),0);
        end

        function stationaryLeadWithPositiveRoadLoad(testCase)
            cfg = collisionAvoidanceControllerConfig();
            entry = verifyTerminalEntry();
            slow = entry.stationary;
            testCase.verifyGreaterThan(slow.minimumRatePerS,0);
            testCase.verifyGreaterThan(slow.reserveM,0);
            testCase.verifyEqual(slow.approachM,slow.energyMps/slow.minimumRatePerS);
            % Exercise the paper's continuous tire equations at positive speed.
            v = cfg.vehicle;
            dc = sqrt(v.Iz/v.m);
            for vx = logspace(-4,log10(slow.speedBoundMps),16)
                loadMps2 = nonlinearBicycleModel.roadLoad(vx,cfg)/v.m;
                testCase.verifyGreaterThanOrEqual(loadMps2/vx,slow.minimumRatePerS);
                testCase.verifyLessThanOrEqual(loadMps2/vx,slow.loadRatePerS);
                transverse = min([0.02*vx,slow.transverseBoundMps, ...
                    sqrt(max(0,slow.speedBoundMps^2-vx^2))]);
                for angle = (0:7)*pi/4
                    vy = transverse*cos(angle);
                    yawRate = transverse*sin(angle)/dc;
                    lateral = [vy+v.lf*yawRate;vy-v.lr*yawRate];
                    tire = nonlinearBicycleModel.tireForces(atan(lateral/vx),0,cfg);
                    dissipation = vx*loadMps2-tire'*lateral/v.m;
                    testCase.verifyGreaterThanOrEqual(dissipation, ...
                        slow.minimumRatePerS*(vx^2+transverse^2));
                end
            end
        end
    end
end
