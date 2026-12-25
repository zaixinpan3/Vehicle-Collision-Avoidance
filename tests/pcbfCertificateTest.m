classdef pcbfCertificateTest < matlab.unittest.TestCase
    % Directional forecasts, the inherited certificate and terminal entry.
    properties
        data
        parameters
    end

    methods (TestClassSetup)
        function buildFrame(testCase)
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
            testCase.parameters = innovationTubeConfig();
            testCase.data = verifyInnovationTube();
        end
    end

    methods (Test)
        function directSupportImprovesTheShapeProjection(testCase)
            c = testCase.parameters;
            o = testCase.data.observer;
            angle = (0:9999)'*(2*pi/10000);
            normals = [cos(angle),sin(angle)];
            for stage = testCase.data.stages
                f = stage.A+stage.G*stage.K;
                for d = 1:2
                    rows = zeros(numel(angle),6);
                    rows(:,2*d-1:2*d) = normals;
                    p = o.P(d,d);
                    residual = stage.support(-rows);
                    testCase.verifyEqual(residual,stage.support(rows),'AbsTol',1e-12);
                    testCase.verifyLessThanOrEqual(max(residual-vecnorm(rows*stage.E,2,2)),1e-12);
                    square = sum((rows*f*chol(stage.shape,'lower')).^2,2)/c.contraction ...
                        +residual.^2/c.supply+(sum((rows*o.correction).^2,2)+p)/c.gamma;
                    coefficient = stage.coefficient(rows,p);
                    outer = sqrt(sum((rows*stage.next).*rows,2)+p/c.gamma);
                    testCase.verifyEqual(coefficient,sqrt(square),'AbsTol',1e-12);
                    testCase.verifyLessThanOrEqual(max(coefficient-outer),1e-12);
                    testCase.verifyGreaterThan(max(outer-coefficient),1e-6);
                end
            end
        end

        function forecastCoversTheNextObserverBound(testCase)
            c = testCase.parameters;
            o = testCase.data.observer;
            % At zero measured yaw use two orthonormal functions per
            % axis in the discounted integral. u is time to the next node.
            basis = @(u) exp(c.alpha*u/2)/sqrt(c.h)*expm(diag(ones(2,1),1)*u) ...
                *o.K*[1,sqrt(3)*(2*u/c.h-1)];
            response = kron(integral(basis,0,c.h,'ArrayValued',true),eye(2));
            stream = RandStream('mt19937ar','Seed',42);
            count = 500;
            budget = o.decay*c.level+o.source;
            energy = linspace(0,budget,count)';
            signals = randn(stream,count,4);
            signals = signals./vecnorm(signals,2,2).*sqrt(energy);
            correction = signals*response'*o.projection';
            levelNext = budget-energy;
            x = randn(stream,count,6);
            radius = sqrt(c.contraction*(sum(x.^2,2)+c.gamma*c.level) ...
                +c.supply+c.gamma*o.source);
            angle = 2*pi*rand(stream,count,1);
            for stage = testCase.data.stages
                error = x*chol(stage.shape);
                centerLoss = error*(stage.A+stage.G*stage.K)'-correction;
                for d = 1:2
                    rows = zeros(count,6);
                    rows(:,2*d-1:2*d) = [cos(angle),sin(angle)];
                    loss = sum(rows.*centerLoss,2)+stage.support(rows) ...
                        +sqrt(o.P(d,d)*levelNext);
                    forecast = stage.coefficient(rows,o.P(d,d)).*radius;
                    testCase.verifyLessThanOrEqual(max(loss-forecast),1e-12);
                end
            end
        end

        function observedRowsHonorBothSensingSigns(testCase)
            t = testCase.data.checks;
            testCase.verifyGreaterThan(min(t.positionReserveM),0);
            testCase.verifyGreaterThan(min(t.speedReserveMps),0);
            testCase.verifyLessThanOrEqual(t.slackM(t.stage==2),t.slackM(t.stage==1)/2+1e-7);
        end

        function selectedFrameControlsTheNextCertificate(testCase)
            % Columns are shortfalls in m for competing feasible policies.
            % The first column has a positive inherited optimum. A fresh
            % zero-slack plan can make the controller value jump to zero.
            for n = [1,2,5,20]
                weights = (n:-1:1)'/n;
                costs = [0.2*ones(n,1),0.1*weights,-0.01*ones(n,1)];
                slack = @(rows) max([zeros(1,size(rows,2));rows./weights],[],1);
                certificate = slack(costs(:,1));
                for available = {1,[1,2],[1,2,3]}
                    plans = costs(:,available{1});
                    [value,index] = min(slack(plans));
                    suffix = [plans(2:end,index);0];
                    if n>1
                        suffix(1) = suffix(1)-0.002;
                    end
                    nextCertificate = slack(suffix);
                    testCase.verifyLessThanOrEqual(value,certificate);
                    testCase.verifyLessThanOrEqual(nextCertificate,(1-1/n)*value+1e-14);
                    if value==0 || n==1
                        testCase.verifyEqual(nextCertificate,0);
                    end
                end
                testCase.verifyGreaterThan(certificate,0);
                testCase.verifyEqual(min(slack(costs)),0);
            end
        end

        function terminalEntriesRequireDifferentTargetProjections(testCase)
            entry = verifyTerminalEntry();
            t = entry.conditions;
            testCase.verifyGreaterThan(entry.decayPerS,entry.loadRatePerS);
            testCase.verifyGreaterThan(entry.yawReserveRad,0);
            testCase.verifyGreaterThan(min(t.reserveM),0);
            testCase.verifyEqual(t.approachM(t.normal==1),0);
            testCase.verifyGreaterThan(t.minimumProjectionMps(t.normal==1),entry.energyMps);
            % A stationary target satisfies the target test only behind.
            testCase.verifyEqual(0>=t.minimumProjectionMps,t.normal==-1);
        end
    end
end
