classdef innovationTubeTest < matlab.unittest.TestCase
    % Joint observation and feedback checks in the fixed prediction frame.
    properties
        data
        parameters
    end

    methods (TestClassSetup)
        function solveAndReplay(testCase)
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
        function gramianMatchesQuadrature(testCase)
            c = testCase.parameters;
            o = testCase.data.observer;
            phi = @(u) [1,u,u^2/2;0,1,u;0,0,1];
            kernel = @(u) exp(c.alpha*u)*(phi(u)*o.K)*(phi(u)*o.K)';
            gram = integral(kernel,0,c.h,'ArrayValued',true);
            testCase.verifyEqual(o.gram,kron(gram,eye(2)),'AbsTol',1e-11);
            testCase.verifyGreaterThan(o.minimumEigenvalue,0);
        end

        function commonEnergySupportIsAttainable(testCase)
            o = testCase.data.observer;
            c = testCase.parameters;
            row = [1,-0.1,0.02,0.3,-0.2,0.1];
            shape = kron(o.P,eye(2));
            g = row*o.gram*row';
            p = row*shape*row';
            budget = o.decay*c.level+o.source;
            gain = sqrt(budget/(g+p));
            response = gain*o.gram*row';
            error = gain*shape*row';
            % A weighted kernel proportional to the projected response
            % attains this energy. The rest is used by the error ellipsoid.
            testCase.verifyEqual(gain^2*g+error'*(shape\error),budget,'AbsTol',1e-13);
            testCase.verifyEqual(row*(response+error),sqrt(budget*(g+p)),'AbsTol',1e-12);
            testCase.verifyLessThan(sqrt(g+p),sqrt(g)+sqrt(p));
        end

        function gainsCertifyTheVehicleSupply(testCase)
            c = testCase.parameters;
            o = testCase.data.observer;
            testCase.verifyGreaterThan(testCase.data.minimumEigenvalue,0);
            for stage = testCase.data.stages
                map = [stage.A+stage.G*stage.K,o.correction,stage.E];
                upper = blkdiag(c.contraction*(stage.shape\eye(6)), ...
                    c.gamma*eye(6),c.supply*eye(6));
                slack = upper-map'*(stage.next\map);
                testCase.verifyGreaterThan(min(eig((slack+slack')/2)),0);
                testCase.verifyGreaterThan(norm(stage.K,'fro'),0);
                testCase.verifyGreaterThan(norm(stage.past,'fro'),0);
            end
        end

        function innovationCancelsDuringNonlinearTracking(testCase)
            t = testCase.data.checks;
            testCase.verifyGreaterThan(min(t.innovation),0);
            testCase.verifyGreaterThan(min(t.correction),0);
            testCase.verifyLessThan(max(t.identityError),1e-8);
            testCase.verifyGreaterThan(min(t.observerReserve),0);
            testCase.verifyGreaterThan(min(t.trackingReserve),0);
            testCase.verifyGreaterThan(min(t.jointReserve),0);
            testCase.verifyGreaterThan(min(t.tubeReserve),0);
        end

        function reoptimizationAcceptsTheShiftedCenter(testCase)
            c = testCase.parameters;
            t = testCase.data.checks;
            fresh = t(t.stage==1,:);
            carried = t(t.stage==2,:);
            testCase.verifyEqual(carried.noiseSign,[-1;1]);
            testCase.verifyGreaterThan(min(carried.shiftReserve),0);
            testCase.verifyEqual(carried.shiftReserve,fresh.tubeReserve,'AbsTol',1e-12);
            testCase.verifyGreaterThan(min(fresh.slackM),0);
            testCase.verifyLessThan(max(fresh.slackM),c.margin);
            testCase.verifyLessThanOrEqual(carried.slackM,fresh.slackM/2+1e-7);
            testCase.verifyGreaterThanOrEqual(t.minimumSampledGapM,c.margin-t.slackM-1e-8);
            testCase.verifyGreaterThan(testCase.data.first.lastProjectionM, ...
                c.terminalSupportM+c.margin);
            testCase.verifyLessThan(testCase.data.domain.energyMps,c.targetMps);
        end
    end
end
