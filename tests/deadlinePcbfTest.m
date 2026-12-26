classdef deadlinePcbfTest < matlab.unittest.TestCase
    % A single shrinking prediction, its optimal value and its terminal test.
    properties
        settings
        replay
    end

    methods (TestClassSetup)
        function simulateFourHolds(testCase)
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
            % Split each command region in two and keep the same total time.
            c = innovationTubeConfig(true);
            c.h = c.h/2;
            c.plant.controller.sampleTime = c.h;
            c.contraction = sqrt(c.contraction);
            c.slackFactor = 0.75;
            c.commandMin = repelem(c.commandMin,1,2);
            c.commandMax = repelem(c.commandMax,1,2);
            c.ratioCenter = repelem(c.ratioCenter,2);
            testCase.settings = c;
            testCase.replay = verifyInnovationTube(c);
        end
    end

    methods (Test)
        function sameHandoffForBothNoiseHistories(testCase)
            c = testCase.settings;
            r = testCase.replay;
            t = r.checks;
            testCase.verifyEqual(t.remainingHolds,repmat((4:-1:1)',2,1));
            testCase.verifyEqual(t.stage+t.remainingHolds,5*ones(8,1));
            testCase.verifyEqual(r.handoff.timeS,4*c.h*ones(2,1),'AbsTol',1e-12);
            testCase.verifyGreaterThan(min(r.handoff.reserveM),0);
            testCase.verifyLessThan(max(r.handoff.energyMps),c.targetProjectionMps);
            testCase.verifyError(@() solvePcbfSuffix(c,r.observer,r.stages,5, ...
                zeros(6,1),0,zeros(2,1)),'pcbf:inactive');
        end

        function optimumContractsOnEverySuffix(testCase)
            c = testCase.settings;
            r = testCase.replay;
            t = r.checks;
            next = find(t.stage>1);
            testCase.verifyGreaterThan(r.first.slackM,0);
            testCase.verifyLessThan(r.first.slackM,c.margin);
            testCase.verifyGreaterThan(min(t.shiftReserve(next)),0);
            testCase.verifyGreaterThan(min(t.shiftPositionGainM(next)),0);
            testCase.verifyGreaterThan(min(t.shiftSpeedGainMps(next)),0);
            testCase.verifyLessThanOrEqual(t.slackM(next),t.tailBoundM(next)+1e-7);
            testCase.verifyLessThanOrEqual(t.tailBoundM(next), ...
                c.slackFactor*t.slackM(next-1)+1e-7);
            boundM = c.margin-c.slackFactor.^(t.stage-1)*r.first.slackM;
            testCase.verifyGreaterThanOrEqual(t.minimumSampledGapM,boundM-1e-7);
        end

        function oneHoldEndsAtTheTerminalSet(testCase)
            c = innovationTubeConfig(true);
            c.commandMin = c.commandMin(:,2);
            c.commandMax = c.commandMax(:,2);
            c.ratioCenter = c.ratioCenter(2);
            c.previous = [0.08;-0.65];
            r = verifyInnovationTube(c);
            testCase.verifyEqual(r.first.weights,1);
            testCase.verifyEqual(r.checks.remainingHolds,[1;1]);
            testCase.verifyEqual(r.handoff.timeS,c.h*ones(2,1),'AbsTol',1e-12);
            testCase.verifyLessThanOrEqual(abs(r.first.command),c.commandStep+1e-8);
            testCase.verifyGreaterThan(min(r.handoff.reserveM),0);
        end

        function impossibleTerminalRowCannotUseSlack(testCase)
            c = testCase.settings;
            r = testCase.replay;
            c.terminalSupportM = c.rangeLimitM+1;
            testCase.verifyError(@() solvePcbfSuffix(c,r.observer,r.stages,1, ...
                zeros(6,1),c.level,c.previous),'jointTube:predict');
        end

        function budgetIsConvexInRootLevel(testCase)
            weights = [1;0;0.1;1;0.35;2];
            budget = @(root) innovationPathBudget(weights,0.8,0.1,root^2);
            root = linspace(0,4,161);
            b = arrayfun(budget,root);
            testCase.verifyGreaterThanOrEqual(min(diff(b)),-1e-13);
            testCase.verifyGreaterThanOrEqual(min(diff(b,2)),-1e-12);
            testCase.verifyGreaterThan(max(diff(b,2)),1e-6);
        end

        function valueIsConvexInLiveData(testCase)
            % Evaluate the conic parameter domain with identical admission data.
            c = testCase.settings;
            r = testCase.replay;
            readout = @(t) [0.005*(1-2*t);zeros(5,1)];
            rootLevel = @(t) sqrt(c.level)*(0.75+0.25*t);
            previous = @(t) c.previous+[0;0.02*t];
            solve = @(t) solvePcbfSuffix(c,r.observer,r.stages,1, ...
                readout(t),rootLevel(t)^2,previous(t));
            left = solve(0);
            right = solve(1);
            middle = solve(0.5);
            testCase.verifyLessThanOrEqual(middle.slackM,(left.slackM+right.slackM)/2+1e-7);
            testCase.verifyGreaterThan(abs(left.slackM-right.slackM),1e-3);
        end
    end
end
