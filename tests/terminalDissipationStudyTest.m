classdef terminalDissipationStudyTest < matlab.unittest.TestCase
    methods (TestClassSetup)
        function addStudyFolder(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'scripts')));
        end
    end
    methods (Test)
        function largerLateralRegionLosesPacificaLongitudinalMargin(testCase)
            data = runTerminalDissipationStudy(15,[.1 1],1);
            rows = data(data.vehicle=="Pacifica",:);
            testCase.verifyEqual(rows.rateDiagnosis,["passes";"insufficientLongitudinalDecayMargin"]);
            testCase.verifyGreaterThan(rows.lambda(2),0);
            testCase.verifyLessThan(2*rows.lambda(2),rows.ell(2));
        end
        function geometryCanFailAfterRatePasses(testCase)
            data = runTerminalDissipationStudy(15,[.1 .5],1);
            rows = data(data.vehicle=="controller",:);
            testCase.verifyTrue(all(rows.coneRateFeasible));
            testCase.verifyEqual(rows.parallelHandoffDiagnosis,["passes";"terminalSeparation"]);
            testCase.verifyGreaterThan(rows.targetPositionMarginMeters(1),0);
            testCase.verifyLessThan(rows.targetPositionMarginMeters(2),0);
        end
        function weightedConeAdmitsSmallLateralMotionAboveTheEnergyCeiling(testCase)
            data = runTerminalDissipationStudy(24,[.1 1],1);
            rows = data(data.vehicle=="controller",:);
            testCase.verifyLessThan(rows.lambdaAtSpeed,zeros(2,1));
            testCase.verifyEqual(rows.weightedParallelHandoff,[true;false]);
            testCase.verifyFalse(any(rows.withinSpeedDomain));
        end
        function exceedingTheEnergyCeilingPrecludesPositiveEnergyDecay(testCase)
            data = runTerminalDissipationStudy(22,.1,1);
            testCase.verifyTrue(all(data.speedBound>data.linearSpeedCeiling));
            testCase.verifyTrue(all(data.lambdaAtSpeed<0));
        end
    end
end
