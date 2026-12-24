classdef fixedHorizonPcbfTest < matlab.unittest.TestCase
    % Independent calculations for the manuscript, not a controller run.

    methods (Test)
        function nonnestedForecastsAndPolicyShift(testCase)
            % Two intervals for the same target position offset in metres.
            offsetsM = [0, 0.40; -0.15, 0.05];
            gapsM = [4.10; 4.20; 4.40];
            valuesM = arrayfun(@(g) comparePlans(g, offsetsM), ...
                gapsM, 'UniformOutput', false);

            % Initial, latest only, retained forecasts, shifted choice, terminal.
            expectedM = [0.50, 0.80, 0.50, 0.25, 0; ...
                         0.30, 0.60, 0.30, 0.15, 0; ...
                         0,    0.20, 0,    0,    0];
            testCase.verifyEqual(vertcat(valuesM{:}), expectedM, 'AbsTol', 1e-9);
        end

        function hardTerminalEntryCannotBeRelaxed(testCase)
            % The final gap cannot reach 0.10 m even with full braking.
            valueM = solveTwoHolds(4.09, 4);
            testCase.verifyEqual(valueM, Inf);
        end

        function oneHoldLeavesOnlyTerminalFeedback(testCase)
            testCase.verifyEqual(storedValue(0.4), 0.4);
            testCase.verifyEqual(storedValue(shiftRows(0.4)), 0);
        end

        function decreaseForArbitraryShortfalls(testCase)
            % All length-four certificates on this signed grid in metres.
            gridM = [-1, -0.1, 0, 0.1, 0.3, 1];
            [a,b,c,d] = ndgrid(gridM);
            rowsM = [a(:), b(:), c(:), d(:)];
            oldM = storedValue(rowsM);
            nextM = storedValue(shiftRows(rowsM));

            testCase.verifyLessThanOrEqual(max(nextM - 0.75*oldM), 1e-12);
            testCase.verifyEqual(nextM(oldM == 0), zeros(nnz(oldM == 0),1));
        end

        function boundaryOfNewPolicyFeasibility(testCase)
            % The new policy requires x <= 0. The stored policy costs 1 m.
            xM = [-0.5; -1e-5; 0; 1e-5; 0.5];
            cheaperNewM = arrayfun(@(x) boundaryValue(x,0),xM);
            cheaperStoredM = arrayfun(@(x) boundaryValue(x,2),xM);
            tiedM = arrayfun(@(x) boundaryValue(x,1),xM);
            testCase.verifyEqual(cheaperNewM,double(xM>0),'AbsTol',1e-9);
            testCase.verifyEqual(cheaperStoredM,ones(size(xM)),'AbsTol',1e-9);
            testCase.verifyEqual(tiedM,ones(size(xM)),'AbsTol',1e-9);
        end
    end
end

function valuesM = comparePlans(gapM, offsetsM)
    [initialM, rowsM, firstAccelMps2] = solveTwoHolds(gapM + offsetsM(1,1), 4);
    nextGapM = gapM - 4 - firstAccelMps2/2;
    closingMps = 4 + firstAccelMps2;
    latestM = solveTwoHolds(nextGapM + offsetsM(2,1), closingMps);
    retainedM = solveTwoHolds(nextGapM + max(offsetsM(:,1)), closingMps);
    savedM = shiftRows(rowsM);
    assert(storedValue(savedM) <= retainedM + 1e-9);
    valuesM = [initialM, latestM, retainedM, min(retainedM,storedValue(savedM)), ...
        storedValue(shiftRows(savedM))];
end

function [valueM, rowsM, firstAccelMps2] = solveTwoHolds(gapM, closingMps)
    % Decisions are two accelerations in m/s^2 and a nonnegative slack in m.
    stepS = 1;
    marginM = 0.10;
    allowanceM = 2*stepS^2/8;
    coastM = gapM - (0:2)'*stepS*closingMps;
    lossS2 = stepS^2*[0,0; 0.5,0; 1.5,0.5];
    nodes = [1,2,2,3];
    weights = [1;1;0.5;0.5];
    stage = [lossS2(nodes,:), -weights];
    terminal = [lossS2(3,:), 0; stepS, stepS, 0];
    rhs = [coastM(nodes)-marginM-allowanceM; coastM(3)-marginM; -closingMps];
    options = optimoptions('linprog', 'Display', 'none');
    [x,valueM,flag] = linprog([0;0;1], [stage;terminal], rhs, [], [], ...
        [-2;-2;0], [0;0;Inf], options);
    if flag == -2
        valueM = Inf;
        rowsM = [];
        firstAccelMps2 = [];
        return
    end
    assert(flag == 1);
    firstAccelMps2 = x(1);
    lowerM = coastM - lossS2*x(1:2);
    rowsM = marginM + allowanceM - min(lowerM(1:2),lowerM(2:3)).';
end

function nextM = shiftRows(rowsM)
    nextM = [rowsM(:,2:end), zeros(size(rowsM,1),1)];
end

function valueM = storedValue(rowsM)
    n = size(rowsM,2);
    valueM = max(max(rowsM,0)./(1-(0:n-1)/n),[],2);
end

function valueM = boundaryValue(xM,newShortfallM)
    % One stage, fixed shortfall in metres and a separate hard feasibility row.
    options = optimoptions('linprog','Display','none');
    [~,costM,flag] = linprog(1,[0;-1],[-xM;-newShortfallM],[],[],0,[],options);
    if flag == -2
        valueM = 1;
    else
        assert(flag == 1);
        valueM = min(1,costM);
    end
end
