classdef directionalCertificateTest < matlab.unittest.TestCase
    % Algebraic checks of the finite-horizon and terminal support bounds.
    methods (TestClassSetup)
        function loadFeedback(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture( ...
                fullfile(root,'src','controller')));
        end
    end

    methods (Test)
        function backwardSupportsMatchForwardImages(testCase)
            original = rng(1234,'twister');
            testCase.addTeardown(@rng,original);
            rows = [eye(6);-eye(6);randn(100,6)];
            bounds = compareSupports(rows,randn(size(rows,1),2),5);
            testCase.verifyEqual(bounds.product,bounds.forward,'AbsTol',1e-11);
            testCase.verifyEqual(bounds.shared,bounds.joint,'AbsTol',1e-11);
            testCase.verifyLessThanOrEqual(bounds.shared,bounds.separate+1e-11);
            testCase.verifyGreaterThan(max(bounds.separate-bounds.shared,[],'all'),1e-4);
        end

        function fullSupportDominatesLastTransition(testCase)
            original = rng(1235,'twister');
            testCase.addTeardown(@rng,original);
            rows = randn(100,6);
            bounds = compareSupports(rows,zeros(100,2),6);
            testCase.verifyEqual(bounds.product(:,1),bounds.last(:,1),'AbsTol',1e-11);
            testCase.verifyLessThanOrEqual(bounds.product,bounds.last+1e-11);
            testCase.verifyLessThanOrEqual(bounds.last,bounds.ellipsoid+1e-11);
            testCase.verifyGreaterThan(max(bounds.last-bounds.product,[],'all'),1e-4);
        end

        function projectedSpeedCoversBothYawSigns(testCase)
            [chi,weight,side,vyMps] = ndgrid([0,0.2,0.8,1],linspace(0,1,51), ...
                [-1,1],[-4,-0.01,0,0.01,4]);
            longitudinal = -1+(1+chi).*weight;
            lateral = side.*sqrt(max(0,1-longitudinal.^2));
            vxMps = 8;
            energyMps = hypot(vxMps,vyMps);
            projectedMps = longitudinal*vxMps+lateral.*vyMps;
            boundMps = chi.*energyMps+sqrt(1-chi.^2).*abs(vyMps);
            testCase.verifyLessThanOrEqual(projectedMps,boundMps+1e-12);
            testCase.verifyLessThanOrEqual(projectedMps,energyMps+1e-12);
        end

        function approachCoefficientIsAttainableInTheLimit(testCase)
            chi = linspace(0,1,101);
            speedMps = 10;
            vyMps = 1e-6;
            vxMps = sqrt(speedMps^2-vyMps^2);
            projectedMps = chi*vxMps+sqrt(1-chi.^2)*vyMps;
            ratio = (projectedMps-chi*speedMps)/vyMps;
            testCase.verifyEqual(ratio,sqrt(1-chi.^2),'AbsTol',1e-7);
        end
    end
end

function bounds = compareSupports(rows,velocityRows,count)
    % Normalized coordinates. Each stage has a box and a velocity disk.
    metric = eye(6);
    stages = cell(1,count);
    for i = count:-1:1
        a = eye(6)+randn(6)/5;
        g = randn(6,2);
        g(:,1:mod(i,3)) = 0;
        [gain,p] = predictiveSafetyGeometry.incrementalFeedback(a,g,metric,eye(6),eye(2));
        h = eye(2)+g'*metric*g;
        stages{i} = struct('a',a,'f',a+g*gain,'readout',g*gain, ...
            'residual',diag(rand(6,1)/10),'velocity',randn(6,2)/10, ...
            'nextRoot',chol(metric),'root',chol(p), ...
            'rate',sqrt(max(eig(p-eye(6),p))), ...
            'beta',sum(vecnorm(chol(h)*gain)));
        metric = p;
    end

    % Lift every free box generator and every disk map independently.
    for i = 1:count
        s = stages{i};
        root = s.nextRoot;
        omega = sum(vecnorm(root*s.residual))+norm(root*s.velocity,2);
        if i == 1
            % Initial readout equals minus the state error on the yaw-rate axis.
            initial = s.f(:,6)-s.readout(:,6);
            box = [initial,s.residual];
            disks = s.velocity;
            radius = norm(root*initial)+omega;
            last = abs(rows*initial);
        else
            box = [s.f*box,s.readout,s.residual];
            disks = [s.f*disks,s.velocity];
            last = radius*vecnorm(rows*s.f/s.root,2,2)+sum(abs(rows*s.readout),2);
            radius = hypot(s.rate*radius,s.beta)+omega;
        end
        projected = rows*disks;
        forwardBox = sum(abs(rows*box),2);
        bounds.forward(:,i) = forwardBox+sum(hypot(projected(:,1:2:end), ...
            projected(:,2:2:end)),2);
        merged = sum(reshape(projected,[],2,i),3);
        bounds.joint(:,i) = forwardBox+vecnorm(merged+velocityRows,2,2);
        bounds.last(:,i) = last+sum(abs(rows*s.residual),2)+vecnorm(rows*s.velocity,2,2);
        bounds.ellipsoid(:,i) = radius*vecnorm(rows/root,2,2);
        [bounds.product(:,i),bounds.shared(:,i)] = ...
            backwardSupports(stages(1:i),rows,velocityRows);
    end
    bounds.separate = bounds.product+vecnorm(velocityRows,2,2);
end

function [product,shared] = backwardSupports(stages,rows,velocityRows)
    boxes = zeros(size(rows,1),1);
    disks = boxes;
    for i = numel(stages):-1:1
        s = stages{i};
        boxes = boxes+sum(abs(rows*s.residual),2);
        disks = disks+vecnorm(rows*s.velocity,2,2);
        velocityRows = velocityRows+rows*s.velocity;
        if i > 1
            boxes = boxes+sum(abs(rows*s.readout),2);
            rows = rows*s.f;
        else
            boxes = boxes+abs(rows*s.a(:,6));
        end
    end
    product = boxes+disks;
    shared = boxes+vecnorm(velocityRows,2,2);
end
