classdef egoLmiObserverTest < matlab.unittest.TestCase
    % Independent SDP and continuous-time checks for the ego observer.
    methods (TestClassSetup)
        function loadDesign(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'scripts')));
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
        function scheduleMatchesIndependentSdp(testCase)
            factor = [1,0.1i,0.2;0,1,0.45+0.34i;0,0,1.2];
            metric = factor'*factor;
            imu = [0.4;0.6];
            limits = [0.1;3];
            level = 0.8;
            [rate,weights] = egoLmiSchedule(metric,level,imu,limits);
            channels = [zeros(1,2);diag(imu)];
            cross = metric*channels;
            testCase.verifyGreaterThanOrEqual(min(eig( ...
                [rate*metric,cross;cross',weights])),-1e-12);
            w = sdpvar(1);
            q = sdpvar(2,1);
            block = [w*metric,cross;cross',diag(q)];
            realBlock = [real(block),-imag(block);imag(block),real(block)];
            constraints = [realBlock>=0, w>=limits(1), w<=limits(2)];
            objective = w*level+sum(q);
            status = optimize(constraints,objective,sdpsettings('solver','sedumi','verbose',0));
            testCase.assertEqual(status.problem,0,status.info);
            testCase.verifyEqual(rate*level+trace(weights),value(objective),'AbsTol',1e-7);
        end

        function missingChannelsAndRateLimits(testCase)
            limits = [0.2;2];   % 1/s
            [rate,q] = egoLmiSchedule(eye(3),0,[0;0],limits);
            testCase.verifyEqual(rate,limits(1));
            testCase.verifyEmpty(q);
            [rate,q] = egoLmiSchedule(eye(3),0,[0;0.5],limits);
            testCase.verifyEqual([rate,q],[2,0.125]);
            [rate,q] = egoLmiSchedule(eye(3),100,[0.5;0],limits);
            testCase.verifyEqual([rate,q],[0.2,1.25],'AbsTol',1e-14);
            rate = egoLmiSchedule(eye(3),0.01,[0.5;0],limits);
            testCase.verifyEqual(rate,limits(2));
        end

        function flowPreservesCoverageWithAndWithoutExcitation(testCase)
            initialError = [0.2i;0.5-0.3i;1];
            initialMetric = eye(3);
            initialLevel = norm(initialError)^2+0.1;
            initial = [initialError;initialMetric(:);initialLevel];
            alpha = 0.4;  % 1/s
            settings = odeset('RelTol',1e-10,'AbsTol',1e-12);
            for acceleration = [0,1.5]  % measured m/s^2
                [time,states] = ode45(@(t,x) flow(t,x,alpha,acceleration), ...
                    linspace(0,2,81),initial,settings);
                gap = zeros(size(time));
                margin = zeros(size(time));
                for j = 1:numel(time)
                    e = states(j,1:3).';
                    metric = reshape(states(j,4:12),3,3);
                    level = real(states(j,13));
                    [~,flag] = chol(metric);
                    testCase.assertEqual(flag,0);
                    gap(j) = level-real(e'*metric*e);
                    row = [0,1,-(3+0.2i)];
                    margin(j) = level*real(row*(metric\row'))-abs(row*e)^2;
                end
                testCase.verifyGreaterThanOrEqual(gap,0.1*exp(-alpha*time)-1e-9);
                testCase.verifyGreaterThanOrEqual(min(margin),-1e-9);
            end
        end
    end
end

function derivative = flow(t,x,alpha,acceleration)
    % The true phasor rotates at 0.2 rad/s. Noise stays inside all disks.
    imu = [0.03;0.01];  % m/s^2 and rad/s
    positionM = 0.1;
    gyro = imu(2)*sin(t);
    phasor = exp(0.2i*t);
    noise = positionM*exp(1i*t);
    forcing = -phasor*[0;imu(1)*exp(2i*t);1i*gyro];
    a = [0,1,0;0,0,acceleration;0,0,1i*(0.2+gyro)];
    h = [1,0,0];
    e = x(1:3);
    metric = reshape(x(4:12),3,3);
    metric = (metric+metric')/2;
    level = real(x(13));
    [rate,q] = egoLmiSchedule(metric,level,imu,[0.1;2]);
    innovation = h*e+noise;
    de = a*e+forcing-metric\(h'*innovation);
    dm = h'*h-a'*metric-metric*a-(alpha+rate)*metric;
    dtau = -alpha*level+positionM^2+trace(q)-abs(innovation)^2;
    derivative = [de;dm(:);dtau];
end
