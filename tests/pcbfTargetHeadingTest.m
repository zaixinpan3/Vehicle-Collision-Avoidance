classdef pcbfTargetHeadingTest < matlab.unittest.TestCase
    % Center-of-mass kinematics, observer uncertainty and angle wrapping.
    methods (TestClassSetup)
        function setupPaths(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            for folder = ["scripts","src/config","src/controller"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,folder)));
            end
        end
    end

    methods (Test)
        function exactHeadingOnAcceleratingAndBrakingTurns(testCase)
            lrM = 1.6;
            vMps = 5-0.4i;
            for betaRad = [-0.09,0,0.09]
                for accelMps2 = [-2,0,1.5]
                    for tS = [0,0.45,1.2]
                        speedMps = 9+accelMps2*tS;
                        travelM = 9*tS+0.5*accelMps2*tS^2;
                        yawRad = pi-0.01+travelM*sin(betaRad)/lrM;
                        egoRad = -0.3+0.6*tS;
                        course = exp(1i*(yawRad-egoRad+betaRad));
                        w = speedMps*course;
                        a = (accelMps2+1i*speedMps^2*sin(betaRad)/lrM)*course;
                        h = pcbfTargetHeading(vMps,0,w-vMps,a,zeros(3),lrM,exp(1i*egoRad),0);
                        testCase.verifyEqual(h.sideslipIntervalRad,[betaRad,betaRad],'AbsTol',1e-13);
                        testCase.verifyEqual(exp(1i*h.relativeRad),exp(1i*(yawRad-egoRad)), ...
                            'AbsTol',1e-13);
                        testCase.verifyEqual(exp(1i*h.inertialRad),exp(1i*yawRad),'AbsTol',1e-13);
                        testCase.verifyEqual(h.inertialErrorRad,0);
                    end
                end
            end
        end

        function accelerationAndJerkMatchVelocityDerivatives(testCase)
            lrM = 1.6;
            dtS = 1e-3;
            for betaRad = [-0.08,0,0.08]
                for accelMps2 = [-2,1.5]
                    v = @(t) (8+accelMps2*t).*exp(1i*(betaRad+0.5 ...
                        +(8*t+0.5*accelMps2*t.^2)*sin(betaRad)/lrM));
                    omega = 8*sin(betaRad)/lrM;
                    a = (v(dtS)-v(-dtS))/(2*dtS);
                    jerk = (v(dtS)-2*v(0)+v(-dtS))/dtS^2;
                    testCase.verifyEqual(a,(v(0)/8)*(accelMps2+8i*omega),'AbsTol',5e-7);
                    testCase.verifyEqual(jerk,(v(0)/8)*(-8*omega^2+3i*accelMps2*omega), ...
                        'AbsTol',5e-7);
                end
            end
        end

        function jointErrorsCoverRelativeAndInertialHeading(testCase)
            stream = RandStream('mt19937ar','Seed',593);
            lrM = 1.6;
            root = [0.08,0,0;0.04,0.1,0;-0.02,0.13,0.1];
            shape = root*root';
            egoMps = 6+0.2i;
            errorsRad = zeros(512,3);
            for j = 1:size(errorsRad,1)
                x = randn(stream,3,1)+1i*randn(stream,3,1);
                e = root*(x/norm(x));
                beta = (rand(stream)-0.5)*0.24;
                speed = 3+9*rand(stream);
                ego = exp(2i*pi*rand(stream));
                target = exp(2i*pi*rand(stream));
                u = conj(ego)*target*exp(1i*beta);
                a = u*(4*rand(stream)-2+1i*speed^2*sin(beta)/lrM);
                vHat = egoMps-0.08*exp(2i*pi*rand(stream));
                qHat = ego-0.03*exp(2i*pi*rand(stream));
                h = pcbfTargetHeading(vHat,0.08,speed*u-egoMps-e(2),a-e(3),shape,lrM,qHat,0.03);
                errorsRad(j,:) = [max((h.sideslipIntervalRad-beta).*[1,-1]), ...
                    abs(angle(target*conj(ego)*exp(-1i*h.relativeRad)))-h.relativeErrorRad, ...
                    abs(angle(target*exp(-1i*h.inertialRad)))-h.inertialErrorRad];
            end
            testCase.verifyLessThanOrEqual(max(errorsRad,[],'all'),1e-13);
        end

        function nearRestAndMissingEgoOrientation(testCase)
            for speed = [0,0.01,0.02]
                h = pcbfTargetHeading(7,0.02,speed-7,0,zeros(3),1.6,1,0);
                testCase.verifyTrue(isnan(h.relativeRad) && isnan(h.inertialRad));
                testCase.verifyEqual(h.relativeErrorRad,pi);
            end
            h = pcbfTargetHeading(5,0,1i-5,0,zeros(3),1.6);
            testCase.verifyEqual(h.relativeRad,pi/2,'AbsTol',1e-15);
            testCase.verifyTrue(isnan(h.inertialRad));
        end

        function uncertainAccelerationCanAdmitAForwardTurn(testCase)
            % The center alone would give an impossible sine in either turn.
            for turn = [-1,1]
                h = pcbfTargetHeading(1,0,0,turn*1.1i,diag([0,0,0.2^2]),1);
                beta = sort(turn*[asin(0.9),pi/2]);
                testCase.verifyEqual(h.sideslipIntervalRad,beta,'AbsTol',1e-14);
                testCase.verifyEqual(h.relativeRad,-mean(beta),'AbsTol',1e-14);
                testCase.verifyEqual(h.relativeErrorRad,diff(beta)/2,'AbsTol',1e-14);
            end
        end

        function incompatibleInputsAreRejected(testCase)
            testCase.verifyError(@() pcbfTargetHeading(1,0,0,2i,zeros(3),1.6), ...
                'pcbfTargetHeading:inconsistent');
            testCase.verifyError(@() pcbfTargetHeading(1,0,0,0,diag([1,1,-1]),1.6), ...
                'pcbfTargetHeading:shape');
            testCase.verifyError(@() pcbfTargetHeading(1,0,0,0,zeros(3),1.6,0,0.01), ...
                'pcbfTargetHeading:phasor');
        end
    end
end
