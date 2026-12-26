classdef tubePcbfTest < matlab.unittest.TestCase
    % Deterministic algebra and sensor-interface checks. No trajectory campaign.
    properties
        design
    end
    methods (TestClassSetup)
        function prepareFilter(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            for folder = ["src/config","src/estimator","src/controller","scripts"]
                testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,folder)));
            end
            originalPath = path;
            testCase.addTeardown(@path,originalPath);
            b = nrmmEllipsoidConfig();
            b.positionError = 1e-4;
            b.radarError = 1e-4;
            b.accelerationError = 1e-4;
            b.yawRateError = 1e-4;
            b.imuAccelerationMax = 5;
            b.curvatureMax = 0;
            b.targetAccelerationMax = 0;
            testCase.design = nrmmContinuousDesign(b);
        end
    end
    methods (Test)
        function straightCrossingCanOverlapBetweenSamples(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'src','controller')));
            t = [0 .012 .0192 .030 .05];
            body = [2.4;.95;0;0];
            ego = [10*t;zeros(2,5)];
            other = [-3.05*ones(1,5);-3.53+15*t;pi/2*ones(1,5);zeros(4,5);repmat(body,1,5)];
            g = predictiveSafetyGeometry.rectangleClearanceNumeric(ego,other,body);
            testCase.verifyEqual(g,[.18 0 -.108 0 .20],'AbsTol',1e-12);
        end

        function commonNormalRejectsPositiveSeparationForInteriorOverlap(testCase)
            ego = [0 .5;0 0;0 0];
            target = [-3.05 -3.05;-3.53 -2.78;pi/2 pi/2];
            shapes = repmat([2.4;.95;0;0],1,2);
            [normal,gap] = predictiveSafetyGeometry.commonNormal(ego,target,shapes);
            testCase.verifyEqual(normal,[-15;-10]/hypot(15,10),'AbsTol',1e-12);
            testCase.verifyEqual(gap,-2.7/hypot(15,10),'AbsTol',1e-12);
        end

        function forecastCoversBiasedFixesDuringEgoTurns(testCase)
            % Analytic relative motion, with one fix per full control hold.
            % The ego turns at 10 m/s. The target travels straight at 15 m/s.
            cfg = testCase.design;
            h = cfg.sampleTime;
            initial = 10+20i; % m
            for direction = [-1 1]
                rate = .3*direction; % rad/s
                bias = 1i*direction*cfg.radarError;
                state = onlineNrmmTrackingRuntime("ellipsoidInitialize",0, ...
                    [initial+bias;5;0],[cfg.radarError;.001;.001], ...
                    [-cfg.positionError;10;1],[cfg.positionError;.001;.001],cfg);
                storage = state.tau;
                frame.durations = h;
                frame.yawRate = rate+direction*cfg.yawRateError;
                frame.acceleration = [cfg.accelerationError;10*rate];
                for j = 1:20
                    t = j*h;
                    body = exp(-1i*rate*t);
                    ego = 10*expm1(1i*rate*t)/(1i*rate);
                    rho = body*(initial+15*t-ego);
                    frame.time = t;
                    frame.position = [real(ego)-cfg.positionError;imag(ego)];
                    frame.relativePosition = [real(rho);imag(rho+bias)];
                    % Integrate the 3 m/s^2 acceleration bound from t=0.
                    storage = nrmmContinuousObserver.forecastStorage(cfg,storage, ...
                        abs(initial)+5*t+1.5*t^2,5+3*t,3);
                    state = onlineNrmmTrackingRuntime("ellipsoidStep",state,frame);
                    delta = [rho;15*body-10;0]-state.x;
                    actual = real(delta'*cfg.flow.radar.w*delta);
                    testCase.verifyLessThanOrEqual(actual,storage+1e-10);
                    testCase.verifyLessThanOrEqual(actual,state.tau+1e-10);
                end
            end
        end
    end
end
