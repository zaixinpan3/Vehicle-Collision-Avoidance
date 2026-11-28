classdef nrmmNativeKernelTest < matlab.unittest.TestCase
    properties (TestParameter)
        informative = struct('headingCorrection',true,'gyroOnly',false)
    end
    methods (TestClassSetup)
        function addPaths(testCase)
            root = fileparts(fileparts(mfilename("fullpath")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,"estimator")));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,"solver","nrmm")));
        end
    end
    methods (Test)
        function nativeIntegrationPreservesEveryAcceptedSubstep(testCase,informative)
            testCase.assumeEqual(exist("nrmmObserverIntegrationKernelV2Mex","file"),3, ...
                "Rebuild the optional observer kernel for the continuous vector yaw law.");
            domain = struct("speedMinimum",5,"speedMaximum",20,"scalarAccelerationMaximum",2, ...
                "yawRateMaximum",0.1,"accelerationNormBound",3,"sideslipMaximum",0.1, ...
                "rearAxleDistance",1.6,"relativePositionMaximum",50);
            design = struct("velocity",struct("gain",2.7),"position",struct("gain",2.7), ...
                "target",struct("innovationGains",[8;20;30],"domain",domain), ...
                "yaw",struct("correctionBandwidth",4,"courseModel", ...
                struct("rearAxleDistance",1.5,"sideslipDomainMaximum",0.12)));
            target = [28;0.8;-12;0.2;0.2;0.1];
            predictor = [27.95;0.82];
            state = [10;0.1;0.01;-0.02;0;0;target;predictor;-pi+0.01];
            measurement = struct("yawRate",0.04,"gnssVelocity",[-10.02;-0.12], ...
                "bodyAcceleration",[0.2;0.1],"radarDetectionAvailable",true, ...
                "correspondence",struct("rotationVector",double(informative)*[cos(pi-.01);sin(pi-.01)]), ...
                "lateralVelocity",NaN);
            [expected,expectedDerivatives] = nrmmObserverVectorField("integrate",state,measurement,design,0.0025,5);
            [actual,actualDerivatives] = nrmmObserverIntegrationKernelV2Mex(state,measurement,design,0.0025,5);
            testCase.verifyEqual(actual,expected,AbsTol=1e-10);
            testCase.verifyEqual(actualDerivatives,expectedDerivatives,AbsTol=1e-10);
            testCase.verifySize(actual,[15,6]);
            testCase.verifyLessThanOrEqual(max(abs(actual(end,:))),pi);
        end
    end
end
