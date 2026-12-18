classdef nrmmConstantMotionFamilyTest < matlab.unittest.TestCase
    methods (TestClassSetup)
        function addPaths(testCase)
            root=fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'src','estimator')));
        end
    end
    methods (Test)
        function stoppingAndAcceleratingMembersRemainInsideTheImage(testCase)
            intervals=[0,-2,-.03,-.2;4,2,.03,.2];
            family=struct('epochTime',0,'lower',intervals(1,:).','upper',intervals(2,:).','available',true);
            stream=RandStream('mt19937ar',Seed=13);
            for start=[0,.5,2]
                image=nrmmMotionImage(family,start,start+3,0);
                for trial=1:100
                    p=intervals(1,:).'+diff(intervals,1,1).'.*rand(stream,4,1);
                    d=localPosition(p,start+3)-localPosition(p,start);
                    testCase.verifyLessThanOrEqual(image.lower,d+1e-10);
                    testCase.verifyGreaterThanOrEqual(image.upper,d-1e-10);
                end
            end
        end
    end
end

function p=localPosition(theta,times)
    duration=times;
    if theta(2)<0,duration=min(duration,-theta(1)/theta(2));end
    arc=theta(1)*duration+theta(2)*duration.^2/2;angle=theta(3)*arc/2;
    factor=ones(size(angle));active=angle~=0;factor(active)=sin(angle(active))./angle(active);
    p=(arc.*factor).*[cos(theta(4)+angle);sin(theta(4)+angle)];
end
