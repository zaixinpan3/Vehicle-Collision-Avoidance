classdef diskClearanceTest < matlab.unittest.TestCase
    properties (Constant)
        square = [-1,1,1,-1;-1,-1,1,1]
    end
    methods (TestClassSetup)
        function addGeometry(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            testCase.applyFixture(matlab.unittest.fixtures.PathFixture(fullfile(root,'src','controller')));
        end
    end
    methods (Test)
        function twoInconclusiveObservationsProveSeparation(testCase)
            shape = [4.6;1.9].*testCase.square;
            centers = [-.032,.032;1.932,1.932];
            single = predictiveSafetyGeometry.diskClearance(centers(:,1),.04,shape,shape);
            joint = predictiveSafetyGeometry.diskClearance(centers,[.04,.04],shape,shape);
            testCase.verifyEqual(single.gap,-.008,AbsTol=1e-12);
            testCase.verifyEqual(joint.gap,.008,AbsTol=1e-12);
            testCase.verifyEqual(joint.weights,[.5,.5],AbsTol=1e-12);
            testCase.verifyEqual(joint.radius,.024,AbsTol=1e-12);
        end
        function obliqueCornerUsesBothUnequalDisks(testCase)
            first = testCase.square;
            last = first-[.5;.25];
            centers = [1.9,1.3;1.4,2.2];
            w = predictiveSafetyGeometry.diskClearance(centers,[.6,.8],first,last);
            testCase.verifyEqual(w.normal,[.6;.8],AbsTol=1e-12);
            testCase.verifyEqual(w.endpointGaps,[.5;1],AbsTol=1e-12);
            testCase.verifyEqual(w.center-w.radius*w.normal,[1.3;1.4],AbsTol=1e-12);
        end
        function endpointHullDetectsAnInterveningCrossing(testCase)
            first = testCase.square-[3;0];
            last = testCase.square+[3;0];
            w = predictiveSafetyGeometry.diskClearance([0;0],0,first,last);
            testCase.verifyEqual(w.endpointGaps,[-1;-1],AbsTol=1e-12);
        end
        function overlapRetainsTheCommonNormalPenalty(testCase)
            z = testCase.square;
            w = predictiveSafetyGeometry.diskClearance([1;1],.3,z,z);
            testCase.verifyEqual(w.gap,-.3,AbsTol=1e-12);
            testCase.verifyEqual(norm(w.normal),1,AbsTol=1e-12);
        end
        function tangentDisksResolveContact(testCase)
            z = testCase.square;
            w = predictiveSafetyGeometry.diskClearance([1,1;-1,.5],[1,.5],z,z);
            testCase.verifyEqual(w.center,[1;0],AbsTol=1e-12);
            testCase.verifyEqual(w.radius,0,AbsTol=1e-12);
            testCase.verifyEqual(w.gap,0,AbsTol=1e-12);
        end
        function historyNeededForTheNextQueryCanChange(testCase)
            west = testCase.square-[3;0];
            east = testCase.square+[3;0];
            c = [0,.5,-.5;0,0,0];
            r = [1,1,1];
            old = predictiveSafetyGeometry.diskClearance(c(:,1:2),r(1:2),east,east);
            left = predictiveSafetyGeometry.diskClearance(c,r,west,west);
            right = predictiveSafetyGeometry.diskClearance(c,r,east,east);
            testCase.verifyEqual([old.gap,left.gap,right.gap],[1,1.5,1.5],AbsTol=1e-12);
            testCase.verifyEqual(left.center,-right.center,AbsTol=1e-12);
        end
        function redundantDisksAndRigidFrameChangesPreserveTheGap(testCase)
            angle = .371;
            rotation = [cos(angle),-sin(angle);sin(angle),cos(angle)];
            shift = [17;-27];
            z = rotation*testCase.square+shift;
            c = rotation*[1.9,1.3,1.3,1.3;1.4,2.2,2.2,2.2]+shift;
            w = predictiveSafetyGeometry.diskClearance(c,[.6,.8,.8,3],z,z);
            testCase.verifyEqual(w.gap,.5,AbsTol=1e-12);
            testCase.verifyEqual(w.normal,rotation*[.6;.8],AbsTol=1e-12);
        end
        function pairwiseOverlapDoesNotEnsureACommonPosition(testCase)
            z = testCase.square;
            c = 1.1*[1,-.5,-.5;0,sqrt(3)/2,-sqrt(3)/2];
            testCase.verifyError(@() predictiveSafetyGeometry.diskClearance( ...
                c,[1,1,1],z,z),'diskClearance:inconsistent');
        end
    end
end
