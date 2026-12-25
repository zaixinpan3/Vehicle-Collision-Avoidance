classdef pcbfTargetDiskTest < matlab.unittest.TestCase
    % Single target disk about the radar reference and a rotating ego box.
    methods (TestClassSetup)
        function setupPaths(testCase)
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
        end
    end

    methods (Test)
        function trackedPointRadiusCoversAllRotationsAndIsAttained(testCase)
            ego = collisionAvoidanceControllerConfig().vehicle;
            n = exp(1i*linspace(-pi,pi,257)');
            offsetM = -1.2+0.3i;
            [hM,radiusM,pointM] = pcbfDiskSupport(n,ego,0.2,0.15,4.6,1.8,offsetM);
            cornersM = offsetM+2.3*[1,1,-1,-1]+0.9i*[1,-1,1,-1];
            [expectedM,index] = max(abs(cornersM));
            testCase.verifyEqual(radiusM,expectedM,'AbsTol',1e-14);
            % A farthest corner can attain the support along every normal.
            rotatedM = cornersM(index)*exp(1i*(angle(-n)-angle(cornersM(index))));
            testCase.verifyEqual(rotatedM,-radiusM*n,'AbsTol',1e-13);
            [egoM,egoPointM] = pcbfFootprintSupport(n,ego.length/2,ego.width/2,0,0.2,0.15);
            testCase.verifyEqual(hM,egoM+expectedM,'AbsTol',1e-13);
            testCase.verifyEqual(pointM,egoPointM-rotatedM,'AbsTol',1e-13);
        end

        function egoOffsetAndPositionDiskEnterOnce(testCase)
            ego = collisionAvoidanceControllerConfig().vehicle;
            ego.rectangleOffset = [0.3;-0.1];
            centerM = 0.3-0.1i;
            trackM = 6+4i;
            positionErrorM = 0.17;
            deltaM = trackM-centerM-complex(ego.length,ego.width)/2;
            n = deltaM/abs(deltaM);
            [~,radiusM,bodyM] = pcbfDiskSupport(n,ego,0,0,4,2,0);
            endpointM = trackM-positionErrorM*n;
            hM = pcbfCollisionSupport(n,bodyM,endpointM,endpointM,0,0.2);
            expectedM = abs(deltaM)-hypot(2,1)-positionErrorM;
            testCase.verifyEqual(radiusM,hypot(2,1));
            testCase.verifyEqual(-hM,expectedM,'AbsTol',1e-13);
        end

        function radiusShiftsSignedClearanceAndPreservesNormal(testCase)
            ego = collisionAvoidanceControllerConfig().vehicle;
            n = exp(1i*(-256:255)'*pi/256);
            [~,radiusM,bodyM] = pcbfDiskSupport(n,ego,0,0,4,2,0);
            centerM = ego.length/2+1;
            diskM = pcbfCollisionSupport(n,bodyM,centerM,centerM,0,0.1);
            pointM = pcbfCollisionSupport(n,bodyM-radiusM*n,centerM,centerM,0,0.1);
            [gapM,index] = max(-diskM);
            testCase.verifyEqual(diskM-pointM,radiusM*ones(size(n)),'AbsTol',1e-13);
            testCase.verifyEqual(n(index),1);
            testCase.verifyEqual(gapM,1-radiusM,'AbsTol',1e-13);
            testCase.verifyLessThan(gapM,0);
        end

        function staleAllowancesRejectAChangedRadarReference(testCase)
            c = innovationTubeConfig(true);
            c.targetCenterOffsetM = 1.6;
            testCase.verifyError(@() verifyInnovationTube(c),'jointTube:footprint');
            c.support = 8;
            testCase.verifyError(@() verifyInnovationTube(c),'jointTube:footprint');
        end

        function holdAndCoastUseTheSameDisk(testCase)
            c = innovationTubeConfig(true);
            radiusM = hypot(c.targetLengthM,c.targetWidthM)/2;
            v = c.plant.vehicle;
            % For these small positive yaw sectors the largest forward
            % support occurs at an endpoint of the sector.
            combined = @(x) (v.length*cos(x)+v.width*sin(x))/2+radiusM;
            c.support = combined(c.angleBound)+1e-12;
            c.terminalSupportM = combined(c.terminalYawRad)+1e-12;
            report = verifyInnovationTube(c,true);
            testCase.verifyEqual(report.domain.targetRadiusM,radiusM,'AbsTol',1e-13);
            testCase.verifyEqual(report.domain.holdSupportM,c.support,'AbsTol',2e-12);
            entry = verifyTerminalEntry();
            testCase.verifyEqual(entry.conditions.supportM, ...
                repmat(report.domain.coastSupportM,2,1),'AbsTol',1e-13);
            testCase.verifyEqual(entry.stationary.supportM,report.domain.coastSupportM, ...
                'AbsTol',1e-13);
            testCase.verifyGreaterThanOrEqual(report.first.lastProjectionM, ...
                c.terminalSupportM+c.margin);
            testCase.verifyLessThan(report.first.slackM,1e-7);
            testCase.verifyGreaterThan(min(report.checks.minimumSampledGapM),c.margin);
        end
    end
end
