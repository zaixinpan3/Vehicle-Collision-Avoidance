classdef controllerSourceBudgetTest < matlab.unittest.TestCase
    %controllerSourceBudgetTest Check controller size and shared theory location.

    methods (Test)
        function controllerAndConfigurationFitSevenSourceFiles(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            sources = [dir(fullfile(root,'src','controller','**','*.m')); ...
                dir(fullfile(root,'src','controller','**','*.cpp')); ...
                dir(fullfile(root,'src','controller','**','*.c')); ...
                dir(fullfile(root,'src','controller','**','*.h')); ...
                dir(fullfile(root,'src','controller','**','*.hpp')); ...
                dir(fullfile(root,'src','config','collisionAvoidanceControllerConfig.m'))];

            testCase.verifyLessThanOrEqual(numel(sources),7, ...
                'Core sources include all controller subdirectories and controller configuration.');
        end

        function bothAlgorithmsShareTheTheoryDocument(testCase)
            root = fileparts(fileparts(mfilename('fullpath')));
            testCase.verifyTrue(isfile(fullfile(root,'paper','manuscript.tex')));
            for directory = ["src/controller","src/estimator"]
                theory = dir(fullfile(root,directory,'**','*THEORY*.md'));
                testCase.verifyEmpty(theory);
            end
        end
    end
end
