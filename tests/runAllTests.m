function results = runAllTests()
% RUNALLTESTS Execute the complete matlab.unittest verification suite for tln_project.
%   Fails hard via assertSuccess(results) on any failed or incomplete test.

    testsDir = fileparts(mfilename('fullpath'));
    projectRoot = fileparts(testsDir);
    origPath = path();
    cleanupObj = onCleanup(@() path(origPath));

    addpath(projectRoot);
    addpath(testsDir);
    srcDir = fullfile(projectRoot, 'src');
    if isfolder(srcDir)
        addpath(genpath(srcDir));
    end
    modelsDir = fullfile(projectRoot, 'models');
    if isfolder(modelsDir)
        addpath(modelsDir);
    end

    testFiles = { ...
        'testSceneSensors.m', ...
        'testPerceptionFusion.m', ...
        'testStateflowControl.m', ...
        'testClosedLoopIntegration.m', ...
        'testAdvancedModels.m'};

    suite = matlab.unittest.Test.empty(1, 0);
    for i = 1:numel(testFiles)
        fPath = fullfile(testsDir, testFiles{i});
        if ~isfile(fPath)
            error('runAllTests:MissingTestFile', 'Expected test file missing: %s', fPath);
        end
        fileSuite = matlab.unittest.TestSuite.fromFile(fPath);
        suite = [suite, reshape(fileSuite, 1, [])]; %#ok<AGROW>
    end

    runner = matlab.unittest.TestRunner.withTextOutput('Verbosity', 3);
    results = runner.run(suite);

    numTotal = numel(results);
    numPassed = sum([results.Passed]);
    numFailed = sum([results.Failed]);
    numIncomplete = sum([results.Incomplete]);
    totalDuration = sum([results.Duration]);

    fprintf('\n=== TLN TEST SUITE SUMMARY ===\n');
    fprintf('Total: %d | Passed: %d | Failed: %d | Incomplete: %d | Duration: %.2f s\n', ...
        numTotal, numPassed, numFailed, numIncomplete, totalDuration);

    assertSuccess(results);
end
