
%% V1.3.6 - Select Representative PID Controllers
% Uses all five optimization runs per algorithm
% Same normalized compromise-selection rule
% Simulation-only validation

clear; clc;

projectFolder = fileparts(mfilename('fullpath'));
resultFolder = fullfile(projectFolder, ...
    'V1_3_5_Results');

data = load(fullfile(resultFolder, ...
    'FinalComparison.mat'));

allResults = data.allResults;

algorithmNames = {'rNSGAII','AGEMOEAII','SMPSO'};

nAlgorithms = numel(algorithmNames);
nRuns = size(allResults,2);

%% 1. COLLECT ALL FEASIBLE PARETO POINTS

globalF = [];

for a = 1:nAlgorithms
    for s = 1:nRuns

        R = allResults{a,s};

        if isempty(R)
            continue;
        end

        globalF = [globalF; ...
            R.ParetoObjectives];

    end
end

if isempty(globalF)
    error('No feasible Pareto solutions found.');
end

%% 2. COMMON NORMALIZATION

ideal = min(globalF,[],1);
nadir = max(globalF,[],1);

scale = max(nadir-ideal,1e-12);

fprintf('\nCommon ideal: %.6f, %.6f\n',ideal);
fprintf('Common range: %.6f, %.6f\n',scale);

%% 3. SELECT ONE CONTROLLER PER ALGORITHM

chosen = zeros(nAlgorithms,6);

for a = 1:nAlgorithms

    allK = [];
    allF = [];

    for s = 1:nRuns

        R = allResults{a,s};

        if isempty(R)
            continue;
        end

        allK = [allK; R.ParetoGains];
        allF = [allF; R.ParetoObjectives];

    end

    if isempty(allF)
        error('No solutions for %s',algorithmNames{a});
    end

    % Remove duplicate gain/fitness combinations
    [~,idx] = unique([allK allF], ...
        'rows','stable');

    allK = allK(idx,:);
    allF = allF(idx,:);

    % Distance from common normalized ideal
    normalizedF = (allF-ideal)./scale;

    score = sqrt(sum(normalizedF.^2,2));

    [~,bestIdx] = min(score);

    K = allK(bestIdx,:);

    %% 4. INDEPENDENTLY VERIFY SELECTED GAINS

    [F,G] = SegwayFitness(K,3,0);

    if ~all(G <= 1e-6)
        error('Selected controller violates constraints.');
    end

    chosen(a,:) = [K,F,score(bestIdx)];

    fprintf('\n%s selected:\n',algorithmNames{a});

    fprintf('Kp=%.5f, Ki=%.5f, Kd=%.5f\n',K);
    fprintf('ITAE=%.6f\n',F(1));
    fprintf('Energy=%.6f J\n',F(2));

end

%% 5. CREATE RESULTS TABLE

selectedControllers = table( ...
    algorithmNames(:), ...
    chosen(:,1), ...
    chosen(:,2), ...
    chosen(:,3), ...
    chosen(:,4), ...
    chosen(:,5), ...
    chosen(:,6), ...
    'VariableNames', ...
    {'Algorithm','Kp','Ki','Kd', ...
     'ITAE','Energy_J','CompromiseScore'});

disp(' ');
disp('===== SELECTED CONTROLLERS =====');
disp(selectedControllers);

%% 6. SAVE FOR ROBUSTNESS TESTING

save(fullfile(resultFolder, ...
    'SelectedControllers.mat'), ...
    'selectedControllers','ideal','nadir');

writetable(selectedControllers, ...
    fullfile(resultFolder, ...
    'SelectedControllers.csv'));

fprintf('\nV1.3.6 selection completed.\n');
