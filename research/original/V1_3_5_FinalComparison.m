
%% V1.3.5 - FINAL MULTI-OBJECTIVE COMPARISON
% Algorithms: rNSGAII, AGEMOEAII, SMPSO
% 5 seeds per algorithm, identical settings
% Simulation-only research

clear; clc; close all;

%% 1. PROJECT AND OUTPUT FOLDERS

projectFolder = fileparts(mfilename('fullpath'));

if isempty(projectFolder)
    projectFolder = pwd;
end

addpath(projectFolder);

resultFolder = fullfile(projectFolder, ...
    'V1_3_5_Results');

if ~exist(resultFolder,'dir')
    mkdir(resultFolder);
end

requiredFiles = {'platemo','SegwayFitness', ...
    'SegwayPlatEMOEval','SegwayInit', ...
    'rNSGAII','AGEMOEAII','SMPSO'};

for i = 1:numel(requiredFiles)
    if isempty(which(requiredFiles{i}))
        error('Missing function: %s',requiredFiles{i});
    end
end

%% 2. EXPERIMENT SETTINGS

algorithmNames = {'rNSGAII','AGEMOEAII','SMPSO'};

seeds = [101 102 103 104 105];

lower = [180 0 20];
upper = [400 1 70];

N = 30;
maxFE = 300;

% Fixed reference point for 2D hypervolume
% Both coordinates must be worse than the
% objective region being compared.
hvReference = [0.06 30];

% Preferred objective point for rNSGAII
preferredPoint = [0.016618 9.317135];

settings = struct( ...
    'algorithms',{algorithmNames}, ...
    'seeds',seeds, ...
    'lower',lower, ...
    'upper',upper, ...
    'N',N, ...
    'maxFE',maxFE, ...
    'hvReference',hvReference, ...
    'preferredPoint',preferredPoint);

nAlgorithms = numel(algorithmNames);
nSeeds = numel(seeds);

allResults = cell(nAlgorithms,nSeeds);

records = struct( ...
    'Algorithm',{}, ...
    'Seed',{}, ...
    'Feasible',{}, ...
    'ParetoCount',{}, ...
    'BestITAE',{}, ...
    'BestEnergy_J',{}, ...
    'HV',{}, ...
    'Runtime_s',{}, ...
    'Status',{});

%% 3. RUN ALL EXPERIMENTS

global SEGWAY_SEED SEGWAY_SEEDED

for a = 1:nAlgorithms

    name = algorithmNames{a};

    for s = 1:nSeeds

        seed = seeds(s);

        fprintf('\n==============================\n');
        fprintf('%s | Seed %d | Run %d/5\n', ...
            name,seed,s);
        fprintf('==============================\n');

        SEGWAY_SEED = seed;
        SEGWAY_SEEDED = false;

        % Algorithm configuration
        if strcmp(name,'rNSGAII')

            algorithmSpec = {@rNSGAII, ...
                preferredPoint,[1 1],0.1};

        else

            algorithmSpec = str2func(name);

        end

        rec = struct( ...
            'Algorithm',name, ...
            'Seed',seed, ...
            'Feasible',0, ...
            'ParetoCount',0, ...
            'BestITAE',NaN, ...
            'BestEnergy_J',NaN, ...
            'HV',NaN, ...
            'Runtime_s',NaN, ...
            'Status','Failed');

        try

            %% RUN PLATEMO

            tic;

            [Dec,Obj,Con] = platemo( ...
                'algorithm',algorithmSpec, ...
                'initFcn',@seededInit, ...
                'evalFcn',@SegwayPlatEMOEval, ...
                'once',true, ...
                'D',3, ...
                'lower',lower, ...
                'upper',upper, ...
                'N',N, ...
                'maxFE',maxFE);

            runtime = toc;

            %% INDEPENDENT PHYSICAL REEVALUATION
            % Obj returned by PlatEMO may contain
            % penalties for infeasible candidates.
            % Recalculate original F and G.

            [physicalObj,physicalCon] = ...
                SegwayFitness(Dec,3,0);

            feasible = ...
                all(physicalCon <= 1e-6,2) & ...
                all(isfinite(physicalObj),2);

            K = Dec(feasible,:);
            F = physicalObj(feasible,:);

            %% REMOVE EXACT DUPLICATES

            if ~isempty(F)

                [~,uniqueIdx] = unique( ...
                    [K F],'rows','stable');

                K = K(uniqueIdx,:);
                F = F(uniqueIdx,:);

            end

            %% EXTRACT NON-DOMINATED FRONT

            if ~isempty(F)

                nd = getNonDominated(F);

                paretoK = K(nd,:);
                paretoF = F(nd,:);

                [~,order] = sort(paretoF(:,1));

                paretoK = paretoK(order,:);
                paretoF = paretoF(order,:);

                HV = hypervolume2D( ...
                    paretoF,hvReference);

                bestITAE = min(paretoF(:,1));
                bestEnergy = min(paretoF(:,2));

            else

                paretoK = zeros(0,3);
                paretoF = zeros(0,2);

                HV = NaN;
                bestITAE = NaN;
                bestEnergy = NaN;

            end

            %% SAVE FULL RUN DATA

            runData = struct();

            runData.algorithm = name;
            runData.seed = seed;

            runData.Dec = Dec;
            runData.PlatEMOObj = Obj;
            runData.PlatEMOCon = Con;

            runData.PhysicalObj = physicalObj;
            runData.PhysicalCon = physicalCon;

            runData.ParetoGains = paretoK;
            runData.ParetoObjectives = paretoF;

            runData.HV = HV;
            runData.runtime = runtime;

            allResults{a,s} = runData;

            filename = sprintf( ...
                '%s_Seed_%d.mat',name,seed);

            save(fullfile(resultFolder,filename), ...
                'runData','settings');

            %% SUMMARY RECORD

            rec.Feasible = sum(feasible);
            rec.ParetoCount = size(paretoF,1);
            rec.BestITAE = bestITAE;
            rec.BestEnergy_J = bestEnergy;
            rec.HV = HV;
            rec.Runtime_s = runtime;

            if any(feasible)
                rec.Status = 'Completed';
            else
                rec.Status = 'No feasible solutions';
            end

            fprintf('Feasible: %d/%d\n', ...
                sum(feasible),size(Dec,1));

            fprintf('Non-dominated: %d\n', ...
                size(paretoF,1));

            fprintf('HV: %.6f\n',HV);

        catch ME

            fprintf(2,'Run failed: %s\n',ME.message);
            rec.Status = ['Error: ' ME.message];

        end

        %% SAVE PROGRESS AFTER EVERY RUN

        records(end+1) = rec;

        save(fullfile(resultFolder, ...
            'checkpoint.mat'), ...
            'allResults','records','settings');

    end

end

%% 4. BUILD FINAL SUMMARY TABLE

summaryTable = struct2table(records);

disp(' ');
disp('========== V1.3.5 SUMMARY ==========');
disp(summaryTable);

writetable(summaryTable, ...
    fullfile(resultFolder,'FinalSummary.csv'));

save(fullfile(resultFolder, ...
    'FinalComparison.mat'), ...
    'allResults','summaryTable','settings');

%% 5. ALGORITHM STATISTICS

fprintf('\n===== ALGORITHM STATISTICS =====\n');

for a = 1:nAlgorithms

    name = algorithmNames{a};

    idx = strcmp(summaryTable.Algorithm,name) ...
        & isfinite(summaryTable.HV);

    values = summaryTable.HV(idx);

    if isempty(values)

        fprintf('%s: No valid HV values\n',name);
        continue;

    end

    fprintf('\n%s\n',name);
    fprintf('Successful runs: %d/%d\n', ...
        numel(values),nSeeds);

    fprintf('Mean HV: %.6f\n',mean(values));
    fprintf('Std HV: %.6f\n',std(values));
    fprintf('Median HV: %.6f\n',median(values));

end

%% 6. POOLED NON-DOMINATED FRONT PLOT

figure('Color','w', ...
    'Name','V1.3.5 Final Pareto Comparison');

hold on;

colors = lines(nAlgorithms);

for a = 1:nAlgorithms

    pooledF = [];

    for s = 1:nSeeds

        result = allResults{a,s};

        if isempty(result)
            continue;
        end

        pooledF = [pooledF; ...
            result.ParetoObjectives];

    end

    if isempty(pooledF)
        continue;
    end

    % Unique objective values
    pooledF = unique(pooledF,'rows');

    % Non-dominated across all runs of this algorithm
    nd = getNonDominated(pooledF);

    pooledF = pooledF(nd,:);

    [~,order] = sort(pooledF(:,1));
    pooledF = pooledF(order,:);

    scatter(pooledF(:,1),pooledF(:,2), ...
        38,colors(a,:),'filled', ...
        'DisplayName',algorithmNames{a});

end

% Original nominal baseline
plot(0.016618,9.317135,'rp', ...
    'MarkerSize',14, ...
    'MarkerFaceColor','r', ...
    'DisplayName','Original PD baseline');

xlabel('Pitch ITAE (rad.s^2)');
ylabel('Modelled Battery Energy (J)');

title('V1.3.5 - Pooled Feasible Non-Dominated Fronts');

legend('Location','best');
grid on;
box on;

savefig(gcf,fullfile(resultFolder, ...
    'FinalParetoComparison.fig'));

saveas(gcf,fullfile(resultFolder, ...
    'FinalParetoComparison.png'));

fprintf('\nAll results saved to:\n%s\n',resultFolder);

%% 7. REPRODUCIBLE INITIALIZATION

function X = seededInit(N)

    global SEGWAY_SEED SEGWAY_SEEDED

    % PlatEMO calls rng('shuffle') internally.
    % Apply the experimental seed once when
    % its initialization function is first called.

    if ~SEGWAY_SEEDED
        rng(SEGWAY_SEED,'twister');
        SEGWAY_SEEDED = true;
    end

    X = SegwayInit(N);

end

%% 8. NON-DOMINATED FILTER

function keep = getNonDominated(F)

    n = size(F,1);

    keep = true(n,1);

    for i = 1:n

        for j = 1:n

            if i == j
                continue;
            end

            if all(F(j,:) <= F(i,:)) && ...
               any(F(j,:) < F(i,:))

                keep(i) = false;
                break;

            end

        end

    end

end

%% 9. TWO-OBJECTIVE HYPERVOLUME

function HV = hypervolume2D(F,reference)

    if isempty(F)
        HV = NaN;
        return;
    end

    % Only points inside reference rectangle
    inside = all(F < reference,2);

    F = F(inside,:);

    if isempty(F)
        HV = 0;
        return;
    end

    % Remove dominated points
    F = F(getNonDominated(F),:);

    % Sort by first objective
    F = sortrows(F,1);

    HV = 0;
    previousY = reference(2);

    % Union of dominated rectangles
    for i = 1:size(F,1)

        width = reference(1)-F(i,1);
        height = max(0,previousY-F(i,2));

        HV = HV + width*height;

        previousY = min(previousY,F(i,2));

    end

end
