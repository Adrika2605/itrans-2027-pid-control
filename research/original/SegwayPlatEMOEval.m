
function [PopDec,PopObj,PopCon] = SegwayPlatEMOEval(PopDec)
% V1.3.4 - Corrected Segway Fitness Evaluation
%
% F1 = Pitch ITAE
% F2 = Modelled battery energy
%
% Constraints: G <= 0 is feasible
% Applies equal penalties to infeasible candidates

%% 1. EVALUATE CANDIDATES

[PopObj,PopCon] = SegwayFitness(PopDec,3,0);

%% 2. CALCULATE CONSTRAINT VIOLATION

violation = sum(max(PopCon,0),2);

% Identify infeasible candidates
infeasible = violation > 1e-6;

%% 3. APPLY CONSTRAINT PENALTIES

% Initialize penalty for every candidate
penalty = zeros(size(PopObj,1),1);

% Only infeasible candidates receive a penalty
if any(infeasible)

    penalty(infeasible) = ...
        1e3*(1 + violation(infeasible));

end

% Apply penalty to both objectives
PopObj = PopObj + repmat(penalty,1,2);

end
