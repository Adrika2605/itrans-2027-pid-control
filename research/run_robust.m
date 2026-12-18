function run_robust
root=fileparts(mfilename('fullpath')); cd(root); addpath(root); addpath(fullfile(root,'original'));
out=fullfile(root,'results'); if ~exist(out,'dir'),mkdir(out);end
diary(fullfile(out,'execution.log'));
fprintf('Executed %s on MATLAB %s\n',datestr(now,30),version);
D=load(fullfile(root,'original','SelectedControllers.mat')); C=D.selectedControllers;
names=["PD";string(C.Algorithm)]; K=[260 0 40;C.Kp C.Ki C.Kd];
% Confirm copied extension retains original nominal behavior before tests.
nominal=zeros(4,7);
for a=1:4
 [f,g]=SegwayFitness(K(a,:),3,0); [fn,gn]=RobustFitness(K(a,:),3,0);
 assert(max(abs(f-fn)./max(abs(f),1e-12))<1e-5,'Nominal regression failed');
 assert(max(abs(g-gn))<1e-4,'Constraint regression failed');
 nominal(a,:)=[f fn max(abs(f-fn)) max(g) max(gn)];
end
NT=array2table(nominal,'VariableNames',{'OriginalITAE','OriginalEnergy_J','ExtendedITAE','ExtendedEnergy_J','MaxAbsoluteDifference','OriginalMaxG','ExtendedMaxG'});
NT=addvars(NT,names,'Before',1,'NewVariableNames','Controller');writetable(NT,fullfile(out,'nominal_regression.csv'));
% Each explicit scenario is fixed before observing results. Push impulse = peak*duration/2.
S=[]; id=0;
for tilt=[-8 -5 -3 3 5 8]
 for payload=[0 10 20]
  id=id+1; S=[S;id 1 tilt payload 0 1 1 1 1]; %#ok<AGROW>
 end
end
for force=[-100 -50 50 100]
 for payload=[0 20]
  id=id+1; S=[S;id 2 3 payload force 1 1 1 1]; %#ok<AGROW>
 end
end
motor=[1.25 1 1 1;1 1 .85 1;1 1 1 .85;1.25 1 .85 .85];
for m=1:size(motor,1)
 for payload=[0 20]
  id=id+1; S=[S;id 3 3 payload 0 motor(m,:)]; %#ok<AGROW>
 end
end
% Shared draws isolate controller differences; scenario sampling is not optimizer replication.
rng(20261104,'twister'); U=rand(100,8);
for k=1:100
 id=id+1; S=[S;id 4 -5+10*U(k,1) 20*U(k,2) -100+200*U(k,3) 1+.3*U(k,4) .9+.2*U(k,5) .85+.15*U(k,6) .85+.15*U(k,7)]; %#ok<AGROW>
end
ST=array2table(S,'VariableNames',{'Scenario','Family','Tilt_deg','Payload_kg','PushPeak_N','Rscale','Lscale','Kscale','Vscale'});
writetable(ST,fullfile(out,'scenarios.csv')); save(fullfile(out,'design.mat'),'S','U','K','names');
rows={}; traces=cell(size(S,1),4);
for s=1:size(S,1)
 cfg=struct('pushPeak',S(s,5),'Rscale',S(s,6),'Lscale',S(s,7),'Kscale',S(s,8),'Vscale',S(s,9));
 for a=1:4
  [f,g,r]=RobustFitness(K(a,:),S(s,3),S(s,4),cfg);
  assert(isfield(r,'t'),'Solver failed without trace in scenario %d controller %d: %s',s,a,r.reason);
  rows(end+1,:)={s,S(s,2),names(a),f(1),f(2),r.completed,r.safe,r.passed,r.terminalSettled,r.recovery,r.peakPitchDeg,r.peakPosition,r.peakVelocity,r.peakCurrent,r.peakVoltage,r.finalPosition,r.finalVelocity,r.finalPitchDeg,max(g),r.energyResidual,r.externalWork,r.t(end)}; %#ok<AGROW>
  traces{s,a}=r;
 end
 if mod(s,10)==0, fprintf('Completed %d/%d scenarios\n',s,size(S,1));end
end
R=cell2table(rows,'VariableNames',{'Scenario','Family','Controller','ITAE','Energy_J','Completed','Safe','Feasible','TerminalSettled','Recovery_s','PeakPitch_deg','PeakPosition_m','PeakVelocity_mps','PeakCurrent_A','PeakVoltage_V','FinalPosition_m','FinalVelocity_mps','FinalPitch_deg','MaxG','EnergyResidual_J','ExternalWork_J','EndTime_s'});
writetable(R,fullfile(out,'robustness.csv'));save(fullfile(out,'robustness.mat'),'R','ST','traces','K','names','-v7.3');
% Convergence: nominal, largest initial tilt, push, combined motor, first random case.
checks=[10 18 26 34 35]; cr={};
for s=checks
 for a=1:4
  cfg=struct('pushPeak',S(s,5),'Rscale',S(s,6),'Lscale',S(s,7),'Kscale',S(s,8),'Vscale',S(s,9),'MaxStep',.0015,'RelTol',1e-9,'AbsTol',1e-11);
  [f,g,r]=RobustFitness(K(a,:),S(s,3),S(s,4),cfg); old=traces{s,a};
  cr(end+1,:)={s,names(a),abs(f(1)-old.ITAE),abs(f(2)-old.energy),r.passed==old.passed,abs(r.energyResidual)}; %#ok<AGROW>
 end
end
CT=cell2table(cr,'VariableNames',{'Scenario','Controller','ITAE_AbsoluteDifference','EnergyAbsoluteDifference_J','FeasibilityAgrees','EnergyResidual_J'});writetable(CT,fullfile(out,'convergence.csv'));
% Portable time histories for representative 100 N, 20 kg case.
for a=1:4
 r=traces{26,a}; T=array2table([r.t r.z(:,1:4) r.z(:,6:7) r.voltage],'VariableNames',{'Time_s','Position_m','Velocity_mps','Pitch_rad','PitchRate_radps','Current_A','BatteryEnergy_J','Voltage_V'});
 writetable(T,fullfile(out,'push_trace_'+names(a)+'.csv'));
end
fprintf('Completed %d robustness simulations and 20 convergence reruns.\n',height(R));diary off
end
