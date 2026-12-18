function analyze_results
root=fileparts(mfilename('fullpath'));cd(root); out=fullfile(root,'results'); fig=fullfile(root,'figures');if ~exist(fig,'dir'),mkdir(fig);end
R=readtable(fullfile(out,'robustness.csv'),'TextType','string'); D=load(fullfile(root,'original','FinalComparison.mat'));
names=["PD" "rNSGAII" "AGEMOEAII" "SMPSO"]; colors=[.1 .1 .1;.05 .4 .7;.8 .3 .08;.1 .6 .4];
set(groot,'defaultFigureVisible','off','defaultAxesFontName','Times New Roman','defaultAxesFontSize',12);
% Paired seed sign-flip tests; identical seed labels are treated as blocks.
H=zeros(5,3); prs={}; P=[];
for a=1:3
 for s=1:5
  r=D.allResults{a,s};H(s,a)=r.HV;
  F=r.ParetoObjectives;
  for k=1:size(F,1),prs(end+1,:)={names(a+1),r.seed,F(k,1),F(k,2)};end %#ok<AGROW>
 end
end
writetable(cell2table(prs,'VariableNames',{'Algorithm','Seed','ITAE','Energy_J'}),fullfile(out,'pareto_points.csv'));
HS=table(names(2:4)',mean(H)',std(H)',median(H)','VariableNames',{'Algorithm','MeanHV','SDHV','MedianHV'});writetable(HS,fullfile(out,'hv_summary.csv'));
pairs=nchoosek(1:3,2); pv=zeros(3,1);
for k=1:3
 d=H(:,pairs(k,1))-H(:,pairs(k,2)); vals=zeros(32,1);
 for b=0:31,sg=2*bitget(b,1:5)'-1; vals(b+1)=mean(sg.*d);end
 pv(k)=mean(abs(vals)>=abs(mean(d))-1e-12);
end
[sp,ix]=sort(pv); adj=cummax(min(1,sp.*(3:-1:1)'));ph=zeros(3,1);ph(ix)=adj;
HP=table(names(pairs(:,1)+1)',names(pairs(:,2)+1)',pv,ph,'VariableNames',{'AlgorithmA','AlgorithmB','ExactPairedP','HolmP'});writetable(HP,fullfile(out,'hv_tests.csv'));
% Count failures first; energy comparisons use common feasible cases only.
rr={};
for f=1:4
 for a=1:4
  T=R(R.Family==f & R.Controller==names(a),:);ok=T.Feasible==1; n=height(T); phat=mean(ok);z=1.95996398454;den=1+z*z/n;cen=(phat+z*z/(2*n))/den;half=z*sqrt(phat*(1-phat)/n+z*z/(4*n*n))/den;
  rr(end+1,:)={f,names(a),n,sum(T.Completed),sum(T.Safe),sum(ok),sum(isfinite(T.Recovery_s)),median(T.Energy_J(ok)),median(T.ITAE(ok)),median(T.Recovery_s(ok)),'n/a'}; %#ok<AGROW>
  if f==4,rr{end,end}=sprintf('%.4f to %.4f',cen-half,cen+half);end
 end
end
SS=cell2table(rr,'VariableNames',{'Family','Controller','N','Completed','Safe','Feasible','Recovered','MedianFeasibleEnergy_J','MedianFeasibleITAE','MedianFeasibleRecovery_s','Wilson95_Feasibility'});writetable(SS,fullfile(out,'robustness_summary.csv'));
rng(20261105,'twister'); br={}; B=R(R.Family==4 & R.Controller=="PD",:);
for a=2:4
 T=R(R.Family==4 & R.Controller==names(a),:);assert(isequal(T.Scenario,B.Scenario));
 ok=T.Feasible==1 & B.Feasible==1;
 delta=100*(B.Energy_J(ok)-T.Energy_J(ok))./B.Energy_J(ok);
 de=100*(T.ITAE(ok)-B.ITAE(ok))./B.ITAE(ok); n=numel(delta);
 if n>0,ix=randi(n,n,10000);ci=prctile(mean(delta(ix),1),[2.5 97.5]);else,ci=[NaN NaN];end
 br(end+1,:)={names(a),n,mean(delta),ci(1),ci(2),mean(de),sum(T.Feasible==1 & B.Feasible==0),sum(T.Feasible==0 & B.Feasible==1)}; %#ok<AGROW>
end
BS=cell2table(br,'VariableNames',{'Controller','JointFeasibleN','MeanEnergySaving_pct','CI95Low_pct','CI95High_pct','MeanITAEIncrease_pct','OnlyOptimizedFeasible','OnlyBaselineFeasible'});writetable(BS,fullfile(out,'paired_uncertainty.csv'));
f=figure('Position',[100 100 700 340]);tiledlayout(1,2,'Padding','compact');nexttile;hold on
for a=1:3
 F=[];for s=1:5,F=[F;D.allResults{a,s}.ParetoObjectives];end %#ok<AGROW>
 scatter(F(:,1),F(:,2),12,colors(a+1,:),'filled','DisplayName',names(a+1));
end
scatter(.016618038,9.3171354,50,'k','p','filled','DisplayName','PD'); xlabel('Pitch ITAE (rad s^2)');ylabel('Battery energy (J)');legend('Location','northeast');grid on
nexttile;hold on
for a=1:3,scatter(a*ones(5,1),H(:,a),25,colors(a+1,:),'filled');end
xlim([.5 3.5]);xticks(1:3);xticklabels(names(2:4));ylabel('Raw hypervolume (rad s^2 J)');grid on
saveplot(f,fig,'nominal_pareto');
f=figure('Position',[100 100 700 500]);tiledlayout(2,2,'Padding','compact');
fields={'Pitch_rad','Position_m','Current_A','BatteryEnergy_J'};yl={'Pitch (deg)','Position (m)','Motor current (A)','Battery energy (J)'};
for k=1:4
 nexttile;hold on
 for a=1:4
  T=readtable(fullfile(out,'push_trace_'+names(a)+'.csv'));v=T.(fields{k});if k==1,v=rad2deg(v);end
  plot(T.Time_s,v,'Color',colors(a,:),'LineWidth',1.1,'DisplayName',names(a));
 end
 xline(2,':','HandleVisibility','off','Color',[.4 .4 .4]);xline(2.2,':','HandleVisibility','off','Color',[.4 .4 .4]);xlabel('Time (s)');ylabel(yl{k});grid on
 if k==1,legend('Location','best');end
end
saveplot(f,fig,'push_response');
f=figure('Position',[100 100 700 340]);tiledlayout(1,2,'Padding','compact');nexttile
A=zeros(4,4);for fam=1:4,for a=1:4,T=R(R.Family==fam & R.Controller==names(a),:);A(fam,a)=100*mean(T.Feasible);end,end
bars=bar(A);for a=1:4,bars(a).FaceColor=colors(a,:);end
xticklabels({'Tilt/payload','Push','Motor','Joint random'});ylabel('Feasible cases (%)');ylim([0 105]);legend(names,'Location','southoutside','NumColumns',2);grid on
nexttile;errorbar(1:3,BS.MeanEnergySaving_pct,BS.MeanEnergySaving_pct-BS.CI95Low_pct,BS.CI95High_pct-BS.MeanEnergySaving_pct,'ko','LineWidth',1.2);xlim([.5 3.5]);xticks(1:3);xticklabels(names(2:4));ylabel('Mean paired energy saving (%)');title({'Jointly feasible random cases','Bootstrap 95% CI'},'FontSize',11);grid on
saveplot(f,fig,'robustness_comparison');
f=figure('Position',[100 100 700 360]);hold on
for a=1:4
 T=R(R.Family==1 & R.Controller==names(a),:);plot(T.Scenario,T.PeakPitch_deg,'o-','Color',colors(a,:),'DisplayName',names(a));
end
yline(15,'r--','Pitch limit');xlabel('Tilt/payload scenario ID');ylabel('Peak absolute pitch (deg)');legend('Location','best');grid on;saveplot(f,fig,'tilt_envelope');
disp(SS);disp(BS);disp(HP);fprintf('Maximum absolute energy residual: %.9g J\n',max(abs(R.EnergyResidual_J)));
end
function saveplot(f,folder,name)
set(f,'Color','w');set(findall(f,'Type','axes'),'Color','w','XColor','k','YColor','k','GridColor',[.6 .6 .6]);set(findall(f,'Type','text'),'Color','k');set(findall(f,'Type','legend'),'Color','w','TextColor','k','EdgeColor',[.7 .7 .7]);
exportgraphics(f,fullfile(folder,[name '.png']),'Resolution',300,'BackgroundColor','white');exportgraphics(f,fullfile(folder,[name '.pdf']),'ContentType','vector','BackgroundColor','white');close(f);
end
