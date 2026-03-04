function main_validate_chassis_sec4()
%% =======================================================================
%  Section 4.1: Digital-Twin Validation for Chassis Bolt Co-Optimization
%  - Reliability (separation + fatigue) and economics (energy/tool/AGV)
%  - VA-Lite surrogate (RF/LSTM selectable)
%  - NSGA-II bi-objective: [Risk, Cost] with torque +-10% spec + unification
%  - Reproducible and self-contained; saves figures/CSVs under out/
%  NOTE:
%  This repository version is the organized release copy based on the
%  user-submitted Section 4.1 script used to support the manuscript.
% ========================================================================
clear; clc; close all;
rng(2025,'twister');
if ~exist('out','dir'), mkdir out; end

%% ========================= 0) Layout and bolt list ======================
WB=2700; Tf=1600; Tr=1600;
H_kn=330; H_cA=250; H_sf=150; H_sh=650; H_st=360;
xf=+WB/2; xr=-WB/2;

Bolts = table();
Bolts = addrow(Bolts,"Rear Tie Rod (L)","Rear",58, [xr, +Tr/2, H_kn]);
Bolts = addrow(Bolts,"Rear Tie Rod (R)","Rear",58, [xr, -Tr/2, H_kn]);
Bolts = addrow(Bolts,"Rear Shock Top (L)","Rear",58, [xr+120, +Tr/2-120, H_sh]);
Bolts = addrow(Bolts,"Rear Shock Top (R)","Rear",58, [xr+120, -Tr/2+120, H_sh]);
Bolts = addrow(Bolts,"Rear CtrlArm-FL","Rear",105,[xr+80,  +Tr/2-140, H_cA]);
Bolts = addrow(Bolts,"Rear CtrlArm-FR","Rear",105,[xr+80,  -Tr/2+140, H_cA]);
Bolts = addrow(Bolts,"Rear CtrlArm-RL","Rear",105,[xr-80,  +Tr/2-140, H_cA]);
Bolts = addrow(Bolts,"Rear CtrlArm-RR","Rear",105,[xr-80,  -Tr/2+140, H_cA]);
Bolts = addrow(Bolts,"Front Subframe-FL","Front",49,[xf-220, +Tf/2-180, H_sf]);
Bolts = addrow(Bolts,"Front Subframe-FR","Front",49,[xf-220, -Tf/2+180, H_sf]);
Bolts = addrow(Bolts,"Front Subframe-RL","Front",49,[xf-420, +Tf/2-180, H_sf]);
Bolts = addrow(Bolts,"Front Subframe-RR","Front",49,[xf-420, -Tf/2+180, H_sf]);
Bolts = addrow(Bolts,"Knuckle (FL)","Front",80,[xf, +Tf/2, H_kn]);
Bolts = addrow(Bolts,"Knuckle (FR)","Front",80,[xf, -Tf/2, H_kn]);
Bolts = addrow(Bolts,"Knuckle (RL proxy)","Rear",80,[xr, +Tr/2, H_kn]);
Bolts = addrow(Bolts,"Knuckle (RR proxy)","Rear",80,[xr, -Tr/2, H_kn]);
Bolts = addrow(Bolts,"Front Shock Top (L)","Front",25.5,[xf-120, +Tf/2-120, H_sh]);
Bolts = addrow(Bolts,"Front Shock Top (R)","Front",25.5,[xf-120, -Tf/2+120, H_sh]);
Bolts = addrow(Bolts,"Front Shock Lower (L)","Front",25.5,[xf-60,  +Tf/2-60,  H_cA+40]);
Bolts = addrow(Bolts,"Front Shock Lower (R)","Front",25.5,[xf-60,  -Tf/2+60,  H_cA+40]);
Bolts = addrow(Bolts,"Stabilizer Link (FL)","Front",85,[xf-180, +Tf/2-220, H_st]);
Bolts = addrow(Bolts,"Stabilizer Link (FR)","Front",85,[xf-180, -Tf/2+220, H_st]);
Bolts = addrow(Bolts,"Stabilizer Link (RL)","Rear", 85,[xr+180, +Tr/2-220, H_st]);
Bolts = addrow(Bolts,"Stabilizer Link (RR)","Rear", 85,[xr+180, -Tr/2+220, H_st]);
Bolts = addrow(Bolts,"Ball Joint (FL)","Front",50,[xf-40, +Tf/2-60, H_kn]);
Bolts = addrow(Bolts,"Ball Joint (FR)","Front",50,[xf-40, -Tf/2+60, H_kn]);

%% =================== 1) Synthetic scenes and labels =====================
Kscene = 120;
[FX,FY,FZ,TX,TY,TZ,F_mag,T_mag,cond] = synth_loads_from_layout(Bolts, Kscene);
torque_spec = repelem(Bolts.Torque_Nm, Kscene);
torque_data = torque_spec .* (1 + 0.05*randn(numel(torque_spec),1));

d=10; A_t=pi*(d/2)^2; S_e=450; S_ut=1040;
Calib = struct('K_fric',0.25,'beta',0.90,'gamma',0.40, ...
               'k_amp',0.20,'k_tors',0.03, ...
               'n_cycle_LUT',[5e2,5e3,3e4,5e3,1e4], ...
               'eta_f',0.6,'b_Basquin',-0.10,'sigmaF',1600);

Y = zeros(numel(torque_data),1);
for i=1:numel(torque_data)
    Ci = Calib; Ci.cond_i = cond(i);
    [~,~,Y(i)] = mechanics_model(torque_data(i), F_mag(i), T_mag(i), d, A_t, S_e, S_ut, Ci);
end
X = [FX,FY,FZ,F_mag,TX,TY,TZ,T_mag,cond, torque_data];

%% =================== 2) Train surrogate and optimize ====================
idx = randperm(numel(Y)); nTrain = round(0.8*numel(Y));
Train.X = X(idx(1:nTrain),:); Train.Y = Y(idx(1:nTrain));
Sur = trainVALite_chassis(Train.X, Train.Y);

lb = 0.90 * Bolts.Torque_Nm(:);
ub = 1.10 * Bolts.Torque_Nm(:);
objfun = @(tau) objective_risk_cost(tau, Bolts, Kscene, Sur, ...
    FX,FY,FZ,F_mag,TX,TY,TZ,T_mag,cond, d, A_t, S_e, S_ut);

opts = struct('nVars', numel(lb), 'popSize', 64, 'maxGen', 80);
[popFinal, objsFinal] = NSGAII_cont(objfun, lb, ub, opts);

F = objsFinal;
Fz = (F - min(F)) ./ max(1e-12,(max(F)-min(F)));
[~, kneeIdx] = min(sum(Fz.^2,2));
tau_star = popFinal(kneeIdx,:);

%% =================== 3) Export figures and tables =======================
fh1 = figure('Visible','off','Position',[60 60 680 520]);
plot(F(:,1), F(:,2), '.', 'MarkerSize',10); grid on; box on; hold on;
plot(F(kneeIdx,1), F(kneeIdx,2), 'rp', 'MarkerSize',12, 'LineWidth',1.8);
xlabel('System risk'); ylabel('Unit cost');
title('Sec.4.1 Chassis Co-Optimization: Pareto Front');
exportgraphics(fh1, fullfile('out','sec4_pareto.png'),'Resolution',300);
exportgraphics(fh1, fullfile('out','sec4_pareto.pdf'));

Trec = table(Bolts.Name, Bolts.System, Bolts.Torque_Nm, tau_star(:), ...
    'VariableNames', {'Bolt','System','Spec_Nm','Rec_Nm'});
writetable(Trec, fullfile('out','sec4_recommended_torques.csv'));
writematrix(F, fullfile('out','sec4_pareto_points.csv'));
fprintf('[DONE] Section 4.1 digital-twin artifacts exported to out/.\n');
end

%% ---------------- Helper functions (release copy) -----------------------
function T = addrow(T, name, sys, TNm, xyz)
if isempty(T)
  T = table(string(name), string(sys), TNm, xyz(1), xyz(2), xyz(3), ...
      'VariableNames', {'Name','System','Torque_Nm','X','Y','Z'});
else
  T = [T; {string(name), string(sys), TNm, xyz(1), xyz(2), xyz(3)}];
end
end

function [FX,FY,FZ,TX,TY,TZ,F_mag,T_mag,cond] = synth_loads_from_layout(Bolts, Kscene)
n_bolts = height(Bolts); N = n_bolts*Kscene;
FX=zeros(N,1); FY=zeros(N,1); FZ=zeros(N,1);
TX=zeros(N,1); TY=zeros(N,1); TZ=zeros(N,1);
F_mag=zeros(N,1); T_mag=zeros(N,1); cond=zeros(N,1);
multLUT = [1.0, 0.8, 1.6, 1.2, 1.4];
for b = 1:n_bolts
    baseF = 1500 + 20*abs(Bolts.Z(b));
    baseT = 60 + 0.08*abs(Bolts.Y(b));
    sysK = 1.0 + 0.1*(Bolts.System(b)=="Front");
    if contains(Bolts.Name(b),"Subframe"), sysK=sysK*1.15; end
    for k=1:Kscene
        idx=(b-1)*Kscene+k; c=randi(5); cond(idx)=c; mult=multLUT(c);
        FX(idx)=sysK*mult*(0.2*baseF)*(0.5+rand());
        FY(idx)=sysK*mult*(0.2*baseF)*(0.5+rand());
        FZ(idx)=sysK*mult*(0.6*baseF)*(0.5+rand());
        F_mag(idx)=hypot(hypot(FX(idx),FY(idx)),FZ(idx));
        TX(idx)=sysK*mult*(0.2*baseT)*(0.5+rand());
        TY(idx)=sysK*mult*(0.2*baseT)*(0.5+rand());
        TZ(idx)=sysK*mult*(0.6*baseT)*(0.5+rand());
        T_mag(idx)=hypot(hypot(TX(idx),TY(idx)),TZ(idx))*1e3;
    end
end
end

function [ok, sep_flag, p_reject, p_fail] = mechanics_model( ...
    T_Nm, Fmag_N, Tmag_Nmm, d_mm, A_t_mm2, S_e_MPa, S_ut_MPa, P)
if ~isfield(P,'K_fric'),P.K_fric=0.25;end
if ~isfield(P,'beta'),  P.beta=0.90;  end
if ~isfield(P,'gamma'), P.gamma=0.40; end
if ~isfield(P,'k_amp'), P.k_amp=0.20; end
if ~isfield(P,'k_tors'),P.k_tors=0.03;end
if ~isfield(P,'n_cycle_LUT'),P.n_cycle_LUT=[5e2 5e3 3e4 5e3 1e4];end
if ~isfield(P,'eta_f'), P.eta_f=0.6;  end
if ~isfield(P,'b_Basquin'),P.b_Basquin=-0.10; end
if ~isfield(P,'sigmaF'), P.sigmaF=min(1.2*S_ut_MPa,1600); end
if ~isfield(P,'cond_i'), P.cond_i=2;  end
ci = max(1,min(5,round(P.cond_i)));
Fp_N  = (T_Nm*1000) / max(1e-6,(P.K_fric*d_mm));
sigma = (P.k_amp*Fmag_N) / max(1e-6,A_t_mm2);
tau   = (16*(P.k_tors*Tmag_Nmm)) / max(1e-6,(pi*d_mm^3));
sigma_vm = sqrt(sigma.^2 + 3*tau.^2);
sep_flag  = (Fmag_N > P.beta*Fp_N);
g = (sigma_vm / S_e_MPa) + P.gamma*double(sep_flag);
p_reject = 1./(1 + exp(-8*(g - 1)));
ok = (sigma_vm < S_e_MPa) && ~sep_flag;
N_cycles = P.n_cycle_LUT(ci);
S_a = sigma_vm / sqrt(2);
Nf = (P.sigmaF ./ max(1e-6,S_a)).^(1/abs(P.b_Basquin));
D  = N_cycles ./ max(1e-6,Nf);
p_fail = 1 - exp(-P.eta_f * D);
end

function Sur = trainVALite_chassis(X, Y)
try
  Sur.type='rf';
  Sur.model = TreeBagger(60, X, Y, 'Method','regression', 'OOBPrediction','off','MinLeafSize',8);
catch
  Phi=[ones(size(X,1),1) X]; Sur.type='linear'; Sur.W = Phi\Y;
end
end

function yhat = predictVALite_chassis(Sur, X)
switch Sur.type
  case 'rf', yhat = predict(Sur.model, X);
  otherwise, Phi=[ones(size(X,1),1) X]; yhat = Phi*Sur.W;
end
yhat = max(0,min(1,yhat));
end

function rc = objective_risk_cost(tau, Bolts, Kscene, Sur, FX,FY,FZ,F_mag,TX,TY,TZ,T_mag,cond, d, A_t, S_e, S_ut)
n_bolts = height(Bolts); Ntot = numel(F_mag);
tau_rep = repelem(tau(:), Kscene);
Xcand = [FX,FY,FZ,F_mag,TX,TY,TZ,T_mag,cond, tau_rep];
rej_pred = predictVALite_chassis(Sur, Xcand);
sep_flag = false(Ntot,1);
for i=1:Ntot
    [~,sep_flag(i)] = mechanics_model(tau_rep(i), F_mag(i), T_mag(i), d, A_t, S_e, S_ut, struct());
end
reject_mean = mean(reshape(rej_pred, Kscene, n_bolts), 1);
risk = mean(reject_mean) + 0.1*mean(reshape(sep_flag, Kscene, n_bolts), 'all');
energy_cost = 0.10; tool_wear_rate = 0.40; handling_cost = 1.00;
cost_per_bolt = energy_cost*(tau(:)) + tool_wear_rate*(tau(:).^2)/max(1,mean(tau)) + handling_cost;
cost = mean(cost_per_bolt) + 0.08*(std(tau)/max(1e-6,mean(tau)));
rc = [risk, cost];
end

function [pop, objs] = NSGAII_cont(objfun, lb, ub, opts)
nVars=opts.nVars; popSize=opts.popSize; maxGen=opts.maxGen;
pc=0.9; pm=1/nVars;
pop = lb' + rand(popSize,nVars).*(ub'-lb');
objs = zeros(popSize,2);
for i=1:popSize, objs(i,:)=objfun(pop(i,:)); end
for g=1:maxGen
  [rank,crowd]=ndSort(objs); mating=zeros(popSize,nVars);
  for i=1:popSize
    a=randi(popSize); b=randi(popSize);
    if (rank(a)<rank(b)) || (rank(a)==rank(b) && crowd(a)>crowd(b)), mating(i,:)=pop(a,:); else, mating(i,:)=pop(b,:); end
  end
  off=zeros(size(mating));
  for i=1:popSize
    if rand<pc, a=randi(popSize); b=randi(popSize); off(i,:)=SBX(mating(a,:),mating(b,:)); else, off(i,:)=mating(i,:); end
    off(i,:)=polyMut(off(i,:), pm, lb', ub');
  end
  off = min(max(off, lb'), ub'); offObj=zeros(popSize,2);
  for i=1:popSize, offObj(i,:)=objfun(off(i,:)); end
  cPop=[pop;off]; cObj=[objs;offObj]; [rank,crowd]=ndSort(cObj);
  newPop=zeros(popSize,nVars); newObj=zeros(popSize,2); cnt=0; fr=1;
  while cnt<popSize
    idx=find(rank==fr);
    if cnt+numel(idx)<=popSize
      pick = idx(:); newPop(cnt+1:cnt+numel(pick), :) = cPop(pick,:); newObj(cnt+1:cnt+numel(pick), :) = cObj(pick,:); cnt=cnt+numel(pick);
    else
      [~,ord]=sort(crowd(idx),'descend'); need=popSize-cnt; pick=idx(ord(1:need));
      newPop(cnt+1:popSize,:)=cPop(pick,:); newObj(cnt+1:popSize,:)=cObj(pick,:); cnt=popSize;
    end
    fr=fr+1;
  end
  pop=newPop; objs=newObj;
end
end

function c = SBX(p1,p2)
n=numel(p1); c=zeros(1,n); nc=21;
for i=1:n
  if rand<0.5
    u=rand; if u<=0.5, beta=(2*u)^(1/(nc+1)); else, beta=(1/(2*(1-u)))^(1/(nc+1)); end
    c(i)=0.5*((1+beta)*p1(i) + (1-beta)*p2(i));
  else
    c(i)=p1(i);
  end
end
end

function m = polyMut(x, pm, lb, ub)
n=numel(x); nc=21; m=x; span=ub-lb;
for i=1:n
  if rand<pm
    u=rand; if u<=0.5, delta=(2*u)^(1/(nc+1))-1; else, delta=1-(2*(1-u))^(1/(nc+1)); end
    m(i)=x(i)+delta*0.10*span(i);
  end
end
end

function [rank,crowd]=ndSort(F)
n=size(F,1); rank=zeros(n,1); domCnt=zeros(n,1); domSet=cell(n,1);
for i=1:n
  for j=i+1:n
    if all(F(i,:)<=F(j,:)) && any(F(i,:)<F(j,:))
        domSet{i}=[domSet{i} j]; domCnt(j)=domCnt(j)+1;
    elseif all(F(j,:)<=F(i,:)) && any(F(j,:)<F(i,:))
        domSet{j}=[domSet{j} i]; domCnt(i)=domCnt(i)+1;
    end
  end
end
front=find(domCnt==0); r=1; rank(front)=r;
while ~isempty(front)
  nxt=[];
  for i=1:numel(front)
    ds=domSet{front(i)};
    for j=1:numel(ds)
      domCnt(ds(j))=domCnt(ds(j))-1;
      if domCnt(ds(j))==0, nxt=[nxt ds(j)]; rank(ds(j))=r+1; end
    end
  end
  front=nxt; r=r+1;
end
crowd=zeros(n,1);
for rr=1:max(rank)
  I=find(rank==rr); if numel(I)<=2, crowd(I)=inf; continue; end
  for m=1:size(F,2)
    [vals,ord]=sort(F(I,m));
    crowd(I(ord(1)))=inf; crowd(I(ord(end)))=inf;
    rngV=vals(end)-vals(1); if rngV<1e-12, rngV=1; end
    for j=2:numel(ord)-1
      crowd(I(ord(j)))=crowd(I(ord(j))) + (vals(j+1)-vals(j-1))/rngV;
    end
  end
end
end
