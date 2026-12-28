function futsal_study_part1(mode,opts)
%FUTSAL_STUDY_PART1  Robot Futsal control study, part 1 (final consolidated version).
%
%   ARMS  R  existing-style open-loop mapping      P  PID (speed + yaw loops)
%         F  Fuzzy-PI (standalone fuzzy)           PL PID + plain slew limiter
%         H1 PID + Fuzzy supervisor (acceleration limit, steering gain)
%
%   ALL parameters in nominalParams() are ASSUMED, not measured. Gains are
%   initial values (tuning is part 2): do not read rankings as final.
%
%   MODES
%     futsal_study_part1                 default 'all': reuse saved models/results if they
%                                        exist, compute only what is missing, then SHOW figures
%     futsal_study_part1('plot')         only redraw the figures from saved results
%     futsal_study_part1('force')        rebuild models and recompute everything
%     futsal_study_part1('open',struct('arm','H1','scenario','slalom'))
%                                        open one saved model; press Run in Simulink
%   OPTIONS (second argument, struct): nMC (20), outDir ('futsal_results'),
%     mcScenario ('slalom'), savePNG (false)
%
%   REQUIREMENTS  Simulink, Fuzzy Logic Toolbox (sugfis), MATLAB R2020a+.

if nargin < 1 || isempty(mode), mode = 'all'; end
if nargin < 2, opts = struct; end
if isstruct(mode), opts = mode; mode = 'all'; end      % older calling style
opts = setdef(opts,'nMC',20);
opts = setdef(opts,'outDir','futsal_results');
opts = setdef(opts,'mcScenario','slalom');
opts = setdef(opts,'savePNG',false);
if isfield(opts,'openArm')                      % older calling style
    mode = 'open'; opts.arm = opts.openArm;
    if isfield(opts,'openScenario'), opts.scenario = opts.openScenario; end
end
assert(license('test','Simulink') || exist('new_system')>0,'Simulink is required.'); %#ok<EXIST>
assert(exist('sugfis','file')>0,'Fuzzy Logic Toolbox (sugfis, R2018b+) is required.');
if ~exist(opts.outDir,'dir'), mkdir(opts.outDir); end
setappdata(0,'futsalSave',opts.savePNG);
force = strcmp(mode,'force');
fprintf('== Futsal simulation study, part 1 (mode: %s) ==\n',mode);

arms  = {'R','P','F','PL','H1'};
armNm = {'Existing (open-loop)','PID','Fuzzy-PI','PID + slew limit','PID + Fuzzy supervisor'};
scNames = {'launch','reversal','sharp_turn','spot_turn','slalom','ball_hit'};
nomFile = fullfile(opts.outDir,'nominal_results.mat');
mcFile  = fullfile(opts.outDir,'montecarlo_results.mat');

% stale copies of the models would shadow the saved ones: close them
for a = 1:numel(arms)
    if bdIsLoaded(['futsal_' arms{a}]), close_system(['futsal_' arms{a}],0); end
end
addpath(fullfile(pwd,opts.outDir),'-begin');

% ---- parameters, fuzzy systems (stored in a MAT file the models read themselves) ----
p = nominalParams();
assignin('base','p',p);
fisLoop = makeLoopFIS(); fisSup = makeSupervisorFIS();
writeFuzzyHelpers(opts.outDir,fisLoop,fisSup);
scn = struct;
for k = 1:numel(scNames), scn.(scNames{k}) = scenario(scNames{k},p); end
writeWorkspaceMat(opts.outDir,p,fisLoop,fisSup,scn.sharp_turn);

if strcmp(mode,'plot')
    plotFromSaved(opts,arms,armNm,p,scNames,scn,nomFile,mcFile); return
end

% ---- make sure every model exists and is self-sufficient (no rebuild if already saved) ----
for a = 1:numel(arms)
    f = fullfile(opts.outDir,['futsal_' arms{a} '.slx']);
    if force || ~exist(f,'file')
        buildModel(arms{a},opts.outDir); fprintf('  built   futsal_%s\n',arms{a});
    else
        load_system(fullfile(opts.outDir,['futsal_' arms{a}]));
        setInitFcn(['futsal_' arms{a}],opts.outDir);
        save_system(['futsal_' arms{a}]); close_system(['futsal_' arms{a}]);
        fprintf('  reused  futsal_%s\n',arms{a});
    end
end

if strcmp(mode,'open')
    if ~isfield(opts,'arm'), opts.arm = 'P'; end
    if ~isfield(opts,'scenario'), opts.scenario = 'sharp_turn'; end
    sc = scn.(opts.scenario);
    assignin('base','cmdTS',sc.cmdTS); assignin('base','FdTS',sc.FdTS);
    mdlName = ['futsal_' opts.arm];
    open_system(fullfile(pwd,opts.outDir,mdlName));
    set_param(mdlName,'StopTime',num2str(sc.T));
    fprintf('Opened %s, scenario "%s" (%g s). Press Run.\n',mdlName,opts.scenario,sc.T);
    fprintf('After Run:  D = squeeze(logS.Data); plot(logS.Time, D(:,1))   %% speed v\n');
    return
end

% ---- nominal runs (skipped if already saved) ----
if force || ~exist(nomFile,'file')
    fprintf('Nominal runs...\n');
    R = struct; M = struct;
    for s = 1:numel(scNames)
        for a = 1:numel(arms)
            out = runCase(['futsal_' arms{a}],p,scn.(scNames{s}));
            R.(scNames{s}).(arms{a}) = parseLog(out,p);
            M.(scNames{s}).(arms{a}) = metrics(R.(scNames{s}).(arms{a}),scn.(scNames{s}),p);
        end
        fprintf('  scenario %-10s done\n',scNames{s});
    end
    save(nomFile,'R','M','p','arms','scNames');
    writeMetricsTable(M,arms,scNames,fullfile(opts.outDir,'nominal_metrics.csv'));
else
    fprintf('Nominal results already saved: reused.\n');
end

% ---- Monte-Carlo (skipped if already saved) ----
if opts.nMC > 0 && (force || ~exist(mcFile,'file'))
    S = load(nomFile);
    fprintf('Monte-Carlo (%d samples, scenario %s)...\n',opts.nMC,opts.mcScenario);
    mc = monteCarlo(arms,p,scn.(opts.mcScenario),opts.nMC,S.M.(opts.mcScenario)); %#ok<NASGU>
    save(mcFile,'mc','arms');
elseif exist(mcFile,'file')
    fprintf('Monte-Carlo results already saved: reused.\n');
end

plotFromSaved(opts,arms,armNm,p,scNames,scn,nomFile,mcFile);
fprintf('Done. Figures are open in MATLAB; data in %s\n',fullfile(pwd,opts.outDir));
end

function plotFromSaved(opts,arms,armNm,p,scNames,scn,nomFile,mcFile)
assert(exist(nomFile,'file')>0,'No saved results yet: run futsal_study_part1 first.');
close(findall(0,'Type','figure','Tag','futsal'));
S = load(nomFile); st = style(); od = opts.outDir;
figLaunch(S.R.launch,arms,armNm,p,st,od);
figReversal(S.R.reversal,arms,armNm,p,st,od);
figTurn(S.R.sharp_turn,arms,armNm,p,st,od);
figDisturbance(S.R.ball_hit,arms,armNm,scn.ball_hit,p,st,od);
figHeatmap(S.M,arms,armNm,scNames,st,od);
if exist(mcFile,'file')
    T = load(mcFile); figRobustness(T.mc,arms,armNm,opts.mcScenario,st,od);
end
end

function writeFuzzyHelpers(outDir,fisLoop,fisSup)
% The fuzzy blocks read their FIS from futsal_fis.mat next to these files, so a
% model needs nothing in the MATLAB workspace to evaluate them.
save(fullfile(outDir,'futsal_fis.mat'),'fisLoop','fisSup');
specs = {'fuzEvalLoop','fisLoop'; 'fuzEvalSup','fisSup'};
for k = 1:size(specs,1)
    fid = fopen(fullfile(outDir,[specs{k,1} '.m']),'w');
    fprintf(fid,'function y = %s(u)\n',specs{k,1});
    fprintf(fid,'persistent fis\n');
    fprintf(fid,'if isempty(fis)\n');
    fprintf(fid,'    d = fileparts(mfilename(''fullpath''));\n');
    fprintf(fid,'    S = load(fullfile(d,''futsal_fis.mat''));\n');
    fprintf(fid,'    fis = S.%s;\n',specs{k,2});
    fprintf(fid,'end\n');
    fprintf(fid,'y = evalfis(fis,u(:)'');\n');
    fprintf(fid,'y = y(:);\n');
    fprintf(fid,'end\n');
    fclose(fid);
end
addpath(fullfile(pwd,outDir),'-begin');
clear fuzEvalLoop fuzEvalSup
end

%% ======================================================================
%  PARAMETERS  (ALL ASSUMED - REPLACE WITH MEASURED VALUES WHEN AVAILABLE)
%  ======================================================================
function p = nominalParams()
% Supply / motor / driver
p.Voc = 7.4;    % V   battery open-circuit voltage          (ASSUMED)
p.Rb  = 0.15;   % Ohm battery internal resistance           (ASSUMED)
p.R   = 2.5;    % Ohm motor armature resistance             (ASSUMED)
p.L   = 1e-3;   % H   motor armature inductance             (ASSUMED)
p.Kt  = 0.0175; % N*m/A motor torque constant               (ASSUMED)
p.Ke  = 0.0175; % V*s/rad back-EMF constant                 (ASSUMED)
p.G   = 10;     % -    gear ratio                           (ASSUMED)
p.eta = 0.8;    % -    gearbox efficiency                   (ASSUMED)
p.db  = 0.08;   % -    driver/motor duty dead-band          (ASSUMED)
p.mmL = 1.0;    % -    left  motor gain mismatch factor     (ASSUMED)
p.mmR = 1.0;    % -    right motor gain mismatch factor     (ASSUMED)
% Chassis
p.r   = 0.035;  % m    wheel radius                         (ASSUMED)
p.b   = 0.18;   % m    track width                          (ASSUMED)
p.m   = 2.0;    % kg   mass                                 (ASSUMED)
p.Iz  = 0.02;   % kg*m^2 yaw inertia                        (ASSUMED)
p.Jw  = 1.1e-4; % kg*m^2 rotor+gear+wheel inertia at wheel  (ASSUMED)
p.mu  = 0.5;    % -    tyre-floor friction coefficient      (ASSUMED)
p.cv  = 1.0;    % N*s/m viscous drag                        (ASSUMED)
p.Fc  = 0.3;    % N    Coulomb rolling resistance           (ASSUMED)
p.cw  = 0.01;   % N*m*s/rad yaw viscous                     (ASSUMED)
p.Tcw = 0.01;   % N*m  yaw Coulomb                          (ASSUMED)
p.vs  = 0.02;   % m/s  tanh smoothing, translation
p.ws  = 0.1;    % rad/s tanh smoothing, yaw
% Communication / sensing (S2: wheel-speed based measurement)
p.tdelay = 0.04;  % s  command latency                      (ASSUMED)
p.sigv = 0.01;  p.sigw = 0.03;   % measurement noise std     (ASSUMED)
p.qv   = 0.005; p.qw   = 0.01;   % quantisation steps        (ASSUMED)
p.seed = 11;
% Timing
p.Ts = 2e-4;    % s plant solver step (fixed-step ode4)
p.Tc = 0.01;    % s controller sample time (multiple of Ts)
% Operator command limits and shaping
p.vmax = 1.0;   % m/s    full-stick speed command
p.wmax = 6.0;   % rad/s  full-stick yaw-rate command
p.avmax = 3.0;  % m/s^2  max commanded acceleration
p.awmax = 30;   % rad/s^2 max commanded yaw acceleration
p.aPL   = 0.7;  % -      fixed fraction of avmax used by PL arm
p.Ks    = 30;   % 1/s    slew-limiter tracking gain
% Controller gains: [P I D N]  (INITIAL values, tuned in part 2)
p.pidv = [0.8  5.0  0.01  50];
p.pidw = [0.08 0.5  0.001 50];
% Fuzzy-PI scaling: [Ge Gde Gdu]
p.fzv = [2.5  0.15  5.0];
p.fzw = [0.3  0.012 2.5];
% Derived
p = derive(p);
% Open-loop feed-forward gains of arm R: fixed from NOMINAL values
vfull = p.Voc*p.r/(p.G*p.Ke);          % no-load speed at full duty
p.kffv = 1/vfull;
p.kffw = p.b/(2*vfull);
end

function p = derive(p)
p.meq  = p.m  + 2*p.Jw/p.r^2;
p.Ieq  = p.Iz + 2*p.Jw*(p.b/2)^2/p.r^2;
p.Fmax = p.mu*p.m*9.81/2;              % traction limit per wheel
p.ktw  = p.G*p.eta*p.Kt/p.r;           % wheel force per ampere
end

%% ======================================================================
%  FUZZY SYSTEMS
%  ======================================================================
function fis = makeLoopFIS()
% Sugeno PI-type loop controller: inputs e,de in [-1,1], output du in [-1,1]
fis = sugfis('Name','loopFLC');
mfn = {'NB','NS','Z','PS','PB'}; c = [-1 -0.5 0 0.5 1];
inN = {'e','de'};
for k = 1:2
    fis = addInput(fis,[-1 1],'Name',inN{k});
    for j = 1:5
        fis = addMF(fis,inN{k},'trimf',[c(j)-0.5 c(j) c(j)+0.5],'Name',mfn{j});
    end
end
fis = addOutput(fis,[-1 1],'Name','du');
for j = 1:5
    fis = addMF(fis,'du','constant',c(j),'Name',['o' num2str(j)]);
end
rules = zeros(25,5); n = 0;
for ie = 1:5
    for id = 1:5
        n = n+1;
        s = max(-2,min(2,(ie-3)+(id-3)));
        rules(n,:) = [ie id s+3 1 1];
    end
end
fis = addRule(fis,rules);
end

function fis = makeSupervisorFIS()
% Inputs: sv = |v_cmd|/vmax, sw = |w_cmd|/wmax (both 0..1)
% Outputs: ascale (acceleration-limit fraction), ksteer (steering gain)
fis = sugfis('Name','supervisorFLC');
nm = {'L','M','H'}; cc = [0 0.5 1];
inN = {'sv','sw'};
for k = 1:2
    fis = addInput(fis,[0 1],'Name',inN{k});
    for j = 1:3
        fis = addMF(fis,inN{k},'trimf',[cc(j)-0.5 cc(j) cc(j)+0.5],'Name',nm{j});
    end
end
% rule table rows: sv = L,M,H ; cols: sw = L,M,H
A = [1.0 0.9 0.8;  0.9 0.7 0.5;  0.8 0.5 0.3];   % acceleration scale
K = [1.0 1.0 1.0;  1.0 0.9 0.8;  1.0 0.7 0.6];   % steering gain
aU = unique(A(:))'; kU = unique(K(:))';
fis = addOutput(fis,[0.3 1],'Name','ascale');
for j = 1:numel(aU), fis = addMF(fis,'ascale','constant',aU(j),'Name',['a' num2str(j)]); end
fis = addOutput(fis,[0.6 1],'Name','ksteer');
for j = 1:numel(kU), fis = addMF(fis,'ksteer','constant',kU(j),'Name',['k' num2str(j)]); end
rules = zeros(9,6); n = 0;
for i = 1:3
    for j = 1:3
        n = n+1;
        rules(n,:) = [i j find(aU==A(i,j)) find(kU==K(i,j)) 1 1];
    end
end
fis = addRule(fis,rules);
end

%% ======================================================================
%  SCENARIOS
%  ======================================================================
function s = scenario(name,p)
dt = 1e-3;
switch name
    case 'launch',     T = 3;
        kv = [0 0; .5 0; .55 p.vmax; T p.vmax]; kw = [0 0; T 0]; Fd = [];
    case 'reversal',   T = 5;
        kv = [0 0; .5 0; .55 p.vmax; 2.5 p.vmax; 2.55 -p.vmax; T -p.vmax]; kw = [0 0; T 0]; Fd = [];
    case 'sharp_turn', T = 5;
        kv = [0 0; .3 0; .5 .6; T .6];
        kw = [0 0; 2 0; 2.05 p.wmax; 3 p.wmax; 3.05 0; T 0]; Fd = [];
    case 'spot_turn',  T = 3;
        kv = [0 0; T 0]; kw = [0 0; .5 0; .55 p.wmax; 2 p.wmax; 2.05 0; T 0]; Fd = [];
    case 'slalom',     T = 6;
        kv = [0 0; .3 0; .5 .6; T .6]; kw = []; Fd = [];
    case 'ball_hit',   T = 4;
        kv = [0 0; .3 0; .5 .6; T .6]; kw = [0 0; T 0]; Fd = [2 2.2 3.0];
    otherwise, error('unknown scenario %s',name);
end
t = (0:dt:T)';
v = interp1(kv(:,1),kv(:,2),t,'linear','extrap');
if isempty(kw)
    w = 0.6*p.wmax*sin(2*pi*0.5*(t-1)).*(t>=1);
else
    w = interp1(kw(:,1),kw(:,2),t,'linear','extrap');
end
fd = zeros(size(t));
if ~isempty(Fd), fd(t>=Fd(1) & t<=Fd(2)) = Fd(3); end
s.name = name; s.T = T; s.t = t; s.v = v; s.w = w; s.fd = fd;
s.cmdTS = timeseries([v w],t);
s.FdTS  = timeseries(fd,t);
end

%% ======================================================================
%  MODEL CONSTRUCTION
%  ======================================================================
function buildModel(arm,outDir)
mdl = ['futsal_' arm];
if bdIsLoaded(mdl), close_system(mdl,0); end
new_system(mdl); open_system(mdl);
set_param(mdl,'Solver','ode4','SolverType','Fixed-step','FixedStep','p.Ts','StopTime','5');

add_block('simulink/Sources/From Workspace',[mdl '/Cmd'],'Position',P(0,0), ...
    'VariableName','cmdTS','Interpolate','on','OutputAfterFinalValue','Holding final value');
add_block('simulink/Sources/From Workspace',[mdl '/Disturbance'],'Position',P(0,6), ...
    'VariableName','FdTS','Interpolate','on','OutputAfterFinalValue','Holding final value');
add_block('simulink/Signal Routing/Demux',[mdl '/Dm'],'Position',P(1,0),'Outputs','2');
add_block('simulink/Continuous/Transport Delay',[mdl '/DlyV'],'Position',P(2,0), ...
    'DelayTime','p.tdelay','BufferSize','8192');
add_block('simulink/Continuous/Transport Delay',[mdl '/DlyW'],'Position',P(2,1), ...
    'DelayTime','p.tdelay','BufferSize','8192');

buildController(mdl,arm);
buildPlant(mdl);
buildSensors(mdl);

add_block('simulink/Signal Routing/Mux',[mdl '/LogMux'],'Position',P(6,3),'Inputs','15');
add_block('simulink/Sinks/To Workspace',[mdl '/LogOut'],'Position',P(7,3), ...
    'VariableName','logS','SaveFormat','Timeseries','Decimation','5','MaxDataPoints','inf');

L(mdl,'Cmd/1','Dm/1');
L(mdl,'Dm/1','DlyV/1'); L(mdl,'Dm/2','DlyW/1');
L(mdl,'DlyV/1','Ctrl/1'); L(mdl,'DlyW/1','Ctrl/2');
L(mdl,'Sens/1','Ctrl/3'); L(mdl,'Sens/2','Ctrl/4');
L(mdl,'Ctrl/1','Plant/1'); L(mdl,'Ctrl/2','Plant/2');
L(mdl,'Disturbance/1','Plant/3');
L(mdl,'Plant/1','Sens/1'); L(mdl,'Plant/2','Sens/2');
for k = 1:9, L(mdl,sprintf('Plant/%d',k),sprintf('LogMux/%d',k)); end   % v w x y iL iR Vb FtL FtR
L(mdl,'Ctrl/1','LogMux/10'); L(mdl,'Ctrl/2','LogMux/11');               % uL uR
L(mdl,'Ctrl/3','LogMux/12'); L(mdl,'Ctrl/4','LogMux/13');               % vref wref
L(mdl,'Dm/1','LogMux/14');   L(mdl,'Dm/2','LogMux/15');                 % raw vcmd wcmd
L(mdl,'LogMux/1','LogOut/1');
setInitFcn(mdl,outDir);
save_system(mdl,fullfile(outDir,mdl));
end

function buildPlant(mdl)
S = mkSub(mdl,'Plant',{'uL','uR','Fd'}, ...
    {'v','w','x','y','iL','iR','Vb','FtL','FtR'},P(4,2));
% battery
B(S,'absL','simulink/Math Operations/Abs',P(0,6));
B(S,'absR','simulink/Math Operations/Abs',P(0,7));
B(S,'sumI','simulink/Math Operations/Sum',P(1,6),'Inputs','++');
B(S,'gRb','simulink/Math Operations/Gain',P(2,6),'Gain','p.Rb');
B(S,'Voc','simulink/Sources/Constant',P(2,7),'Value','p.Voc');
B(S,'VbS','simulink/Math Operations/Sum',P(3,6),'Inputs','+-');
% half-track yaw term and the two chassis states (created first so lines can refer to them)
B(S,'gwh','simulink/Math Operations/Gain',P(1,9),'Gain','0.5*p.b');
B(S,'Intv','simulink/Continuous/Integrator',P(5,12));
B(S,'Intw','simulink/Continuous/Integrator',P(5,15));
L(S,'Intw/1','gwh/1');
sides = {'L','R'}; sgn = {'+-','++'};
for k = 1:2
    s = sides{k}; r = 2*(k-1);
    B(S,['dz' s],'simulink/Discontinuities/Dead Zone',P(0,r),'LowerValue','-p.db','UpperValue','p.db');
    B(S,['gdz' s],'simulink/Math Operations/Gain',P(1,r),'Gain','1/(1-p.db)');
    B(S,['pV' s],'simulink/Math Operations/Product',P(2,r));
    B(S,['om' s],'simulink/Math Operations/Sum',P(2,r+1),'Inputs',sgn{k});
    B(S,['gom' s],'simulink/Math Operations/Gain',P(3,r+1),'Gain','1/p.r');
    B(S,['emf' s],'simulink/Math Operations/Gain',P(4,r+1),'Gain',['p.G*p.Ke*p.mm' s]);
    B(S,['gR' s],'simulink/Math Operations/Gain',P(4,r),'Gain','p.R');
    B(S,['ve' s],'simulink/Math Operations/Sum',P(5,r),'Inputs','+--');
    B(S,['gL' s],'simulink/Math Operations/Gain',P(6,r),'Gain','1/p.L');
    B(S,['Inti' s],'simulink/Continuous/Integrator',P(7,r));
    B(S,['gF' s],'simulink/Math Operations/Gain',P(8,r),'Gain',['p.ktw*p.mm' s]);
    B(S,['sF' s],'simulink/Discontinuities/Saturation',P(9,r),'UpperLimit','p.Fmax','LowerLimit','-p.Fmax');
    L(S,['u' s '/1'],['dz' s '/1']); L(S,['dz' s '/1'],['gdz' s '/1']);
    L(S,['gdz' s '/1'],['pV' s '/1']);
    L(S,'Intv/1',['om' s '/1']); L(S,'gwh/1',['om' s '/2']);
    L(S,['om' s '/1'],['gom' s '/1']); L(S,['gom' s '/1'],['emf' s '/1']);
    L(S,['Inti' s '/1'],['gR' s '/1']);
    L(S,['pV' s '/1'],['ve' s '/1']); L(S,['gR' s '/1'],['ve' s '/2']); L(S,['emf' s '/1'],['ve' s '/3']);
    L(S,['ve' s '/1'],['gL' s '/1']); L(S,['gL' s '/1'],['Inti' s '/1']);
    L(S,['Inti' s '/1'],['gF' s '/1']); L(S,['gF' s '/1'],['sF' s '/1']);
    L(S,['Inti' s '/1'],['i' s '/1']); L(S,['sF' s '/1'],['Ft' s '/1']);
end
% battery wiring (currents are integrator states, so no algebraic loop)
L(S,'IntiL/1','absL/1'); L(S,'IntiR/1','absR/1');
L(S,'absL/1','sumI/1'); L(S,'absR/1','sumI/2'); L(S,'sumI/1','gRb/1');
L(S,'Voc/1','VbS/1'); L(S,'gRb/1','VbS/2'); L(S,'VbS/1','Vb/1');
% the dead-zone/voltage lines need VbS, wired here
L(S,'VbS/1','pVL/2'); L(S,'VbS/1','pVR/2');
% chassis translation
B(S,'gvs','simulink/Math Operations/Gain',P(0,12),'Gain','1/p.vs');
B(S,'thv','simulink/Math Operations/Trigonometric Function',P(1,12),'Operator','tanh');
B(S,'gFc','simulink/Math Operations/Gain',P(2,12),'Gain','p.Fc');
B(S,'gcv','simulink/Math Operations/Gain',P(2,13),'Gain','p.cv');
B(S,'Fnet','simulink/Math Operations/Sum',P(3,12),'Inputs','++---');
B(S,'gm','simulink/Math Operations/Gain',P(4,12),'Gain','1/p.meq');
L(S,'sFL/1','Fnet/1'); L(S,'sFR/1','Fnet/2');
L(S,'Intv/1','gvs/1'); L(S,'gvs/1','thv/1'); L(S,'thv/1','gFc/1'); L(S,'gFc/1','Fnet/3');
L(S,'Intv/1','gcv/1'); L(S,'gcv/1','Fnet/4'); L(S,'Fd/1','Fnet/5');
L(S,'Fnet/1','gm/1'); L(S,'gm/1','Intv/1'); L(S,'Intv/1','v/1');
% chassis yaw
B(S,'dF','simulink/Math Operations/Sum',P(0,15),'Inputs','+-');
B(S,'gdF','simulink/Math Operations/Gain',P(1,15),'Gain','p.b/2');
B(S,'gws','simulink/Math Operations/Gain',P(0,16),'Gain','1/p.ws');
B(S,'thw','simulink/Math Operations/Trigonometric Function',P(1,16),'Operator','tanh');
B(S,'gTc','simulink/Math Operations/Gain',P(2,16),'Gain','p.Tcw');
B(S,'gcw','simulink/Math Operations/Gain',P(2,17),'Gain','p.cw');
B(S,'Tnet','simulink/Math Operations/Sum',P(3,15),'Inputs','+--');
B(S,'gI','simulink/Math Operations/Gain',P(4,15),'Gain','1/p.Ieq');
L(S,'sFR/1','dF/1'); L(S,'sFL/1','dF/2'); L(S,'dF/1','gdF/1'); L(S,'gdF/1','Tnet/1');
L(S,'Intw/1','gws/1'); L(S,'gws/1','thw/1'); L(S,'thw/1','gTc/1'); L(S,'gTc/1','Tnet/2');
L(S,'Intw/1','gcw/1'); L(S,'gcw/1','Tnet/3');
L(S,'Tnet/1','gI/1'); L(S,'gI/1','Intw/1'); L(S,'Intw/1','w/1');
% pose
B(S,'Intpsi','simulink/Continuous/Integrator',P(6,15));
B(S,'cosp','simulink/Math Operations/Trigonometric Function',P(7,15),'Operator','cos');
B(S,'sinp','simulink/Math Operations/Trigonometric Function',P(7,16),'Operator','sin');
B(S,'pxp','simulink/Math Operations/Product',P(8,15));
B(S,'pyp','simulink/Math Operations/Product',P(8,16));
B(S,'Intx','simulink/Continuous/Integrator',P(9,15));
B(S,'Inty','simulink/Continuous/Integrator',P(9,16));
L(S,'Intw/1','Intpsi/1'); L(S,'Intpsi/1','cosp/1'); L(S,'Intpsi/1','sinp/1');
L(S,'Intv/1','pxp/1'); L(S,'cosp/1','pxp/2'); L(S,'Intv/1','pyp/1'); L(S,'sinp/1','pyp/2');
L(S,'pxp/1','Intx/1'); L(S,'pyp/1','Inty/1');
L(S,'Intx/1','x/1'); L(S,'Inty/1','y/1');
end

function buildSensors(mdl)
S = mkSub(mdl,'Sens',{'v','w'},{'vm','wm'},P(4,6));
ch = {'v','w'}; sg = {'p.sigv','p.sigw'}; q = {'p.qv','p.qw'};
for k = 1:2
    c = ch{k};
    B(S,['n' c],'simulink/Sources/Band-Limited White Noise',P(0,3*k), ...
        'Cov',['(' sg{k} ')^2*p.Tc'],'Ts','p.Tc','seed',sprintf('p.seed+%d',k));
    B(S,['s' c],'simulink/Math Operations/Sum',P(1,3*k),'Inputs','++');
    B(S,['q' c],'simulink/Discontinuities/Quantizer',P(2,3*k),'QuantizationInterval',q{k});
    B(S,['f' c],'simulink/Discrete/Discrete Filter',P(3,3*k), ...
        'Numerator','[0.3]','Denominator','[1 -0.7]','SampleTime','p.Tc');
    L(S,[c '/1'],['s' c '/1']); L(S,['n' c '/1'],['s' c '/2']);
    L(S,['s' c '/1'],['q' c '/1']); L(S,['q' c '/1'],['f' c '/1']);
    L(S,['f' c '/1'],[c 'm/1']);
end
end

function buildController(mdl,arm)
S = mkSub(mdl,'Ctrl',{'vcmd','wcmd','vm','wm'},{'uL','uR','vref','wref'},P(3,0));
% ---- command shaping ----
switch arm
    case {'R','P','F'}
        B(S,'vrefB','simulink/Math Operations/Gain',P(0,0),'Gain','1');
        B(S,'wrefB','simulink/Math Operations/Gain',P(0,1),'Gain','1');
        L(S,'vcmd/1','vrefB/1'); L(S,'wcmd/1','wrefB/1');
    case 'PL'
        B(S,'avC','simulink/Sources/Constant',P(0,0),'Value','p.aPL*p.avmax');
        B(S,'awC','simulink/Sources/Constant',P(0,1),'Value','p.awmax');
        addSlew(S,'SlewV',P(1,0)); addSlew(S,'SlewW',P(1,1));
        L(S,'vcmd/1','SlewV/1'); L(S,'avC/1','SlewV/2');
        L(S,'wcmd/1','SlewW/1'); L(S,'awC/1','SlewW/2');
        B(S,'vrefB','simulink/Math Operations/Gain',P(2,0),'Gain','1');
        B(S,'wrefB','simulink/Math Operations/Gain',P(2,1),'Gain','1');
        L(S,'SlewV/1','vrefB/1'); L(S,'SlewW/1','wrefB/1');
    case 'H1'
        B(S,'absV','simulink/Math Operations/Abs',P(0,3));
        B(S,'absW','simulink/Math Operations/Abs',P(0,4));
        B(S,'nV','simulink/Math Operations/Gain',P(1,3),'Gain','1/p.vmax');
        B(S,'nW','simulink/Math Operations/Gain',P(1,4),'Gain','1/p.wmax');
        B(S,'cV','simulink/Discontinuities/Saturation',P(2,3),'UpperLimit','1','LowerLimit','0');
        B(S,'cW','simulink/Discontinuities/Saturation',P(2,4),'UpperLimit','1','LowerLimit','0');
        B(S,'supMux','simulink/Signal Routing/Mux',P(3,3),'Inputs','2');
        addFuzzyBlock(S,'Sup',P(4,3),'fisSup');
        B(S,'supDm','simulink/Signal Routing/Demux',P(5,3),'Outputs','2');
        B(S,'gAv','simulink/Math Operations/Gain',P(6,3),'Gain','p.avmax');
        B(S,'wScale','simulink/Math Operations/Product',P(6,4));
        B(S,'awC','simulink/Sources/Constant',P(6,5),'Value','p.awmax');
        addSlew(S,'SlewV',P(7,3)); addSlew(S,'SlewW',P(7,4));
        L(S,'vcmd/1','absV/1'); L(S,'wcmd/1','absW/1');
        L(S,'absV/1','nV/1'); L(S,'absW/1','nW/1'); L(S,'nV/1','cV/1'); L(S,'nW/1','cW/1');
        L(S,'cV/1','supMux/1'); L(S,'cW/1','supMux/2');
        L(S,'supMux/1','Sup/1'); L(S,'Sup/1','supDm/1');
        L(S,'supDm/1','gAv/1');
        L(S,'wcmd/1','wScale/1'); L(S,'supDm/2','wScale/2');
        L(S,'vcmd/1','SlewV/1'); L(S,'gAv/1','SlewV/2');
        L(S,'wScale/1','SlewW/1'); L(S,'awC/1','SlewW/2');
        B(S,'vrefB','simulink/Math Operations/Gain',P(8,3),'Gain','1');
        B(S,'wrefB','simulink/Math Operations/Gain',P(8,4),'Gain','1');
        L(S,'SlewV/1','vrefB/1'); L(S,'SlewW/1','wrefB/1');
end
% ---- speed / yaw loops ----
switch arm
    case 'R'
        B(S,'uv','simulink/Math Operations/Gain',P(10,0),'Gain','p.kffv');
        B(S,'uw','simulink/Math Operations/Gain',P(10,1),'Gain','p.kffw');
        L(S,'vrefB/1','uv/1'); L(S,'wrefB/1','uw/1');
    case {'P','PL','H1'}
        B(S,'ev','simulink/Math Operations/Sum',P(10,0),'Inputs','+-');
        B(S,'ew','simulink/Math Operations/Sum',P(10,1),'Inputs','+-');
        addPID(S,'uv',P(11,0),'p.pidv'); addPID(S,'uw',P(11,1),'p.pidw');
        L(S,'vrefB/1','ev/1'); L(S,'vm/1','ev/2'); L(S,'wrefB/1','ew/1'); L(S,'wm/1','ew/2');
        L(S,'ev/1','uv/1'); L(S,'ew/1','uw/1');
    case 'F'
        B(S,'ev','simulink/Math Operations/Sum',P(10,0),'Inputs','+-');
        B(S,'ew','simulink/Math Operations/Sum',P(10,1),'Inputs','+-');
        L(S,'vrefB/1','ev/1'); L(S,'vm/1','ev/2'); L(S,'wrefB/1','ew/1'); L(S,'wm/1','ew/2');
        addFPI(S,'uv',P(11,0),'p.fzv','ev'); addFPI(S,'uw',P(11,1),'p.fzw','ew');
end
% ---- mixer ----
B(S,'mixL','simulink/Math Operations/Sum',P(13,0),'Inputs','+-');
B(S,'mixR','simulink/Math Operations/Sum',P(13,1),'Inputs','++');
B(S,'satL','simulink/Discontinuities/Saturation',P(14,0),'UpperLimit','1','LowerLimit','-1');
B(S,'satR','simulink/Discontinuities/Saturation',P(14,1),'UpperLimit','1','LowerLimit','-1');
L(S,'uv/1','mixL/1'); L(S,'uw/1','mixL/2'); L(S,'uv/1','mixR/1'); L(S,'uw/1','mixR/2');
L(S,'mixL/1','satL/1'); L(S,'mixR/1','satR/1');
L(S,'satL/1','uL/1'); L(S,'satR/1','uR/1');
L(S,'vrefB/1','vref/1'); L(S,'wrefB/1','wref/1');
end


function writeWorkspaceMat(outDir,p,fisLoop,fisSup,sc) %#ok<INUSD>
cmdTS = sc.cmdTS; FdTS = sc.FdTS; %#ok<NASGU>
save(fullfile(outDir,'futsal_workspace.mat'),'p','fisLoop','fisSup','cmdTS','FdTS');
end

function setInitFcn(mdl,outDir)
% Makes a saved model self-sufficient: missing inputs are loaded when it is run by hand.
mf = fullfile(pwd,outDir,'futsal_workspace.mat'); od = fullfile(pwd,outDir);
str = sprintf(['if ~exist(''p'',''var''), load(''%s'',''p''); end; ' ...
               'if ~exist(''cmdTS'',''var''), load(''%s'',''cmdTS''); end; ' ...
               'if ~exist(''FdTS'',''var''), load(''%s'',''FdTS''); end; ' ...
               'addpath(''%s'');'],mf,mf,mf,od);
set_param(mdl,'InitFcn',str);
end

function addSlew(parent,name,pos)
S = mkSub(parent,name,{'x','a'},{'s'},pos);
B(S,'dif','simulink/Math Operations/Sum',P(0,0),'Inputs','+-');
B(S,'gK','simulink/Math Operations/Gain',P(1,0),'Gain','p.Ks');
B(S,'mn','simulink/Math Operations/MinMax',P(2,0),'Function','min','Inputs','2');
B(S,'na','simulink/Math Operations/Gain',P(2,2),'Gain','-1');
B(S,'mx','simulink/Math Operations/MinMax',P(3,0),'Function','max','Inputs','2');
B(S,'Int','simulink/Continuous/Integrator',P(4,0));
L(S,'x/1','dif/1'); L(S,'Int/1','dif/2'); L(S,'dif/1','gK/1');
L(S,'gK/1','mn/1'); L(S,'a/1','mn/2'); L(S,'a/1','na/1');
L(S,'mn/1','mx/1'); L(S,'na/1','mx/2'); L(S,'mx/1','Int/1'); L(S,'Int/1','s/1');
end

function addPID(S,name,pos,gv)
B(S,name,'simulink/Continuous/PID Controller',pos,'Controller','PID', ...
    'P',[gv '(1)'],'I',[gv '(2)'],'D',[gv '(3)'],'N',[gv '(4)'], ...
    'TimeDomain','Discrete-time','SampleTime','p.Tc', ...
    'LimitOutput','on','UpperSaturationLimit','1','LowerSaturationLimit','-1', ...
    'AntiWindupMode','clamping');
end

function addFPI(S,name,pos,gv,errBlk)
% Fuzzy-PI: e,de -> scale -> FLC -> du -> integrate -> u
x = pos(1); y = pos(2);
q = @(dx,dy) [x+dx y+dy x+dx+40 y+dy+30];
B(S,[name '_ge'],'simulink/Math Operations/Gain',q(0,0),'Gain',[gv '(1)']);
B(S,[name '_se'],'simulink/Discontinuities/Saturation',q(60,0),'UpperLimit','1','LowerLimit','-1');
B(S,[name '_z'],'simulink/Discrete/Unit Delay',q(0,60),'SampleTime','p.Tc');
B(S,[name '_d'],'simulink/Math Operations/Sum',q(60,60),'Inputs','+-');
B(S,[name '_gd'],'simulink/Math Operations/Gain',q(120,60),'Gain',[gv '(2)/p.Tc']);
B(S,[name '_sd'],'simulink/Discontinuities/Saturation',q(180,60),'UpperLimit','1','LowerLimit','-1');
B(S,[name '_mx'],'simulink/Signal Routing/Mux',q(240,30),'Inputs','2');
addFuzzyBlock(S,[name '_F'],q(300,30),'fisLoop');
B(S,[name '_gu'],'simulink/Math Operations/Gain',q(360,30),'Gain',[gv '(3)']);
B(S,name,'simulink/Discrete/Discrete-Time Integrator',q(420,30), ...
    'IntegratorMethod','Integration: Forward Euler','SampleTime','p.Tc', ...
    'LimitOutput','on','UpperSaturationLimit','1','LowerSaturationLimit','-1');
L(S,[errBlk '/1'],[name '_ge/1']); L(S,[name '_ge/1'],[name '_se/1']);
L(S,[errBlk '/1'],[name '_z/1']);
L(S,[errBlk '/1'],[name '_d/1']); L(S,[name '_z/1'],[name '_d/2']);
L(S,[name '_d/1'],[name '_gd/1']); L(S,[name '_gd/1'],[name '_sd/1']);
L(S,[name '_se/1'],[name '_mx/1']); L(S,[name '_sd/1'],[name '_mx/2']);
L(S,[name '_mx/1'],[name '_F/1']); L(S,[name '_F/1'],[name '_gu/1']);
L(S,[name '_gu/1'],[name '/1']);
end

function addFuzzyBlock(S,name,pos,fisVar)
% Core-Simulink fuzzy evaluation: an Interpreted MATLAB Function block that calls
% evalfis on the FIS in the base workspace (helper files are written by writeFuzzyHelpers).
% No dependence on the Fuzzy Logic Controller block's library path.
if strcmp(fisVar,'fisLoop'), fn = 'fuzEvalLoop'; nout = '1'; else, fn = 'fuzEvalSup'; nout = '2'; end
paths = {'simulink/User-Defined Functions/Interpreted MATLAB Function', ...
         'simulink/User-Defined Functions/Interpreted MATLAB Fcn'};
ok = false; lastErr = '';
for k = 1:numel(paths)
    try
        add_block(paths{k},[S '/' name],'Position',pos);
        ok = true; break
    catch ME
        lastErr = ME.message;
    end
end
if ~ok, error('Could not add Interpreted MATLAB Function block: %s',lastErr); end
set_param([S '/' name],'MATLABFcn',fn,'OutputDimensions',nout,'SampleTime','p.Tc');
end

%% ======================================================================
%  RUN + POST-PROCESS
%  ======================================================================
function out = runCase(mdl,p,sc)
in = Simulink.SimulationInput(mdl);
in = in.setVariable('p',p);
in = in.setVariable('cmdTS',sc.cmdTS);
in = in.setVariable('FdTS',sc.FdTS);
in = in.setModelParameter('StopTime',num2str(sc.T));
out = sim(in);
end

function d = parseLog(out,p) %#ok<INUSD>
ts = out.logS;
D = squeeze(ts.Data);
if size(D,1) ~= numel(ts.Time), D = D.'; end
d.t = ts.Time(:);
n = {'v','w','x','y','iL','iR','Vb','FtL','FtR','uL','uR','vref','wref','vcmd','wcmd'};
for k = 1:numel(n), d.(n{k}) = D(:,k); end
end

function m = metrics(d,sc,p)
dt = d.t(2)-d.t(1);
vc = interp1(sc.t,sc.v,d.t,'linear','extrap'); wc = interp1(sc.t,sc.w,d.t,'linear','extrap');
vid = lag1(vc,dt,0.15); wid = lag1(wc,dt,0.10);        % common ideal reference
m.IAEv = trapz(d.t,abs(vid-d.v));                      % m
m.IAEw = trapz(d.t,abs(wid-d.w));                      % rad
m.pkI  = max(d.iL+d.iR);                               % A (sum of both motors)
m.minVb = min(d.Vb);                                   % V
m.util = max(max(abs(d.FtL),abs(d.FtR)))/p.Fmax;       % 1 = traction limit
m.TVu  = sum(abs(diff(d.uL)))+sum(abs(diff(d.uR)));    % actuation activity
m.maxLat = max(abs(d.y));                              % m (straight-line drift)
i0 = find(d.t>=0.5,1); k90 = find(d.v(i0:end)>=0.9*p.vmax,1);
if isempty(k90), m.t90 = NaN; else, m.t90 = d.t(i0+k90-1)-0.5; end
end

function y = lag1(u,dt,tau)
a = exp(-dt/tau); y = filter(1-a,[1 -a],u,u(1)*(1-a)*0);
end

function writeMetricsTable(M,arms,scNames,fname)
fid = fopen(fname,'w');
fprintf(fid,'scenario,arm,IAEv_m,IAEw_rad,peak_current_A,min_supply_V,traction_util,TVu,max_lateral_m,t90_s\n');
for s = 1:numel(scNames)
    for a = 1:numel(arms)
        m = M.(scNames{s}).(arms{a});
        fprintf(fid,'%s,%s,%.5g,%.5g,%.5g,%.5g,%.5g,%.5g,%.5g,%.5g\n',scNames{s},arms{a}, ...
            m.IAEv,m.IAEw,m.pkI,m.minVb,m.util,m.TVu,m.maxLat,m.t90);
    end
end
fclose(fid);
end

function mc = monteCarlo(arms,p0,sc,N,Mnom)
rng(1);
J = nan(N,numel(arms)); IV = J; IW = J;
refV = Mnom.P.IAEv; refW = Mnom.P.IAEw;
for n = 1:N
    q = p0;
    u = @(lo,hi) lo+(hi-lo)*rand;
    kk = u(0.85,1.15);  q.Kt = p0.Kt*kk; q.Ke = p0.Ke*kk;
    q.R = p0.R*u(0.8,1.2); q.m = p0.m*u(0.75,1.25); q.Iz = p0.Iz*u(0.75,1.25);
    q.mu = u(0.3,0.7); q.db = u(0.04,0.12); q.Voc = u(6.4,8.4); q.Rb = p0.Rb*u(0.7,1.3);
    q.tdelay = u(0.02,0.10); q.mmL = u(0.9,1.1); q.mmR = u(0.9,1.1);
    q.cv = p0.cv*u(0.5,1.5); q.Fc = p0.Fc*u(0.5,1.5);
    q.sigv = p0.sigv*u(0.5,1.5); q.sigw = p0.sigw*u(0.5,1.5);
    q.seed = 100+n; q = derive(q);          % controller gains and kff stay at nominal values
    for a = 1:numel(arms)
        try
            out = runCase(['futsal_' arms{a}],q,sc);
            m = metrics(parseLog(out,q),sc,q);
            IV(n,a) = m.IAEv; IW(n,a) = m.IAEw;
            J(n,a) = m.IAEv/refV + m.IAEw/refW;
        catch ME
            warning('MC sample %d arm %s failed: %s',n,arms{a},ME.message);
        end
    end
    if mod(n,5)==0, fprintf('  MC %d/%d\n',n,N); end
end
mc.J = J; mc.IAEv = IV; mc.IAEw = IW;
valid = all(~isnan(J),2);                       % only samples where every arm ran
[~,win] = min(J(valid,:),[],2);
mc.win = accumarray(win,1,[numel(arms) 1])/max(1,nnz(valid));
end

%% ======================================================================
%  FIGURES  (one engineering message per figure)
%  ======================================================================
function st = style()
st.col = [0.45 0.45 0.45;  0.00 0.35 0.75;  0.90 0.45 0.00;  0.00 0.60 0.30;  0.80 0.10 0.10];
st.ls  = {'-','-','-','-','-'}; st.lw = 1.5;
end

function ax = fmt(ax,xl,yl,ttl)
grid(ax,'on'); box(ax,'on'); ax.GridAlpha = 0.15; ax.FontSize = 10;
if ~isempty(xl), xlabel(ax,xl); end
if ~isempty(yl), ylabel(ax,yl); end
if ~isempty(ttl), title(ax,ttl,'FontWeight','normal','FontSize',10); end
end

function plotArms(ax,R,arms,fld,st,tlim)
hold(ax,'on');
for a = 1:numel(arms)
    d = R.(arms{a});
    plot(ax,d.t,d.(fld),'Color',st.col(a,:),'LineWidth',st.lw);
end
if nargin>5, xlim(ax,tlim); end
end

function saveFig(f,outDir,name)
set(f,'Color','w','Tag','futsal','Name',name,'NumberTitle','off');
if isappdata(0,'futsalSave') && getappdata(0,'futsalSave')
    try, exportgraphics(f,fullfile(outDir,[name '.png']),'Resolution',300);
    catch, print(f,fullfile(outDir,[name '.png']),'-dpng','-r300'); end
end
drawnow;
end

function figLaunch(R,arms,armNm,p,st,outDir)
f = figure('Position',[100 100 760 820]); tl = tiledlayout(3,1,'TileSpacing','compact');
title(tl,'Launch from standstill: speed, supply load and traction margin','FontWeight','bold');
ax = nexttile; plotArms(ax,R,arms,'v',st,[0 3]);
d = R.(arms{1}); plot(ax,d.t,d.vcmd,'k--','LineWidth',1.1);
fmt(ax,'','Speed v (m/s)','');
legend(ax,[armNm {'operator command'}],'Location','southeast','Box','off','FontSize',8);
ax = nexttile; hold(ax,'on');
for a = 1:numel(arms), d = R.(arms{a}); plot(ax,d.t,d.iL+d.iR,'Color',st.col(a,:),'LineWidth',st.lw); end
xlim(ax,[0 3]); fmt(ax,'','Total motor current (A)','');
ax = nexttile; hold(ax,'on');
for a = 1:numel(arms), d = R.(arms{a}); plot(ax,d.t,max(abs(d.FtL),abs(d.FtR))/p.Fmax,'Color',st.col(a,:),'LineWidth',st.lw); end
plot(ax,[0 3],[1 1],'k:','LineWidth',1); text(ax,0.05,1.06,'traction limit','FontSize',8);
xlim(ax,[0 3]); ylim(ax,[0 1.15]); fmt(ax,'Time (s)','Traction utilisation F/F_{max} (-)','');
saveFig(f,outDir,'Fig1_launch'); drawnow;
end

function figReversal(R,arms,armNm,p,st,outDir) %#ok<INUSD>
f = figure('Position',[100 100 760 820]); tl = tiledlayout(3,1,'TileSpacing','compact');
title(tl,'Full-speed direction reversal: tracking, current spike and supply sag','FontWeight','bold');
ax = nexttile; plotArms(ax,R,arms,'v',st,[2 4.5]); d = R.(arms{1}); plot(ax,d.t,d.vcmd,'k--','LineWidth',1.1);
fmt(ax,'','Speed v (m/s)',''); legend(ax,[armNm {'operator command'}],'Location','southeast','Box','off','FontSize',8);
ax = nexttile; hold(ax,'on');
for a = 1:numel(arms), d = R.(arms{a}); plot(ax,d.t,d.iL+d.iR,'Color',st.col(a,:),'LineWidth',st.lw); end
xlim(ax,[2 4.5]); fmt(ax,'','Total motor current (A)','');
ax = nexttile; plotArms(ax,R,arms,'Vb',st,[2 4.5]); fmt(ax,'Time (s)','Supply voltage V_b (V)','');
saveFig(f,outDir,'Fig2_reversal'); drawnow;
end

function figTurn(R,arms,armNm,p,st,outDir) %#ok<INUSD>
f = figure('Position',[100 100 900 760]); tl = tiledlayout(2,2,'TileSpacing','compact');
title(tl,'Sharp turn at 0.6 m/s: yaw tracking, speed loss and resulting path','FontWeight','bold');
ax = nexttile; plotArms(ax,R,arms,'w',st,[1.8 4]); d = R.(arms{1}); plot(ax,d.t,d.wcmd,'k--','LineWidth',1.1);
fmt(ax,'Time (s)','Yaw rate (rad/s)','');
legend(ax,[armNm {'operator command'}],'Location','northeast','Box','off','FontSize',8);
ax = nexttile; plotArms(ax,R,arms,'v',st,[1.8 4]); fmt(ax,'Time (s)','Speed v (m/s)','');
ax = nexttile([1 2]); hold(ax,'on');
for a = 1:numel(arms), d = R.(arms{a}); plot(ax,d.x,d.y,'Color',st.col(a,:),'LineWidth',st.lw); end
axis(ax,'equal'); fmt(ax,'x (m)','y (m)','Path in the floor plane');
saveFig(f,outDir,'Fig3_sharp_turn'); drawnow;
end

function figDisturbance(R,arms,armNm,sc,p,st,outDir) %#ok<INUSD>
f = figure('Position',[100 100 760 600]); tl = tiledlayout(2,1,'TileSpacing','compact');
title(tl,'Disturbance rejection: 3 N ball-contact pulse at cruise','FontWeight','bold');
ax = nexttile; plotArms(ax,R,arms,'v',st,[1.8 3.6]);
xregion_safe(ax,2,2.2); fmt(ax,'','Speed v (m/s)','');
legend(ax,armNm,'Location','southeast','Box','off','FontSize',8);
ax = nexttile; hold(ax,'on');
for a = 1:numel(arms), d = R.(arms{a}); plot(ax,d.t,d.vcmd-d.v,'Color',st.col(a,:),'LineWidth',st.lw); end
xlim(ax,[1.8 3.6]); xregion_safe(ax,2,2.2); fmt(ax,'Time (s)','Command - speed (m/s)','');
saveFig(f,outDir,'Fig4_disturbance'); drawnow;
end

function xregion_safe(ax,a,b)
yl = ylim(ax); patch(ax,[a b b a],[yl(1) yl(1) yl(2) yl(2)],[0.8 0.8 0.8],'FaceAlpha',0.35,'EdgeColor','none');
uistack(findobj(ax,'Type','patch'),'bottom'); ylim(ax,yl);
set(findobj(ax,'Type','patch'),'HandleVisibility','off');
end

function figHeatmap(M,arms,armNm,scNames,st,outDir) %#ok<INUSD>
mets = {'IAEv','IAEw','pkI','TVu'};
mlab = {'IAE_v','IAE_w','peak I','actuation TV'};
cmpA = setdiff(1:numel(arms),find(strcmp(arms,'P')));
f = figure('Position',[100 100 1250 480]);
tl = tiledlayout(1,numel(cmpA),'TileSpacing','compact');
title(tl,'Metric ratio versus the PID baseline (blue = better than PID, red = worse)','FontWeight','bold');
cm = [linspace(0.15,1,32)' linspace(0.35,1,32)' ones(32,1); ones(32,1) linspace(1,0.3,32)' linspace(1,0.3,32)'];
for k = 1:numel(cmpA)
    a = cmpA(k); Z = nan(numel(scNames),numel(mets));
    for s = 1:numel(scNames), for j = 1:numel(mets)
        Z(s,j) = M.(scNames{s}).(arms{a}).(mets{j})/max(eps,M.(scNames{s}).P.(mets{j}));
    end, end
    ax = nexttile; imagesc(ax,log2(Z),[-1.5 1.5]); colormap(ax,cm);
    set(ax,'XTick',1:numel(mets),'XTickLabel',mlab,'YTick',1:numel(scNames),'TickLabelInterpreter','none');
    if k==1, set(ax,'YTickLabel',strrep(scNames,'_',' ')); else, set(ax,'YTickLabel',[]); end
    xtickangle(ax,30); title(ax,armNm{a},'FontWeight','normal','FontSize',10);
    for s = 1:numel(scNames), for j = 1:numel(mets)
        text(ax,j,s,sprintf('%.2f',Z(s,j)),'HorizontalAlignment','center','FontSize',8);
    end, end
end
cb = colorbar; cb.Layout.Tile = 'east'; cb.Label.String = 'log_2(ratio to PID)';
saveFig(f,outDir,'Fig5_metric_heatmap'); drawnow;
end

function figRobustness(mc,arms,armNm,scName,st,outDir)
f = figure('Position',[100 100 1100 420]); tl = tiledlayout(1,3,'TileSpacing','compact');
title(tl,sprintf('Robustness over %d paired parameter samples (%s scenario)',size(mc.J,1),strrep(scName,'_',' ')),'FontWeight','bold');
cats = categorical(arms,arms);
for k = 1:2
    ax = nexttile; hold(ax,'on'); Y = {mc.IAEv,mc.IAEw}; ylab = {'IAE_v (m)','IAE_w (rad)'};
    for a = 1:numel(arms)
        y = Y{k}(:,a); y = y(~isnan(y));
        boxchart(ax,repmat(cats(a),numel(y),1),y,'BoxFaceColor',st.col(a,:),'MarkerColor',st.col(a,:));
    end
    fmt(ax,'',ylab{k},'');
end
ax = nexttile; b = bar(ax,cats,mc.win*100,'FaceColor','flat'); b.CData = st.col;
fmt(ax,'','Share of samples with lowest cost (%)','Cost = IAE_v/IAE_v^{PID,nom} + IAE_w/IAE_w^{PID,nom}');
saveFig(f,outDir,'Fig6_robustness'); drawnow;
end

%% ======================================================================
%  SMALL HELPERS
%  ======================================================================
function pos = P(c,r)
pos = [40+c*130, 30+r*55, 80+c*130, 60+r*55];
end

function h = B(sys,name,lib,pos,varargin)
h = add_block(lib,[sys '/' name],'Position',pos,varargin{:});
end

function L(sys,a,b)
add_line(sys,a,b,'autorouting','on');
end

function s = mkSub(parent,name,ins,outs,pos)
s = [parent '/' name];
add_block('built-in/Subsystem',s,'Position',pos);
Simulink.SubSystem.deleteContents(s);
for k = 1:numel(ins)
    add_block('built-in/Inport',[s '/' ins{k}],'Port',num2str(k),'Position',[20 30+60*(k-1) 50 44+60*(k-1)]);
end
for k = 1:numel(outs)
    add_block('built-in/Outport',[s '/' outs{k}],'Port',num2str(k),'Position',[1500 30+60*(k-1) 1530 44+60*(k-1)]);
end
end

function o = setdef(o,f,v)
if ~isfield(o,f), o.(f) = v; end
end
