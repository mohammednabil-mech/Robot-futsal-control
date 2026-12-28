function futsal_gui(outDir)
%FUTSAL_GUI  Explorer for the results of futsal_study_part1.
%
%   futsal_gui                 uses the folder 'futsal_results' (relative to the
%                              current folder, as futsal_study_part1 does)
%   futsal_gui('my_results')   uses another results folder
%
%   Left: HTML control panel (futsal_gui.html, must sit next to this file).
%   Right: four MATLAB axes (speed, yaw rate, total motor current, path) for the
%   selected scenario and controllers. Buttons can reload the saved results, show
%   the study's own figures, export the plots, open a model in Simulink, or run
%   the study. Nothing in futsal_study_part1.m has to change.
%
%   REQUIREMENTS  MATLAB R2021a+ (uihtml events), the files of futsal_study_part1,
%   and for running the study: Simulink and Fuzzy Logic Toolbox.
%   Run it from the folder that contains futsal_study_part1.m and the results folder.
%
%   NOT TESTED in MATLAB by its author. All study parameters remain assumed values.

if nargin < 1 || isempty(outDir), outDir = 'futsal_results'; end
here     = fileparts(mfilename('fullpath'));
htmlFile = fullfile(here,'futsal_gui.html');
assert(isfile(htmlFile),'futsal_gui.html must be in the same folder as futsal_gui.m');

app.outDir  = char(outDir);
app.arms    = {'R','P','F','PL','H1'};
app.armNm   = {'Existing (open-loop)','PID','Fuzzy-PI','PID + slew limit','PID + Fuzzy supervisor'};
app.scNames = {'launch','reversal','sharp_turn','spot_turn','slalom','ball_hit'};
app.col     = [0.45 0.45 0.45;  0.00 0.35 0.75;  0.90 0.45 0.00;  0.00 0.60 0.30;  0.80 0.10 0.10];
app.has     = false;
app.R = struct; app.M = struct;
app.sel.scenario = 'sharp_turn';
app.sel.arms     = app.arms;

fig = uifigure('Name','Futsal study explorer','Position',[60 60 1320 800],'Color','w');
gl  = uigridlayout(fig,[1 2],'ColumnWidth',{400,'1x'},'RowHeight',{'1x'}, ...
    'Padding',0,'ColumnSpacing',0);
h = uihtml(gl,'HTMLSource',htmlFile);
h.Layout.Row = 1; h.Layout.Column = 1;
pl = uigridlayout(gl,[2 2],'Padding',[10 10 10 10],'RowSpacing',10,'ColumnSpacing',10);
pl.Layout.Row = 1; pl.Layout.Column = 2;
ax = gobjects(1,4);
for k = 1:4
    ax(k) = uiaxes(pl);
    ax(k).Layout.Row = ceil(k/2); ax(k).Layout.Column = mod(k-1,2)+1;
end
app.ax = ax; app.h = h;
fig.UserData = app;
h.HTMLEventReceivedFcn = @(src,evt) onEvent(src,evt,fig);
end

%% ------------------------------------------------------------------------
function onEvent(src,evt,fig)
app = fig.UserData;
try
    switch evt.HTMLEventName
        case 'Ready'
            app = loadResults(app); fig.UserData = app;
            pushInit(src,app);

        case 'Select'
            d = evt.HTMLEventData;
            sc = char(string(d.scenario));
            if any(strcmp(sc,app.scNames)), app.sel.scenario = sc; end
            app.sel.arms = splitArms(d.arms,app.arms);
            fig.UserData = app;
            refresh(src,app);

        case 'Reload'
            app = loadResults(app); fig.UserData = app;
            pushInit(src,app);
            sendEventToHTMLSource(src,'Status','Results reloaded.');

        case 'ShowFigures'
            requireResults(app);
            futsal_study_part1('plot',struct('outDir',app.outDir));
            sendEventToHTMLSource(src,'Status','Study figures opened.');

        case 'OpenModel'
            d = evt.HTMLEventData;
            arm = char(string(d.arm)); sc = char(string(d.scenario));
            if ~any(strcmp(arm,app.arms)) || ~any(strcmp(sc,app.scNames))
                error('Unknown arm or scenario.');
            end
            futsal_study_part1('open',struct('outDir',app.outDir,'arm',arm,'scenario',sc));
            sendEventToHTMLSource(src,'Status',sprintf('Opened futsal_%s, scenario %s. Press Run in Simulink.',arm,sc));

        case 'RunStudy'
            d = evt.HTMLEventData;
            nMC = max(0,min(200,round(double(d.nMC))));
            mode = 'all'; if logical(d.force), mode = 'force'; end
            sendEventToHTMLSource(src,'Busy',sprintf('Running study (%s, %d Monte-Carlo samples)...',mode,nMC));
            drawnow;
            futsal_study_part1(mode,struct('outDir',app.outDir,'nMC',nMC));
            app = loadResults(app); fig.UserData = app;
            pushInit(src,app);
            sendEventToHTMLSource(src,'Done','Study finished. Results reloaded.');

        case 'Export'
            requireResults(app);
            [file,path] = uiputfile({'*.png';'*.pdf'},'Export plots','futsal_gui_plots.png');
            if isequal(file,0)
                sendEventToHTMLSource(src,'Status','Export cancelled.'); return
            end
            f2 = figure('Visible','off','Color','w','Position',[100 100 1200 800]);
            cleanup = onCleanup(@() close(f2));
            tl = tiledlayout(f2,2,2,'TileSpacing','compact');
            a2 = gobjects(1,4);
            for k = 1:4, a2(k) = nexttile(tl); end
            drawPlots(a2,app);
            exportgraphics(f2,fullfile(path,file),'Resolution',300);
            sendEventToHTMLSource(src,'Status',['Exported ' file]);

        otherwise
            error('Unknown event: %s',evt.HTMLEventName);
    end
catch ME
    fprintf('futsal_gui error: %s\n',ME.message);
    sendEventToHTMLSource(src,'Error',ME.message);
end
end

%% ------------------------------------------------------------------------
function app = loadResults(app)
f = fullfile(app.outDir,'nominal_results.mat');
app.has = isfile(f);
if app.has
    S = load(f);
    app.R = S.R; app.M = S.M;
    app.arms = cellstr(S.arms); app.scNames = cellstr(S.scNames);
    app.sel.arms = intersect(app.sel.arms,app.arms,'stable');
    if ~any(strcmp(app.sel.scenario,app.scNames)), app.sel.scenario = app.scNames{1}; end
end
end

function requireResults(app)
if ~app.has, error('No saved results yet. Run the study first.'); end
end

function pushInit(src,app)
n   = numel(app.arms);
hex = strings(1,n);
for i = 1:n
    c = round(255*app.col(min(i,size(app.col,1)),:));
    hex(i) = string(sprintf('#%02X%02X%02X',c));
end
nm = strings(1,n);
for i = 1:n
    if i <= numel(app.armNm), nm(i) = string(app.armNm{i}); else, nm(i) = string(app.arms{i}); end
end
d = struct('has',app.has,'arms',string(app.arms),'names',nm,'colors',hex, ...
    'scenarios',string(app.scNames),'scenario',string(app.sel.scenario));
sendEventToHTMLSource(src,'Init',d);
end

function arms = splitArms(x,allowed)
s = char(string(x));
if isempty(s), arms = {}; return; end
arms = strsplit(s,',');
arms = intersect(arms,allowed,'stable');      % validate against the known arms
end

function refresh(src,app)
drawPlots(app.ax,app);
if app.has
    sendEventToHTMLSource(src,'Metrics',metricsPayload(app));
end
end

function d = metricsPayload(app)
fld = {'IAEv','IAEw','pkI','minVb','util','t90'};
fmt = {'%.3f','%.3f','%.2f','%.2f','%.2f','%.2f'};
sel = app.sel.arms;
if isempty(sel), d = struct('rows',[]); return; end
V = nan(numel(sel),numel(fld));
for i = 1:numel(sel)
    m = app.M.(app.sel.scenario).(sel{i});
    for j = 1:numel(fld), V(i,j) = m.(fld{j}); end
end
best = zeros(numel(sel),numel(fld));
for j = 1:numel(fld)
    col = V(:,j);
    if all(isnan(col)), continue; end
    if strcmp(fld{j},'minVb'), tgt = max(col); else, tgt = min(col); end
    best(:,j) = double(col == tgt);
end
rows = repmat(struct('arm','','cells',[],'best',[]),1,numel(sel));
for i = 1:numel(sel)
    c = strings(1,numel(fld));
    for j = 1:numel(fld)
        if isnan(V(i,j)), c(j) = "-"; else, c(j) = string(sprintf(fmt{j},V(i,j))); end
    end
    rows(i).arm = sel{i}; rows(i).cells = c; rows(i).best = best(i,:);
end
d = struct('rows',rows);
end

%% ------------------------------------------------------------------------
function drawPlots(ax,app)
for k = 1:numel(ax)
    legend(ax(k),'off'); cla(ax(k)); hold(ax(k),'on'); grid(ax(k),'on'); box(ax(k),'on');
    ax(k).GridAlpha = 0.15; ax(k).FontSize = 10;
end
sel = app.sel.arms;
if ~app.has
    text(ax(1),0.5,0.5,'No saved results yet','Units','normalized','HorizontalAlignment','center');
    return
end
S = app.R.(app.sel.scenario);
for i = 1:numel(sel)
    ia = find(strcmp(app.arms,sel{i}),1);
    c  = app.col(min(ia,size(app.col,1)),:);
    d  = S.(sel{i});
    nm = app.armNm{min(ia,numel(app.armNm))};
    plot(ax(1),d.t,d.v,'Color',c,'LineWidth',1.5,'DisplayName',nm);
    plot(ax(2),d.t,d.w,'Color',c,'LineWidth',1.5);
    plot(ax(3),d.t,d.iL+d.iR,'Color',c,'LineWidth',1.5);
    plot(ax(4),d.x,d.y,'Color',c,'LineWidth',1.5);
end
if ~isempty(sel)
    d0 = S.(sel{1});
    plot(ax(1),d0.t,d0.vcmd,'k--','LineWidth',1.1,'DisplayName','operator command');
    plot(ax(2),d0.t,d0.wcmd,'k--','LineWidth',1.1);
    legend(ax(1),'Location','best','Box','off','FontSize',8);
    axis(ax(4),'equal');
end
ttl = strrep(app.sel.scenario,'_',' ');
title(ax(1),['Speed, ' ttl],'FontWeight','normal');           ylabel(ax(1),'v (m/s)');
title(ax(2),'Yaw rate','FontWeight','normal');                ylabel(ax(2),'\omega (rad/s)');
title(ax(3),'Total motor current','FontWeight','normal');     ylabel(ax(3),'I (A)');
title(ax(4),'Path in the floor plane','FontWeight','normal'); xlabel(ax(4),'x (m)'); ylabel(ax(4),'y (m)');
xlabel(ax(1),'Time (s)'); xlabel(ax(2),'Time (s)'); xlabel(ax(3),'Time (s)');
end
