%% run_stepper_exp2.m
% การทดลองที่ 2: Acceleration กับ Loss Step (ความถี่เพิ่มต่อเนื่องโดยไม่หยุดระหว่างขั้น)
%   แบบ ก (expType = 'A') : เปลี่ยนความถี่ทันที  100 -> 200 -> 400 -> ... -> 12800
%   แบบ ข (expType = 'B') : ค่อย ๆ ไต่ระหว่างขั้นด้วย rampRate (Hz/s)
%   ทั้งสองแบบค้างความถี่ละ holdTime วินาที (แบบ ข เริ่มนับหลังไต่ถึง)
%
% วิธีใช้
%   1) ในโมเดล MotorXploerkuy ตั้ง M0, M1, M2 (และ DIR) ตามเดิม ไม่ต้อง Save
%   2) ตั้ง expType ด้านล่างเป็น 'A' หรือ 'B' แล้ว Save สคริปต์
%   3) พิมพ์ run_stepper_exp2 ครั้งเดียว = โหมดนั้น แบบนั้น ครบ nReps รอบ
%
% สคริปต์สร้างสำเนาโมเดล MotorXploerkuy_exp2.slx ในโฟลเดอร์นี้เอง ต้นฉบับไม่ถูกแก้
% EN = 0 ตอนรัน, EN = 1 ตอนหยุด/พัก
%
% *** ข้อสำคัญ: สคริปต์ "ไม่หยุดเองกลางรอบ" เมื่อมอเตอร์หลุด จะรันจนครบทุกขั้นแล้วค่อยตัดสินจากข้อมูล
%     ถ้ามอเตอร์ครางค้างนาน ร้อนผิดปกติ ให้ Ctrl+C (และพร้อมตัดไฟ)
%     ถ้าไม่ต้องการรันถึงความถี่สูง ให้ตัด freqList ให้สั้นลง ***
%
% เกณฑ์ผ่านของแต่ละขั้น: ความเร็วเฉลี่ยช่วง evalWindow วินาทีสุดท้ายของช่วงค้าง
%     ต่างจากทฤษฎีไม่เกิน passTol %   หลังขั้นแรกที่ไม่ผ่าน ขั้นถัดไปไม่นับ
%     (เกณฑ์นี้อาจตรวจไม่พบการหลุดเพียงไม่กี่สเต็ป)

clear; clc; close all;

%% ===== ตั้งค่า =====
expType     = 'B';           % 'A' = แบบ ก (ทันที),  'B' = แบบ ข (ค่อย ๆ ไต่)
freqList    = 100 * 2.^(0:10);  % 100 ถึง 102400 Hz% 100 200 400 800 1600 3200 6400 12800 Hz
holdTime    = 10;            % เวลาค้างแต่ละความถี่ (วินาที)
rampRate    = 1000;          % อัตราเร่งของแบบ ข (Hz/s)
nReps       = 3;             % จำนวนรอบ
evalWindow  = 5;             % ใช้ช่วงท้ายกี่วินาทีของช่วงค้างในการตัดสิน
passTol     = 5;             % เกณฑ์ผ่าน: |ความคลาดเคลื่อนความเร็วเฉลี่ย| <= passTol %
stopRunTime = 2;             % รัน f = 0 เพื่อหยุดมอเตอร์ (วินาที)
restTime    = 5;             % พักเพิ่มระหว่างรอบ (วินาที)
stepsPerRev = 200;
usePacing   = true;
enRun       = 0;
enStop      = 1;
srcName     = 'MotorXploerkuy';
simName     = 'MotorXploerkuy_exp2';

expType = upper(expType);
if ~any(strcmp(expType, {'A', 'B'})), error('expType ต้องเป็น ''A'' หรือ ''B'''); end
if evalWindow >= holdTime, error('evalWindow ต้องน้อยกว่า holdTime'); end

%% ===== โหลดโมเดลต้นฉบับ อ่านค่าที่ตั้งไว้ =====
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
if ~bdIsLoaded(srcName)
    candidates = {fullfile(here, [srcName '.slx']), ...
                  fullfile(here, '..', 'brush DC', [srcName '.slx'])};
    found = find(cellfun(@isfile, candidates), 1);
    if isempty(found), error('ไม่พบ %s.slx กรุณาเปิดโมเดลก่อน', srcName); end
    load_system(candidates{found});
end
srcFile = get_param(srcName, 'FileName');

M0  = readConst(srcName, 'M0');
M1  = readConst(srcName, 'M1');
M2  = readConst(srcName, 'M2');
DIR = readConst(srcName, 'DIR');
if ~all(ismember([M0 M1 M2], [0 1])), error('M0, M1, M2 ต้องเป็น 0 หรือ 1'); end
microstep = min(2^(M0 + 2*M1 + 4*M2), 32);
names     = containers.Map([1 2 4 8 16 32], {'Full', 'Half', '1-4', '1-8', '1-16', '1-32'});
modeName  = names(microstep);

% ค่าที่อ่านจากต้นฉบับ (รวมค่าที่ยังไม่ได้ Save) ส่งเข้าสำเนาทุกครั้งที่รัน
fixed = {'M0', num2str(M0); 'M1', num2str(M1); 'M2', num2str(M2); 'DIR', num2str(DIR); ...
         'PWM Range', '0'; ...
         'Constant', get_param([srcName '/Constant'], 'Value')};
if getSimulinkBlockHandle([srcName '/Gain1']) ~= -1
    gain1 = get_param([srcName '/Gain1'], 'Gain');
else
    gain1 = '';
end

build_exp2_model(srcFile, fullfile(here, [simName '.slx']));

%% ===== สร้างโปรไฟล์ความถี่ =====
[profile, seg] = makeProfile(expType, freqList, holdTime, rampRate);
totalTime = seg(end).tEnd;
if expType == 'A'
    typeName = 'A';                          typeText = 'A (step change)';
else
    typeName = sprintf('B%g', rampRate);     typeText = sprintf('B (ramp %g Hz/s)', rampRate);
end

fprintf('\nการทดลอง 2 แบบ %s | โหมด %s step (M0=%d M1=%d M2=%d) DIR=%g\n', ...
    expType, modeName, M0, M1, M2, DIR);
fprintf('ความถี่ %s Hz, ค้างขั้นละ %g s, รอบละ %.1f s x %d รอบ\n', ...
    mat2str(freqList), holdTime, totalTime, nReps);
fprintf('สคริปต์ไม่หยุดเองเมื่อมอเตอร์หลุด ถ้าผิดปกติให้ Ctrl+C และพร้อมตัดไฟ\n\n');

stamp     = datestr(now, 'yyyymmdd_HHMMSS');
session   = fullfile(here, 'rawdata', 'exp2', sprintf('%s_%s_%s', modeName, typeName, stamp));
sumFolder = fullfile(session, 'summary');
mkdir(session);

info = struct('modeName', modeName, 'microstep', microstep, 'M', [M0 M1 M2], 'DIR', DIR, ...
    'EN', enRun, 'expType', expType, 'freqList', freqList, 'holdTime', holdTime, ...
    'rampRate', rampRate, 'nReps', nReps, 'evalWindow', evalWindow, 'passTol', passTol, ...
    'stepsPerRev', stepsPerRev, 'seg', seg, 'stamp', stamp);

state = containers.Map(); state('finished') = false;
cleaner = onCleanup(@() emergencyStop(state, simName, fixed, gain1, enStop));

%% ===== รันทีละรอบ =====
dt = 0.001;
tg = (0:round(totalTime/dt))' * dt;
cmdFreq  = interp1(profile(:,1), profile(:,2), tg, 'previous', 'extrap');
cmdOmega = 2*pi*cmdFreq / (stepsPerRev*microstep);
fld = {'omega', 'currentRaw', 'current'};
stack = struct('omega', nan(numel(tg), nReps), 'currentRaw', nan(numel(tg), nReps), ...
               'current', nan(numel(tg), nReps));
AllSteps = table();
RepResult = table();

for r = 1:nReps
    fprintf('รอบ %d/%d : รัน %.1f วินาที\n', r, nReps, totalTime);
    out = runProfile(simName, profile, enRun, totalTime, usePacing, fixed, gain1);
    runProfile(simName, [0 0; stopRunTime 0], enStop, stopRunTime, usePacing, fixed, gain1);

    [t,  omega]  = ts2vec(out.simout1);
    [tr, curRaw] = ts2vec(out.simout3);
    [tc, cur]    = ts2vec(out.simout);
    run = struct('rep', r, 't', t, 'omega', omega, ...
        'currentRaw', resampleTo(t, tr, curRaw), 'current', resampleTo(t, tc, cur), ...
        'cmdFreq', interp1(tg, cmdFreq, min(t, tg(end)), 'previous'), ...
        'echoT', [], 'echoFreq', [], ...
        'simout', out.simout, 'simout1', out.simout1, 'simout3', out.simout3);
    if any(strcmp(out.who, 'simout_echo'))
        [run.echoT, run.echoFreq] = ts2vec(out.simout_echo);
    end

    repFolder = fullfile(session, sprintf('%s_rep%d', typeName, r));
    mkdir(repFolder);
    save(fullfile(repFolder, 'data.mat'), 'run', 'info');
    T = table(run.t, run.cmdFreq, run.omega, run.currentRaw, run.current, ...
        'VariableNames', {'Time_s', 'CmdFreq_Hz', 'Omega_rad_s', 'CurrentRaw', 'Current_A'});
    if ~isempty(run.echoT)
        T.EchoFreq_Hz = resampleTo(run.t, run.echoT, run.echoFreq);
    end
    writetable(T, fullfile(repFolder, 'raw.csv'));

    steps = evaluateSteps(run, seg, evalWindow, passTol, stepsPerRev, microstep, modeName, expType, r);
    writetable(steps, fullfile(repFolder, 'step_result.csv'));
    AllSteps = [AllSteps; steps]; %#ok<AGROW>

    [lastPass, firstFail, complete] = repOutcome(steps);
    RepResult = [RepResult; table(r, lastPass, firstFail, complete, ...
        'VariableNames', {'Rep', 'LastPass_Hz', 'FirstFail_Hz', 'AllStepsMeasured'})]; %#ok<AGROW>

    cmdO = 2*pi*run.cmdFreq / (stepsPerRev*microstep);
    fig = plotRun(run.t, cmdO, run.omega, run.currentRaw, run.current, ...
        sprintf('%s step, %s, rep %d', modeName, typeText, r), 'off');
    saveFigure(fig, fullfile(repFolder, 'signals'));
    close(fig);

    % ค่าเฉลี่ยข้ามรอบ: เติมเฉพาะช่วงที่มีข้อมูลจริง
    for s = 1:3
        [tu, iu] = unique(run.t, 'stable');
        y = run.(fld{s})(iu);
        stack.(fld{s})(:, r) = interp1(tu, y, tg, 'linear', NaN);
    end

    disp(steps(:, {'StepFreq_Hz', 'OmegaTheory_rad_s', 'Omega_mean', 'SpeedError_pct', 'Result'}));
    fprintf('รอบ %d: ผ่านต่อเนื่องถึง %g Hz, ไม่ผ่านครั้งแรกที่ %g Hz (NaN = ไม่พบ)\n\n', r, lastPass, firstFail);

    if r < nReps && restTime > 0, pause(restTime); end
end
state('finished') = true;
set_param([srcName '/EN'], 'Value', num2str(enStop));

%% ===== สรุป =====
mkdir(sumFolder);
avg = struct('t', tg, 'cmdFreq', cmdFreq, 'omega', mean(stack.omega, 2, 'omitnan'), ...
    'currentRaw', mean(stack.currentRaw, 2, 'omitnan'), 'current', mean(stack.current, 2, 'omitnan'));

StepSummary = table();
for k = 1:numel(freqList)
    S = AllSteps(AllSteps.StepFreq_Hz == freqList(k), :);
    meas = S(S.Result ~= "NoData", :);
    row = table(string(modeName), string(expType), freqList(k), S.OmegaTheory_rad_s(1), ...
        sum(S.Result == "Pass"), sum(S.Result == "Fail"), sum(S.Result == "AfterFail"), height(meas), ...
        'VariableNames', {'Mode', 'Type', 'StepFreq_Hz', 'OmegaTheory_rad_s', ...
        'PassCount', 'FailCount', 'AfterFailCount', 'MeasuredReps'});
    cols = {'Omega_mean', 'Omega_std', 'SpeedError_pct', 'Raw_mean', 'I_mean_A', 'I_rms_A', 'I_std_A'};
    for c = 1:numel(cols)
        row.(cols{c})         = mean(meas.(cols{c}), 'omitnan');
        row.([cols{c} '_SD']) = std(meas.(cols{c}), 'omitnan');
    end
    StepSummary = [StepSummary; row]; %#ok<AGROW>
end
writetable(AllSteps,    fullfile(sumFolder, 'all_steps.csv'));
writetable(StepSummary, fullfile(sumFolder, 'step_summary.csv'));
writetable(RepResult,   fullfile(sumFolder, 'rep_result.csv'));
writetable(table(avg.t, avg.cmdFreq, avg.omega, avg.currentRaw, avg.current, ...
    'VariableNames', {'Time_s', 'CmdFreq_Hz', 'Omega_rad_s', 'CurrentRaw', 'Current_A'}), ...
    fullfile(sumFolder, 'avg_raw.csv'));
save(fullfile(sumFolder, 'session.mat'), 'info', 'AllSteps', 'StepSummary', 'RepResult', 'avg');

% หน้าต่าง 1: สัญญาณเฉลี่ยตามเวลา
fig1 = plotRun(avg.t, cmdOmega, avg.omega, avg.currentRaw, avg.current, ...
    sprintf('%s step, %s, average of %d reps', modeName, typeText, nReps), 'on');
saveFigure(fig1, fullfile(sumFolder, 'avg_signals'));

% หน้าต่าง 2: สรุปทีละขั้นความถี่
fig2 = figure('Name', 'Step summary', 'Color', 'w', 'Position', [90 60 1200 850], ...
    'WindowStyle', 'normal', 'Visible', 'on');
setLight(fig2);
tl = tiledlayout(fig2, 3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
F = StepSummary.StepFreq_Hz;

ax = nexttile(tl); hold(ax, 'on');
errorbar(ax, F, StepSummary.Omega_mean, StepSummary.Omega_mean_SD, '-o', 'LineWidth', 1.2);
plot(ax, F, StepSummary.OmegaTheory_rad_s, '--', 'LineWidth', 1.2);
legend(ax, {'Measured', 'Theory'}, 'Location', 'northwest');
formatAxis(ax, 'Angular velocity (rad/s)', F);

ax = nexttile(tl);
bar(ax, 1:numel(F), StepSummary.PassCount);
set(ax, 'XTick', 1:numel(F), 'XTickLabel', string(F)); ylim(ax, [0 nReps]);
grid(ax, 'on'); ylabel(ax, sprintf('Passed reps (of %d)', nReps)); xlabel(ax, 'STEP frequency (Hz)');

plotCols  = {'SpeedError_pct', 'Raw_mean', 'I_mean_A', 'I_std_A'};
plotLabel = {'Speed error (%)', 'Current raw, mean (PA1)', 'Current, mean (A)', 'Current ripple, SD (A)'};
for p = 1:numel(plotCols)
    ax = nexttile(tl);
    errorbar(ax, F, StepSummary.(plotCols{p}), StepSummary.([plotCols{p} '_SD']), '-o', 'LineWidth', 1.2);
    formatAxis(ax, plotLabel{p}, F);
end
title(tl, sprintf('%s step, %s (values include failed steps)', modeName, typeText));
saveFigure(fig2, fullfile(sumFolder, 'step_summary'));

fprintf('จบ: โหมด %s แบบ %s สั่ง f = 0 และ EN = %g แล้ว\nบันทึกที่: %s\n', modeName, expType, enStop, session);
disp(RepResult);
disp(StepSummary(:, {'StepFreq_Hz', 'PassCount', 'FailCount', 'AfterFailCount', ...
    'OmegaTheory_rad_s', 'Omega_mean', 'SpeedError_pct'}));
figure(fig1); figure(fig2); drawnow;

%% ===== ฟังก์ชันช่วย =====
function [profile, seg] = makeProfile(expType, freqList, holdTime, rampRate)
    % profile = [เวลา ความถี่] ทุก 1 ms,  seg = ช่วงเวลาของแต่ละขั้น
    dt = 0.001;
    seg = struct('freq', {}, 'tStart', {}, 'tHold', {}, 'tEnd', {});
    t0 = 0; prev = 0;
    for k = 1:numel(freqList)
        rampT = 0;
        if expType == 'B', rampT = abs(freqList(k) - prev) / rampRate; end
        seg(k) = struct('freq', freqList(k), 'tStart', t0, 'tHold', t0 + rampT, ...
                        'tEnd', t0 + rampT + holdTime);
        t0 = seg(k).tEnd; prev = freqList(k);
    end
    t = (0:round(t0/dt))' * dt;
    f = zeros(size(t));
    prev = 0;
    for k = 1:numel(seg)
        s = seg(k);
        inRamp = t >= s.tStart - dt/2 & t < s.tHold - dt/2;
        f(inRamp) = prev + (s.freq - prev) * (t(inRamp) - s.tStart) / (s.tHold - s.tStart);
        f(t >= s.tHold - dt/2) = s.freq;      % ขั้นถัดไปจะเขียนทับช่วงหลังของมันเอง
        prev = s.freq;
    end
    profile = [t f];
end

function steps = evaluateSteps(d, seg, evalWindow, passTol, stepsPerRev, microstep, modeName, expType, r)
    steps = table();
    failed = false;
    for k = 1:numel(seg)
        s = seg(k);
        theory = 2*pi*s.freq / (stepsPerRev*microstep);
        m = d.t >= s.tEnd - evalWindow & d.t < s.tEnd;
        covered = any(m) && max(d.t) >= s.tEnd - 0.05;   % ต้องมีข้อมูลครบถึงปลายช่วงค้าง
        v = nan(1, 8);
        if covered
            w = d.omega(m);  cr = d.currentRaw(m);  ca = d.current(m);
            v = [mean(w), std(w), 100*(abs(mean(w)) - theory)/theory, ...
                 mean(cr), mean(ca), sqrt(mean(ca.^2)), std(ca), nnz(m)];
        end
        if ~covered
            result = "NoData";
        elseif failed
            result = "AfterFail";
        elseif abs(v(3)) <= passTol
            result = "Pass";
        else
            result = "Fail";
            failed = true;
        end
        steps = [steps; table(string(modeName), string(expType), r, s.freq, s.tStart, s.tHold, s.tEnd, ...
            theory, v(1), v(2), v(3), v(4), v(5), v(6), v(7), v(8), result, ...
            'VariableNames', {'Mode', 'Type', 'Rep', 'StepFreq_Hz', 'tStart_s', 'tHold_s', 'tEnd_s', ...
            'OmegaTheory_rad_s', 'Omega_mean', 'Omega_std', 'SpeedError_pct', 'Raw_mean', ...
            'I_mean_A', 'I_rms_A', 'I_std_A', 'N', 'Result'})]; %#ok<AGROW>
    end
end

function [lastPass, firstFail, complete] = repOutcome(steps)
    p = steps.StepFreq_Hz(steps.Result == "Pass");
    q = steps.StepFreq_Hz(steps.Result == "Fail");
    lastPass = 0;      if ~isempty(p), lastPass  = max(p); end
    firstFail = NaN;   if ~isempty(q), firstFail = q(1);   end
    complete = ~any(steps.Result == "NoData");
end

function fig = plotRun(t, cmdOmega, omega, curRaw, cur, titleText, vis)
    if strcmp(vis, 'on'), style = 'normal'; else, style = get(0, 'DefaultFigureWindowStyle'); end
    fig = figure('Color', 'w', 'Position', [40 80 1400 820], 'Visible', vis, 'WindowStyle', style);
    setLight(fig);
    ax = gobjects(3, 1);
    ax(1) = subplot(3, 1, 1, 'Parent', fig); hold(ax(1), 'on');
    plot(ax(1), t, omega, 'Color', [0.65 0.78 0.92]);
    plot(ax(1), t, movmean(omega, 1000, 'omitnan'), 'Color', [0 0.25 0.6], 'LineWidth', 1.3);
    plot(ax(1), t, cmdOmega, 'r--', 'LineWidth', 1.2);
    legend(ax(1), {'Measured (raw)', 'Measured, 1 s moving mean', 'Command (theory)'}, ...
        'Location', 'northwest');
    ylabel(ax(1), 'Angular velocity (rad/s)'); title(ax(1), titleText); grid(ax(1), 'on');
    ax(2) = subplot(3, 1, 2, 'Parent', fig);
    plot(ax(2), t, curRaw); ylabel(ax(2), 'Current raw (PA1)'); grid(ax(2), 'on');
    ax(3) = subplot(3, 1, 3, 'Parent', fig);
    plot(ax(3), t, cur); ylabel(ax(3), 'Current (A)'); grid(ax(3), 'on');
    xlabel(ax(3), 'Time (s)');
    linkaxes(ax, 'x');
end

function formatAxis(ax, label, F)
    set(ax, 'XScale', 'log');
    xticks(ax, F); xlim(ax, [min(F)*0.85, max(F)*1.18]);
    grid(ax, 'on'); ylabel(ax, label); xlabel(ax, 'STEP frequency (Hz)');
end

function setLight(fig)
    try
        fig.Theme = 'light';
    catch
    end
end

function saveFigure(fig, base)
    set(fig, 'CreateFcn', 'set(gcbf, ''Visible'', ''on'')');
    savefig(fig, [base '.fig']);
    set(fig, 'CreateFcn', '');
    drawnow;
    try
        exportgraphics(fig, [base '.png'], 'Resolution', 150);
    catch e
        warning('เซฟ png ไม่สำเร็จ: %s (ไฟล์ .fig ยังอยู่)', e.message);
    end
end

function v = readConst(modelName, blockName)
    str = get_param([modelName '/' blockName], 'Value');
    v = str2double(str);
    if isnan(v), v = double(evalin('base', str)); end
end

function out = runProfile(simName, profile, en, dur, usePacing, fixed, gain1)
    simIn = Simulink.SimulationInput(simName);
    simIn = simIn.setVariable('stepFreqProfile', profile);
    simIn = simIn.setBlockParameter([simName '/EN'], 'Value', num2str(en));
    for i = 1:size(fixed, 1)
        simIn = simIn.setBlockParameter([simName '/' fixed{i,1}], 'Value', fixed{i,2});
    end
    if ~isempty(gain1)
        simIn = simIn.setBlockParameter([simName '/Gain1'], 'Gain', gain1);
    end
    simIn = simIn.setModelParameter('StopTime', num2str(dur, 10));
    if usePacing
        simIn = simIn.setModelParameter('EnablePacing', 'on', 'PacingRate', 1);
    end
    out = sim(simIn);
end

function emergencyStop(state, simName, fixed, gain1, enStop)
    if state('finished'), return; end
    fprintf(2, '\nหยุดกลางทาง -> สั่ง Stepper Frequency = 0 และ EN = %g ...\n', enStop);
    try
        runProfile(simName, [0 0; 3 0], enStop, 3, false, fixed, gain1);
    catch
        fprintf(2, 'สั่งหยุดไม่สำเร็จ กรุณาตัดไฟมอเตอร์เอง\n');
    end
end

function [t, y] = ts2vec(ts)
    t = double(ts.Time(:));
    y = double(squeeze(ts.Data));
    y = y(:);
end

function yq = resampleTo(tq, t, y)
    [t, iu] = unique(t, 'stable');  y = y(iu);
    if numel(t) < 2
        yq = repmat(y(1), size(tq));
    else
        yq = interp1(t, y, tq, 'linear', 'extrap');
    end
end
