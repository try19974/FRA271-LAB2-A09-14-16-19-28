%% run_stepper_exp1.m
% การทดลองที่ 1: ความถี่กับลักษณะการหมุน (ออกตัวจากหยุดนิ่งทุกรอบ)
%
% วิธีใช้
%   1) เปิดโมเดล ตั้ง M0, M1, M2 เป็นโหมดที่ต้องการ (ไม่ต้อง Save) แล้วไม่ต้องกด Run ใน Simulink
%   2) พิมพ์ run_stepper_exp1 ครั้งเดียว สคริปต์วนทุกความถี่ x ทุกรอบ ของโหมดนั้น
%   3) จบแล้วเปลี่ยนโหมด พิมพ์รันใหม่ ครบทุกโหมดแล้วรัน compare_exp1
%
% 1 รอบ:  รัน runTime วินาที -> สั่ง f = 0 -> บันทึก -> พัก restTime วินาที
% EN: สคริปต์ส่ง EN = 0 ตอนรัน (ไดรเวอร์ทำงาน) และ EN = 1 ตอนหยุด/พัก (ปิดไดรเวอร์)
% การหยุดมอเตอร์ส่ง Stepper Frequency = 0 พร้อม EN = 1   ส่วน DIR ใช้ค่าตามที่ตั้งในโมเดล
%
% โครงสร้างไฟล์
%   rawdata/exp1/<โหมด>_<วันเวลา>/
%       f100/f100_rep1/   data.mat, raw.csv, stats.csv, signals.fig, signals.png
%       f100/f100_rep2/ ...
%       f100/f100_avg/    data.mat, avg_raw.csv, stats_avg.csv, signals_avg.fig/png
%       summary/          session.mat, rep_stats.csv, freq_summary.csv, กราฟสรุปโหมด
%
% สัญญาณ:  out.simout1 = ความเร็วเชิงมุม (rad/s), out.simout3 = กระแสดิบ (PA1),
%          out.simout = กระแสที่แปลงแล้วในโมเดล (A)  สคริปต์ไม่คำนวณแปลงซ้ำ
%
% หมายเหตุเรื่องค่าเฉลี่ย 3 รอบ
%   เส้นกราฟเฉลี่ย = เฉลี่ยทีละจุดเวลา ใช้ดูแนวโน้ม แต่การแกว่ง/ripple จะดูเรียบกว่าจริง
%   ค่าสถิติ (ค่าเฉลี่ย, SD, RMS) คำนวณแยกแต่ละรอบก่อน แล้วค่อยเฉลี่ย จึงไม่โดนหักล้าง

clear; clc; close all;

%% ===== ตั้งค่า (ต้องใช้ค่าเดียวกันทุกโหมด) =====
modelName   = 'MotorXploerkuy';
freqList    = 100:200:900;   % ความถี่ STEP (Hz) = 100 300 500 700 900
nReps       = 3;             % จำนวนรอบต่อความถี่
runTime     = 10;            % เวลาเก็บข้อมูลต่อรอบ (วินาที)
stopRunTime = 2;             % เวลาของการรัน f = 0 เพื่อหยุดมอเตอร์ (วินาที)
restTime    = 5;             % พักเพิ่มระหว่างรอบ (วินาที)
trimHead    = 1;             % ตัดช่วงสตาร์ทออกตอนคิดค่าสถิติ (ข้อมูลดิบยังเก็บครบ)
stepsPerRev = 200;           % จำนวน full step ต่อรอบ (1.8 deg = 200)
usePacing   = true;          % ให้ Simulink วิ่งเท่าเวลาจริง
dtAvg       = 0.001;         % แกนเวลากลางสำหรับเฉลี่ย 3 รอบ (วินาที)
enRun       = 0;             % ค่า EN ตอนรัน (ชุดนี้ 0 = ไดรเวอร์ทำงาน)
enStop      = 1;             % ค่า EN ตอนหยุดและจบ (ปิดไดรเวอร์)

%% ===== โหลดโมเดล =====
here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
if ~bdIsLoaded(modelName)
    candidates = {fullfile(here, [modelName '.slx']), ...
                  fullfile(here, '..', 'brush DC', [modelName '.slx'])};
    found = find(cellfun(@isfile, candidates), 1);
    if isempty(found)
        error('ไม่พบ %s.slx กรุณาเปิดโมเดลก่อน หรือคัดลอกมาไว้โฟลเดอร์เดียวกับสคริปต์', modelName);
    end
    load_system(candidates{found});
end
fprintf('ใช้โมเดล: %s\n', get_param(modelName, 'FileName'));

need = {'simout', 'simout1', 'simout3'};
tw   = find_system(modelName, 'SearchDepth', 1, 'BlockType', 'ToWorkspace');
have = cellfun(@(b) get_param(b, 'VariableName'), tw, 'UniformOutput', false);
missing = setdiff(need, have);
if ~isempty(missing)
    error('ในโมเดลไม่มี To Workspace ชื่อ: %s', strjoin(missing, ', '));
end

%% ===== อ่านโหมดจากโมเดล =====
M0  = readConst(modelName, 'M0');
M1  = readConst(modelName, 'M1');
M2  = readConst(modelName, 'M2');
DIR = readConst(modelName, 'DIR');
if ~all(ismember([M0 M1 M2], [0 1]))
    error('M0, M1, M2 ต้องเป็น 0 หรือ 1 (ตอนนี้ %g %g %g)', M0, M1, M2);
end
% ตาราง DRV8825: M0 คือบิตต่ำสุด, ค่า 101 / 011 / 111 เป็น 1/32 ทั้งหมด
microstep = min(2^(M0 + 2*M1 + 4*M2), 32);
names     = containers.Map([1 2 4 8 16 32], ...
            {'Full', 'Half', '1-4', '1-8', '1-16', '1-32'});
modeName  = names(microstep);

nF    = numel(freqList);
total = nF * nReps;
estMin = (total*(runTime + stopRunTime) + (total-1)*restTime) / 60;
fprintf('\nโหมด: %s step (M0=%d M1=%d M2=%d)  DIR=%g  EN ตอนรัน=%g ตอนหยุด=%g\n', ...
    modeName, M0, M1, M2, DIR, enRun, enStop);
fprintf('ความถี่ %s Hz x %d รอบ = %d รอบ, ประมาณ %.1f นาที (ไม่รวมเวลาเริ่ม Simulink)\n\n', ...
    mat2str(freqList), nReps, total, estMin);

stamp      = datestr(now, 'yyyymmdd_HHMMSS');
session    = fullfile(here, 'rawdata', 'exp1', sprintf('%s_%s', modeName, stamp));
sumFolder  = fullfile(session, 'summary');
mkdir(session);

info = struct('modeName', modeName, 'microstep', microstep, 'M', [M0 M1 M2], ...
    'DIR', DIR, 'EN', enRun,'freqList', freqList, 'nReps', nReps, 'runTime', runTime, ...
    'restTime', restTime, 'trimHead', trimHead, 'stepsPerRev', stepsPerRev, 'stamp', stamp);

% ถ้า error หรือ Ctrl+C กลางทาง ให้สั่ง f = 0 และ EN = 1 ก่อนออก
state = containers.Map(); state('finished') = false;
cleaner = onCleanup(@() emergencyStop(state, modelName, enStop));

%% ===== รันทุกความถี่ =====
fld = {'omega', 'currentRaw', 'current'};
RepStats    = table();
FreqSummary = table();
avgData     = struct('freq', {}, 't', {}, 'omega', {}, 'currentRaw', {}, 'current', {});
count = 0;

for k = 1:nF
    f = freqList(k);
    omegaTheory = 2*pi*f / (stepsPerRev*microstep);
    rpmTheory   = 60*f   / (stepsPerRev*microstep);
    freqFolder  = fullfile(session, sprintf('f%g', f));
    tg    = (0 : dtAvg : runTime)';
    stack = struct('omega', zeros(numel(tg), nReps), 'currentRaw', zeros(numel(tg), nReps), ...
                   'current', zeros(numel(tg), nReps));
    freqStats = table();

    for r = 1:nReps
        count = count + 1;
        fprintf('(%2d/%d) %s  f = %g Hz  รอบ %d/%d : รัน %g วินาที\n', ...
            count, total, modeName, f, r, nReps, runTime);
        out = runOnce(modelName, f, enRun, runTime, usePacing);
        runOnce(modelName, 0, enStop, stopRunTime, usePacing);   % หยุดมอเตอร์ + ปิดไดรเวอร์

        [t,  omega]  = ts2vec(out.simout1);
        [tr, curRaw] = ts2vec(out.simout3);
        [tc, cur]    = ts2vec(out.simout);
        run = struct('freq', f, 'rep', r, 't', t, 'omega', omega, ...
            'currentRaw', resampleTo(t, tr, curRaw), 'current', resampleTo(t, tc, cur), ...
            'simout', out.simout, 'simout1', out.simout1, 'simout3', out.simout3);

        % ---- บันทึกรอบนี้ ----
        repName   = sprintf('f%g_rep%d', f, r);
        repFolder = fullfile(freqFolder, repName);
        mkdir(repFolder);
        save(fullfile(repFolder, 'data.mat'), 'run', 'info');
        writetable(table(run.t, run.omega, run.currentRaw, run.current, ...
            'VariableNames', {'Time_s', 'Omega_rad_s', 'CurrentRaw', 'Current_A'}), ...
            fullfile(repFolder, 'raw.csv'));

        row = calcStats(run, trimHead, modeName, microstep, f, r, omegaTheory, rpmTheory);
        writetable(row, fullfile(repFolder, 'stats.csv'));
        freqStats = [freqStats; row]; %#ok<AGROW>

        fig = plotSignals(run, sprintf('%s step, f = %g Hz, rep %d', modeName, f, r));
        saveFigure(fig, fullfile(repFolder, 'signals'));
        close(fig);

        for s = 1:3
            stack.(fld{s})(:, r) = resampleTo(tg, run.t, run.(fld{s}));
        end
        fprintf('        ความเร็วเฉลี่ย %.2f rpm (ทฤษฎี %.2f rpm), บันทึกแล้ว\n', row.Speed_rpm, rpmTheory);

        if count < total && restTime > 0
            pause(restTime);
        end
    end

    % ---- เฉลี่ยทุกรอบของความถี่นี้ ----
    avg = struct('freq', f, 't', tg, 'omega', mean(stack.omega, 2), ...
        'currentRaw', mean(stack.currentRaw, 2), 'current', mean(stack.current, 2));
    avgData(k) = avg;

    fs = table(string(modeName), microstep, f, nReps, omegaTheory, rpmTheory, ...
        'VariableNames', {'Mode', 'Microstep', 'StepFreq_Hz', 'Reps', 'OmegaTheory_rad_s', 'RpmTheory'});
    cols = {'Omega_mean', 'Omega_std', 'Speed_rpm', 'SpeedError_pct', 'Raw_mean', 'Raw_std', ...
            'I_mean_A', 'I_meanabs_A', 'I_rms_A', 'I_std_A'};
    for c = 1:numel(cols)
        fs.(cols{c})         = mean(freqStats.(cols{c}));
        fs.([cols{c} '_SD']) = std(freqStats.(cols{c}));     % ความต่างระหว่างรอบ
    end
    RepStats    = [RepStats; freqStats]; %#ok<AGROW>
    FreqSummary = [FreqSummary; fs];     %#ok<AGROW>

    avgFolder = fullfile(freqFolder, sprintf('f%g_avg', f));
    mkdir(avgFolder);
    save(fullfile(avgFolder, 'data.mat'), 'avg', 'stack', 'freqStats', 'fs', 'info');
    writetable(table(avg.t, avg.omega, avg.currentRaw, avg.current, ...
        'VariableNames', {'Time_s', 'Omega_rad_s', 'CurrentRaw', 'Current_A'}), ...
        fullfile(avgFolder, 'avg_raw.csv'));
    writetable(fs, fullfile(avgFolder, 'stats_avg.csv'));
    fig = plotSignals(avg, sprintf('%s step, f = %g Hz, average of %d reps', modeName, f, nReps));
    saveFigure(fig, fullfile(avgFolder, 'signals_avg'));
    close(fig);
end
state('finished') = true;
set_param([modelName '/EN'], 'Value', num2str(enStop));   % ช่อง EN ในโมเดลเป็น 1 ด้วย (ไม่ได้ Save โมเดล)

%% ===== สรุปของโหมด =====
mkdir(sumFolder);
writetable(RepStats,    fullfile(sumFolder, 'rep_stats.csv'));
writetable(FreqSummary, fullfile(sumFolder, 'freq_summary.csv'));
save(fullfile(sumFolder, 'session.mat'), 'info', 'RepStats', 'FreqSummary', 'avgData');

% หน้าต่าง 1: สัญญาณเฉลี่ยตามเวลา (แถว = สัญญาณ, คอลัมน์ = ความถี่)
fig1 = figure('Name', [modeName ' : average signals'], 'Color', 'w', ...
    'Position', [30 80 1500 800], 'WindowStyle', 'normal', 'Visible', 'on');
setLight(fig1);
tl  = tiledlayout(fig1, 3, nF, 'TileSpacing', 'compact', 'Padding', 'compact');
lab = {'Angular velocity (rad/s)', 'Current raw (PA1)', 'Current (A)'};
for s = 1:3
    ax = gobjects(nF, 1);
    for k = 1:nF
        ax(k) = nexttile(tl, (s-1)*nF + k);
        plot(ax(k), avgData(k).t, avgData(k).(fld{s}));
        grid(ax(k), 'on'); xlim(ax(k), [0 runTime]);
        if s == 1, title(ax(k), sprintf('%g Hz', avgData(k).freq)); end
    end
    linkaxes(ax, 'y');
    yAll = vertcat(avgData.(fld{s}));
    if max(yAll) > min(yAll), ylim(ax(1), [min(yAll) max(yAll)] + [-0.05 0.05]*(max(yAll) - min(yAll))); end
    ylabel(ax(1), lab{s});
end
title(tl, sprintf('%s step : average of %d reps', modeName, nReps));
xlabel(tl, 'Time (s)');
saveFigure(fig1, fullfile(sumFolder, 'avg_signals'));

% หน้าต่าง 2: ค่าสรุปเทียบความถี่ (error bar = SD ระหว่างรอบ)
fig2 = figure('Name', [modeName ' : summary vs frequency'], 'Color', 'w', ...
    'Position', [80 60 1200 850], 'WindowStyle', 'normal', 'Visible', 'on');
setLight(fig2);
tl = tiledlayout(fig2, 3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
F  = FreqSummary.StepFreq_Hz;

ax = nexttile(tl); hold(ax, 'on');
errorbar(ax, F, FreqSummary.Speed_rpm, FreqSummary.Speed_rpm_SD, '-o', 'LineWidth', 1.2);
plot(ax, F, FreqSummary.RpmTheory, '--', 'LineWidth', 1.2);
legend(ax, {'Measured', 'Theory'}, 'Location', 'northwest');
formatAxis(ax, 'Speed (rpm)', F);

plotCols  = {'SpeedError_pct', 'Raw_mean', 'I_mean_A', 'I_rms_A', 'I_std_A'};
plotLabel = {'Speed error (%)', 'Current raw, mean (PA1)', 'Current, mean (A)', ...
             'Current, RMS (A)', 'Current ripple, SD (A)'};
for p = 1:numel(plotCols)
    ax = nexttile(tl);
    errorbar(ax, F, FreqSummary.(plotCols{p}), FreqSummary.([plotCols{p} '_SD']), '-o', 'LineWidth', 1.2);
    formatAxis(ax, plotLabel{p}, F);
end
title(tl, sprintf('%s step : mean of %d reps (error bar = SD between reps)', modeName, nReps));
saveFigure(fig2, fullfile(sumFolder, 'mode_summary'));

fprintf('\nจบโหมด %s สั่ง f = 0 และ EN = %g แล้ว\nบันทึกที่: %s\n', modeName, enStop, session);
disp(FreqSummary(:, {'StepFreq_Hz', 'RpmTheory', 'Speed_rpm', 'Speed_rpm_SD', ...
    'SpeedError_pct', 'Raw_mean', 'I_mean_A', 'I_rms_A', 'I_std_A'}));
fprintf('เปลี่ยน M0, M1, M2 แล้วพิมพ์ run_stepper_exp1 อีกครั้งสำหรับโหมดถัดไป\n');
figure(fig1); figure(fig2); drawnow;

%% ===== ฟังก์ชันช่วย =====
function row = calcStats(d, trimHead, modeName, microstep, f, r, omegaTheory, rpmTheory)
    m = d.t >= trimHead;
    w = d.omega(m);  cr = d.currentRaw(m);  ca = d.current(m);
    rpm = abs(mean(w))*60/(2*pi);                       % ขนาดความเร็ว ไม่สนทิศ
    row = table(string(modeName), microstep, f, r, nnz(m), omegaTheory, rpmTheory, ...
        mean(w), std(w), rpm, 100*(rpm - rpmTheory)/rpmTheory, ...
        mean(cr), std(cr), mean(ca), mean(abs(ca)), sqrt(mean(ca.^2)), std(ca), ...
        'VariableNames', {'Mode', 'Microstep', 'StepFreq_Hz', 'Rep', 'N', ...
        'OmegaTheory_rad_s', 'RpmTheory', 'Omega_mean', 'Omega_std', 'Speed_rpm', ...
        'SpeedError_pct', 'Raw_mean', 'Raw_std', 'I_mean_A', 'I_meanabs_A', 'I_rms_A', 'I_std_A'});
end

function fig = plotSignals(d, titleText)
    % สร้างแบบซ่อนไว้ (ไม่ให้หน้าต่างเด้งระหว่างรัน) ใช้บันทึกเป็นไฟล์
    fig = figure('Color', 'w', 'Position', [60 60 1100 800], 'Visible', 'off');
    setLight(fig);
    fld = {'omega', 'currentRaw', 'current'};
    lab = {'Angular velocity (rad/s)', 'Current raw (PA1)', 'Current (A)'};
    ax = gobjects(3, 1);
    for s = 1:3
        ax(s) = subplot(3, 1, s, 'Parent', fig);
        plot(ax(s), d.t, d.(fld{s}));
        grid(ax(s), 'on'); ylabel(ax(s), lab{s});
    end
    title(ax(1), titleText);
    xlabel(ax(3), 'Time (s)');
    linkaxes(ax, 'x');
end

function formatAxis(ax, label, F)
    grid(ax, 'on'); ylabel(ax, label); xlabel(ax, 'STEP frequency (Hz)');
    xticks(ax, F);
    if numel(F) > 1, xlim(ax, [min(F) max(F)] + [-0.05 0.05]*(max(F) - min(F))); end
end

function setLight(fig)
    try
        fig.Theme = 'light';
    catch
    end
end

function saveFigure(fig, base)
    % บันทึก .fig (เปิดแล้วขึ้นหน้าต่างเสมอ) และ .png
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
    if isnan(v)
        v = double(evalin('base', str));
    end
end

function out = runOnce(modelName, freq, en, dur, usePacing)
    simIn = Simulink.SimulationInput(modelName);
    simIn = simIn.setBlockParameter([modelName '/Stepper Frequency'], 'Value', num2str(freq));
    simIn = simIn.setBlockParameter([modelName '/EN'], 'Value', num2str(en));
    simIn = simIn.setBlockParameter([modelName '/PWM Range'], 'Value', '0');   % DC motor ไม่ต้องหมุน
    simIn = simIn.setModelParameter('StopTime', num2str(dur));
    if usePacing
        simIn = simIn.setModelParameter('EnablePacing', 'on', 'PacingRate', 1);
    end
    out = sim(simIn);
end

function emergencyStop(state, modelName, enStop)
    if state('finished'), return; end
    fprintf(2, '\nหยุดกลางทาง -> สั่ง Stepper Frequency = 0 และ EN = %g ...\n', enStop);
    try
        runOnce(modelName, 0, enStop, 3, false);
        set_param([modelName '/EN'], 'Value', num2str(enStop));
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
