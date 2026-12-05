%% plot_exp1_speed.m
% พล็อตความเร็วเชิงมุม (rad/s) ของการทดลองที่ 1  ไม่สั่งมอเตอร์ ไม่ต้องต่อบอร์ด
%
% พิมพ์ plot_exp1_speed แล้วเลือกใน Command Window
%   1) ความถี่เดียวกัน คนละโหมด
%   2) โหมดเดียวกัน หลายความถี่
%   3) สรุปความเร็วเฉลี่ยเทียบความถี่ของทุกโหมด (เส้นประ = ทฤษฎี)
%
% รวมข้อมูลจากทุกชุดที่รันจบของแต่ละโหมด (เช่น ชุด 100-900 กับชุด 1100-1500)
% ถ้าความถี่ซ้ำกันหลายชุด จะใช้ชุดล่าสุด
% บันทึกที่ rawdata/exp1/speed_plots/ (ชื่อซ้ำจะเขียนทับ ไม่สร้างโฟลเดอร์ใหม่ทุกครั้ง)
%   1_same_freq/  ชื่อไฟล์ตามความถี่ เช่น 100Hz
%   2_same_mode/  ชื่อไฟล์ตามโหมด เช่น Full, 1-4
%   3_summary/

clear; clc; close all;

saveFiles = true;   % true = เปิดหน้าต่างและบันทึกไฟล์,  false = แค่เปิดหน้าต่าง

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
root = fullfile(here, 'rawdata', 'exp1');

modeList = {'Full', 'Half', '1-4', '1-8', '1-16', '1-32'};
modeName = {'Full', 'Half', '1/4', '1/8', '1/16', '1/32'};

%% ===== รวบรวมข้อมูล =====
M = struct('name', {}, 'items', {});
cond = [];
for k = 1:numel(modeList)
    folders = dir(fullfile(root, [modeList{k} '_*']));
    folders = folders([folders.isdir]);
    names = sort({folders.name});                 % เก่า -> ใหม่
    items = struct('freq', {}, 'folder', {}, 'theory', {}, 'mean', {}, 'sd', {});
    for j = 1:numel(names)
        file = fullfile(root, names{j}, 'summary', 'session.mat');
        if ~isfile(file), continue; end
        S = load(file, 'info', 'RepStats');
        cond = [cond; S.info.runTime, S.info.nReps, S.info.trimHead, S.info.DIR]; %#ok<AGROW>
        for f = S.info.freqList(:)'
            R = S.RepStats(S.RepStats.StepFreq_Hz == f, :);
            it = struct('freq', f, 'folder', fullfile(root, names{j}, sprintf('f%g', f)), ...
                'theory', R.OmegaTheory_rad_s(1), 'mean', mean(R.Omega_mean), 'sd', std(R.Omega_mean));
            old = find([items.freq] == f);
            if isempty(old), items(end+1) = it; else, items(old) = it; end %#ok<SAGROW>
        end
        fprintf('%-5s : %s  (%s Hz)\n', modeName{k}, names{j}, num2str(S.info.freqList));
    end
    if ~isempty(items)
        [~, order] = sort([items.freq]);
        M(end+1) = struct('name', modeName{k}, 'items', items(order)); %#ok<SAGROW>
    end
end
if isempty(M), error('ไม่พบข้อมูลที่รันจบใน %s', root); end
if size(unique(cond, 'rows'), 1) > 1
    warning('เงื่อนไข (runTime, nReps, trimHead, DIR) ของแต่ละชุดไม่เท่ากัน');
end

allFreq = [];
for k = 1:numel(M), allFreq = union(allFreq, [M(k).items.freq]); end

%% ===== เมนูเลือกกราฟ =====
fprintf('\nจะดูกราฟแบบไหน\n');
fprintf('  1) ความถี่เดียวกัน คนละโหมด\n');
fprintf('  2) โหมดเดียวกัน หลายความถี่\n');
fprintf('  3) สรุปความเร็วเฉลี่ยทุกโหมด\n');
choice = askNumber('พิมพ์ 1, 2 หรือ 3 แล้วกด Enter: ', 1:3, false);
selFreq = [];  selMode = [];
if choice == 1
    fprintf('\nความถี่ที่มี (Hz): %s\n', num2str(allFreq(:)'));
    selFreq = askNumber('พิมพ์ความถี่ (กด Enter เฉยๆ = ทุกความถี่): ', allFreq, true);
    if isempty(selFreq), selFreq = allFreq(:)'; end
elseif choice == 2
    fprintf('\n');
    for k = 1:numel(M), fprintf('  %d) %s step\n', k, M(k).name); end
    selMode = askNumber('พิมพ์เลขโหมด (กด Enter เฉยๆ = ทุกโหมด): ', 1:numel(M), true);
    if isempty(selMode), selMode = 1:numel(M); end
end

outFolder = '';
if saveFiles
    outFolder = fullfile(root, 'speed_plots');
    if ~isfolder(outFolder), mkdir(outFolder); end
end

%% ===== 2) โหมดเดียวกัน หลายความถี่ =====
for k = selMode
    it = M(k).items;
    x = [it.freq];
    fig = newFigure(sprintf('%s step : speed vs frequency', M(k).name), [60+25*k 80+10*k 900 550]);
    a = axes(fig);
    plotMeanSpeed(a, x, it);
    xticks(a, x);
    if numel(x) > 1, xlim(a, [min(x) max(x)] + [-0.05 0.05]*(max(x) - min(x))); end
    xlabel(a, 'STEP frequency (Hz)');
    title(a, sprintf('%s step : mean angular velocity of %d trials', M(k).name, cond(1, 2)));
    saveFigure(fig, outFolder, fullfile('2_same_mode', strrep(M(k).name, '/', '-')));
end

%% ===== 1) ความถี่เดียวกัน คนละโหมด =====
for n = 1:numel(selFreq)
    f = selFreq(n);
    it = M(1).items([]);
    names = {};
    for k = 1:numel(M)
        i = find([M(k).items.freq] == f);
        if ~isempty(i)
            it(end+1) = M(k).items(i); %#ok<SAGROW>
            names{end+1} = M(k).name; %#ok<SAGROW>
        end
    end
    x = 1:numel(it);
    fig = newFigure(sprintf('%g Hz : speed of each mode', f), [80+25*n 100+10*n 900 550]);
    a = axes(fig);
    plotMeanSpeed(a, x, it);
    xticks(a, x); xticklabels(a, names); xlim(a, [0.5 numel(it)+0.5]);
    xlabel(a, 'Drive mode (step)');
    title(a, sprintf('f = %g Hz : mean angular velocity of %d trials', f, cond(1, 2)));
    saveFigure(fig, outFolder, fullfile('1_same_freq', sprintf('%gHz', f)));
end

%% ===== ความเร็วเฉลี่ยเทียบความถี่ =====
if choice == 3
colors = lines(numel(M));
fig = newFigure('Mean speed vs frequency', [100 100 1000 650]);
a = axes(fig); hold(a, 'on');
h = gobjects(numel(M), 1);
Summary = table();
for k = 1:numel(M)
    it = M(k).items;
    h(k) = errorbar(a, [it.freq], [it.mean], [it.sd], 'o', 'Color', colors(k, :), 'LineWidth', 1.4);
    plot(a, [it.freq], [it.theory] .* sign([it.mean]), '--', 'Color', colors(k, :));
    Summary = [Summary; table(repmat(string(M(k).name), numel(it), 1), [it.freq]', [it.theory]', ...
        [it.mean]', [it.sd]', 'VariableNames', {'Mode', 'StepFreq_Hz', 'OmegaTheory_rad_s', ...
        'OmegaMean_rad_s', 'SD_between_reps'})]; %#ok<AGROW>
end
set(a, 'YScale', 'log'); grid(a, 'on'); xticks(a, allFreq);
xlabel(a, 'STEP frequency (Hz)'); ylabel(a, 'Mean angular velocity (rad/s, log scale)');
title(a, sprintf('All modes : mean angular velocity of %d trials (markers = measured, dashed = theory)', cond(1, 2)));
legend(a, h, {M.name}, 'Location', 'eastoutside');
saveFigure(fig, outFolder, fullfile('3_summary', 'mean_speed_vs_freq'));
if saveFiles, writetable(Summary, fullfile(outFolder, '3_summary', 'speed_summary.csv')); end
end

if saveFiles, fprintf('บันทึกที่: %s\n', outFolder); end

%% ===== ฟังก์ชันช่วย =====
function v = askNumber(prompt, allowed, emptyOk)
    while true
        v = str2double(input(prompt, 's'));
        if isnan(v)
            if emptyOk, v = []; return; end
        elseif ismember(v, allowed)
            return
        end
        fprintf('ค่าไม่ถูกต้อง ลองใหม่\n');
    end
end

function plotMeanSpeed(ax, x, it)
    y = [it.mean];
    s = sign(y); s(s == 0) = 1;
    errorbar(ax, x, y, [it.sd], '-o', 'LineWidth', 1.4); hold(ax, 'on');
    plot(ax, x, s .* [it.theory], '--', 'LineWidth', 1.4);
    grid(ax, 'on'); ylabel(ax, 'Angular velocity (rad/s)');
    legend(ax, {'Measured', 'Theory'}, 'Location', 'best');
end

function fig = newFigure(name, pos)
    fig = figure('Name', name, 'Color', 'w', 'Position', pos, 'WindowStyle', 'normal');
    try
        fig.Theme = 'light';
    catch
    end
end

function saveFigure(fig, folder, name)
    if isempty(folder), drawnow; return; end
    base = fullfile(folder, name);
    if ~isfolder(fileparts(base)), mkdir(fileparts(base)); end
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
