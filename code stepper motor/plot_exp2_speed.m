%% plot_exp2_speed.m
% พล็อตความเร็วเชิงมุม (rad/s) ของการทดลองที่ 2  ไม่สั่งมอเตอร์ ไม่ต้องต่อบอร์ด
%   A = เปลี่ยนความถี่ทันที     B = ค่อยๆ ไต่ความถี่ 1000 Hz/s
%
% พิมพ์ plot_exp2_speed แล้วเลือกใน Command Window
%   1) เทียบ A กับ B ของแต่ละโหมด (Theory, A, B)
%   2) สรุปความเร็วสูงสุดที่ผ่านครบทุกรอบ ของทุกโหมด
%
% ใช้ชุดล่าสุดที่รันจบของแต่ละโหมดและแต่ละแบบ
% ขั้นที่อยู่หลังจากหลุดแล้วครบทุกรอบจะไม่พล็อต (มอเตอร์หยุดไปก่อน ไม่ใช่ผลทดสอบของความถี่นั้น)
% บันทึกที่ rawdata/exp2/speed_plots/ (ชื่อซ้ำจะเขียนทับ)

clear; clc; close all;

saveFiles = true;   % true = เปิดหน้าต่างและบันทึกไฟล์,  false = แค่เปิดหน้าต่าง

here = fileparts(mfilename('fullpath'));
if isempty(here), here = pwd; end
root = fullfile(here, 'rawdata', 'exp2');

modeList = {'Full', 'Half', '1-4', '1-8', '1-16', '1-32'};
modeName = {'Full', 'Half', '1/4', '1/8', '1/16', '1/32'};

%% ===== โหลดข้อมูล =====
M = struct('name', {}, 'A', {}, 'B', {});
for k = 1:numel(modeList)
    A = loadLatest(root, [modeList{k} '_A_*']);
    B = loadLatest(root, [modeList{k} '_B1000_*']);
    if isempty(A) && isempty(B), continue; end
    M(end+1) = struct('name', modeName{k}, 'A', A, 'B', B); %#ok<SAGROW>
end
if isempty(M), error('ไม่พบข้อมูลที่รันจบใน %s', root); end

%% ===== เมนู =====
fprintf('\nจะดูกราฟแบบไหน\n');
fprintf('  1) เทียบ A กับ B ของแต่ละโหมด\n');
fprintf('  2) สรุปความเร็วสูงสุดที่ผ่าน ของทุกโหมด\n');
choice = askNumber('พิมพ์ 1 หรือ 2 แล้วกด Enter: ', 1:2, false);
selMode = [];
if choice == 1
    fprintf('\n');
    for k = 1:numel(M), fprintf('  %d) %s step\n', k, M(k).name); end
    selMode = askNumber('พิมพ์เลขโหมด (กด Enter เฉยๆ = ทุกโหมดรวมในหน้าเดียว): ', 1:numel(M), true);
    if isempty(selMode), selMode = 1:numel(M); end
end

outFolder = '';
if saveFiles, outFolder = fullfile(root, 'speed_plots'); end

%% ===== 1) A เทียบ B =====
if choice == 1
    if isscalar(selMode)
        fig = newFigure(sprintf('%s step : A vs B', M(selMode).name), [100 100 1000 600]);
        a = axes(fig);
        plotAB(a, M(selMode));
        xlabel(a, 'STEP frequency (Hz)'); ylabel(a, 'Angular velocity (rad/s)');
        fileName = strrep(M(selMode).name, '/', '-');
    else
        fig = newFigure('All modes : A vs B', [40 60 1300 850]);
        tl = tiledlayout(fig, ceil(numel(selMode)/2), 2, 'TileSpacing', 'compact', 'Padding', 'compact');
        for k = selMode
            plotAB(nexttile(tl), M(k));
        end
        title(tl, 'A = instant step change, B = ramp 1000 Hz/s');
        xlabel(tl, 'STEP frequency (Hz)'); ylabel(tl, 'Angular velocity (rad/s)');
        fileName = 'all_modes';
    end
    saveFigure(fig, outFolder, fullfile('1_A_vs_B', fileName));
end

%% ===== 2) สรุปความเร็วสูงสุดที่ผ่าน =====
if choice == 2
    n = numel(M);
    top = nan(n, 2);  topFreq = nan(n, 2);  noFail = false(n, 2);
    for k = 1:n
        [top(k, 1), topFreq(k, 1), noFail(k, 1)] = highestPass(M(k).A);
        [top(k, 2), topFreq(k, 2), noFail(k, 2)] = highestPass(M(k).B);
    end
    fig = newFigure('Highest speed passed', [100 100 1000 600]);
    a = axes(fig);
    b = bar(a, top, 'grouped'); hold(a, 'on'); grid(a, 'on');
    for j = 1:2
        for k = 1:n
            if isnan(top(k, j)), continue; end
            prefix = '';
            if noFail(k, j), prefix = '\geq '; end
            text(a, b(j).XEndPoints(k), b(j).YEndPoints(k), sprintf('%s%.1f', prefix, top(k, j)), ...
                'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', 'FontSize', 9);
        end
    end
    xticks(a, 1:n); xticklabels(a, {M.name});
    ylim(a, [0 1.15*max(top(:))]);
    xlabel(a, 'Drive mode (step)'); ylabel(a, 'Angular velocity (rad/s)');
    title(a, 'Highest speed passed in all trials');
    legend(a, b, {'A : instant step change', 'B : ramp 1000 Hz/s'}, 'Location', 'northoutside', ...
        'Orientation', 'horizontal');
    saveFigure(fig, outFolder, fullfile('2_summary', 'highest_speed'));
    T = table(string({M.name})', topFreq(:, 1), top(:, 1), noFail(:, 1), topFreq(:, 2), top(:, 2), noFail(:, 2), ...
        'VariableNames', {'Mode', 'A_Freq_Hz', 'A_Omega_rad_s', 'A_NoFailFound', ...
        'B_Freq_Hz', 'B_Omega_rad_s', 'B_NoFailFound'});
    disp(T);
    if saveFiles, writetable(T, fullfile(outFolder, '2_summary', 'highest_speed.csv')); end
end

if saveFiles, fprintf('บันทึกที่: %s\n', outFolder); end

%% ===== ฟังก์ชันช่วย =====
function T = loadLatest(root, pattern)
    T = [];
    folders = dir(fullfile(root, pattern));
    folders = folders([folders.isdir]);
    names = sort({folders.name});
    for j = numel(names):-1:1
        file = fullfile(root, names{j}, 'summary', 'step_summary.csv');
        if isfile(file)
            T = readtable(file);
            T = sortrows(T, 'StepFreq_Hz');
            fprintf('%-14s : %s\n', strrep(pattern, '_*', ''), names{j});
            return
        end
    end
end

function plotAB(ax, m)
    hold(ax, 'on'); grid(ax, 'on');
    % แกน X ถึงขั้นแรกที่ B ไม่ผ่านเลย (ถ้าไม่มี = ทุกความถี่)
    ref = m.B;
    if isempty(ref), ref = m.A; end
    iFail = find(ref.PassCount == 0, 1);
    if isempty(iFail), fMax = max(ref.StepFreq_Hz); else, fMax = ref.StepFreq_Hz(iFail); end

    F = [];  W = [];
    for T = {m.A, m.B}
        if ~isempty(T{1})
            F = [F; T{1}.StepFreq_Hz]; %#ok<AGROW>
            W = [W; T{1}.OmegaTheory_rad_s]; %#ok<AGROW>
        end
    end
    [F, iu] = unique(F);  W = W(iu);
    W = W(F <= fMax);  F = F(F <= fMax);

    h = plot(ax, F, W, 'k--', 'LineWidth', 1.2);
    labels = {'Theory'};
    series = {m.A, m.B};
    style  = {'-o', '-s'};
    names  = {'A : instant', 'B : ramp'};
    color  = lines(2);
    for j = 1:2
        T = series{j};
        if isempty(T), continue; end
        T = T(T.PassCount + T.FailCount > 0 & T.StepFreq_Hz <= fMax, :);
        sd = T.Omega_mean_SD;
        sd(T.PassCount > 0 & T.PassCount < T.MeasuredReps) = NaN;   % ผ่านบางรอบ: แท่ง SD ไม่มีความหมาย
        h(end+1) = errorbar(ax, T.StepFreq_Hz, T.Omega_mean, sd, style{j}, ...
            'Color', color(j, :), 'LineWidth', 1.4, 'MarkerSize', 5 + 3*(j == 1)); %#ok<AGROW>
        labels{end+1} = names{j}; %#ok<AGROW>
    end
    set(ax, 'XScale', 'log'); xticks(ax, F); xticklabels(ax, compose('%g', F));
    xlim(ax, [min(F)/1.2, max(F)*1.2]);
    title(ax, sprintf('%s step : mean angular velocity of 3 trials', m.name));
    legend(ax, h, labels, 'Location', 'northwest');
end

function [omega, freq, noFail] = highestPass(T)
    % ขั้นสูงสุดที่ผ่านครบทุกรอบ โดยทุกขั้นก่อนหน้าต้องผ่านครบด้วย
    omega = NaN;  freq = NaN;  noFail = false;
    if isempty(T), return; end
    ok = T.PassCount == T.MeasuredReps & T.PassCount > 0;
    last = find(~ok, 1) - 1;
    if isempty(last), last = height(T); noFail = true; end
    if last >= 1
        omega = T.OmegaTheory_rad_s(last);
        freq  = T.StepFreq_Hz(last);
    end
end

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
