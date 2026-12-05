%% auto_duty_sweep.m
% รันอัตโนมัติ: แต่ละ duty เป็น "การรัน Simulink 1 ครั้ง" (Run -> เก็บค่า -> Stop)
% ลำดับ:  10% (runTime) -> stop -> พัก -> 0% (stopRunTime) -> stop -> พัก
%         -> 20% -> 0% -> ... -> 100% -> 0% แล้วจบ
% หลังทุก duty จะมีรัน 0% เสมอ เพื่อหยุดมอเตอร์ (บอร์ดน่าจะค้างค่า PWM ล่าสุดหลัง Simulink stop)
% ถ้า error หรือกด Ctrl+C กลางทาง สคริปต์จะสั่ง 0% ให้ก่อนออก
%
% สัญญาณ (To Workspace, Timeseries):
%   simout1 = Motor Angular Velocity, simout = Current (หลัง K),
%   simout2 = PWM, simout3 = Current ดิบ (PA1)

clear; clc; close all;

%% ===== ตั้งค่า =====
modelName   = 'MotorXploerkuy';
pwmBlock    = [modelName '/PWM Range'];   % Constant block ค่า 0-100 (%)
dutyList    = 0:10:100;                   % duty ที่ต้องการวัด (%) หมุนทางบวก (หมุนสวนทางใช้ค่าติดลบ 0:-10:-100) เริ่มที่ 0% (เก็บ/พล็อตเฉพาะ 0% ตัวแรกนี้ ส่วน 0% ที่คั่นหลังแต่ละ duty ไม่เก็บ)
runTime     = 5;                     % วินาทีต่อการรัน duty 1 ครั้ง
stopRunTime = 10;                   % วินาทีของรัน 0% ที่ใช้หยุดมอเตอร์
restTime    = 0;                        % วินาทีที่พักระหว่างการรัน (Simulink หยุดอยู่)
trimHead    = 1;                          % ตัดหัวแต่ละรัน (ช่วงตัวกรองไต่ขึ้น/สตาร์ท/เร่งความเร็ว) ตอนสรุปค่า, ถ้า cutoff 1 Hz ใช้ 2
trimTail    = 0;                          % ตัดท้ายแต่ละรัน (0 = ไม่ตัด)
usePacing   = true;                       % ให้ Simulink วิ่งเท่าเวลาจริง
% กระแส (หน่วย A ตามที่ calibrate 0.2-5 A) ใช้ out.simout ที่แปลงในโมเดลแล้ว (ดิบ-2109)*(1/-33.4) ไม่คำนวณซ้ำในสคริปต์
% ค่าดิบ (out.simout3) เก็บแยกไว้เฉยๆ  abs ใส่เฉพาะค่าเฉลี่ยกระแสของแต่ละ duty ในตารางสรุป

stamp    = datestr(now, 'yyyymmdd_HHMMSS');
outFolder = fullfile(pwd, 'rawdata', ['sweep_' stamp]);
mkdir(outFolder);

%% ===== แผนการรัน: duty, 0, duty, 0, ... =====
planDuty = []; planIsRest = []; planDur = [];
for d = dutyList
    planDuty(end+1) = d;  planIsRest(end+1) = false;  planDur(end+1) = runTime;      %#ok<SAGROW>
    % ทุก duty (รวม 0% รอบแรก) ตามด้วยรัน 0% หยุดมอเตอร์ stopRunTime วินาที (ไม่เก็บค่า)
    planDuty(end+1) = 0;  planIsRest(end+1) = true;   planDur(end+1) = stopRunTime;  %#ok<SAGROW>
end
nRun = numel(planDuty);
fprintf('ทั้งหมด %d รัน ใช้เวลาประมาณ %.0f วินาที\n', nRun, sum(planDur) + (nRun-1)*restTime);

load_system(modelName);

% ตรวจว่ามี To Workspace ครบทั้ง 4 ตัวก่อนเริ่ม
need = {'simout', 'simout1', 'simout2', 'simout3'};
tw_blocks = find_system(modelName, 'SearchDepth', 1, 'BlockType', 'ToWorkspace');
have = cellfun(@(b) get_param(b, 'VariableName'), tw_blocks, 'UniformOutput', false);
missing = setdiff(need, have);
if ~isempty(missing)
    error('ในโมเดลไม่มี To Workspace ชื่อ: %s (และต้อง Save โมเดลด้วย)', strjoin(missing, ', '));
end

% ถ้าหยุดกลางคัน (error / Ctrl+C) ให้สั่ง 0% ก่อนออก
state = containers.Map(); state('finished') = false;
cleaner = onCleanup(@() emergencyStop(state, modelName, pwmBlock)); %#ok<NASGU>

%% ===== รันทีละช่วง =====
runs = struct('duty', {}, 'dur', {}, 't', {}, 'omega', {}, 'current', {}, 'currentRaw', {}, 'pwm', {});
for k = 1:nRun
    if planIsRest(k)
        fprintf('(%2d/%d) 0 %%  : หยุดมอเตอร์ %d วินาที\n', k, nRun, planDur(k));
    else
        fprintf('(%2d/%d) %3d %% : เก็บค่า %d วินาที\n', k, nRun, planDuty(k), planDur(k));
    end

    out = runOnce(modelName, pwmBlock, planDuty(k), planDur(k), usePacing);

    % รัน 0% ใช้แค่หยุดมอเตอร์ ไม่เก็บข้อมูลและไม่เอาไปพล็อต
    if ~planIsRest(k)
        [tw, omega]   = ts2vec(out.simout1);
        [tc, current] = ts2vec(out.simout);
        [tp, pwm]     = ts2vec(out.simout2);
        [tr, curRaw]  = ts2vec(out.simout3);
        current = resampleTo(tw, tc, current, 'linear');
        curRaw  = resampleTo(tw, tr, curRaw,  'linear');
        pwm     = resampleTo(tw, tp, pwm,     'previous');   % PWM เป็นค่าคงที่ อาจถูกบันทึกแค่ 1 จุด

        i = numel(runs) + 1;
        runs(i).duty = planDuty(k);  runs(i).dur = planDur(k);
        runs(i).t = tw;  runs(i).omega = omega;  runs(i).current = current;
        runs(i).currentRaw = curRaw;  runs(i).pwm = pwm;
    end

    if k < nRun && restTime > 0
        fprintf('        หยุดพัก %d วินาที ...\n', restTime);
        pause(restTime);
    end
end
state('finished') = true;   % รันสุดท้ายเป็น 0% อยู่แล้ว ไม่ต้องหยุดฉุกเฉิน

%% ===== เตรียมค่า =====
for k = 1:numel(runs)
    runs(k).currentA = runs(k).current;                 % out.simout (A) จากโมเดล ไม่แก้ค่ารายจุด
    runs(k).rpm      = runs(k).omega * 60 / (2*pi);     % rad/s -> rpm
end

%% ===== สรุปและบันทึก =====
Summary = table();
nMeas   = numel(runs);       % เฉพาะรัน duty ที่วัด (ไม่รวมรัน 0%)
longTbl = cell(nMeas, 1);
for k = 1:nMeas
    r = runs(k);
    m = r.t >= trimHead & r.t <= (r.dur - trimTail);
    Summary = [Summary; table(k, r.duty, nnz(m), ...
        mean(r.omega(m)), std(r.omega(m)), mean(r.rpm(m)), abs(mean(r.currentA(m))), std(r.currentA(m)), ...
        mean(r.currentRaw(m)), std(r.currentRaw(m)), mean(r.pwm(m)), ...
        'VariableNames', {'Run','Duty_pct','N','Omega_rad_s_mean','Omega_rad_s_std','Speed_rpm_mean','CurrentA_mean_abs','CurrentA_std','CurrentRaw_mean','CurrentRaw_std','PWM_mean'})]; %#ok<AGROW>
    longTbl{k} = table(repmat(k, numel(r.t), 1), repmat(r.duty, numel(r.t), 1), r.t, r.omega, r.rpm, r.currentA, r.currentRaw, r.pwm, ...
        'VariableNames', {'Run','Duty_pct','Time_s','Omega_rad_s','Speed_rpm','CurrentA','CurrentRaw','PWM'});
end
Raw = vertcat(longTbl{:});

save(fullfile(outFolder, 'sweep_data.mat'), 'runs', ...
     'Raw', 'Summary', 'trimHead', 'trimTail', 'runTime', 'stopRunTime', 'restTime');
writetable(Raw,     fullfile(outFolder, 'raw_full.csv'));         % เก็บเต็ม ไม่ตัด, เวลาเริ่มจาก 0 ใหม่ในแต่ละรัน
writetable(Summary, fullfile(outFolder, 'summary_per_run.csv'));  % คิดจากช่วงที่ตัดหัวท้ายแล้ว

%% ===== กราฟ =====
% 1) ทุกรันต่อกัน (เว้นช่วงพักตามจริง) แรเงาเขียว = ช่วงที่ใช้คำนวณค่าเฉลี่ย
gap  = 2;                                       % เว้นช่องว่างระหว่างรันบนกราฟ (วินาที)
offs = (0:nMeas-1)' * (runTime + gap);
fig1 = figure('Name','All runs','Color','w','Position',[50 50 1100 850]);
fld = {'omega', 'currentA', 'currentRaw', 'pwm'};
lab = {'Angular velocity (rad/s)', 'Current (A)', 'Current (raw)', 'PWM'};
for s = 1:4
    ax = subplot(4,1,s); hold(ax, 'on');
    yAll = vertcat(runs.(fld{s}));
    yl = [min(yAll) max(yAll)]; if diff(yl) == 0, yl = yl + [-1 1]; end
    for k = 1:nMeas
        x0 = offs(k) + trimHead;  x1 = offs(k) + runs(k).dur - trimTail;
        patch(ax, [x0 x1 x1 x0], [yl(1) yl(1) yl(2) yl(2)], [0.2 0.7 0.3], 'FaceAlpha', 0.15, 'EdgeColor', 'none');
    end
    for k = 1:nMeas
        plot(ax, runs(k).t + offs(k), runs(k).(fld{s}), 'Color', [0.1 0.4 0.8], 'LineWidth', 0.8);
        if s == 1
            text(ax, offs(k) + runs(k).dur/2, yl(2), sprintf('%d%%', runs(k).duty), ...
                'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom');
        end
    end
    ylim(ax, yl); grid(ax, 'on'); ylabel(ax, lab{s});
end
xlabel('Time (s) (ต่อแต่ละ duty เข้าด้วยกัน)'); subplot(4,1,1);
title('เฉพาะรัน duty ที่วัด (แรเงาเขียว = ช่วงที่ใช้คำนวณ)');
linkaxes(findall(fig1, 'Type', 'axes'), 'x');
savefig(fig1, fullfile(outFolder, 'all_runs.fig'));
savePng(fig1, fullfile(outFolder, 'all_runs.png'));

% 2) ค่าเฉลี่ย vs duty (เฉพาะรัน duty ที่วัด)
S = sortrows(Summary, 'Duty_pct');   % เรียง duty จากลบไปบวก เส้นกราฟจะได้ไม่ลากข้ามกลับไปมา
fig2 = figure('Name','Mean vs duty','Color','w','Position',[100 100 900 650]);
subplot(2,1,1);
errorbar(S.Duty_pct, S.Omega_rad_s_mean, S.Omega_rad_s_std, '-o', 'LineWidth', 1);
grid on; ylabel('Angular velocity (rad/s)'); title('ค่าเฉลี่ย ± SD ต่อ duty');
subplot(2,1,2);
errorbar(S.Duty_pct, S.CurrentA_mean_abs, S.CurrentA_std, '-o', 'LineWidth', 1);
grid on; ylabel('Current (A)'); xlabel('Duty cycle (%)');
savefig(fig2, fullfile(outFolder, 'mean_vs_duty.fig'));
savePng(fig2, fullfile(outFolder, 'mean_vs_duty.png'));
figure(fig1); figure(fig2);   % โชว์กราฟทั้งสองหน้าต่างตอนรันเสร็จ

fprintf('เสร็จแล้ว (รันสุดท้ายคือ 0%% มอเตอร์หยุดแล้ว) บันทึกที่: %s\n', outFolder);
disp(Summary);

%% ===== ฟังก์ชันช่วย =====
function out = runOnce(modelName, pwmBlock, duty, dur, usePacing)
    simIn = Simulink.SimulationInput(modelName);
    simIn = simIn.setBlockParameter(pwmBlock, 'Value', num2str(duty));
    simIn = simIn.setModelParameter('StopTime', num2str(dur));
    if usePacing
        simIn = simIn.setModelParameter('EnablePacing', 'on', 'PacingRate', 1);
    end
    out = sim(simIn);
end

function emergencyStop(state, modelName, pwmBlock)
    if state('finished'), return; end
    fprintf(2, '\nหยุดกลางทาง -> สั่งมอเตอร์ 0%% ...\n');
    try
        runOnce(modelName, pwmBlock, 0, 3, false);
    catch
        fprintf(2, 'สั่ง 0%% ไม่สำเร็จ กรุณาตัดไฟมอเตอร์เอง\n');
    end
end

function yq = resampleTo(tq, t, y, method)
    % ถ้ามีจุดเดียว (เช่น Constant block ถูกบันทึกแค่ตอน t=0) ให้ใช้ค่านั้นตลอด
    [t, iu] = unique(t, 'stable');  y = y(iu);
    if numel(t) < 2
        yq = repmat(y(1), size(tq));
    else
        yq = interp1(t, y, tq, method, 'extrap');
    end
end

function [t, y] = ts2vec(ts)
    t = ts.Time(:);
    y = squeeze(ts.Data);
    y = double(y(:));
end

function savePng(fig, fname)
% เซฟ png แบบไม่ให้สคริปต์ล้ม: ลอง exportgraphics -> saveas -> print ถ้าไม่ได้ให้เตือนเฉยๆ
    drawnow;
    try
        exportgraphics(fig, fname, 'Resolution', 200);
        return
    catch e1
        warning('exportgraphics ล้มเหลว (%s) ลอง saveas แทน', e1.message);
    end
    try
        saveas(fig, fname);
    catch e2
        try
            print(fig, fname, '-dpng', '-r150');
        catch e3
            warning('เซฟ %s ไม่สำเร็จ: %s (ไฟล์ .fig ยังเซฟไว้แล้ว)', fname, e3.message);
        end
        warning('saveas ล้มเหลว: %s', e2.message);
    end
end
