function matlab_angle_servo_ui()
    %% Serial port setup
    portName = "COM3";
    baudRate = 115200;

    delete(serialportfind);
    sp = serialport(portName, baudRate);
    configureTerminator(sp, "LF");
    flush(sp);

    %% Create the interface
    fig = uifigure('Name', 'ESP32 Angle Servo - Hammerstein & Lead Compensator (auto log)', ...
                   'Position', [90 60 1050 700]);

    %% Angle plot and not-settled markers
    axAng = uiaxes(fig, 'Position', [45 450 690 215]);
    title(axAng, 'Target vs Measured Angle (Not Settled / Oscillation Markers)');
    xlabel(axAng, 'Time (s)');
    ylabel(axAng, 'Angle (deg)');
    grid(axAng, 'on');
    hold(axAng, 'on');

    hRef = animatedline(axAng, 'Color', [0.85 0.33 0.10], 'LineStyle', '--', ...
                        'LineWidth', 1.8, 'DisplayName', 'Target (deg)');
    hPos = animatedline(axAng, 'Color', [0.00 0.45 0.74], ...
                        'LineWidth', 2.0, 'DisplayName', 'Measured Angle (deg)');
    hNoStop = plot(axAng, nan, nan, 's', 'MarkerSize', 9, ...
                   'MarkerEdgeColor', [0.65 0.00 0.00], ...
                   'MarkerFaceColor', [1.00 0.25 0.15], ...
                   'LineStyle', 'none', 'DisplayName', 'Not Settled / Oscillating');
    legend(axAng, 'Location', 'northwest');

    %% Angular velocity plot
    axVel = uiaxes(fig, 'Position', [45 250 690 155]);
    title(axVel, 'Angular Velocity (deg/s)');
    xlabel(axVel, 'Time (s)');
    ylabel(axVel, 'Velocity (deg/s)');
    grid(axVel, 'on');
    hold(axVel, 'on');
    hVel = animatedline(axVel, 'Color', [0.15 0.25 0.75], 'LineWidth', 1.7);
    yline(axVel, 0, ':', 'Color', [0.5 0.5 0.5]);

    %% PWM control signal plot
    axPwm = uiaxes(fig, 'Position', [45 50 690 155]);
    title(axPwm, 'Motor Control Signal (PWM)');
    xlabel(axPwm, 'Time (s)');
    ylabel(axPwm, 'PWM');
    ylim(axPwm, [-200 200]);
    grid(axPwm, 'on');
    hold(axPwm, 'on');
    hPwm = animatedline(axPwm, 'Color', [0.47 0.67 0.19], 'LineWidth', 1.5);

    %% Side control panel
    pnl = uipanel(fig, 'Title', 'Angle Control & Status', 'Position', [755 50 270 615]);

    lblTarget = uilabel(pnl, 'Text', 'Target Angle: 0.0°', ...
        'Position', [15 550 240 26], 'FontWeight', 'bold', 'FontSize', 13);

    sldAng = uislider(pnl, 'Position', [20 525 225 3], ...
        'Limits', [-360 360], 'Value', 0, ...
        'MajorTicks', [-360 -180 0 180 360]);
    sldAng.ValueChangedFcn = @(src, ~) sendAngle(round(src.Value, 1));

    uibutton(pnl, 'Text', 'Angle 0°', 'Position', [20 435 105 32], ...
        'ButtonPushedFcn', @(~,~) sendAngle(0));
    uibutton(pnl, 'Text', 'Angle +90°', 'Position', [140 435 105 32], ...
        'ButtonPushedFcn', @(~,~) sendAngle(90));
    uibutton(pnl, 'Text', 'Angle +180°', 'Position', [20 395 105 32], ...
        'ButtonPushedFcn', @(~,~) sendAngle(180));
    uibutton(pnl, 'Text', 'Angle -90°', 'Position', [140 395 105 32], ...
        'ButtonPushedFcn', @(~,~) sendAngle(-90));

    lblKc = uilabel(pnl, 'Text', 'Controller Gain Kc: 4.5', ...
        'Position', [15 345 240 24], 'FontWeight', 'bold');
    sldKc = uislider(pnl, 'Position', [20 322 225 3], ...
        'Limits', [1.0 10.0], 'Value', 4.5, ...
        'MajorTicks', [1 4 7 10]);
    sldKc.ValueChangedFcn = @(src, ~) sendKc(round(src.Value, 2));

    uibutton(pnl, 'Text', 'Reset Angle (ZERO)', 'Position', [20 255 225 32], ...
        'BackgroundColor', [1 0.93 0.8], ...
        'ButtonPushedFcn', @(~,~) zeroAngle());

    btnAuto = uibutton(pnl, 'state', 'Text', 'Auto Test (0° <-> 90°)', ...
        'Position', [20 208 225 34]);

    lblLive = uilabel(pnl, 'Text', 'Ang: 0.0° | Vel: 0.0°/s | PWM: 0', ...
        'Position', [15 152 240 30], 'FontSize', 11.5);

    lblStatus = uilabel(pnl, 'Text', 'Status: Stopped at target', ...
        'Position', [15 75 240 60], 'FontSize', 12, 'FontWeight', 'bold', ...
        'FontColor', [0.10 0.50 0.15]);

    btnSave = uibutton(pnl, 'Text', 'Save Data (servo_log)', ...
        'Position', [20 25 225 32], ...
        'ButtonPushedFcn', @(~,~) saveLogToBase());

    fig.CloseRequestFcn = @(~,~) cleanup();

    %% Logging and detection variables
    logData = [];
    noStopX = [];
    noStopY = [];

    lastRef = nan;
    moveStartT = nan;
    lastSignVel = 0;
    reversalCount = 0;
    lastMarkerT = -10;

    %% Log file (written automatically during the session)
    stamp = char(datetime('now', 'Format', 'yyyyMMdd_HHmmss'));
    logName = fullfile(pwd, ['servo_log_' stamp '.csv']);
    logFile = fopen(logName, 'w');
    assert(logFile > 0, 'Cannot create the log file in the current folder');
    fprintf(logFile, 'time_s,target_deg,angle_deg,velocity_degs,pwm\n');
    fprintf('Logging to: %s\n', logName);

    %% Detection thresholds (degrees)
    angTol = 3.0;
    settleTimeout = 1.2;
    movingSpeedMin = 15.0;
    markInterval = 0.25;

    function sendAngle(degVal)
        sldAng.Value = degVal;
        lblTarget.Text = sprintf('Target Angle: %.1f°', degVal);
        moveStartT = nan;
        reversalCount = 0;
        if isvalid(sp)
            writeline(sp, sprintf('A:%.2f', degVal));
        end
    end

    function sendKc(kcVal)
        lblKc.Text = sprintf('Controller Gain Kc: %.2f', kcVal);
        if isvalid(sp)
            writeline(sp, sprintf('KC:%.2f', kcVal));
        end
    end

    function zeroAngle()
        sldAng.Value = 0;
        lblTarget.Text = 'Target Angle: 0.0°';
        moveStartT = nan;
        reversalCount = 0;
        if isvalid(sp)
            writeline(sp, 'ZERO');
        end
    end

    function saveLogToBase()
        assignin('base', 'servo_log', logData);
        fclose(logFile);
        logFile = fopen(logName, 'a');
        uialert(fig, sprintf('%d samples saved to:\n%s', size(logData,1), logName), ...
                'Saved', 'Icon', 'success');
    end

    function cleanup()
        if isvalid(sp)
            writeline(sp, 'A:0');
            pause(0.05);
            delete(sp);
        end
        fclose(logFile);
        assignin('base', 'servo_log', logData);
        fprintf('Log saved: %s (%d samples)\n', logName, size(logData,1));
        delete(fig);
    end

    %% Live read and plot loop
    tStart = tic;
    lastToggle = 0;
    autoState = false;

    while isvalid(fig)
        if btnAuto.Value
            nowT = toc(tStart);
            if nowT - lastToggle >= 3.0
                lastToggle = nowT;
                autoState = ~autoState;
                if autoState
                    sendAngle(90);
                else
                    sendAngle(0);
                end
            end
        end

        while isvalid(sp) && sp.NumBytesAvailable > 0
            lineStr = readline(sp);
            vals = sscanf(lineStr, '%f,%f,%f,%f,%f');
            if numel(vals) == 5
                t = vals(1);
                rDeg = vals(2);
                pDeg = vals(3);
                vDeg = vals(4);
                u = vals(5);

                logData(end+1, :) = [t, rDeg, pDeg, vDeg, u];
                fprintf(logFile, '%.3f,%.2f,%.2f,%.1f,%d\n', t, rDeg, pDeg, vDeg, u);

                if isnan(lastRef) || abs(rDeg - lastRef) > 1e-3
                    lastRef = rDeg;
                    moveStartT = t;
                    reversalCount = 0;
                end

                if abs(vDeg) > movingSpeedMin
                    curSign = sign(vDeg);
                    if lastSignVel ~= 0 && curSign ~= lastSignVel
                        reversalCount = reversalCount + 1;
                    end
                    lastSignVel = curSign;
                end

                addpoints(hRef, t, rDeg);
                addpoints(hPos, t, pDeg);
                addpoints(hVel, t, vDeg);
                addpoints(hPwm, t, u);

                elapsed = t - moveStartT;
                notAtAngle = abs(rDeg - pDeg) > angTol;
                stillMoving = abs(vDeg) > movingSpeedMin;
                isOscillating = (reversalCount >= 2) && stillMoving;
                failedToStop = (~isnan(moveStartT)) && (elapsed >= settleTimeout) && ...
                               (notAtAngle || stillMoving || isOscillating);

                if isOscillating
                    lblStatus.Text = 'Warning: oscillating, not settled!';
                    lblStatus.FontColor = [0.75 0.05 0.05];
                elseif failedToStop
                    lblStatus.Text = sprintf('Warning: not settled (error %.1f° | speed %.1f°/s)', abs(rDeg - pDeg), vDeg);
                    lblStatus.FontColor = [0.80 0.25 0.00];
                elseif stillMoving
                    lblStatus.Text = 'Status: Moving to target';
                    lblStatus.FontColor = [0.00 0.45 0.74];
                else
                    lblStatus.Text = 'Status: Stopped at target';
                    lblStatus.FontColor = [0.10 0.50 0.15];
                end

                if failedToStop && (t - lastMarkerT) >= markInterval
                    noStopX(end+1) = t;
                    noStopY(end+1) = pDeg;
                    set(hNoStop, 'XData', noStopX, 'YData', noStopY);
                    lastMarkerT = t;
                end

                if t > 15
                    xlim(axAng, [t - 15, t]);
                    xlim(axVel, [t - 15, t]);
                    xlim(axPwm, [t - 15, t]);
                end

                lblLive.Text = sprintf('Ang: %.1f° | Vel: %.1f°/s | PWM: %.0f', pDeg, vDeg, u);
            end
        end
        drawnow limitrate;
    end
end