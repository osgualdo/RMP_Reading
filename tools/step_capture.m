function T = step_capture(pwm, duration_ms, pre_ms, opts)
%STEP_CAPTURE  Run a PWM step on the STM32 and capture the RPM response.
%
%   T = step_capture(pwm)                     0 -> pwm %, 1000 ms, 100 ms pre
%   T = step_capture(pwm, duration_ms)
%   T = step_capture(pwm, duration_ms, pre_ms)
%   T = step_capture(..., Port="COM3", Save=true, Plot=true, OutDir=pwd)
%
%   Sends "step <pwm> <duration_ms> <pre_ms>" to the board over the ST-Link
%   virtual COM port, reads the CSV table it prints, and returns it as a
%   table with columns t_ms, pwm, counts, rpm. Optionally saves a CSV file
%   and plots the response together with first-order estimates
%   (gain, time constant).
%
%   Close the VS Code Serial Monitor first: only one program can use the
%   COM port at a time.
%
%   Example:
%       T = step_capture(100, 1500);
%       T = step_capture(80, 2000, 200, Port="COM3");

arguments
    pwm         (1,1) double {mustBeInRange(pwm, -100, 100)}
    duration_ms (1,1) double {mustBePositive, mustBeInteger} = 1000
    pre_ms      (1,1) double {mustBeNonnegative, mustBeInteger} = 100
    opts.Port   (1,1) string = ""
    opts.Baud   (1,1) double = 115200
    opts.Save   (1,1) logical = true
    opts.Plot   (1,1) logical = true
    opts.OutDir (1,1) string = pwd
end

%% Open the serial port
port = opts.Port;
if port == ""
    ports = serialportlist("available");
    if isempty(ports)
        error("step_capture:noPort", ...
            "No free COM port found. Is the board connected and the Serial Monitor closed?");
    elseif numel(ports) > 1
        error("step_capture:manyPorts", ...
            "Several COM ports found (%s). Pass one with Port=""COMx"".", strjoin(ports, ", "));
    end
    port = ports(1);
end

s = serialport(port, opts.Baud);
configureTerminator(s, "CR/LF");
cleanup = onCleanup(@() finish(s));   % always stop the motor and release the port

%% Quiet the periodic stream and clear old output
writeline(s, "stream off");
pause(0.3);
flush(s);

%% Start the capture
cmd = sprintf("step %d %d %d", round(pwm), duration_ms, pre_ms);
fprintf("%s: %s\n", port, cmd);
writeline(s, cmd);

s.Timeout = 2;
line = wait_for(s, ["capturing", "cannot", "usage", "Unknown"]);
if ~startsWith(line, "capturing")
    error("step_capture:board", "Board refused the command: %s", line);
end

% Data is printed after the capture finishes: allow for its duration.
s.Timeout = (duration_ms + pre_ms) / 1000 + 5;
header = wait_for(s, "# step");
s.Timeout = 5;
wait_for(s, "t_ms,");
fprintf("%s\n", header);

%% Read rows until "# end"
nmax = 1000;
data = nan(nmax, 4);
n = 0;
while true
    line = strtrim(readline(s));
    if startsWith(line, "# end")
        break
    end
    v = sscanf(line, "%f,%f,%f,%f");
    if numel(v) == 4
        n = n + 1;
        data(n, :) = v.';
    end
end
data = data(1:n, :);
T = array2table(data, VariableNames=["t_ms", "pwm", "counts", "rpm"]);
fprintf("Received %d samples.\n", n);

%% First-order estimates (approximate: RPM is quantized to 1 count/sample)
post = T(T.t_ms > 0, :);
pre  = T(T.t_ms <= 0, :);
y0   = mean(pre.rpm);
ntail = max(1, round(0.2 * height(post)));
yss  = mean(post.rpm(end-ntail+1:end));
dy   = yss - y0;
du   = post.pwm(1) - pre.pwm(end);
K    = dy / du;

% 63 % crossing, linearly interpolated between the two samples around it.
y63 = y0 + 0.632 * dy;
idx = find(abs(post.rpm - y0) >= 0.632 * abs(dy), 1);
if isempty(idx) || dy == 0
    tau = NaN;
elseif idx == 1
    tau = post.t_ms(1);
else
    t1 = post.t_ms(idx-1);  r1 = post.rpm(idx-1);
    t2 = post.t_ms(idx);    r2 = post.rpm(idx);
    tau = t1 + (y63 - r1) * (t2 - t1) / (r2 - r1);
end
fprintf("Initial RPM:   %8.1f\n", y0);
fprintf("Final RPM:     %8.1f  (mean of last %d samples)\n", yss, ntail);
fprintf("Gain K:        %8.3f  RPM per %% PWM\n", K);
fprintf("Time const tau:%8.0f  ms  (63%% of the change)\n", tau);

%% Save
if opts.Save
    if ~isfolder(opts.OutDir)
        mkdir(opts.OutDir);
    end
    name = sprintf("step_%+d_%s.csv", round(pwm), string(datetime("now", Format="yyyyMMdd_HHmmss")));
    file = fullfile(opts.OutDir, name);
    writetable(T, file);
    fprintf("Saved %s\n", file);
end

%% Plot
if opts.Plot
    % Each sample is the mean over the interval ENDING at t_ms, so draw it
    % from t_ms - dt to t_ms (stairs draws a value from its x to the next x).
    dt = median(diff(T.t_ms));
    tx = [T.t_ms - dt; T.t_ms(end)];
    figure(Name="Step response");
    yyaxis left
    stairs(tx, [T.rpm; T.rpm(end)], LineWidth=1.2);
    ylabel("RPM");
    hold on
    yline(yss, "--", sprintf("final %.1f RPM", yss));
    if ~isnan(tau)
        yline(y63, ":", "63%");
        xline(tau, ":", sprintf("\\tau = %.0f ms", tau));
    end
    hold off
    yyaxis right
    stairs(tx, [T.pwm; T.pwm(end)], LineWidth=1);
    ylabel("PWM (%)");
    ylim(sort([min(T.pwm) max(T.pwm)]) + [-5 5]);
    xlabel("t (ms)");
    title(sprintf("Step %.0f%% \\rightarrow %.0f%%  (K = %.2f RPM/%%, \\tau = %.0f ms)", ...
        pre.pwm(end), post.pwm(1), K, tau));
    grid on
end
end

%% ---- helpers -----------------------------------------------------------

function line = wait_for(s, prefixes)
% Read lines until one starts with any of the given prefixes.
while true
    line = readline(s);
    if isempty(line)
        error("step_capture:timeout", "Timed out waiting for '%s'.", strjoin(prefixes, "' or '"));
    end
    line = strtrim(line);
    if any(startsWith(line, prefixes))
        return
    end
end
end

function finish(s)
% Runs on normal exit, error or Ctrl+C: make sure the motor is off.
try
    writeline(s, "stop");
    pause(0.1);
    writeline(s, "stream on");
    pause(0.1);
catch
end
delete(s);
end
