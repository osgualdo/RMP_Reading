%% Prueba del controlador PI_celeste en el motor: escalon de referencia
% Envia "pi_celeste <ref>" a la placa, registra t, ref, rpm y duty, y compara con la
% simulacion del lazo cerrado disenado en Control System Designer.
clear; clc; close all;

%% Parametros
port = "COM3";
ref  = 250;          % referencia [RPM] (0..350)
tDur = 3;          % duracion de la prueba [s]

% Modelo y controlador (deben coincidir con el diseno y con PI_celeste.h)
K = 3.7;    tau = 0.0217;  Ts = 0.01;   % <-- K y tau del modelo de Celeste (rpm.m)
if isnan(K), error("Pon en K (y tau) el modelo que identifico Celeste con rpm.m."); end
Gd = c2d(tf(K, [tau 1]), Ts, 'zoh');
Gd.InputDelay = 1;                               % 1 muestra: medicion + actuacion
C  = tf([0.18 -0.11358], [1 -1], Ts);        % C(z) = 0.18 (z-0.631)/(z-1)

%% Adquisicion
s = serialport(port, 115200);
configureTerminator(s, "CR/LF");
s.Timeout = 2;
cleanup = onCleanup(@() terminar(s));            % al salir (o Ctrl+C): parar motor

writeline(s, "stream off");
pause(0.3); flush(s);

cmd = sprintf("pi_celeste %d", round(ref));
writeline(s, cmd);
fprintf("Enviado: %s\n", cmd);

data = nan(round(tDur/Ts) + 200, 4);
n = 0;
parado = false;
t0 = tic;
while true
    line = strtrim(readline(s));
    if isempty(line)
        warning("Timeout: la placa dejo de enviar datos.");
        break;
    end
    if contains(line, "END"), break; end

    v = sscanf(line, '%f,%f,%f,%f');
    if numel(v) ~= 4
        if startsWith(line, "FAULT")
            warning("La placa detuvo el motor: %s (encoder sin pulsos con duty alto). " + ...
                    "Revisa cables, alimentacion y tierra del encoder.", line);
            continue;                            % luego llega END
        end
        if ~strcmp(line, cmd), fprintf("Placa: %s\n", line); end   % PID started, usage, busy...
        if n == 0 && toc(t0) > 3
            error("La placa no inicio el PI_celeste. Revisa el puerto o reflashea el firmware.");
        end
        continue;
    end
    n = n + 1;
    data(n,:) = v';
    if v(1)/1000 >= tDur && ~parado
        writeline(s, "stop");                    % la placa responde con END
        parado = true;
    end
end
data = data(1:n, :);
clear cleanup;
if n == 0, error("No llegaron datos."); end
save("pi_celeste_step.mat", "data");

t = data(:,1) / 1000;       % [s]
r = data(:,2);              % referencia [RPM]
y = data(:,3);              % velocidad medida [RPM]
u = data(:,4);              % duty [%]

%% Simulacion del lazo cerrado con la misma referencia
T   = feedback(C*Gd, 1);    % r -> y
Tu  = feedback(C, Gd);      % r -> u
ys  = lsim(T,  r);
us  = lsim(Tu, r);

%% Indicadores
nTail = max(1, round(0.2*n));
yss   = mean(y(end-nTail+1:end));
Mp    = max(0, (max(y) - ref) / ref * 100);
i95   = find(y >= 0.95*ref, 1);
fprintf("\nReferencia      = %d RPM\n", ref);
fprintf("RPM final       = %.1f RPM  (error %.1f RPM)\n", yss, ref - yss);
fprintf("Sobreimpulso    = %.1f %%\n", Mp);
if ~isempty(i95)
    fprintf("Tiempo al 95%%   = %.3f s\n", t(i95));
end

%% Graficas
c1 = [0.255 0.169 0.58];  c2 = [0.58 0.169 0.255];
figure('Color', 'w', 'Position', [100 100 900 650]);
tiledlayout(2, 1, 'TileSpacing', 'compact');

ax1 = nexttile;
stairs(t, r, '--k'); hold on;
stairs(t, y, 'Color', c1, 'LineWidth', 1.2);
plot(t, ys, 'Color', c2, 'LineWidth', 1.5);
ylabel('RPM'); title(sprintf('Control PI\\_celeste: escalon a %d RPM', ref));
legend('Referencia', 'Motor (real)', 'Simulacion', 'Location', 'southeast');

ax2 = nexttile;
stairs(t, u, 'Color', c1, 'LineWidth', 1.2); hold on;
plot(t, us, 'Color', c2, 'LineWidth', 1.5);
ylabel('Duty (%)'); xlabel('Tiempo (s)'); ylim([0 105]);
legend('Real', 'Simulacion', 'Location', 'southeast');

linkaxes([ax1 ax2], 'x');
set([ax1 ax2], 'XGrid', 'on', 'YGrid', 'on', 'Box', 'off');

%% ---- funciones locales ----
function terminar(s)
% Se ejecuta al terminar, con error o con Ctrl+C: detiene el motor.
try
    writeline(s, "stop");
    pause(0.1);
    writeline(s, "stream on");
    pause(0.1);
catch
end
delete(s);
end
