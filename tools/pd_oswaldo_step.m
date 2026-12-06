%% Prueba del controlador PD_oswaldo (posicion) en el motor: escalon de referencia
% Envia "pd_oswaldo <grados>" a la placa, registra t, ref, posicion y duty, y
% compara con la simulacion (lineal y con saturacion).
clear; clc; close all;

%% Parametros
port = "COM3";
ref  = 90;         % referencia [grados] (negativo = gira al reves)
                   % u(0) = 4.8*ref -> con ref <= ~20 casi no satura
tDur = 1.5;        % duracion de la prueba [s]

% Modelo y controlador (deben coincidir con el diseno y con PD_oswaldo.h)
K = 4.021;  tau = 0.0288;  Ts = 0.01;
A1 = 0;  B0 = 4.8;  B1 = -3.392;               % u(k) = 4.8 e(k) - 3.392 e(k-1)
umax = 100;

Gw = c2d(tf(K, [tau 1]), Ts, 'zoh');
Gw.InputDelay = 1;
Gth = minreal(absorbDelay(Gw) * tf([6*Ts 0], [1 -1], Ts));   % [grados/%]
C   = tf([B0 B1], [1 -A1], Ts);

%% Adquisicion
s = serialport(port, 115200);
configureTerminator(s, "CR/LF");
s.Timeout = 2;
cleanup = onCleanup(@() terminar(s));            % al salir (o Ctrl+C): parar motor

writeline(s, "stream off");
pause(0.3); flush(s);

cmd = sprintf("pd_oswaldo %d", round(ref));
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
            warning("La placa detuvo el motor: %s. Revisa el encoder y que " + ...
                    "'motor 30' de RPM positivas.", line);
            continue;                            % luego llega END
        end
        if ~strcmp(line, cmd), fprintf("Placa: %s\n", line); end   % POS started, usage, busy...
        if n == 0 && toc(t0) > 3
            error("La placa no inicio el PD_oswaldo. Revisa el puerto o reflashea el firmware.");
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
save("pd_oswaldo_step.mat", "data");

t = data(:,1) / 1000;       % [s]
r = data(:,2);              % referencia [grados]
y = data(:,3);              % posicion medida [grados]
u = data(:,4);              % duty aplicado [%]

%% Simulacion con la misma referencia
[yl, ul] = sim_lazo(Gth, C, r, Inf);     % lineal
[ys, us] = sim_lazo(Gth, C, r, umax);    % con saturacion

%% Indicadores (banda de 2 %)
fprintf("\nReferencia = %g grados\n", ref);
fprintf("%-16s %10s %10s %12s\n", "", "ts(2%) [s]", "Mp [%]", "e_ss [grados]");
indicadores("Real",           t, y,  ref);
indicadores("Sim. lineal",    t, yl, ref);
indicadores("Sim. saturada",  t, ys, ref);

%% Graficas
c1 = [0.255 0.169 0.58];  c2 = [0.58 0.169 0.255];  c3 = [0.45 0.45 0.45];
figure('Color', 'w', 'Position', [100 100 900 650]);
tiledlayout(2, 1, 'TileSpacing', 'compact');

ax1 = nexttile;
stairs(t, r, '--k'); hold on;
stairs(t, y, 'Color', c1, 'LineWidth', 1.4);
plot(t, ys, 'Color', c2, 'LineWidth', 1.5);
plot(t, yl, ':', 'Color', c3, 'LineWidth', 1.5);
ylabel('Posicion (grados)');
title(sprintf('Control PD\\_oswaldo: escalon de %g grados', ref));
legend('Referencia', 'Motor (real)', 'Sim. con saturacion', 'Sim. lineal', ...
       'Location', 'southeast');

ax2 = nexttile;
stairs(t, u, 'Color', c1, 'LineWidth', 1.2); hold on;
stairs(t, us, 'Color', c2, 'LineWidth', 1.2);
yline([-umax umax], ':k', 'HandleVisibility', 'off');
ylabel('Duty (%)'); xlabel('Tiempo (s)'); ylim([-105 105]);
legend('Real (incluye comp. zona muerta)', 'Simulacion', 'Location', 'northeast');

linkaxes([ax1 ax2], 'x');
set([ax1 ax2], 'XGrid', 'on', 'YGrid', 'on', 'Box', 'off');

%% ---- funciones locales ----
function indicadores(nombre, t, y, ref)
% Tiempo de establecimiento (2 %), sobreimpulso y error en estado estacionario.
banda = 0.02 * abs(ref);
fuera = find(abs(y - ref) > banda, 1, 'last');
if isempty(fuera)
    ts = 0;
elseif fuera == numel(y)
    ts = NaN;                                    % nunca entro en la banda
else
    ts = t(fuera + 1);
end
Mp  = max(0, (max(sign(ref)*y) - abs(ref)) / abs(ref) * 100);
nT  = max(1, round(0.2*numel(y)));
ess = ref - mean(y(end-nT+1:end));
fprintf("%-16s %10.3f %10.1f %12.2f\n", nombre, ts, Mp, ess);
end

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
