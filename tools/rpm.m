%% Identificacion del motor: PRBS9 + modelo ARX por minimos cuadrados
% Procedimiento (Control Computarizado, "Pasos para identificar un sistema"):
%   - Se aplica la PRBS9 3 veces seguidas (3N)
%   - 1er periodo: se desecha (transitorio inicial)
%   - 2do periodo: identificacion por ARX + minimos cuadrados
%   - 3er periodo: validacion con Fit(%)
clear; clc; close all;

%% Parametros (deben coincidir con el firmware PRSB9.c)
port     = "COM3";
Ts       = 0.01;     % periodo de muestreo [s]       (PERIOD_MS)
cpr      = 680;      % cuentas por revolucion        (ENCODER_DEFAULT_CPR)
tStart   = 1.0;      % inicio de la PRBS [s]         (T_START_MS)
Tb       = 0.1;      % duracion de un bit [s]        (T_BIT_MS)
nPer     = 3;        % periodos de PRBS              (PRBS_PERIODS)
dutyLow  = 35;       % duty bajo de la PRBS [%]
dutyHigh = 95;       % duty alto de la PRBS [%]

N    = round(511*Tb/Ts);       % muestras en un periodo de PRBS9
tEnd = tStart + nPer*511*Tb;   % fin del experimento [s]

%% Adquisicion
s = serialport(port, 115200);
configureTerminator(s, "CR/LF");
s.Timeout = 2;
cleanup = onCleanup(@() terminar(s));                   % al salir (o Ctrl+C): parar motor

% 1) Apagar el stream "RPM: ..." para que la placa no pierda el comando
writeline(s, "stream off");
pause(0.3); flush(s);

% 2) Enviar el comando y esperar la confirmacion de la placa
cmd = sprintf("prbs9 %d %d", dutyLow, dutyHigh);
writeline(s, cmd);
fprintf("Enviado: %s\n", cmd);
t0 = tic;
while true
    line = strtrim(readline(s));
    if startsWith(line, "PRBS9 test started")
        fprintf("Placa: %s\n", line);
        break;
    elseif ~isempty(line) && ~strcmp(line, cmd)
        fprintf("Placa: %s\n", line);                   % usage, busy, Unknown command...
    end
    if toc(t0) > 3
        error("La placa no confirmo el inicio de la PRBS9. Revisa el puerto o reflashea el firmware.");
    end
end
fprintf("Adquiriendo %.0f s...\n", tEnd);

% 3) Leer datos hasta END
data  = nan(round(tEnd/Ts) + 500, 3);                   % prealocado
n     = 0;
tAcq  = tic;
while true
    line = readline(s);
    if isempty(line)
        warning("Timeout: la placa dejo de enviar datos (sin END).");
        break;
    end
    if contains(line, "END"), break; end
    if toc(tAcq) > tEnd + 20
        warning("Se supero el tiempo maximo de adquisicion.");
        break;
    end

    v = sscanf(line, '%f,%f,%f');
    if numel(v) ~= 3, continue; end
    n = n + 1;
    data(n,:) = v';

    if mod(n, 100) == 0                                 % progreso cada ~1 s
        fprintf("t = %5.1f / %.1f s\n", v(1)/1000, tEnd);
    end
end
data = data(1:n, :);
clear cleanup;                                          % para motor y libera el puerto
if n == 0
    error("No llegaron datos.");
end
save("prbs.mat", "data");

t = data(:,1) / 1000;                % tiempo [s]
u = data(:,2);                       % duty [%]
y = data(:,3) * 60 / (Ts*cpr);       % velocidad [RPM]

%% Division de los datos en 3 periodos de N muestras
i0 = find(t > tStart, 1);                       % primera muestra con PRBS
if isempty(i0) || i0 + nPer*N - 1 > numel(t)
    error("Datos incompletos: se necesitan %d periodos de PRBS (%d muestras).", nPer, nPer*N);
end
iTr  = i0        : i0 +   N - 1;                % periodo 1: transitorio (se desecha)
iId  = i0 +   N  : i0 + 2*N - 1;                % periodo 2: identificacion
iVal = i0 + 2*N  : i0 + 3*N - 1;                % periodo 3: validacion

%% Identificacion: ARX de 1er orden por minimos cuadrados
%   y(k) = b0*u(k) + a1*y(k-1) + b1*u(k-1) + e(k)
%   y(k) = P' * m(k) + e(k)
%     P'    = [b0  a1  b1]                      (parametros)
%     m'(k) = [u(k)  y(k-1)  u(k-1)]            (mediciones)
%
%   Y' = P' * M' + E'   ->   J = E'E minimo   ->   P = (M'M)^-1 M'Y
k  = iId;
MT = [u(k)';                                    % u(k)
      y(k-1)';                                  % y(k-1)
      u(k-1)'];                                 % u(k-1)
M  = MT';
Y  = y(k);

P  = M \ Y;                                     % = inv(M'*M)*M'*Y (forma recomendada)
b0 = P(1);  a1 = P(2);  b1 = P(3);
fprintf("\nP = [b0 a1 b1] = [%.5f  %.5f  %.5f]\n", b0, a1, b1);

%% Funcion de transferencia discreta y continua
Gz = tf([b0 b1], [1 -a1], Ts)                   % G(z) = (b0 + b1 z^-1)/(1 - a1 z^-1)
Gs = d2c(Gz)                                    % G(s) equivalente

K   = (b0 + b1) / (1 - a1);                     % ganancia estatica [RPM/%]
tau = -Ts / log(a1);                            % constante de tiempo [s] (a1 = e^(-Ts/tau))
fprintf("Modelo 1er orden: G(s) = %.3f / (%.4f s + 1)\n", K, tau);

%% Validacion con el 3er periodo
ym = lsim(Gz, u);                               % salida simulada con todos los datos
                                                % (el 1er periodo absorbe la condicion inicial)
yv  = y(iVal);
yvm = ym(iVal);
fit = 100 * (1 - norm(yv - yvm) / norm(yv - mean(yv)));
fprintf("Fit (validacion) = %.1f %%\n", fit);

% Opcional: comparacion con el System Identification Toolbox
if license('test', 'Identification_Toolbox')
    datos_val = iddata(yv, u(iVal), Ts);
    figure; compare(datos_val, Gz);
end

%% Graficas
c1 = [0.255 0.169 0.58];  c2 = [0.58 0.169 0.255];

% Experimento completo con los 3 periodos marcados
figure('Color', 'w', 'Position', [100 100 900 600]);
tiledlayout(2, 1, 'TileSpacing', 'compact');
ax1 = nexttile;
stairs(t, u, 'Color', c1); ylabel('Duty (%)'); ylim([0 105]);
title('Experimento PRBS9: transitorio | identificacion | validacion');
ax2 = nexttile;
plot(t, y, 'Color', c1); hold on; plot(t, ym, 'Color', c2, 'LineWidth', 1.2);
ylabel('RPM'); xlabel('Tiempo (s)'); legend('Real', 'Modelo', 'Location', 'best');
for ax = [ax1 ax2]
    xline(ax, t([iId(1) iVal(1)]), '--k', 'HandleVisibility', 'off');
end
linkaxes([ax1 ax2], 'x'); set([ax1 ax2], 'XGrid', 'on', 'YGrid', 'on');

% Validacion (3er periodo)
figure('Color', 'w', 'Position', [150 150 900 450]);
plot(t(iVal), yv, '-', 'Color', c1); hold on;
plot(t(iVal), yvm, '-', 'Color', c2, 'LineWidth', 1.5);
xlabel('Tiempo (s)'); ylabel('RPM'); grid on;
legend('Real', sprintf('Modelo estimado (Fit %.1f %%)', fit), 'Location', 'best');
title('Validacion');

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
