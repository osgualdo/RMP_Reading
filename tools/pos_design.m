%% Diseno del controlador de POSICION del motor de CD
% Planta: el modelo de velocidad identificado (PRBS9 + ARX) mas un integrador.
% Metodo: diseno directo en z por lugar de las raices, cancelando el polo
% del motor con el cero del controlador (PD discreto).
% Los coeficientes que imprime se copian en App/Inc/pos.h.
clear; clc; close all;

%% Parametros (cada integrante pone los suyos)
K     = 3.656;     % ganancia del modelo de velocidad [RPM/%]   (rpm.m)
tau   = 0.0162;    % constante de tiempo [s]                    (rpm.m)
Ts    = 0.01;      % periodo de muestreo [s]                    (POS_TS_MS)
MpDes = 0;         % sobreimpulso deseado [%]  (0 = criticamente amortiguado)
ref   = 90;        % referencia para la simulacion [grados]
umax  = 100;       % saturacion del actuador [%]

%% 1) Modelo de posicion
% Velocidad: G_w(s) = K/(tau s + 1)  [RPM/%]
% Posicion:  theta = integral de la velocidad; 1 RPM = 6 grados/s
%   G_theta(s) = 6K / (s (tau s + 1))  [grados/%]
Gws  = tf(K, [tau 1]);
Gths = tf(6*K, [tau 1 0])

% Discreto, consistente con como se mide en el micro:
%   velocidad: ZOH + 1 muestra de retardo (medicion + actuacion)
%   posicion:  theta(k) = theta(k-1) + 6*Ts*rpm(k)   ->   6Ts z/(z-1)
Gw = c2d(Gws, Ts, 'zoh');
Gw.InputDelay = 1;
Gth = minreal(absorbDelay(Gw) * tf([6*Ts 0], [1 -1], Ts))

a = exp(-Ts/tau);          % polo del motor en z
g = 6*Ts*K*(1 - a);        % ganancia: G_theta(z) = g / ((z-1)(z-a))
fprintf('G_theta(z) = %.4f / ((z - 1)(z - %.4f))\n\n', g, a);

%% 2) Controlador: C(z) = Kc (z - a) / z
% El cero cancela el polo del motor; el polo en z = 0 lo hace realizable.
% Lazo abierto que queda: L(z) = g Kc / (z (z - 1))
% Ecuacion caracteristica:  z^2 - z + g Kc = 0
%   g Kc = 0.25  -> polo doble en z = 0.5 (criticamente amortiguado)
%   g Kc > 0.25  -> polos complejos (hay sobreimpulso)
%   g Kc < 1     -> estable
if MpDes <= 0
    c = 0.25;
else
    zetaDes = -log(MpDes/100) / sqrt(pi^2 + log(MpDes/100)^2);
    c = fzero(@(c) zeta_de(c) - zetaDes, [0.2501 0.999]);
end
Kc = c / g;

C = Kc * tf([1 -a], [1 0], Ts)
L = minreal(C * Gth);
T = feedback(L, 1);                 % r -> theta
U = feedback(C, Gth);               % r -> u

polosLC = pole(T);
fprintf('Kc = %.4f   ->  polos de lazo cerrado: %s\n', Kc, mat2str(polosLC.', 4));
fprintf('Margen: estable para Kc < %.3f\n\n', 1/g);

%% 3) Ecuacion en diferencias para pos.h
%   C(z) = (B0 + B1 z^-1) / (1 - A1 z^-1)
%   u(k) = A1 u(k-1) + B0 e(k) + B1 e(k-1)
A1 = 0;  B0 = Kc;  B1 = -Kc*a;
fprintf('Para App/Inc/pos.h:\n');
fprintf('  #define POS_A1   %.4ff\n', A1);
fprintf('  #define POS_B0   %.4ff\n', B0);
fprintf('  #define POS_B1  (%.4ff)\n', B1);
% Forma paralela: C = Kp + Kd (1 - z^-1)/Ts
Kp = Kc*(1 - a);  Kd = Kc*a*Ts;
fprintf('  Equivalente PD: Kp = %.4f %%/grado, Kd = %.5f %%*s/grado\n\n', Kp, Kd);

%% 4) Simulacion
n  = round(1.0/Ts);
t  = (0:n-1)' * Ts;
r  = ref * ones(n, 1);
[yl, ul] = sim_lazo(Gth, C, r, Inf);      % lineal (sin saturacion)
[ys, us] = sim_lazo(Gth, C, r, umax);     % con saturacion +-100 %

info = stepinfo(yl, t, ref, 'SettlingTimeThreshold', 0.02);
infs = stepinfo(ys, t, ref, 'SettlingTimeThreshold', 0.02);
fprintf('Referencia %g grados\n', ref);
fprintf('  Lineal:          ts(2%%) = %.3f s   Mp = %.1f %%   u(0) = %.0f %%\n', ...
        info.SettlingTime, info.Overshoot, ul(find(ul ~= 0, 1)));
fprintf('  Con saturacion:  ts(2%%) = %.3f s   Mp = %.1f %%\n', ...
        infs.SettlingTime, infs.Overshoot);

%% 5) Graficas
c1 = [0.255 0.169 0.58];  c2 = [0.58 0.169 0.255];

figure('Color', 'w', 'Position', [100 100 600 500]);
rlocus(Gth * tf([1 -a], [1 0], Ts)); hold on;
plot(real(polosLC), imag(polosLC), 'p', 'MarkerSize', 14, ...
     'MarkerFaceColor', c2, 'MarkerEdgeColor', c2);
zgrid; axis equal; xlim([-1.2 1.2]); ylim([-1.2 1.2]);
title(sprintf('Lugar de las raices (polos con K_c = %.3f)', Kc));

figure('Color', 'w', 'Position', [150 150 900 650]);
tiledlayout(2, 1, 'TileSpacing', 'compact');
ax1 = nexttile;
stairs(t, r, '--k'); hold on;
plot(t, yl, 'Color', c1, 'LineWidth', 1.5);
plot(t, ys, 'Color', c2, 'LineWidth', 1.5);
ylabel('Posicion (grados)');
title(sprintf('Control de posicion: escalon de %g grados', ref));
legend('Referencia', 'Lineal', 'Con saturacion', 'Location', 'southeast');
ax2 = nexttile;
stairs(t, ul, 'Color', c1, 'LineWidth', 1.2); hold on;
stairs(t, us, 'Color', c2, 'LineWidth', 1.2);
yline([-umax umax], ':k', 'HandleVisibility', 'off');
ylabel('Duty (%)'); xlabel('Tiempo (s)');
legend('Lineal', 'Con saturacion', 'Location', 'northeast');
linkaxes([ax1 ax2], 'x'); xlim([0 0.5]);
set([ax1 ax2], 'XGrid', 'on', 'YGrid', 'on', 'Box', 'off');

%% ---- funciones locales ----
function z = zeta_de(c)
% Amortiguamiento de las raices de z^2 - z + c (c > 0.25), via s = ln(z)/Ts.
r  = sqrt(c);
th = atan2(sqrt(c - 0.25), 0.5);
z  = -log(r) / sqrt(log(r)^2 + th^2);
end
