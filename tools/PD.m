K = 4.021;  tau = 0.0288;  Ts = 0.01;
a = exp(-Ts/tau);                                    % 0.7067, polo del motor

% Planta de velocidad (igual que en el PI)
Gw = c2d(tf(K, [tau 1]), Ts, 'zoh');
Gw.InputDelay = 1;

% Planta de POSICION: theta(k) = theta(k-1) + 6*Ts*rpm(k)
Gth = minreal(absorbDelay(Gw) * tf([6*Ts 0], [1 -1], Ts))   % [grados/%]

% PD inicial: cero en a (cancela el polo del motor), polo en 0
C0 = 3.533 * tf([1 -a], [1 0], Ts);
controlSystemDesigner(Gth, C0)