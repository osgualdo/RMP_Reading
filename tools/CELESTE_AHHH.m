K = 3.7;  tau = 0.0217;  Ts = 0.01;
Gd = c2d(tf(K, [tau 1]), Ts, 'zoh');
Gd.InputDelay = 1;                               % 1 muestra: medicion + actuacion
% C0 = 0.212 * tf([1 -0.7067], [1 -1], Ts);        % PI inicial (cancelacion)
controlSystemDesigner(Gd, C0)