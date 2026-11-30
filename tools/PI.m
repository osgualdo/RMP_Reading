K = 3.656;  tau = 0.0162;  Ts = 0.01;
Gd = c2d(tf(K, [tau 1]), Ts, 'zoh');
Gd.InputDelay = 1;                 % 1 muestra: medicion + actuacion
controlSystemDesigner(Gd)
