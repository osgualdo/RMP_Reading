function [y, u] = sim_lazo(G, C, r, umax)
% SIM_LAZO  Simula el lazo cerrado discreto muestra por muestra, con
% saturacion del actuador, igual que lo hace el microcontrolador:
%
%   y(k) = salida de la planta G(z) (usa solo u pasados)
%   e(k) = r(k) - y(k)
%   u(k) = salida de C(z), limitada a [-umax, umax]
%
% El valor limitado es el que se guarda como u(k-1) (anti-windup), igual
% que en pid.c / pos.c.
%
%   G, C : funciones de transferencia discretas (mismo Ts)
%   r    : vector de referencia
%   umax : limite del actuador [%]; usa Inf para simulacion lineal

G = absorbDelay(G);
[gn, gd] = tfdata(G, 'v');
[cn, cd] = tfdata(C, 'v');

% Coeficientes en potencias de z^-1, normalizados para que den(1) = 1
[gn, gd] = alinear(gn, gd);
[cn, cd] = alinear(cn, cd);
if gn(1) ~= 0
    error('La planta debe tener al menos un retardo (sin termino directo).');
end

r = r(:);
n = numel(r);
y = zeros(n, 1);  u = zeros(n, 1);  e = zeros(n, 1);
ng = numel(gn);  nc = numel(cn);

for k = 1:n
    % Planta: y(k) = sum gn(i) u(k-i+1) - sum gd(i) y(k-i+1), i >= 2
    acc = 0;
    for i = 2:ng
        if k-i+1 >= 1
            acc = acc + gn(i)*u(k-i+1) - gd(i)*y(k-i+1);
        end
    end
    y(k) = acc;

    % Controlador
    e(k) = r(k) - y(k);
    acc = cn(1)*e(k);
    for i = 2:nc
        if k-i+1 >= 1
            acc = acc + cn(i)*e(k-i+1) - cd(i)*u(k-i+1);
        end
    end
    u(k) = min(max(acc, -umax), umax);
end
end

function [num, den] = alinear(num, den)
% Misma longitud y den(1) = 1.
L = max(numel(num), numel(den));
num = [zeros(1, L-numel(num)) num];
den = [zeros(1, L-numel(den)) den];
num = num / den(1);
den = den / den(1);
end
