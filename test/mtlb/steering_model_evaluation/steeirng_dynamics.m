
% Cargar datos
csv_file_path = ['../data/run37_2025-06-22.csv'];
data = readtable(csv_file_path);

% Asume que estas son las columnas (ajusta los nombres si son distintos)
steer_target = data.AS_Steering;  % Columna con el ángulo de dirección objetivo
steer_measured = data.Steering;  % Columna con la dirección real medida
time = data.TimeStamp;  % Tiempo en segundos (si no existe, créalo con sampling rate constante)

% Parámetros del modelo
zeta = 0.5;
wn = 16;
dt = mean(diff(time));  % Asume muestreo constante

% Inicialización
steer_theta = zeros(size(steer_target));
steer_theta_dot = 0;

% Simulación del modelo de 2º orden (Euler explícito)
for k = 2:length(steer_target)
    wn2 = wn^2;
    damping = 2*zeta*wn;

    steer_theta_ddot = wn2 * (steer_target(k-1) - steer_theta(k-1)) - damping * steer_theta_dot;
    steer_theta_dot = steer_theta_dot + steer_theta_ddot * dt;
    steer_theta(k) = steer_theta(k-1) + steer_theta_dot * dt;
end

% Gráfica comparativa
figure;
plot(time, steer_target, 'b', 'LineWidth', 1.2); hold on;
plot(time, steer_measured, 'k', 'LineWidth', 1.2);
plot(time, steer_theta, 'r', 'LineWidth', 1.2);
legend('Target', 'Measured', '2nd order model');
xlabel('Time [s]');
ylabel('Steering Angle [rad]');
title('Steering System Model vs Real Data');
grid on;
