% Directorio con los CSV
folder_path = '/media/gil/Extreme SSD/data/CAT17x_data/CSV/2025-06-22/';
files = dir(fullfile(folder_path, 'run*.csv'));

% Inicializar almacenamiento de resultados
all_params = zeros(length(files), 2);

% Loop sobre todos los CSV
fprintf('==== RESUMEN DE OPTIMIZACIÓN POR ARCHIVO ====\n');

for i = 1:length(files)
    csv_file_path = fullfile(folder_path, files(i).name);
    data = readtable(csv_file_path);

    steer_target = data.AS_Steering;
    steer_measured = data.Steering;
    time = data.TimeStamp;
    dt = mean(diff(time));

    simulate_steering = @(params) ...
        simulate_2nd_order(steer_target, time, params(1), params(2));

    cost_function = @(params) ...
        sqrt(mean( (simulate_steering(params) - steer_measured).^2 ));

    params0 = [0.5, 15]; % initial guess within underdamped region
    lb = [0.01, 5];      % enforce zeta < 1
    ub = [2, 100];     % upper bound zeta < 1
    options = optimset('Display', 'off');

    [opt_params, fval] = fmincon(cost_function, params0, [], [], [], [], lb, ub, [], options);

    all_params(i,:) = opt_params;

    fprintf('%2d | %s | zeta = %.4f | wn = %.4f | RMSE = %.4f\n', ...
        i, files(i).name, opt_params(1), opt_params(2), fval);
end

% Calcular media de los parámetros
mean_params = mean(all_params, 1);

fprintf('\n===== RESULTADO FINAL =====\n');
fprintf('Media zeta = %.4f\n', mean_params(1));
fprintf('Media wn = %.4f\n', mean_params(2));

% Función auxiliar de simulación
function steer_theta = simulate_2nd_order(steer_target, time, zeta, wn)
    dt = mean(diff(time));
    steer_theta = zeros(size(steer_target));
    steer_theta_dot = 0;

    for k = 2:length(steer_target)
        wn2 = wn^2;
        damping = 2*zeta*wn;

        steer_theta_ddot = wn2 * (steer_target(k-1) - steer_theta(k-1)) - damping * steer_theta_dot;
        steer_theta_dot = steer_theta_dot + steer_theta_ddot * dt;
        steer_theta(k) = steer_theta(k-1) + steer_theta_dot * dt;
    end
end
