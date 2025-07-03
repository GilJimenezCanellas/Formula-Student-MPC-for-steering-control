% Comparison of the nonlinear model vs the linear model of the Vehicle
% Save the data from the vehicle
% data_run = readtable('../data/run3_2024-08-07.csv'); % Fast driverless Autocross run
% data_run = readtable('data/run16_2024-08-07.csv'); % Mid-speed driverless Trackdrive with some oscilations in straights
data_run = readtable('../data/run37_2025-06-22.csv'); % Mid-speed driverless trackdrive with cat17x

% The data is sampled at 100 Hz, here we can select the sample_step
% in order to try a lower sampling rate (sample_step = 5 => 20 Hz)
sample_step = 1;

% Start and end index
ini = 1;
num = length(data_run.AS_Motor);

% Sampling time updated
ts = 0.01 * sample_step;

% Save the relevant data into arrays
time = data_run.TimeStamp(ini:sample_step:num);

% Limovelo is the team's SLAM algorithm
limovelo_x = data_run.limovelo_x(ini:sample_step:num); % Position x in the global reference frame (the starting point is the (0,0))
limovelo_y = data_run.limovelo_y(ini:sample_step:num); % Position y in the global reference frame 
% limovelo_vx = data_run.limovelo_vx(ini:sample_step:num); % Longitudinal velocity in the vehicle's reference frame
% limovelo_vy = data_run.limovelo_vy(ini:sample_step:num); % Lateral velocity in the vehicle's reference frame
VN_vx = data_run.VN_vx(ini:sample_step:num); % Longitudinal velocity in the vehicle's reference frame
VN_vy = data_run.VN_vy(ini:sample_step:num); % Lateral velocity in the vehicle's reference frame
VN_gz = data_run.VN_gz(ini:sample_step:num); % Angular velocity in the z axis
as_steering = data_run.AS_Steering(ini:sample_step:num); % Steering command
steering = data_run.Steering(ini:sample_step:num); % Measured steering angle

% x0 vector [ y vy phi r ]
init = zeros(4, 1);
init(1) = limovelo_y(1);
init(2) = VN_vy(1);
init(3) = 0.0;
init(4) = VN_gz(1);

% State matrix of the form [ x1 x2 x3 ... xN ]'
N = length(time);
state_linear = zeros(N, 4);
state_nonlinear = zeros(N, 4);
state_linear(1, :) = init';
state_nonlinear(1, :) = init';

% Inputs (the only input of this system is the steering angle)
u = steering;

% Iterate throughout the whole points
for i = 1:N-1
    % Update the linear model states
    state_linear(i+1, :) = linear_model(state_linear(i, :), u(i), VN_vx(i), ts, car);

    % Update the nonlinear model states
    state_nonlinear(i+1, :) = nonlinear_model(state_nonlinear(i, :), u(i), VN_vx(i), ts, car);
end

figure;

subplot(3, 1, 1);
hold on;
plot(time(1:70), state_nonlinear(1:70, 1), 'g', 'LineWidth', 1.5); 
plot(time(1:70), state_linear(1:70, 1), 'b', 'LineWidth', 1.5); 
plot(time(1:70), limovelo_y(1:70), 'm--', 'LineWidth', 1.5); 
hold off;
xlabel('Time (s)');
ylabel('Position Y (m)');
title('Comparison of Estimated Position Y and Real Position Y over Time');
legend('Nonlinear Model Position Y', 'Linear Model Position Y', 'Real Position Y');
grid on;

subplot(3, 1, 2);
hold on;
plot(time, state_nonlinear(:, 2), 'g', 'LineWidth', 1.5); 
plot(time, state_linear(:, 2), 'b', 'LineWidth', 1.5);
plot(time, VN_vy, 'r', 'LineWidth', 1.5); 
hold off;
xlabel('Time (s)');
ylabel('Vy (m/s)');
title('Comparison of Models Vy and Estimated Vy (from the teams SLAM limovelo)');
legend('Nonlinear Model Vy', 'Linear Model Vy', 'limovelo\_vy');
grid on;

subplot(3, 1, 3);
hold on;
plot(time, state_nonlinear(:, 4), 'g', 'LineWidth', 1.5);
plot(time, state_linear(:, 4), 'b', 'LineWidth', 1.5);
plot(time, VN_gz, 'r', 'LineWidth', 1.5);
hold off;
xlabel('Time (s)');
ylabel('Yaw Rate (rad/s)'); 
title('Comparison of Models Yaw Rate and Measured Yaw Rate (Angular Velocity Z)');
legend('Nonlinear Model Yaw Rate', 'Linear Model Yaw Rate', 'VN\_gz');
grid on;