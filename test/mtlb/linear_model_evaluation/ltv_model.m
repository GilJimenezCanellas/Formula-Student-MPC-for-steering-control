% Evaluate the linear model
% Save the data from the vehicle
data_run = readtable('../data/run3_2024-08-07.csv'); % Fast driverless Autocross run
% data_run = readtable('data/run16_2024-08-07.csv'); % Mid-speed driverless Trackdrive with some oscilations in straights
% data_run = readtable('../data/run37_2025-06-22.csv'); % Mid-speed driverless trackdrive with cat17x

% The data is sampled at 100 Hz, here we can select the sample_step
% in order to try a lower sampling rate (sample_step = 5 => 20 Hz)
sample_step = 5;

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
limovelo_vx = data_run.limovelo_vx(ini:sample_step:num); % Longitudinal velocity in the vehicle's reference frame
limovelo_vy = data_run.limovelo_vy(ini:sample_step:num); % Lateral velocity in the vehicle's reference frame
VN_gz = data_run.VN_gz(ini:sample_step:num); % Angular velocity in the z axis
as_steering = data_run.AS_Steering(ini:sample_step:num); % Steering command
steering = data_run.Steering(ini:sample_step:num); % Measured steering angle

% x0 vector [ y vy phi r ]
init = zeros(4, 1);
init(1) = limovelo_y(1);
init(2) = limovelo_vy(1);
init(3) = 0.0;
init(4) = VN_gz(1);

% State matrix of the form [ x1 x2 x3 ... xN ]'
N = length(time);
state = zeros(N, 4);
state(1, :) = init';

% Inputs (the only input of this system is the steering angle)
u = steering;

% Iterate throughout the whole points
for i = 1:N-1
    % Vx is the varying parameter of matrices A and B
    vx = limovelo_vx(i);

    % Construct matrices A and B. Set a saturation for low velocity 
    % (x_dot = Ax + Bu)
    if (vx < 3) % && i < 2000)
        A = [0 1 0 0;
             0 0 0 0;
             0 0 0 1;
             0 0 0 0];
         
        B = [0;
             0;
             0;
             0];
    else 
        A = [0 1 vx 0;
             0 ((car.C_f_+car.C_r_)/(car.m*vx)) 0 ((car.lf*car.C_f_-car.lr*car.C_r_)/(car.m*vx)-vx);
             0 0 0 1;
             0 ((car.lf*car.C_f_-car.lr*car.C_r_)/(car.Iz*vx)) 0 ((car.lf^2*car.C_f_+car.lr^2*car.C_r_)/(car.Iz*vx))];
         
        B = [0;
             -car.C_f_/car.m;
             0;
             -car.lf*car.C_f_/car.Iz];
    end

    % Compute matrix exponential integration and discretization
    exp_matrix = expm([A B; zeros(size(B,2), size(A,1)+size(B,2))] * ts);

    % Construct C and D. x(k+1) = Cx + Du
    C = exp_matrix(1:4, 1:4);
    D = exp_matrix(1:4, 5:end);

    % Update the states
    state(i+1, :) = (C * state(i, :)' + D * u(i))';
end

figure;

% First plot: position y and limovelo_y vs. time
% NOTE: This plot is representing the first y state from the starting, 
% because this ltv model calculates the y state not from the same reference 
% frame as the SLAM does. 
% Thus the only case that we can cosider is in the starting of the run. 
% This leads to big errors, because the model don't represents well the 
% dynamics well for low velocities.
subplot(3, 1, 1);
hold on;
plot(time(1:70), state(1:70, 1), 'b', 'LineWidth', 1.5); 
plot(time(1:70), limovelo_y(1:70), 'm--', 'LineWidth', 1.5); 
hold off;
xlabel('Time (s)');
ylabel('Position Y (m)');
title('Comparison of Estimated Position Y and Real Position Y over Time');
legend('Model Position Y', 'Real Position Y');
grid on;

% Second plot: model vy and limovelo_vy vs. time
subplot(3, 1, 2);
hold on;
plot(time, state(:, 2), 'g', 'LineWidth', 1.5); 
plot(time, limovelo_vy, 'r', 'LineWidth', 1.5); 
hold off;
xlabel('Time (s)');
ylabel('Vy (m/s)');
title('Comparison of Model Vy and Estimated Vy (from the teams SLAM limovelo)');
legend('Model Vy', 'limovelo\_vy');
grid on;

% Third plot: model yaw rate and VN_gz vs. time
subplot(3, 1, 3);
hold on;
plot(time, state(:, 4), 'g', 'LineWidth', 1.5);
plot(time, VN_gz, 'r', 'LineWidth', 1.5);
hold off;
xlabel('Time (s)');
ylabel('Yaw Rate (rad/s)'); 
title('Comparison of Model Yaw Rate and Measured Yaw Rate (Angular Velocity Z)');
legend('Model Yaw Rate', 'VN\_gz');
grid on;

% % Plot the model vy and r, compared to the estimated ones
% figure;
% 
% % Left column plots
% subplot(2, 2, 1);
% hold on;
% plot(time, state(:, 2), 'g', 'LineWidth', 1.5); 
% plot(time, limovelo_vy, 'r', 'LineWidth', 1.5); 
% hold off;
% xlabel('Time (s)');
% ylabel('Vy (m/s)');
% title('Comparison of model Vy and estimated Vy (from the teams SLAM limovelo)');
% legend('Model Vy', 'Estimated Vy');
% grid on;
% 
% subplot(2, 2, 3);
% hold on;
% plot(time, state(:, 4), 'g', 'LineWidth', 1.5);
% plot(time, VN_gz, 'r', 'LineWidth', 1.5);
% hold off;
% xlabel('Time (s)');
% ylabel('Yaw Rate'); 
% title('Comparison of Model Yaw Rate and Measured Yaw Rate (Angular Velocity Z)');
% legend('Model Yaw Rate', 'Measured Yaw Rate');
% grid on;
% 
% % Right column plot for positions
% subplot(2, 2, [2, 4]); % Span across the right side
% hold on;
% plot(limovelo_x(1:100), limovelo_y(1:100), 'b', 'LineWidth', 1.5);  % Real positions from SLAM
% plot(limovelo_x(1:100), state(1:100, 1), 'm--', 'LineWidth', 1.5);  % Estimated positions
% hold off;
% xlabel('Position X (m)');
% ylabel('Position Y (m)');
% title('Comparison of Real and Estimated Positions');
% legend('Real Position (SLAM)', 'Estimated Position');
% grid on;
