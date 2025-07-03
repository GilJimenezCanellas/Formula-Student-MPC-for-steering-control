clear;
close all;
clc;

% MPC parameters
mpc.n_horizon_ = 65;
mpc.n_states_ = 6;
mpc.Ts_ = 0.025;
mpc.q_lat_ = 20.0;
mpc.q_vy_ = 0.0;
mpc.q_phi_ = 0.0;
mpc.q_r_ = 0.0;
mpc.q_delta_ = 1.0;
mpc.r_delta_ = 2.0;
mpc.p_lat_ = 20.0;
mpc.p_vy_ = 0.0;
mpc.p_phi_ = 0.0;
mpc.p_r_ = 0.0;
mpc.p_delta_ = 0.0;
mpc.r_delta_command_ = 0.0;

% MPC restrictions
mpc.max_steering_ = 25*pi/180; % rad
mpc.max_steering_dot_ = 80*pi/180; % rad/s

% Car parameters. We are using a dynamic bicycle model
car.lr = 0.765; % Length from the cog to the rear axle [m]
car.lf = 0.765; % Length fron the cog to the front axle [m]
car.m = 205; % Vehicle mass [kg]
car.Iz = 188; % Vehicle inertia in the Z axis [kg/m^2]
car.D_r = 1200; %2563.599; % Paceja coefficients, for rear and front axles
car.D_f = 1000; %2208.0635; % Fy_i = D_i*sin(C_i*atan(B_i*slip_angle)), i being [front, rear]
car.C_r = -1.27;
car.C_f = -1.27;
car.B_r = 10.55;
car.B_f = 10.55;
car.C_f_ = car.D_f*car.C_f*car.B_f;
car.C_r_ = car.D_r*car.C_r*car.B_r;
% car.C_f_ = -50000;
% car.C_r_ = -50000;
car.ste.wn = 16.0;
car.ste.zeta = 0.5;

% Steady state simulation
sim.vx = 10.0; % Varying parameter
sim.x0.y = -0.737581; % initial states x0
sim.x0.vy = 0.297199;
sim.x0.phi = -0.0424001;
sim.x0.r = 3.04664;
sim.x0.delta = 0.351552;
sim.x0.delta_dot = -1.13477;
sim.x_ref.y = 0.0; % Steady state simulation/references
sim.x_ref.vy = 0.0;
sim.x_ref.phi = 0.0;
sim.x_ref.r = 0.0;
sim.x_ref.delta = 0.0;
sim.x_ref.delta_dot = 0.0;