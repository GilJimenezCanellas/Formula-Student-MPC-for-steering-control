function state = nonlinear_model(last_state, input, vx, ts, car)

    % Save state variables
    y = last_state(1);
    vy = last_state(2);
    phi = last_state(3);
    r = last_state(4);
    steering = input;

    % Car parameters
    m = car.m;
    Iz = car.Iz;
    lr = car.lr;
    lf = car.lf;
    D_r = car.D_r;
    D_f = car.D_f;
    C_r = car.C_r;
    C_f = car.C_f;
    B_r = car.B_r;
    B_f = car.B_f;

    % Calculate slip angles
    if (vx < 3)
        alpha_r = 0;
        alpha_f = 0;
    else
        alpha_r = atan((vy-lr*r)/vx);
        alpha_f = atan((vy+lf*r)/vx) - steering;
    end

    % Calculate the lateral forces
    Fy_r = D_r*sin(C_r*atan(B_r*alpha_r));
    Fy_f = D_f*sin(C_f*atan(B_f*alpha_f));

    % Calculate the derivatives of the states
    y_dot = vx*sin(phi) + vy*cos(phi);
    vy_dot = 1/m*(Fy_r + Fy_f*cos(steering)) - vx*r;
    phi_dot = r;
    r_dot = 1/Iz*(Fy_f*lf*cos(steering) - Fy_r*lr);

    % Integrate the states
    state(1) = y + y_dot*ts;
    state(2) = vy + vy_dot*ts;
    state(3) = phi + phi_dot*ts;
    state(4) = r + r_dot*ts;
end