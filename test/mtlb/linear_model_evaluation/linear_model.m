function state = linear_model(last_state, input, vx, ts, car)

    % Car parameters
    m = car.m;
    Iz = car.Iz;
    lr = car.lr;
    lf = car.lf;
    C_r_ = car.C_r_;
    C_f_ = car.C_f_;

    if vx < 3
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
             0 (C_f_+C_r_)/(m*vx) 0 (lf*C_f_-lr*C_r_)/(m*vx)-vx;
             0 0 0 1;
             0 (lf*C_f_-lr*C_r_)/(Iz*vx) 0 (lf^2*C_f_+lr^2*C_r_)/(Iz*vx)];
        B = [0;
             -C_f_/m;
             0;
             -lf*C_f_/Iz];
    end

    % Compute the matrix exponential for integration and discretization
    exp_matrix = expm([A B; zeros(size(B,2), size(A,1) + size(B,2))] * ts);

    % Extract matrices C and D for state update
    C = exp_matrix(1:4, 1:4);
    D = exp_matrix(1:4, 5:end);

    % Update and return the next state
    state = C * last_state' + D * input;
end