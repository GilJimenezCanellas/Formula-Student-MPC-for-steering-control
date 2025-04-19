#include "../include/mpc.hh"

// Consturctor
MPC::MPC(ros::NodeHandle* nh, Params* params) : nh_(nh), params_(params), rviz_(params), solver_()
{
    // Save recurrent parameters
    n_states_ = params->mpc.n_states;
    n_controls_ = params->mpc.n_controls;
    n_horizon_ = params->mpc.n_horizon;
    n_planning_ = params->mpc.n_planning;
    Ts_ = params->mpc.Ts;
    disc_ = params->mpc.disc;
    verbose_ = params->mpc.verbose;

    // Car parameters
    m_ = params->car.m;
    Iz_ = params->car.I;
    lf_ = params->car.Lf;
    lr_ = params->car.Lr;
    // Cf_ = params->car.Cf;
    // Cr_ = params->car.Cr;

    Bf = params->car.Bf;
    Br = params->car.Br;
    Cf = params->car.Cf;
    Cr = params->car.Cr;
    Df = params->car.Df;
    Dr = params->car.Dr;

    // Initialize mpc matrices
    x0.resize(n_states_);
    x_ref.resize(n_states_ * n_horizon_);
    // A.resize(n_states_, n_states_);
    // B.resize(n_states_);
    // C.resize(n_states_, n_states_);
    // D.resize(n_states_);
    P.resize(n_states_, n_states_);
    R.resize(n_controls_, n_controls_);
    // q_diag.resize(n_horizon_*n_states_);
    R_.resize(n_horizon_ * n_controls_, n_horizon_ * n_controls_);
    S.resize(n_horizon_ * n_states_, n_horizon_);
    T.resize(n_horizon_ * n_states_, n_states_);
    H.resize(n_horizon_, n_horizon_);
    g.resize(n_horizon_);
    delta_u_opt.resize(n_horizon_ * n_controls_);
    pred_states.resize(n_horizon_ * n_states_);
    planner_traj_frame.resize(n_horizon_ + 1);
    transformed_headings.resize(n_horizon_ + 1);

    A.resize(n_horizon_);
    B.resize(n_horizon_);
    C.resize(n_horizon_);
    D.resize(n_horizon_);

    for (size_t i = 0; i < n_horizon_; ++i)
    {
        A[i].resize(n_states_, n_states_);
        B[i].resize(n_states_);
        C[i].resize(n_states_, n_states_);
        D[i].resize(n_states_);
    }

    vx.resize(n_horizon_);

    S = MatrixXd::Zero(n_horizon_ * n_states_, n_horizon_);

    // Planner and State matrices
    planner.resize(n_planning_, 9);
    car_state.resize(7);
    pred_velocities.resize(n_planning_);

    I = MatrixXd::Identity(n_states_, n_states_);

    // Initialize weights
    latency_ = params->mpc.latency;
    q_lat_ = params->mpc.q_lat;
    q_vy_ = params->mpc.q_vy;
    q_phi_ = params->mpc.q_phi;
    q_r_ = params->mpc.q_r;
    q_delta_ = params->mpc.q_delta;
    r_delta_ = params->mpc.r_delta;
    p_lat_ = params->mpc.p_lat;
    p_vy_ = params->mpc.p_vy;
    p_phi_ = params->mpc.p_phi;
    p_r_ = params->mpc.p_r;
    p_delta_ = params->mpc.p_delta;

    // Weights for the start of the run
    q_lat_init_ = params->mpc.q_lat_init;
    q_phi_init_ = params->mpc.q_phi_init;
    q_delta_init_ = params->mpc.q_delta_init;
    r_delta_init_ = params->mpc.r_delta_init;
    vx_to_finish_init_ = params->mpc.vx_to_finish_init;

    createWeights();

    // Publishers
    pubSteering = nh_->advertise<as_msgs::CarCommands>(params->topics.out_steering, 1);
    pubComputTime = nh_->advertise<std_msgs::Float64>(params->topics.out_duration, 1);

    // Debug
    pubLateralError = nh_->advertise<std_msgs::Float64>(params->topics.debug.out_lateral_error, 1);
    pubHeadingError = nh_->advertise<std_msgs::Float64>(params->topics.debug.out_heading_error, 1);
    pubYawRateRef = nh_->advertise<std_msgs::Float64>(params->topics.debug.out_yaw_rate_ref, 1);

    firstIteration = true;

    double max_steering = 25.0 * M_PI / 180.0;
    double max_delta_steering = 20.0 * M_PI / (180.0 * Ts_);

    damp_ = 0.01;
    omega_ = 2.0 * M_PI / 0.01; // Time cosntant = 0.05 seconds
    alpha_delta_dot = 1 - exp(-2 * M_PI * 10.0); // 10Hz cutoff frequency
    last_delta = 0.0;
    delta_dot_filtered = 0.0;

    solver_.setParams(max_steering, max_delta_steering, n_states_, n_horizon_, n_controls_, verbose_);
}

// Destructor
MPC::~MPC() {}

//////////////////////////////////////////////////////////////////////
//-------------------------- Callbacks  ----------------------------//

// Dynamic recongifure
void MPC::reconfigure(ltv_mpc::dynamicConfig& config)
{
    try
    {
        if (verbose_)
            ROS_WARN("LTV MPC::RECONFIGURE RECEIVED");

        latency_ = config.latency;
        q_lat_ = config.q_lat;
        q_vy_ = config.q_vy;
        q_phi_ = config.q_phi;
        q_r_ = config.q_r;
        q_delta_ = config.q_delta;
        r_delta_ = config.r_delta;

        // For the final weight of the last prediction horizon point
        p_lat_ = config.p_lat;
        p_vy_ = config.p_vy;
        p_phi_ = config.p_phi;
        p_r_ = config.p_r;
        p_delta_ = config.p_delta;

        createWeights();

        dynamic_recieved_ = true;

        if (verbose_)
            ROS_WARN_STREAM("Dynamic recieved: latency, q_lat, q_vy, q_phi, q_r, q_delta: "
                            << latency_ << ", " << q_lat_ << ", " << q_vy_ << ", " << q_phi_ << ", " << q_r_ << ", "
                            << q_delta_);
    }
    catch (exception& e)
    {
        ROS_ERROR_STREAM("MPC::RECONFIGURE DIED" << e.what());
    }
}

// Callback palanner
void MPC::plannerCallback(const as_msgs::ObjectiveArrayCurv::ConstPtr& msg)
{
    if (msg->objectives.size() < n_planning_)
    {
        if (verbose_)
            ROS_WARN("LTV MPC: Too short, Planner");
        return;
    }

    for (size_t i = 0; i < n_planning_; ++i)
    {
        planner(i, 0) = msg->objectives[i].x;
        planner(i, 1) = msg->objectives[i].y;
        planner(i, 2) = msg->objectives[i].s;
        planner(i, 3) = (fabs(msg->objectives[i].k) < 1e-7) ? 1e-7 : msg->objectives[i].k; // avoid absolut zeros
        planner(i, 4) = msg->objectives[i].vx;
        planner(i, 5) = 1.5; // msg->objectives[i].L;
        planner(i, 6) = 1.5; // msg->objectives[i].R;
        planner(i, 7) = msg->objectives[i].ax;
        planner(i, 8) = msg->objectives[i].w;
    }

    createKDTree();
    planner_recieved_ = true;
}

// Callback state
void MPC::stateCallback(const as_msgs::CarState::ConstPtr& msg)
{
    // state = [ x, y, theta, vx, vy, w, delta ]
    car_state << msg->odom.position.x, msg->odom.position.y, msg->odom.heading,
                 msg->odom.velocity.x, msg->odom.velocity.y, msg->odom.velocity.w, 
                 msg->steering;

    if (planner_recieved_ && dynamic_recieved_ && vels_flag_)
    {
        if (init_state_ && car_state(3) > vx_to_finish_init_)
        {
            init_state_ = false;
            createWeights();
        }

        auto total_tac = chrono::system_clock::now();
        auto tac = chrono::system_clock::now();

        findReferences();

        auto tic = chrono::system_clock::now();
        chrono::duration<double> comput_time = tic - tac;
        if (verbose_)
            ROS_WARN("Elapsed time to create references: %f ms", comput_time.count() * 1000.0);
        tac = chrono::system_clock::now();

        createModelMatrices();

        tic = chrono::system_clock::now();
        comput_time = tic - tac;
        if (verbose_)
            ROS_WARN("Elapsed time to create model matrices: %f ms", comput_time.count() * 1000.0);
        tac = chrono::system_clock::now();

        solve();

        tic = chrono::system_clock::now();
        comput_time = tic - tac;
        if (verbose_)
            ROS_WARN("Elapsed time to solve: %f ms", comput_time.count() * 1000.0);
        comput_time_ = tic - total_tac;

        std_msgs::Float64 comput_time_msg;
        comput_time_msg.data = comput_time_.count() * 1000.0;
        pubComputTime.publish(comput_time_msg);

        if (verbose_)
            ROS_WARN("TOTAAAAL ELAPSED TIME: %f ms", comput_time_.count() * 1000.0);

        tac = chrono::system_clock::now();

        publish();
        visualize();

        tic = chrono::system_clock::now();
        comput_time = tic - tac;

        if (verbose_)
            ROS_WARN("Elapsed time to publish and visualize: %f ms", comput_time.count() * 1000.0);
    }
    else
    {
        if (verbose_)
            ROS_ERROR_STREAM("MPC: Still not able to compute steering");
    }
}

void MPC::velsCallback(const as_msgs::CarVelocityArray::ConstPtr& msg)
{
    if (msg->velocities.size() < n_horizon_)
    {
        if (verbose_)
            ROS_WARN("MPC: Velocity profile too short!");
        return;
    }

    // pred_velocities.resize(msg->velocities.size()-idx0);
    for (size_t i = 0; i < msg->velocities.size(); i++)
        pred_velocities(i) = msg->velocities[i].x;
    vels_flag_ = true; // we have received velocity data
}

/////////////////////////////////////////////////////////////////////////
//-------------------------- MPC functions  ---------------------------//

// Select the references and convert it into the car's frame
void MPC::findReferences()
{
    vector<double> selected_index(n_horizon_ + 1);
    vector<double> heading_track(n_horizon_ + 1);
    vector<double> consec_heading_track(n_horizon_ + 1);

    Point p;
    p[0] = car_state(0);
    p[1] = car_state(1);

    // Planner point closest to the car
    int next_state = planner_tree_.nnSearch(p);
    selected_index[0] = next_state;

    // Precompute cos and sin of reference heading
    reference_x = planner(selected_index[0], 0);
    reference_y = planner(selected_index[0], 1);
    reference_heading = calcHeading(planner(selected_index[0] + 1, 0) - planner(selected_index[0], 0),
                                    planner(selected_index[0] + 1, 1) - planner(selected_index[0], 1));
    reference_heading = continuous(reference_heading, 0.0);
    cos_ref = cos(reference_heading);
    sin_ref = sin(reference_heading);

    VectorXd x_ref_aux = VectorXd::Zero(n_states_ * (n_horizon_ + 1));
    for (size_t i = 0; i < n_states_ * (n_horizon_ + 1); ++i)
        x_ref_aux(i) = 0.0;

    for (size_t i = 0; i <= n_horizon_; ++i)
    {
        double x = planner(selected_index[i], 0);
        double y = planner(selected_index[i], 1);
        // vx[i] = planner(selected_index[i], 4);
        vx[i] = pred_velocities(selected_index[i]);

        // Calculate the heading based on predicted position
        int go2idx = static_cast<int>(vx[i] * Ts_ / disc_);
        double x_ = planner(selected_index[i] + go2idx, 0);
        double y_ = planner(selected_index[i] + go2idx, 1);

        // Calculate the heading of the trajectory
        double diff_x = x_ - x;
        double diff_y = y_ - y;
        double mu_ = calcHeading(diff_x, diff_y);

        mu_ = (i == 0) ? continuous(mu_, car_state(2)) : continuous(mu_, heading_track[i - 1]);

        heading_track[i] = mu_;

        // Predicted next position
        p[0] = x + vx[i] * cos(mu_) * Ts_;
        p[1] = y + vx[i] * sin(mu_) * Ts_;

        // Find the closest trajectory point to the predicted position
        next_state = planner_tree_.nnSearch(p);
        next_state = (next_state <= selected_index[i]) ? selected_index[i] + 1 : next_state;

        if (i != n_horizon_)
            selected_index[i + 1] = next_state;

        // Convert planner point to car frame
        double translated_x = x - reference_x;
        double translated_y = y - reference_y;
        double rotated_x = translated_x * cos_ref + translated_y * sin_ref;
        double rotated_y = -translated_x * sin_ref + translated_y * cos_ref;

        planner_traj_frame[i] = Vector2d(rotated_x, rotated_y);

        // Calculate the heading of the trajectory, with two consecutive points
        double consec_diff_x = planner(selected_index[i] + 1, 0) - planner(selected_index[i], 0);
        double consec_diff_y = planner(selected_index[i] + 1, 1) - planner(selected_index[i], 1);
        double consec_mu = calcHeading(consec_diff_x, consec_diff_y);

        consec_mu = (i == 0) ? continuous(consec_mu, car_state(2)) : continuous(consec_mu, consec_heading_track[i - 1]);

        consec_heading_track[i] = consec_mu;

        // Update heading to trajectory frame
        transformed_headings[i] = consec_heading_track[i] - reference_heading;
        transformed_headings[i] = (i == 0) ? continuous(transformed_headings[i], reference_heading) :
                                             continuous(transformed_headings[i], transformed_headings[i - 1]);

        // Fill the x_ref matrix
        MatrixXd ref_matrix(n_states_, 1);
        ref_matrix << planner_traj_frame[i](1), 
                      0, 
                      transformed_headings[i], 
                      planner(selected_index[i], 8), 
                      0,
                      0,
                      0;

        x_ref_aux.block(i * n_states_, 0, n_states_, 1) = ref_matrix;
    }
    // Fill x_ref vector [x_ref1 x_ref2 ... x_refN]^T, without x_ref0 which is irrelevant
    x_ref = x_ref_aux.block(n_states_, 0, n_states_ * n_horizon_, 1);

    // appendSingleRowToCSV(x_ref, "x_ref");

    // Print the first 10 values of x_ref
    if (verbose_)
        std::cout << "First 10 values of x_ref: \n" << x_ref.block(0, 0, 10, 1).transpose() << std::endl;
}

// This function has four main things to do
// 1 - Fill x0 vector (y, vy, phi, r, delta)
// 2 - Creates A and B based on car parameters (x_dot = Ax + Bu)
// 3 - Discretize the system to create C and D using Exponential matrix method
// 4 - Build S and T matrices to get rid of state variables
// 5 - Finally build H and g matrices to solve the optimization problem
void MPC::createModelMatrices()
{
    auto tac = chrono::system_clock::now();

    // Convert car state to reference frame
    double translated_x = car_state(0) - reference_x;
    double translated_y = car_state(1) - reference_y;
    double rotated_y = -translated_x * sin_ref + translated_y * cos_ref;
    double heading_rotated = car_state(2) - reference_heading;
    heading_rotated = continuous(heading_rotated, 0.0);

    delta_dot_filtered += alpha_delta_dot * ((car_state(6) - last_delta) / Ts_ - delta_dot_filtered);

    // Fill initial/measured state
    x0(0) = rotated_y;           // y
    x0(1) = car_state(4);        // vy
    x0(2) = heading_rotated;     // heading respect the reference frame
    x0(3) = car_state(5);        // yaw rate
    x0(4) = car_state(6);        // Steering
    x0(5) = delta_dot_filtered;  // Filtered steering dot
    x0(6) = pred_states(6);      // Filtered steering 

    last_delta = car_state(6);

    // appendSingleRowToCSV(x0, "x0");

    vector<double> prev_vy(n_horizon_);
    vector<double> prev_phi(n_horizon_);
    vector<double> prev_r(n_horizon_);
    vector<double> prev_delta(n_horizon_);

    prev_vy[0] = car_state(4);
    prev_phi[0] = heading_rotated;
    prev_r[0] = car_state(5);
    prev_delta[0] = car_state(6);

    if (firstIteration)
    {
        for (size_t i = 1; i < n_horizon_; ++i)
        {
            prev_vy[i] = car_state(4);
            prev_phi[i] = heading_rotated;
            prev_r[i] = car_state(5);
            prev_delta[i] = min(max(car_state(6), -25.0 * M_PI / 180.0), 25.0 * M_PI / 180.0);
        }
        firstIteration = false;
    }
    else
    {
        for (size_t i = 1; i < n_horizon_ - 1; ++i)
        {
            prev_vy[i] = pred_states((i + 1) * n_states_ + 1);
            prev_phi[i] = pred_states((i + 1) * n_states_ + 2);
            prev_r[i] = pred_states((i + 1) * n_states_ + 3);
            prev_delta[i] = min(max(pred_states((i + 1) * n_states_ + 4), -25.0 * M_PI / 180.0), 25.0 * M_PI / 180.0);
        }
        prev_vy[n_horizon_ - 1] = pred_states((n_horizon_ - 1) * n_states_ + 1);
        prev_phi[n_horizon_ - 1] = pred_states((n_horizon_ - 1) * n_states_ + 2);
        prev_r[n_horizon_ - 1] = pred_states((n_horizon_ - 1) * n_states_ + 3);
        prev_delta[n_horizon_ - 1] =
            min(max(pred_states((n_horizon_ - 1) * n_states_ + 4), -25.0 * M_PI / 180.0), 25.0 * M_PI / 180.0);
    }

    double sa_f, sa_r, sa_f_linear, sa_r_linear;

    Cf_ = Df * Cf * Bf;
    Cr_ = Dr * Cr * Br;

    // Contruct n_horizon_ A, B, C, D matrices
    for (size_t i = 0; i < n_horizon_; ++i)
    {
        vx[i] = max(2.0, vx[i]);
        // vx[i] = max(2.0, car_state(3));

        // Stiffness variable
        // sa_f = atan(car_state(4) + lf_ * car_state(5) / vx[i]) - car_state(6); // prev_delta[i];
        // sa_r = atan(car_state(4) - lr_ * car_state(5) / vx[i]);

        // Cf_ = Df*sin(Cf*atan(Bf*sa_f))/sa_f;
        // Cr_ = Dr*sin(Cr*atan(Br*sa_r))/sa_r;

        // Define matrix A
        // A[i] << 0, cos(prev_phi[i]), vx[i]*sin(prev_phi[i])/prev_phi[i], 0, 0,
        //         0, (Cf_*cos(prev_delta[i]) + Cr_) / (m_ * vx[i]), 0, ((lf_ * Cf_*cos(prev_delta[i]) - lr_ * Cr_) /
        //         (m_ * vx[i])) - vx[i], -Cf_*cos(prev_delta[i]) / m_, 0, 0, 0, 1, 0, 0, (lf_ * Cf_*cos(prev_delta[i])
        //         - lr_ * Cr_) / (Iz_ * vx[i]), 0, (lf_ * lf_ * Cf_*cos(prev_delta[i]) + lr_ * lr_ * Cr_) / (Iz_ *
        //         vx[i]), -lf_ * Cf_*cos(prev_delta[i]) / Iz_, 0, 0, 0, 0, 1;

        double limited_heading;
        if (prev_phi[i] > 0 && prev_phi[i] < 1e-7)
            limited_heading = 1e-7;
        else if (prev_phi[i] < 0 && prev_phi[i] > -1e-7)
            limited_heading = -1e-7;
        else
            limited_heading = prev_phi[i];

        // most simple case
        A[i] << 0, cos(limited_heading), vx[i], 0, 0, 0, 0, // cos(transformed_headings[i+1]) - cos(prev_phi[i])
                0, (Cf_ * cos(prev_delta[i]) + Cr_) / (m_ * vx[i]), 0, ((lf_ * Cf_ * cos(prev_delta[i]) - lr_ * Cr_) / (m_ * vx[i])) - vx[i], -Cf_ * cos(prev_delta[i]) / m_, 0, 0, 
                0, 0, 0, 1, 0, 0, 0, 
                0, (lf_ * Cf_ * cos(prev_delta[i]) - lr_ * Cr_) / (Iz_ * vx[i]), 0, (lf_ * lf_ * Cf_ * cos(prev_delta[i]) + lr_ * lr_ * Cr_) / (Iz_ * vx[i]), -lf_ * Cf_ * cos(prev_delta[i]) / Iz_, 0, 0, 
                0, 0, 0, 0, 0, 1, 0,
                0, 0, 0, 0, - omega_ * omega_, - 2.0 * damp_ * omega_, omega_ * omega_,
                0, 0, 0, 0, 0, 0, 1;

        // Define vector b
        B[i] << 0, 0, 0, 0, 0, omega_ * omega_, 1;

        // // Discretize the system (for now using Euler's method)
        // // Fill C and D matrices (x(k+1) = Cx(k) + Du(k))
        // C = MatrixXd::Identity(n_states_, n_states_) + A * Ts_;
        // D = B * Ts_;

        MatrixXd A_discrete = (A[i] * Ts_).exp(); // Matrix exponential of A * Ts_

        // Discrete-time system matrix C
        C[i] = A_discrete;

        // For D, you can approximate the integral with the following:
        D[i] = (A_discrete - I) * A[i].ldlt().solve(B[i]);
    }

    auto tic = chrono::system_clock::now();
    chrono::duration<double> comput_time = tic - tac;
    if (verbose_)
        ROS_WARN("Elapsed time to build A, B, C, D: %f ms", comput_time.count() * 1000.0);
    tac = chrono::system_clock::now();

    // Build S and T matrices
    vector<MatrixXd> C_powers(n_horizon_ + 1);
    C_powers[0] = MatrixXd::Identity(n_states_, n_states_);
    for (size_t i = 1; i <= n_horizon_; ++i)
        C_powers[i] = C_powers[i - 1] * C[i - 1];

    for (size_t i = 0; i < n_horizon_; ++i)
        T.block(n_states_ * i, 0, n_states_, n_states_) = C_powers[i + 1];

    S = MatrixXd::Zero(n_horizon_ * n_states_, n_horizon_);

    for (size_t i = 0; i < n_horizon_; ++i)
    {
        for (size_t j = 0; j <= i; ++j)
            S.block(n_states_ * i, j, n_states_, 1) = C_powers[i - j] * D[i - j];
    }

    tic = chrono::system_clock::now();
    comput_time = tic - tac;
    if (verbose_)
        ROS_WARN("Elapsed time to build S and T: %f ms", comput_time.count() * 1000.0);
    tac = chrono::system_clock::now();

    // Calculation of Q_ * S
    MatrixXd QS = S.array().colwise() * q_diag.array();

    tic = chrono::system_clock::now();
    comput_time = tic - tac;
    if (verbose_)
        ROS_WARN("Elapsed time to compute Q * S: %f ms", comput_time.count() * 1000.0);
    tac = chrono::system_clock::now();

    MatrixXd S_transpose = S.transpose();

    tic = chrono::system_clock::now();
    comput_time = tic - tac;
    if (verbose_)
        ROS_WARN("Elapsed time to compute S_transpose: %f ms", comput_time.count() * 1000.0);
    tac = chrono::system_clock::now();

    MatrixXd StQS = S_transpose * QS;

    tic = chrono::system_clock::now();
    comput_time = tic - tac;
    if (verbose_)
        ROS_WARN("Elapsed time to compute StQS: %f ms", comput_time.count() * 1000.0);
    tac = chrono::system_clock::now();

    // Build H and g matrices
    H = 2 * (StQS + R_);

    tic = chrono::system_clock::now();
    comput_time = tic - tac;
    if (verbose_)
        ROS_WARN("Elapsed time to build H: %f ms", comput_time.count() * 1000.0);
    tac = chrono::system_clock::now();

    g = (2 * (x0.transpose() * T.transpose() - x_ref.transpose()) * QS).transpose();

    tic = chrono::system_clock::now();
    comput_time = tic - tac;
    if (verbose_)
        ROS_WARN("Elapsed time to build g: %f ms", comput_time.count() * 1000.0);
}

// This function solves the optimization problem and finds the optimal solution
void MPC::solve()
{
    // Solution without constraints
    // delta_u_opt = H.ldlt().solve(-g); // Cholesk variant (for positive and negative defined matrices)
    // delta_u_opt = H.llt().solve(-g); // Cholesky decomposition (need to find if H is positive define)

    // Solution with constraints using HPIPM solver
    solver_.solve(H, g, S, T, x0);
    delta_u_opt = solver_.getSolution();

    if (verbose_)
        std::cout << "First 10 values of delta_u_opt: \n" << delta_u_opt.block(0, 0, 10, 1).transpose() << std::endl;

    // Print the first 10 values of delta_u_opt
    for (size_t i = 0; i < n_horizon_; ++i)
        // cout << "Predicted y position: " << planner_traj_frame[i](1) << ", Optimum y position: " <<
        // delta_u_opt(i*n_controls_, 0) << endl;

    // Calculate predicted states
    pred_states = S * delta_u_opt + T * x0;

    // appendSingleRowToCSV(delta_u_opt, "delta_u_opt");
    // appendSingleRowToCSV(pred_states, "pred_states");

    // if (verbose_)
        // std::cout << "First 10 values of pred_states: \n" << pred_states.block(0, 0, 10, 1).transpose() << std::endl;

    // debugging steering commands
    for (size_t i = 0; i < 10; ++i) {
        cout << "steering state (" << i <<") = " << pred_states(i*n_states_ + 4) << endl;
        cout << "steering dot state (" << i <<") = " << pred_states(i*n_states_ + 5) << endl;
        cout << "steering input (" << i <<") = " << pred_states(i*n_states_ + 6) << endl;
        cout << "steering delta (" << i <<") = " << delta_u_opt(i*n_controls_) << endl;
    }
}

void MPC::publish()
{
    as_msgs::CarCommands msg;
    prepareMsg(&msg);
    pubSteering.publish(msg);

    std_msgs::Float64 time_msg;
    time_msg.data = comput_time_.count() * 1000.0; // Convert to milliseconds
    pubComputTime.publish(time_msg);

    // Debug
    std_msgs::Float64 lateral_dist_msg;
    lateral_dist_msg.data = pred_states(0);
    pubLateralError.publish(lateral_dist_msg);

    std_msgs::Float64 heading_error_msg;
    heading_error_msg.data = pred_states(2);
    pubHeadingError.publish(heading_error_msg);

    std_msgs::Float64 yaw_rate_ref_msg;
    yaw_rate_ref_msg.data = pred_states(3);
    pubYawRateRef.publish(yaw_rate_ref_msg);
}

// Create the variables to visualize the solution
// propagate inputs to get predicted states
// Fill messages to visualize both inputs and states (must convert to reference frame)
void MPC::visualize()
{
    MatrixXd pred_positions_frame = MatrixXd::Zero(n_horizon_, 4);

    for (size_t i = 0; i < n_horizon_; ++i)
    {
        double rotated_x = planner_traj_frame[i](0);
        double rotated_y = pred_states(i * n_states_);
        double inverse_rotated_x = rotated_x * cos_ref - rotated_y * sin_ref;
        double inverse_rotated_y = rotated_x * sin_ref + rotated_y * cos_ref;
        double global_x = inverse_rotated_x + reference_x;
        double global_y = inverse_rotated_y + reference_y;

        pred_positions_frame(i, 0) = global_x;
        pred_positions_frame(i, 1) = global_y;
        pred_positions_frame(i, 2) = continuous(pred_states(i * n_states_ + 2) + reference_heading, 0.0);
        pred_positions_frame(i, 3) = pred_states(i * n_states_ + 4);
    }

    rviz_.rviz_predicted(pred_positions_frame);

    MatrixXd reference_position = MatrixXd::Zero(n_horizon_, 2);

    for (size_t i = 0; i < n_horizon_; ++i)
    {
        double rotated_x = planner_traj_frame[i](0);
        double rotated_y = planner_traj_frame[i](1);
        double inverse_rotated_x = rotated_x * cos_ref - rotated_y * sin_ref;
        double inverse_rotated_y = rotated_x * sin_ref + rotated_y * cos_ref;
        double global_x = inverse_rotated_x + reference_x;
        double global_y = inverse_rotated_y + reference_y;

        reference_position(i, 0) = planner_traj_frame[i](0); // global_x;
        reference_position(i, 1) = planner_traj_frame[i](1); // global_y;
    }

    rviz_.rviz_actual(reference_position);
}

/////////////////////////////////////////////////////////////////////////////
//-------------------------- Auxiliar functions  --------------------------//

void MPC::createWeights()
{
    // Create matrix P
    P = MatrixXd::Zero(n_states_, n_states_);
    P(0, 0) = p_lat_;
    P(1, 1) = p_vy_;
    P(2, 2) = p_phi_;
    P(3, 3) = p_r_;
    P(4, 4) = 0.0; // steering delayed
    P(5, 5) = 0.0; // steering delayed velocity
    P(6, 6) = p_delta_;

    // Create matrix R
    R = MatrixXd::Zero(n_controls_, n_controls_);
    if (init_state_)
        R(0, 0) = r_delta_init_;
    else
        R(0, 0) = r_delta_;

    VectorXd diag_values(n_states_);
    if (init_state_)
        diag_values << q_lat_init_, q_vy_, q_phi_init_, q_r_, 0.0, 0.0, q_delta_init_;
    else
        diag_values << q_lat_, q_vy_, q_phi_, q_r_, 0.0, 0.0, q_delta_;

    q_diag.resize(n_states_ * n_horizon_);
    for (size_t i = 0; i < n_horizon_; ++i)
        q_diag.segment(i * n_states_, n_states_) = diag_values;

    // Create matrix R_
    R_ = MatrixXd::Zero(n_horizon_ * n_controls_, n_horizon_ * n_controls_);
    for (size_t i = 0; i < n_horizon_; ++i)
        R_.block(i * n_controls_, i * n_controls_, n_controls_, n_controls_) = R;

    // Print the first 20x20 values of R_
    if (verbose_)
        std::cout << "First 20x20 values of R_: \n" << R_.block(0, 0, 20, 20) << std::endl;
}

void MPC::createKDTree()
{
    vector<Point> tree;
    for (size_t i = 0; i < planner.rows(); i++)
    {
        Point p;
        p[0] = planner(i, 0);
        p[1] = planner(i, 1);
        tree.push_back(p);
    }
    planner_tree_.build(tree);
}

double MPC::calcHeading(const double& x, const double& y)
{
    if (x >= 0)
        return atan2(y, x);
    else if (y > 0)
        return M_PI - atan2(y, fabs(x));
    else
        return -M_PI + (atan2(fabs(y), fabs(x)));
}

double MPC::continuous(const double& psi, const double& psi_last)
{

    double diff = psi - psi_last;

    int k = 0;
    while (abs(diff) > (2 * M_PI - 1))
    {
        if (k > 12)
        {
            k = 0;
            break;
        }
        if (k > 0)
            k = -k;
        else if (k <= 0)
            k = -k + 1;
        diff = psi - psi_last + 2 * M_PI * k;
    }
    return psi + 2 * M_PI * k;
}

void MPC::prepareMsg(as_msgs::CarCommands* msg)
{
    double steering = pred_states(6 + latency_ * n_states_);
    // if (isnan(steering) || car_state(3) < 5.0) steering = 0.0;

    msg->header.stamp = ros::Time::now();
    msg->motor = 0.0;
    msg->steering = steeringSafety(steering);
}

double MPC::steeringSafety(const double& steering)
{
    if (isnan(steering))
        return 0.0;
    else if (car_state(3) < 0.3)
        return 0.0;
    else if (steering > 25.0 * M_PI / 180.0)
        return 25.0 * M_PI / 180.0;
    else if (steering < -25.0 * M_PI / 180.0)
        return -25.0 * M_PI / 180.0;
    else
        return steering;
}

void MPC::appendSingleRowToCSV(const std::vector<double>& vector, std::string vectorname)
{
    std::string filename = "/home/gil/bcnemotorsport/src/ltv_mpc/test/data/" + vectorname + ".csv";

    // Open the CSV file in append mode
    std::ofstream file(filename, std::ios::app);

    if (!file.is_open())
    {
        std::cerr << "Error: Could not open x0.csv for writing" << std::endl;
        return;
    }

    // Write the 5x1 vector as a new row in the CSV
    for (size_t i = 0; i < vector.size() - 1; ++i)
        file << vector[i] << ",";
    file << vector[vector.size() - 1] << "\n";

    file.close();
}

void MPC::appendSingleRowToCSV(const VectorXd& vector, std::string vectorname)
{
    std::string filename = "/home/gil/bcnemotorsport/src/ltv_mpc/test/data/" + vectorname + ".csv";

    // Open the CSV file in append mode
    std::ofstream file(filename, std::ios::app);

    if (!file.is_open())
    {
        std::cerr << "Error: Could not open x0.csv for writing" << std::endl;
        return;
    }

    // Write the 5x1 vector as a new row in the CSV
    for (size_t i = 0; i < vector.size() - 1; ++i)
        file << vector(i) << ",";
    file << vector(vector.size() - 1) << "\n";

    file.close();
}