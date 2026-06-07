% sensor_model.m
% Generates true flight trajectory and simulates noisy, biased MEMS sensors

% Ensure parameters are loaded
if ~exist('params', 'var')
    parameters_ekf;
end

fprintf('Generating true trajectory and simulating sensors...\n');

% Initialize simulation time vector
t_span = t_start:dt:t_end;
n_steps = length(t_span);

% 1. Pre-allocate arrays for True Trajectory
true_att   = zeros(3, n_steps); % [phi; theta; psi] (true)
true_rates = zeros(3, n_steps); % [p; q; r] (true body angular rates)
true_biases= zeros(3, n_steps); % [b_p; b_q; b_r] (true gyro biases)

% 2. Pre-allocate arrays for Sensor Measurements
gyro_meas  = zeros(3, n_steps); % Noisy, biased gyro rates
acc_meas   = zeros(3, n_steps); % Noisy accelerometer values
mag_meas   = zeros(3, n_steps); % Noisy magnetometer values

% Set initial biases
bias_init = [0.03; -0.04; 0.02]; % Constant gyro biases (rad/s)
b_curr = bias_init;

for i = 1:n_steps
    t = t_span(i);
    
    % --- Dynamic Flight Profile (Euler Angles) ---
    phi_t   = 0.25 * sin(0.5 * t);          % Roll oscillates +- 14.3 degrees
    theta_t = 0.15 * cos(0.8 * t + 0.5);    % Pitch oscillates +- 8.6 degrees
    psi_t   = 0.1 * t + 0.05 * sin(0.3 * t); % Yaw rotates continuously with small wave
    
    % Wrap yaw to [-pi, pi]
    psi_t = atan2(sin(psi_t), cos(psi_t));
    
    true_att(:, i) = [phi_t; theta_t; psi_t];
    
    % --- Compute Analytical Euler Rates ---
    dphi_t   = 0.25 * 0.5 * cos(0.5 * t);
    dtheta_t = 0.15 * 0.8 * -sin(0.8 * t + 0.5);
    dpsi_t   = 0.1 + 0.05 * 0.3 * cos(0.3 * t);
    dEuler   = [dphi_t; dtheta_t; dpsi_t];
    
    % --- Kinematics: Map Euler Rates to Body Rates ---
    % invR_kinematic maps dEuler to body rates [p; q; r]
    invR_kin = [
        1,  0,          -sin(theta_t);
        0,  cos(phi_t),  sin(phi_t)*cos(theta_t);
        0, -sin(phi_t),  cos(phi_t)*cos(theta_t)
    ];
    w_true = invR_kin * dEuler;
    true_rates(:, i) = w_true;
    
    % --- Simulate Gyro Bias Random Walk ---
    % dBias/dt = White Noise (sigma_bias)
    bias_noise = params.sigma_bias * sqrt(dt) * randn(3, 1);
    b_curr = b_curr + bias_noise;
    true_biases(:, i) = b_curr;
    
    % --- Noisy Gyroscope Measurement ---
    gyro_noise = params.sigma_gyro * randn(3, 1);
    gyro_meas(:, i) = w_true + b_curr + gyro_noise;
    
    % --- Noisy Accelerometer Measurement ---
    % Measures gravity rotated to the body frame: R^T * [0; 0; g]
    % (assumes low linear accelerations, which is typical for standard AHRS filters)
    g = params.g;
    acc_true = [
        -g * sin(theta_t);
         g * sin(phi_t)*cos(theta_t);
         g * cos(phi_t)*cos(theta_t)
    ];
    acc_noise = params.sigma_acc * randn(3, 1);
    acc_meas(:, i) = acc_true + acc_noise;
    
    % --- Noisy Magnetometer Measurement ---
    % Measures earth magnetic field rotated to body frame: R^T * m_earth
    R = [
        cos(theta_t)*cos(psi_t),  sin(phi_t)*sin(theta_t)*cos(psi_t) - cos(phi_t)*sin(psi_t),  cos(phi_t)*sin(theta_t)*cos(psi_t) + sin(phi_t)*sin(psi_t);
        cos(theta_t)*sin(psi_t),  sin(phi_t)*sin(theta_t)*sin(psi_t) + cos(phi_t)*cos(psi_t),  cos(phi_t)*sin(theta_t)*sin(psi_t) - sin(phi_t)*cos(psi_t);
        -sin(theta_t),            sin(phi_t)*cos(theta_t),                              cos(phi_t)*cos(theta_t)
    ];
    mag_true = R' * params.m_earth;
    mag_noise = params.sigma_mag * randn(3, 1);
    mag_meas(:, i) = mag_true + mag_noise;
end

fprintf('Sensor data generated. Steps: %d\n', n_steps);
