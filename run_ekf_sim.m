% run_ekf_sim.m
% Main script to run the EKF Sensor Fusion Simulator.
% Generates true and noisy data, executes EKF loop, and saves telemetry.

clear; clc; close all;

% 1. Set Simulation Timing Parameters
t_start = 0;
t_end   = 40;        % 40 seconds simulation
dt      = 0.01;      % 100 Hz update rate (IMU standard)

% 2. Load parameters and simulate sensor data
parameters_ekf;
sensor_model;

% 3. Initialize EKF State and Covariance
% True initial state is true_att(:, 1). We add an initial error offset.
init_offset = [deg2rad(12); deg2rad(-10); deg2rad(25)]; % Attitude offset

x = zeros(6, 1);
x(1:3) = true_att(:, 1) + init_offset; % Initial attitude estimate (with error)
x(4:6) = [0; 0; 0];                    % Initial bias estimate (actual is [0.03; -0.04; 0.02])

P = params.P0; % Initial covariance

% 4. Pre-allocate arrays for EKF logging
est_att  = zeros(3, n_steps);
est_bias = zeros(3, n_steps);
est_cov  = zeros(6, n_steps); % Store diagonals of P (variance)

% 5. Pre-allocate array for Raw Gyro Integration (Comparative Baseline)
raw_int_att = zeros(3, n_steps);
raw_int_att(:, 1) = x(1:3); % Start at same estimate

% 6. EKF Simulation Loop
fprintf('Running EKF Estimation loop...\n');
for i = 1:n_steps
    % --- Raw Gyroscope Integration (no EKF filtering) ---
    if i > 1
        % Kinematic rate matrix based on previous raw integration state
        phi_int   = raw_int_att(1, i-1);
        theta_int = raw_int_att(2, i-1);
        cos_th_int = cos(theta_int);
        if abs(cos_th_int) < 1e-4
            cos_th_int = sign(cos_th_int)*1e-4;
        end
        R_kin_int = [
            1, sin(phi_int)*tan(theta_int), cos(phi_int)*tan(theta_int);
            0, cos(phi_int),               -sin(phi_int);
            0, sin(phi_int)/cos_th_int,     cos(phi_int)/cos_th_int
        ];
        
        raw_int_att(:, i) = raw_int_att(:, i-1) + R_kin_int * gyro_meas(:, i) * dt;
        raw_int_att(1:3, i) = atan2(sin(raw_int_att(1:3, i)), cos(raw_int_att(1:3, i)));
    end
    
    % --- EKF Algorithm ---
    % EKF Predict Step
    [x, P] = ekf_predict(x, P, gyro_meas(:, i), dt, params);
    
    % EKF Update Step (Correct with Accelerometer and Magnetometer)
    [x, P] = ekf_update(x, P, acc_meas(:, i), mag_meas(:, i), params);
    
    % Log states and covariance diagonals
    est_att(:, i) = x(1:3);
    est_bias(:, i) = x(4:6);
    est_cov(:, i) = diag(P);
end
fprintf('Estimation loop finished.\n');

% 7. Save results for plotting
save('ekf_data.mat', 't_span', 'true_att', 'true_biases', 'gyro_meas', 'acc_meas', ...
     'mag_meas', 'est_att', 'est_bias', 'est_cov', 'raw_int_att');
fprintf('Data saved to ekf_data.mat.\n');

% Run visualization
visualize_ekf;
