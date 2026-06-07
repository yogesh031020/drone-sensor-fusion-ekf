% parameters_ekf.m
% Configures noise covariances and initial conditions for the EKF Simulator

% 1. Sensor Noise Standard Deviations
params.sigma_gyro  = 0.02;      % Gyroscope angular rate noise (rad/s)
params.sigma_bias  = 0.001;     % Gyroscope bias drift random walk rate (rad/s^2)
params.sigma_acc   = 0.15;      % Accelerometer noise (m/s^2) (high due to motor vibration)
params.sigma_mag   = 0.05;      % Magnetometer noise (normalized units)

% 2. Process Noise Covariance (6x6)
% State vector: [phi; theta; psi; b_p; b_q; b_r]
% Gyro noise directly affects attitude rate, bias drift affects bias rate.
params.Q = diag([ ...
    params.sigma_gyro^2, params.sigma_gyro^2, params.sigma_gyro^2, ... % Attitude prediction noise
    params.sigma_bias^2, params.sigma_bias^2, params.sigma_bias^2 ...  % Bias drift noise
]);

% 3. Measurement Noise Covariance (6x6)
% Measurements: [ax; ay; az; mx; my; mz]
params.R = diag([ ...
    params.sigma_acc^2, params.sigma_acc^2, params.sigma_acc^2, ...    % Accelerometer noise
    params.sigma_mag^2, params.sigma_mag^2, params.sigma_mag^2 ...     % Magnetometer noise
]);

% 4. Initial Estimation Error Covariance (6x6)
% Confidence in initial state values:
params.P0 = diag([ ...
    deg2rad(15)^2, deg2rad(15)^2, deg2rad(30)^2, ... % Initial attitude uncertainty
    0.05^2, 0.05^2, 0.05^2 ...                       % Initial gyro bias uncertainty
]);

% 5. Physical Constants
params.g = 9.81;  % Gravity magnitude (m/s^2)

% Normalized local Earth magnetic field vector in inertial frame (Bengaluru, India area approx)
% Earth magnetic vector: [Bx; By; Bz]
params.m_earth = [0.65; 0.05; -0.75]; 
params.m_earth = params.m_earth / norm(params.m_earth); % Normalize to unit vector

fprintf('EKF Simulation parameters initialized.\n');
