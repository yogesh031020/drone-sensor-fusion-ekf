function [x_pred, P_pred] = ekf_predict(x, P, gyro, dt, params)
% EKF_PREDICT State propagation and covariance update
%
% State vector:
% x = [phi; theta; psi; bp; bq; br]
% where:
%   phi, theta, psi : attitude Euler angles (rad)
%   bp, bq, br       : gyroscope biases (rad/s)
%
% gyro  : raw gyroscope measurement vector [p_raw; q_raw; r_raw]
% dt    : time step (s)
% params: parameter struct containing covariances Q and R

phi   = x(1);
theta = x(2);
psi   = x(3);
bp    = x(4);
bq    = x(5);
br    = x(6);

% 1. Compute estimated true rates (gyro raw - bias estimate)
p_hat = gyro(1) - bp;
q_hat = gyro(2) - bq;
r_hat = gyro(3) - br;

% Kinematic mapping matrix (Euler rates from body angular rates)
tan_th = tan(theta);
cos_th = cos(theta);
if abs(cos_th) < 1e-4
    cos_th = sign(cos_th) * 1e-4; % prevent division by zero
end
sec_th = 1 / cos_th;

R_kin = [
    1, sin(phi)*tan_th, cos(phi)*tan_th;
    0, cos(phi),       -sin(phi);
    0, sin(phi)*sec_th, cos(phi)*sec_th
];

% Calculate derivatives of attitude
d_att = R_kin * [p_hat; q_hat; r_hat];

% 2. Predict State Vector (Euler integration)
x_pred = zeros(6, 1);
x_pred(1:3) = x(1:3) + d_att * dt;
x_pred(4:6) = x(4:6); % Bias stays constant in process step

% Wrap predicted attitude angles to [-pi, pi]
x_pred(1:3) = atan2(sin(x_pred(1:3)), cos(x_pred(1:3)));

% 3. Construct Continuous State Jacobian Ac (6x6)
Ac = zeros(6, 6);

% --- Row 1: d(dphi_dt)/dx ---
Ac(1, 1) = (cos(phi)*tan_th)*q_hat - (sin(phi)*tan_th)*r_hat; % d/dphi
Ac(1, 2) = (sin(phi)*(sec_th^2))*q_hat + (cos(phi)*(sec_th^2))*r_hat; % d/dtheta
% d/dpsi is 0
Ac(1, 4:6) = -R_kin(1, :); % d/dbias = -R_kin

% --- Row 2: d(dtheta_dt)/dx ---
Ac(2, 1) = -sin(phi)*q_hat - cos(phi)*r_hat; % d/dphi
% d/dtheta is 0
% d/dpsi is 0
Ac(2, 4:6) = -R_kin(2, :); % d/dbias

% --- Row 3: d(dpsi_dt)/dx ---
Ac(3, 1) = (cos(phi)*sec_th)*q_hat - (sin(phi)*sec_th)*r_hat; % d/dphi
Ac(3, 2) = (sin(phi)*sec_th*tan_th)*q_hat + (cos(phi)*sec_th*tan_th)*r_hat; % d/dtheta
% d/dpsi is 0
Ac(3, 4:6) = -R_kin(3, :); % d/dbias

% Rows 4-6 (gyro bias derivatives) are all 0

% 4. Propagate Covariance P
% Discrete state transition matrix: F = I + Ac * dt
F = eye(6) + Ac * dt;

% Discrete process noise: Qd = Q * dt
Qd = params.Q * dt;

% Propagate P_pred = F * P * F' + Qd
P_pred = F * P * F' + Qd;

end
