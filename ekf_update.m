function [x_up, P_up] = ekf_update(x, P, acc_raw, mag_raw, params)
% EKF_UPDATE Measurement correction step using accelerometer and magnetometer
%
% State vector:
% x = [phi; theta; psi; bp; bq; br]
%
% acc_raw : accelerometer measurement vector [ax; ay; az]
% mag_raw : magnetometer measurement vector [mx; my; mz]

phi   = x(1);
theta = x(2);
psi   = x(3);

g = params.g;
m_e = params.m_earth;

% 1. Compute predicted measurement vector h(x) (6x1)
% Rotation matrix components from body to inertial (Z-Y-X Euler angles)
c_ph = cos(phi);   s_ph = sin(phi);
c_th = cos(theta); s_th = sin(theta);
c_ps = cos(psi);   s_ps = sin(psi);

% R transpose is the rotation from inertial to body frame
Rt = [
    c_th*c_ps,                      c_th*s_ps,                      -s_th;
    s_ph*s_th*c_ps - c_ph*s_ps,     s_ph*s_th*s_ps + c_ph*c_ps,     s_ph*c_th;
    c_ph*s_th*c_ps + s_ph*s_ps,     c_ph*s_th*s_ps - s_ph*c_ps,     c_ph*c_th
];

% Predict accelerometer output: Rt * [0; 0; g]
h_acc = [
    -g * s_th;
     g * s_ph * c_th;
     g * c_ph * c_th
];

% Predict magnetometer output: Rt * m_earth
h_mag = Rt * m_e;

h_x = [h_acc; h_mag];

% 2. Construct measurement Jacobian H (6x6)
H = zeros(6, 6);

% --- Accelerometer Jacobian (rows 1-3, columns 1-3) ---
H(1, 2) = -g * c_th; % d(ax)/dtheta
% d(ax)/dphi = 0, d(ax)/dpsi = 0

H(2, 1) =  g * c_ph * c_th; % d(ay)/dphi
H(2, 2) = -g * s_ph * s_th; % d(ay)/dtheta
% d(ay)/dpsi = 0

H(3, 1) = -g * s_ph * c_th; % d(az)/dphi
H(3, 2) = -g * c_ph * s_th; % d(az)/dtheta
% d(az)/dpsi = 0

% --- Magnetometer Jacobian (rows 4-6, columns 1-3) ---
% We use analytical derivatives of the rotation matrix transpose Rt
% Rt = R_x(-phi) * R_y(-theta) * R_z(-psi)
Rx = [1, 0, 0; 0, c_ph, -s_ph; 0, s_ph, c_ph];
Ry = [c_th, 0, s_th; 0, 1, 0; -s_th, 0, c_th];
Rz = [c_ps, -s_ps, 0; s_ps, c_ps, 0; 0, 0, 1];

% Matrix derivatives
dRx_dphi = [0, 0, 0; 0, -s_ph, -c_ph; 0, c_ph, -s_ph];
dRy_dtheta = [-s_th, 0, c_th; 0, 0, 0; -c_th, 0, -s_th];
dRz_dpsi = [-s_ps, -c_ps, 0; c_ps, -s_ps, 0; 0, 0, 0];

dRt_dphi = dRx_dphi * Ry * Rz;
dRt_dtheta = Rx * dRy_dtheta * Rz;
dRt_dpsi = Rx * Ry * dRz_dpsi;

% Magnetometer derivatives
H(4:6, 1) = dRt_dphi * m_e;   % d(mag)/dphi
H(4:6, 2) = dRt_dtheta * m_e; % d(mag)/dtheta
H(4:6, 3) = dRt_dpsi * m_e;   % d(mag)/dpsi

% Last 3 columns of H (gyro biases) are all zeros since measurements 
% do not directly depend on biases.

% 3. EKF Correction Math
% Innovation: y_k = z_k - h(x)
z = [acc_raw; mag_raw];
y = z - h_x;

% Innovation Covariance: S = H * P * H' + R
S = H * P * H' + params.R;

% Kalman Gain: K = P * H' * inv(S)
K = P * H' / S;

% Corrected state: x_up = x + K * y
x_up = x + K * y;

% Wrap attitude angles to [-pi, pi]
x_up(1:3) = atan2(sin(x_up(1:3)), cos(x_up(1:3)));

% Corrected covariance: P_up = (I - K * H) * P
P_up = (eye(6) - K * H) * P;

% Force symmetry on covariance matrix to prevent numerical issues
P_up = 0.5 * (P_up + P_up');

end
