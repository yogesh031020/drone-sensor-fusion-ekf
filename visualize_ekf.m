% visualize_ekf.m
% Plots the EKF estimation performance, bias convergence, and error bounds.

% Load data
if exist('ekf_data.mat', 'file')
    load('ekf_data.mat');
else
    error('ekf_data.mat not found. Run run_ekf_sim.m first.');
end

% Convert raw logging arrays to degrees for readability
t = t_span;
true_att_deg  = rad2deg(true_att);
est_att_deg   = rad2deg(est_att);
raw_int_att_deg = rad2deg(raw_int_att);

% 1. Attitude Estimation Performance Figure
fig_att = figure('Name', 'Attitude Estimation Performance', 'NumberTitle', 'off', 'Position', [100, 50, 1000, 850]);

% Roll Axis
subplot(3, 1, 1);
plot(t, true_att_deg(1, :), 'k-', 'LineWidth', 2.0); hold on;
plot(t, raw_int_att_deg(1, :), 'r-.', 'LineWidth', 1.2);
plot(t, est_att_deg(1, :), 'b--', 'LineWidth', 1.5);
grid on;
legend('True', 'Raw Gyro Integration (Drifts)', 'EKF Estimated', 'Location', 'best');
ylabel('Roll \phi (deg)');
title('Attitude Estimation Comparison');

% Pitch Axis
subplot(3, 1, 2);
plot(t, true_att_deg(2, :), 'k-', 'LineWidth', 2.0); hold on;
plot(t, raw_int_att_deg(2, :), 'r-.', 'LineWidth', 1.2);
plot(t, est_att_deg(2, :), 'b--', 'LineWidth', 1.5);
grid on;
ylabel('Pitch \theta (deg)');

% Yaw Axis
subplot(3, 1, 3);
plot(t, true_att_deg(3, :), 'k-', 'LineWidth', 2.0); hold on;
plot(t, raw_int_att_deg(3, :), 'r-.', 'LineWidth', 1.2);
plot(t, est_att_deg(3, :), 'b--', 'LineWidth', 1.5);
grid on;
xlabel('Time (s)');
ylabel('Yaw \psi (deg)');

% Save Attitude Plot
try
    saveas(fig_att, 'ekf_attitude_telemetry.png');
    fprintf('Saved attitude comparison plot as ekf_attitude_telemetry.png\n');
catch ME
    fprintf('Warning: Failed to save attitude plot: %s\n', ME.message);
end

% 2. Bias Estimation Figure
fig_bias = figure('Name', 'Gyro Bias Estimation Convergence', 'NumberTitle', 'off', 'Position', [150, 100, 1000, 800]);

labels = {'bp (Roll)', 'bq (Pitch)', 'br (Yaw)'};
for i = 1:3
    subplot(3, 1, i);
    plot(t, true_biases(i, :), 'k-', 'LineWidth', 2.0); hold on;
    plot(t, est_bias(i, :), 'b--', 'LineWidth', 1.8);
    grid on;
    ylabel([labels{i}, ' (rad/s)']);
    if i == 1
        title('Gyroscope Bias Estimations vs Actual Drift');
        legend('True Bias', 'EKF Estimate', 'Location', 'best');
    end
end
xlabel('Time (s)');

% Save Bias Plot
try
    saveas(fig_bias, 'ekf_bias_telemetry.png');
    fprintf('Saved bias convergence plot as ekf_bias_telemetry.png\n');
catch ME
    fprintf('Warning: Failed to save bias plot: %s\n', ME.message);
end

% 3. Attitude Errors & 3-Sigma Covariance Bounds
fig_err = figure('Name', 'Estimation Error and 3-Sigma Covariance Bounds', 'NumberTitle', 'off', 'Position', [200, 150, 1000, 800]);

att_names = {'Roll', 'Pitch', 'Yaw'};
for i = 1:3
    subplot(3, 1, i);
    
    % Compute angle error wrapped to [-pi, pi]
    err = rad2deg(atan2(sin(true_att(i, :) - est_att(i, :)), cos(true_att(i, :) - est_att(i, :))));
    
    % Compute 3-sigma bounds from diagonal of P (variance -> std dev)
    sigma3 = rad2deg(3 * sqrt(est_cov(i, :)));
    
    plot(t, err, 'b-', 'LineWidth', 1.2); hold on;
    plot(t, sigma3, 'r--', 'LineWidth', 1.5);
    plot(t, -sigma3, 'r--', 'LineWidth', 1.5);
    grid on;
    ylabel([att_names{i}, ' Error (deg)']);
    if i == 1
        title('Attitude Estimation Errors vs \pm3\sigma Covariance Envelopes');
        legend('Actual Error', '\pm3\sigma Boundary', 'Location', 'best');
    end
end
xlabel('Time (s)');

% Save Error Bounds Plot
try
    saveas(fig_err, 'ekf_error_bounds_telemetry.png');
    fprintf('Saved error bounds plot as ekf_error_bounds_telemetry.png\n');
catch ME
    fprintf('Warning: Failed to save error bounds plot: %s\n', ME.message);
end
