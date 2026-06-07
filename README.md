# 🛰️ Drone Sensor Fusion: Extended Kalman Filter (EKF) AHRS (MATLAB)

An industry-grade **Extended Kalman Filter (EKF)** implementing an Attitude and Heading Reference System (AHRS). It estimates a quadcopter's true orientation (Roll, Pitch, and Yaw) and dynamically calibrates gyroscope biases by fusing noisy data from an IMU (accelerometer, gyroscope) and a magnetometer.

---

## 📊 Performance & Telemetry Results

### 1. Attitude Tracking (True vs. Raw Integration vs. EKF)
Shows how a simple, raw integration of gyroscope rates drifts away rapidly due to sensor bias, while the EKF filters out accelerometer noise and stays locked onto the true state.
![Attitude Telemetry](ekf_attitude_telemetry.png)

### 2. Gyroscope Bias Convergence
Demonstrates the filter dynamically discovering and tracking unknown gyroscope sensor biases ($b_p, b_q, b_r$) starting from zero.
![Bias Telemetry](ekf_bias_telemetry.png)

### 3. Error Covariance & $3\sigma$ Bounds
Validates the mathematical consistency of the estimator. The actual estimation error stays bounded within the shrinking $\pm 3\sigma$ covariance envelope.
![Error Bounds](ekf_error_bounds_telemetry.png)

---

## 📈 System Model

### 1. State Vector (6-Dimensional)
$$\mathbf{x} = \begin{bmatrix} \phi & \theta & \psi & b_p & b_q & b_r \end{bmatrix}^T$$
*   $\phi, \theta, \psi$ : Attitude Euler angles (Roll, Pitch, Yaw)
*   $b_p, b_q, b_r$ : Gyroscope biases (rad/s) representing sensor drift errors

### 2. Process Model (Input: Gyroscope Rates)
$$\mathbf{u} = \begin{bmatrix} p_{raw} & q_{raw} & r_{raw} \end{bmatrix}^T$$
Predicts Euler rates by subtracting the bias estimates and mapping to inertial frame:
$$\dot{\mathbf{x}}_{1:3} = R_{kin}(\phi, \theta) (\mathbf{u} - \mathbf{x}_{4:6})$$
$$\dot{\mathbf{x}}_{4:6} = \mathbf{0}_{3\times 1}$$

### 3. Measurement Model (Observation)
Fuses gravity (accelerometer) and earth's magnetic field (magnetometer) to correct prediction drift:
$$\mathbf{z} = \begin{bmatrix} \mathbf{a}_{body} \\ \mathbf{m}_{body} \end{bmatrix} = \begin{bmatrix} R(\phi, \theta)^T \mathbf{g}_{ECI} \\ R(\phi, \theta, \psi)^T \mathbf{m}_{earth} \end{bmatrix}$$

---

## 📂 File Map
*   **[parameters_ekf.m](file:///D:/Drone_Projects/Drone-Sensor-Fusion-EKF-MATLAB/parameters_ekf.m)**: Sets up the covariance matrices ($Q$, $R$, $P_0$) and Earth magnetic constant constants.
*   **[sensor_model.m](file:///D:/Drone_Projects/Drone-Sensor-Fusion-EKF-MATLAB/sensor_model.m)**: Simulates a dynamic trajectory with IMU white noise, random-walk bias drift, and magnetometer anomalies.
*   **[ekf_predict.m](file:///D:/Drone_Projects/Drone-Sensor-Fusion-EKF-MATLAB/ekf_predict.m)**: Propagates the state vector and calculates the state Jacobian ($F_k$) to project the error covariance $P$.
*   **[ekf_update.m](file:///D:/Drone_Projects/Drone-Sensor-Fusion-EKF-MATLAB/ekf_update.m)**: Performs measurement projection, computes analytical measurement Jacobians ($H_k$), calculates Kalman Gain, and applies updates.
*   **[run_ekf_sim.m](file:///D:/Drone_Projects/Drone-Sensor-Fusion-EKF-MATLAB/run_ekf_sim.m)**: The simulation orchestrator running the estimation loop at 100 Hz.
*   **[visualize_ekf.m](file:///D:/Drone_Projects/Drone-Sensor-Fusion-EKF-MATLAB/visualize_ekf.m)**: Exports comparative attitude charts, bias convergence plots, and error bounds.

---

## 🚀 How to Run in MATLAB Online
1.  Open **[MATLAB Online](https://matlab.mathworks.com/)**.
2.  In the files sidebar, create a new folder named `Drone_Sensor_Fusion_EKF`.
3.  Upload the 6 `.m` files from your local directory into it.
4.  In the **Command Window**, run:
    ```matlab
    run_ekf_sim
    ```
5.  Check your files panel for the newly exported `.png` telemetry reports!
