# UAV 3D Extended Kalman Filter (NumPy)
An Extended Kalman Filter that estimates a UAV's 3D position and yaw by fusing body-frame velocity commands with noisy GPS (x, y) and barometer (z) measurements. Prediction, Jacobian and update are written from scratch in NumPy, with no ROS or filtering library.

<img width="3000" height="2400" alt="uav_ekf_3d" src="https://github.com/user-attachments/assets/27481685-91ed-4ee3-ac3b-a2593227f986" />

## Results
Test: a climbing spiral flown for 60 s at 10 Hz (forward 2 m/s, climb 0.5 m/s, yaw rate 0.2 rad/s). Measurement noise σ = 1.0 m (x, y) and 1.5 m (z).

| Over 20 runs (different random seeds) | 3D position RMSE |
|---|---|
| Raw GPS / barometer | 2.06 m |
| EKF estimate | 0.49 m |

The filter cuts the position error by about 4×. The numbers stay the same (0.48 m) when noise is also added to the true vehicle's velocities, so the result does not depend on the truth model being identical to the filter model.

## Model
State $x = [x, y, z, \psi]^T$ (position and yaw), input $u = [v_{bx}, v_{by}, v_{bz}, \omega]^T$ (body-frame velocities and yaw rate).

**Prediction**

```math
x_k = f(x_{k-1}, u_k) =
\begin{bmatrix}
x_{k-1} + (v_{bx}\cos\psi - v_{by}\sin\psi)\,\Delta t \\
y_{k-1} + (v_{bx}\sin\psi + v_{by}\cos\psi)\,\Delta t \\
z_{k-1} + v_{bz}\,\Delta t \\
\psi_{k-1} + \omega\,\Delta t
\end{bmatrix}
```

**Jacobian used to propagate the covariance** ($P_k = G_k P_{k-1} G_k^T + Q$)

```math
G_k = \frac{\partial f}{\partial x} =
\begin{bmatrix}
1 & 0 & 0 & (-v_{bx}\sin\psi - v_{by}\cos\psi)\,\Delta t \\
0 & 1 & 0 & (v_{bx}\cos\psi - v_{by}\sin\psi)\,\Delta t \\
0 & 0 & 1 & 0 \\
0 & 0 & 0 & 1
\end{bmatrix}
```

**Measurement** (GPS x, y and barometer z; linear)

```math
z = H x, \qquad
H = \begin{bmatrix}
1 & 0 & 0 & 0 \\
0 & 1 & 0 & 0 \\
0 & 0 & 1 & 0
\end{bmatrix}
```

## Limitations
- Yaw is not measured (H only observes x, y, z). In this simulation the yaw-rate input is exact, so yaw does not drift; with a real, noisy gyro it would drift without a heading measurement (magnetometer or GPS course).
- The velocity inputs are treated as known commands. Q is a tuning matrix added directly to the state covariance rather than a noise model mapped through the input Jacobian.
- Simulated data only.

## Run it
```bash
git clone https://github.com/engAli2004/uav-3d-ekf-state-estimation.git
cd uav-3d-ekf-state-estimation
pip3 install -r requirements.txt
python3 EKF_localizer.py      # shows the 3D plot and saves uav_ekf_3d.png
```

## License
MIT. See [LICENSE](LICENSE).
