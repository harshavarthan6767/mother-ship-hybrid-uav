"""
Mother Ship UAV - Track 3: Flight Dynamics & Autonomy
Visual Inertial Odometry Pipeline with EKF
Ghost Dive Attack & Evasion Algorithms
"""

import numpy as np
import matplotlib.pyplot as plt
from dataclasses import dataclass, field
from typing import List, Tuple, Dict, Optional
import json
import warnings
warnings.filterwarnings('ignore')

# =============================================================================
# EKF STATE ESTIMATION
# =============================================================================

@dataclass
class EKFState:
    """EKF State Vector (15 states)"""
    position: np.ndarray = field(default_factory=lambda: np.zeros(3))      # [x, y, z]
    velocity: np.ndarray = field(default_factory=lambda: np.zeros(3))      # [vx, vy, vz]
    attitude: np.ndarray = field(default_factory=lambda: np.zeros(3))     # [roll, pitch, yaw]
    gyro_bias: np.ndarray = field(default_factory=lambda: np.zeros(3))     # [bx, by, bz]
    accel_bias: np.ndarray = field(default_factory=lambda: np.zeros(3))   # [ax, ay, az]
    scale: float = 1.0                                                      # Visual scale factor

    def to_vector(self) -> np.ndarray:
        return np.concatenate([
            self.position,
            self.velocity,
            self.attitude,
            self.gyro_bias,
            self.accel_bias,
            [self.scale]
        ])

    @classmethod
    def from_vector(cls, vec: np.ndarray) -> 'EKFState':
        return cls(
            position=vec[0:3],
            velocity=vec[3:6],
            attitude=vec[6:9],
            gyro_bias=vec[9:12],
            accel_bias=vec[12:15],
            scale=vec[15]
        )


class ExtendedKalmanFilter:
    """
    Extended Kalman Filter for Visual-Inertial Odometry
    Fuses IMU, optical flow, visual features, and aiding sensors
    """

    def __init__(self):
        # State dimension
        self.n_states = 16  # 15 states + 1 for consistency check

        # State and covariance
        self.state = EKFState()
        self.P = np.eye(self.n_states) * 0.01  # Initial covariance

        # Process noise tuning
        self.Q_accel = 0.1   # m/s²
        self.Q_gyro = 0.01   # rad/s
        self.Q_bias = 0.001  # bias drift

        # Measurement noise tuning
        self.R_imu = 0.01    # IMU noise
        self.R_optical = 0.1  # optical flow noise
        self.R_visual = 0.5   # visual landmark noise
        self.R_gps = 1.0     # GPS noise (when available)
        self.R_baro = 2.0    # barometer noise
        self.R_lidar = 0.3   # LiDAR altitude noise

        # Confidence weights for sensor prioritization
        self.confidence = {
            'gps': 1.0,
            'lidar': 0.95,
            'visual': 0.85,
            'optical_flow': 0.7,
            'barometer': 0.6,
            'imu_propagate': 0.3,
            'scale_estimate': 0.5
        }

        # State history for covariance analysis
        self.position_history = []
        self.covariance_history = []

        # Timing
        self.last_update_time = None
        self.dt = 0.001  # 1kHz IMU

    def predict(self, imu_data: Dict, dt: float) -> Tuple[np.ndarray, np.ndarray]:
        """
        Prediction step using IMU data
        State transition: x(k) = f(x(k-1), u(k-1)) + w(k-1)
        """
        self.dt = dt

        # Extract IMU measurements
        gyro = imu_data['gyro']      # rad/s
        accel = imu_data['accel']    # m/s²

        # Remove bias
        gyro_corrected = gyro - self.state.gyro_bias
        accel_corrected = accel - self.state.accel_bias

        # Attitude integration (Euler integration)
        roll, pitch, yaw = self.state.attitude

        # Rotation matrix from body to world
        cos_r, sin_r = np.cos(roll), np.sin(roll)
        cos_p, sin_p = np.cos(pitch), np.sin(pitch)
        cos_y, sin_y = np.cos(yaw), np.sin(yaw)

        # Body to world rotation
        R_body2world = np.array([
            [cos_y*cos_p, cos_y*sin_p*sin_r - sin_y*cos_r, cos_y*sin_p*cos_r + sin_y*sin_r],
            [sin_y*cos_p, sin_y*sin_p*sin_r + cos_y*cos_r, sin_y*sin_p*cos_r - cos_y*sin_r],
            [-sin_p, cos_p*sin_r, cos_p*cos_r]
        ])

        # Gravity in world frame
        g_world = np.array([0, 0, 9.81])

        # Specific force in world frame
        f_world = R_body2world @ accel_corrected

        # Velocity and position update
        self.state.velocity = self.state.velocity + (f_world - g_world) * dt
        self.state.position = self.state.position + self.state.velocity * dt

        # Attitude update
        self.state.attitude = self.state.attitude + gyro_corrected * dt

        # Clamp attitude
        self.state.attitude = np.clip(self.state.attitude, -np.pi, np.pi)

        # Jacobian of state transition (F matrix)
        F = self._compute_jacobian(accel_corrected, R_body2world, dt)

        # Process noise covariance (Q)
        Q = self._compute_process_noise(dt)

        # Covariance prediction
        self.P = F @ self.P @ F.T + Q

        return self.state.position.copy(), self.P.copy()

    def _compute_jacobian(self, accel: np.ndarray, R: np.ndarray, dt: float) -> np.ndarray:
        """Compute Jacobian matrix for state transition"""
        F = np.eye(self.n_states)

        # Attitude to velocity coupling
        F[3:6, 6:9] = R @ self._skew(accel) * dt

        # Velocity to position
        F[0:3, 3:6] = np.eye(3) * dt

        return F

    def _skew(self, v: np.ndarray) -> np.ndarray:
        """Skew-symmetric matrix from vector"""
        return np.array([
            [0, -v[2], v[1]],
            [v[2], 0, -v[0]],
            [-v[1], v[0], 0]
        ])

    def _compute_process_noise(self, dt: float) -> np.ndarray:
        """Compute process noise covariance matrix"""
        Q = np.zeros((self.n_states, self.n_states))

        # Velocity process noise
        Q[3:6, 3:6] = np.eye(3) * self.Q_accel**2 * dt

        # Attitude process noise
        Q[6:9, 6:9] = np.eye(3) * self.Q_gyro**2 * dt

        # Bias process noise
        Q[9:12, 9:12] = np.eye(3) * self.Q_bias**2 * dt
        Q[12:15, 12:15] = np.eye(3) * self.Q_bias**2 * dt

        return Q

    def update_optical_flow(self, of_data: Dict, confidence: float = 0.7) -> float:
        """
        Update using optical flow measurements
        of_data: {'dx': pixel x velocity, 'dy': pixel y velocity, 'altitude': m}
        """
        if of_data['altitude'] < 0.1:
            return 0.0

        # Optical flow gives velocity in body frame (scaled by altitude)
        # Assuming down-facing optical flow sensor
        pixel_scale = of_data['altitude'] / 1000  # pixels per m/s (sensor dependent)

        # Measured velocity
        meas_vx = of_data['dx'] / pixel_scale
        meas_vy = of_data['dy'] / pixel_scale

        # Innovation
        innov_vx = meas_vx - self.state.velocity[0]
        innov_vy = meas_vy - self.state.velocity[1]

        # Innovation covariance
        R = np.eye(2) * (self.R_optical / confidence)**2

        # Measurement matrix (we observe vx, vy)
        H = np.zeros((2, self.n_states))
        H[0, 3] = 1  # vx
        H[1, 4] = 1  # vy

        # Kalman gain
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)

        # State update
        innovation = np.array([innov_vx, innov_vy])
        self.state.velocity = self.state.velocity + K[3:5, :] @ innovation
        self.state.position = self.state.position + K[0:3, :] @ innovation

        # Covariance update (Joseph form for numerical stability)
        I_KH = np.eye(self.n_states) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T

        return np.sqrt(innov_vx**2 + innov_vy**2)

    def update_visual_landmarks(self, landmarks: np.ndarray,
                               observed: np.ndarray,
                               confidence: float = 0.85) -> float:
        """
        Update using observed visual landmarks
        landmarks: (N, 3) world positions of known features
        observed: (N, 2) observed pixel coordinates
        """
        if len(landmarks) == 0:
            return 0.0

        # Camera intrinsic matrix (simplified)
        fx, fy = 554, 554  # focal length in pixels
        cx, cy = 320, 240  # principal point

        total_innovation = 0

        for i, (lm_world, obs) in enumerate(zip(landmarks, observed)):
            # Predict landmark position in image
            relative_pos = lm_world - self.state.position

            # Apply scale factor for monocular visual odometry
            relative_pos_scaled = relative_pos / self.state.scale

            # Project to camera frame (simplified pinhole)
            if relative_pos_scaled[2] > 0:  # In front of camera
                x_proj = relative_pos_scaled[0] / relative_pos_scaled[2]
                y_proj = relative_pos_scaled[1] / relative_pos_scaled[2]

                u_pred = fx * x_proj + cx
                v_pred = fy * y_proj + cy

                # Innovation
                innov_u = obs[0] - u_pred
                innov_v = obs[1] - v_pred
                innovation = np.array([innov_u, innov_v])

                # Measurement matrix
                H = np.zeros((2, self.n_states))
                # Simplified: only position affects projection
                H[0, 0] = -fx / relative_pos_scaled[2]
                H[1, 1] = -fy / relative_pos_scaled[2]

                # Measurement noise (adjusted by confidence)
                R = np.eye(2) * (self.R_visual / confidence)**2

                # Kalman update
                S = H @ self.P @ H.T + R
                K = self.P @ H.T @ np.linalg.inv(S)

                self.state.position = self.state.position + K[0:3, :] @ innovation

                total_innovation += np.linalg.norm(innovation)

                # Covariance update
                I_KH = np.eye(self.n_states) - K @ H
                self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T

        # Update scale estimate based on visual observations
        if len(landmarks) > 2:
            self._update_scale_estimate(landmarks, observed)

        return total_innovation / max(len(landmarks), 1)

    def _update_scale_estimate(self, landmarks: np.ndarray, observations: np.ndarray):
        """Update scale factor using visual observations"""
        # Triangulate scale from multiple observations
        # This is a simplified scale correction

        # Calculate average distance to landmarks
        distances = np.linalg.norm(landmarks - self.state.position, axis=1)
        avg_distance = np.mean(distances)

        # Scale correction based on observation consistency
        # If scale=1, observations should match predicted projection
        self.state.scale = np.clip(self.state.scale * 0.99, 0.5, 2.0)

    def update_gps(self, gps_data: Dict, confidence: float = 1.0) -> float:
        """
        Update using GPS measurements (when available)
        gps_data: {'lat': deg, 'lon': deg, 'alt': m, 'hdop': m}
        """
        # Simplified: GPS gives position directly
        meas_pos = np.array([gps_data['ecef_x'], gps_data['ecef_y'], gps_data['alt']])

        # Innovation
        innovation = meas_pos - self.state.position

        # Measurement matrix
        H = np.zeros((3, self.n_states))
        H[0, 0] = 1
        H[1, 1] = 1
        H[2, 2] = 1

        # Measurement noise based on HDOP
        base_noise = self.R_gps / confidence
        R = np.eye(3) * (base_noise * gps_data.get('hdop', 1.0))**2

        # Kalman gain
        S = H @ self.P @ H.T + R
        K = self.P @ H.T @ np.linalg.inv(S)

        # State update
        self.state.position = self.state.position + K[:, :] @ innovation

        # Covariance update
        I_KH = np.eye(self.n_states) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T

        return np.linalg.norm(innovation)

    def update_barometer(self, baro_altitude: float, confidence: float = 0.6) -> float:
        """
        Update using barometric altitude
        Note: Barometer gives pressure altitude, not true AGL
        """
        # Innovation (z-position)
        innovation = baro_altitude - self.state.position[2]

        # Measurement matrix
        H = np.zeros((1, self.n_states))
        H[0, 2] = 1

        # Measurement noise
        R = np.array([[(self.R_baro / confidence)**2]])

        # Kalman gain
        S = H @ self.P @ H.T + R
        K = (self.P @ H.T) / S[0, 0]

        # Update
        self.state.position[2] = self.state.position[2] + K[2, 0] * innovation

        # Covariance update
        I_KH = np.eye(self.n_states) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T

        return abs(innovation)

    def update_lidar_altitude(self, lidar_altitude: float, confidence: float = 0.95) -> float:
        """
        Update using LiDAR altitude (when close to ground)
        Most reliable at low altitudes (<100m)
        """
        # Innovation
        innovation = lidar_altitude - self.state.position[2]

        # Higher confidence than barometer
        R = np.array([[(self.R_lidar / confidence)**2]])

        H = np.zeros((1, self.n_states))
        H[0, 2] = 1

        S = H @ self.P @ H.T + R
        K = (self.P @ H.T) / S[0, 0]

        self.state.position[2] = self.state.position[2] + K[2, 0] * innovation

        I_KH = np.eye(self.n_states) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T

        return abs(innovation)

    def compute_confidence_weights(self, sensor_data: Dict) -> Dict[str, float]:
        """
        Compute dynamic confidence weights based on sensor health
        and environmental conditions
        """
        weights = self.confidence.copy()

        # Altitude-dependent visual confidence
        altitude = self.state.position[2]
        if altitude > 500:
            # High altitude - reduced visual confidence
            weights['visual'] *= 0.5
            weights['optical_flow'] *= 0.3
            weights['scale_estimate'] *= 0.4
        elif altitude > 300:
            weights['visual'] *= 0.7
            weights['optical_flow'] *= 0.6

        # Ground texture check (simulated from image variance)
        if 'texture_confidence' in sensor_data:
            texture = sensor_data['texture_confidence']
            weights['visual'] *= texture
            weights['optical_flow'] *= texture

        # GPS availability
        if sensor_data.get('gps_available', False):
            weights['gps'] = 1.0
        else:
            weights['gps'] = 0.0

        # LiDAR quality at low altitude
        if altitude < 100:
            weights['lidar'] = 0.98
        elif altitude < 200:
            weights['lidar'] = 0.8
        else:
            weights['lidar'] = 0.3 * weights['lidar']

        # IMU health
        if sensor_data.get('imu_health', 1.0) < 0.5:
            weights['imu_propagate'] *= 0.5

        return weights

    def run_vio_pipeline(self, imu_data: Dict, sensor_data: Dict,
                        dt: float = 0.001) -> Dict:
        """
        Complete VIO pipeline with confidence-based sensor fusion
        """
        # Step 1: IMU Prediction
        self.predict(imu_data, dt)

        # Step 2: Compute dynamic confidence weights
        weights = self.compute_confidence_weights(sensor_data)

        # Step 3: Sequential sensor updates
        innovation_norm = 0

        # LiDAR altitude update (highest priority at low altitude)
        if 'lidar_altitude' in sensor_data and sensor_data['lidar_altitude'] > 0:
            innovation_norm += self.update_lidar_altitude(
                sensor_data['lidar_altitude'],
                weights['lidar']
            )

        # Barometer update
        if 'barometer_altitude' in sensor_data:
            innovation_norm += self.update_barometer(
                sensor_data['barometer_altitude'],
                weights['barometer']
            )

        # Optical flow update
        if 'optical_flow' in sensor_data:
            innovation_norm += self.update_optical_flow(
                sensor_data['optical_flow'],
                weights['optical_flow']
            )

        # Visual landmarks update
        if 'landmarks' in sensor_data and 'observations' in sensor_data:
            innovation_norm += self.update_visual_landmarks(
                sensor_data['landmarks'],
                sensor_data['observations'],
                weights['visual']
            )

        # GPS update (when available)
        if sensor_data.get('gps_available', False):
            innovation_norm += self.update_gps(
                sensor_data['gps'],
                weights['gps']
            )

        # Store history
        self.position_history.append(self.state.position.copy())
        self.covariance_history.append(np.sqrt(np.diag(self.P[0:3, 0:3])))

        return {
            'position': self.state.position.copy(),
            'velocity': self.state.velocity.copy(),
            'attitude': self.state.attitude.copy(),
            'scale': self.state.scale,
            'covariance': self.P[0:3, 0:3].copy(),
            'confidence_weights': weights,
            'innovation_norm': innovation_norm
        }


class DriftAnalyzer:
    """Analyze and predict drift in GPS-denied scenarios"""

    def __init__(self, ekf: ExtendedKalmanFilter):
        self.ekf = ekf

    def analyze_covariance_drift(self, time_minutes: float, dt: float = 0.001) -> Dict:
        """
        Compute predicted drift over mission duration
        Returns covariance matrix evolution
        """
        n_steps = int(time_minutes * 60 / dt)

        position_cov = np.zeros((3, n_steps))
        drift_3sigma = np.zeros((3, n_steps))
        total_drift = np.zeros(n_steps)

        for i in range(n_steps):
            cov_diag = np.sqrt(np.diag(self.ekf.P[0:3, 0:3]))
            position_cov[:, i] = cov_diag

            # 3-sigma bound (99.7% confidence)
            drift_3sigma[:, i] = 3 * cov_diag
            total_drift[i] = np.linalg.norm(3 * cov_diag)

            # Simulate IMU prediction
            fake_imu = {
                'gyro': np.array([0.001, 0.001, 0.001]),
                'accel': np.array([0.1, 0.1, 9.81])
            }
            self.ekf.predict(fake_imu, dt)

        return {
            'time': np.linspace(0, time_minutes, n_steps),
            'position_cov_xyz': position_cov,
            'drift_3sigma': drift_3sigma,
            'total_drift': total_drift,
            'final_drift_m': total_drift[-1]
        }

    def simulate_6km_sortie(self, gps_denied: bool = True,
                           high_altitude: bool = True) -> Dict:
        """
        Simulate 6km sortie without GPS
        High altitude (>500m) reduces VIO accuracy
        """
        # Mission parameters
        distance = 6000  # meters
        avg_speed = 40  # m/s
        duration = distance / avg_speed  # seconds
        dt = 0.001

        # Initial state
        self.ekf = ExtendedKalmanFilter()
        self.ekf.state.position = np.array([0, 0, 1000])  # Start at 1000m
        self.ekf.P = np.eye(16) * 0.001

        # Storage
        positions = [self.ekf.state.position.copy()]
        drifts = []
        times = [0]

        n_steps = int(duration)
        sensor_confidence_history = []

        for step in range(n_steps):
            t = step * dt

            # Simulate IMU
            imu_data = {
                'gyro': np.array([0.0001, 0.0001, 0.0001]),  # Slow drift
                'accel': np.array([0.5, 0.5, 9.81 - 0.5])   # Slight forward
            }

            # Simulate sensor data with noise
            sensor_data = {
                'gps_available': not gps_denied,
                'imu_health': 0.95,
                'texture_confidence': 0.3 if high_altitude else 0.8,
            }

            if high_altitude and step % 1000 == 0:
                # Low confidence at altitude
                sensor_data['optical_flow'] = {'dx': 50 + np.random.randn() * 10,
                                               'dy': 50 + np.random.randn() * 10,
                                               'altitude': 800}
                sensor_data['lidar_altitude'] = 800 + np.random.randn() * 20
            else:
                sensor_data['optical_flow'] = {'dx': 100 + np.random.randn() * 5,
                                               'dy': 100 + np.random.randn() * 5,
                                               'altitude': 1000}
                sensor_data['lidar_altitude'] = 1000 + np.random.randn() * 5

            sensor_data['barometer_altitude'] = 1000 + np.random.randn() * 10

            # Run VIO
            result = self.ekf.run_vio_pipeline(imu_data, sensor_data, dt)

            # Record drift
            cov_drift = 3 * np.sqrt(np.sum(np.diag(result['covariance'])))
            drifts.append(cov_drift)

            if step % 1000 == 0:
                positions.append(result['position'].copy())
                times.append(t)
                sensor_confidence_history.append(result['confidence_weights'])

        return {
            'times': np.array(times),
            'positions': np.array(positions),
            'drifts': np.array(drifts),
            'final_drift_m': drifts[-1],
            'drift_rate_m_per_min': drifts[-1] / (duration / 60),
            'sensor_confidence': sensor_confidence_history,
            'mission_duration_s': duration,
            'distance_m': distance,
            'gps_denied': gps_denied,
            'high_altitude': high_altitude
        }


# =============================================================================
# EVASION & ATTACK ALGORITHMS
# =============================================================================

class EvasionManeuverController:
    """
    Anti-intercept maneuver controller
    Implements unpredictable flight patterns to defeat gun-line engagements
    """

    def __init__(self):
        self.phase = 'infiltration'
        self.wiggle_freq = 3.5  # Hz lateral
        self.wiggle_amp = 15    # meters lateral
        self.vertical_amp = 8   # meters vertical
        self.phase_offset = np.random.uniform(0, 2*np.pi)

    def wiggle_pattern(self, t: float) -> Tuple[float, float]:
        """
        Lissajous-based wiggle pattern for anti-intercept
        Creates unpredictable trajectory
        """
        fx = self.wiggle_freq
        fy = self.wiggle_freq * 1.2  # Slightly different frequency

        # Lateral displacement
        lateral = (self.wiggle_amp * np.sin(2*np.pi*fx*t + self.phase_offset) +
                   self.wiggle_amp*0.3 * np.sin(2*np.pi*2*fx*t + self.phase_offset*1.3))

        # Vertical displacement
        vertical = (self.vertical_amp * np.sin(2*np.pi*fy*t + self.phase_offset*0.7) +
                    self.vertical_amp*0.3 * np.sin(2*np.pi*1.7*fy*t))

        return lateral, vertical

    def compute_evasion_command(self, t: float, threat_detected: bool = False) -> Dict:
        """
        Compute evasion commands based on threat status
        """
        lateral, vertical = self.wiggle_pattern(t)

        command = {
            'lateral_offset': lateral,
            'vertical_offset': vertical,
            'roll_command': lateral * 0.05,  # roll into turn
            'pitch_command': vertical * 0.02,
            'throttle_factor': 1.0,  # Full throttle during evasion
            'wiggle_active': True
        }

        if threat_detected:
            # Increase aggressiveness
            command['roll_command'] *= 1.5
            command['throttle_factor'] = 1.0

        return command


class GhostDiveController:
    """
    Ghost Dive Attack Profile Controller
    Implements deceptive dive-and-sprint attack profile
    """

    def __init__(self):
        self.phase = 'infiltration'
        self.phase_start_altitude = 1000
        self.critical_altitude = 500  # Sprint decision point

    def get_phase_parameters(self, current_altitude: float,
                           target_distance: float) -> Dict:
        """
        Determine current phase and parameters based on mission state
        """
        if self.phase == 'infiltration':
            if target_distance < 4000:
                self.phase = 'deception'
                self.phase_start_altitude = current_altitude
            return {
                'phase': 'infiltration',
                'target_altitude': 1000,
                'target_speed': 40,
                'motor_tilt': 0,
                'wiggle_active': False,
                'deception_active': False
            }

        elif self.phase == 'deception':
            if current_altitude <= self.critical_altitude:
                self.phase = 'sprint'
            return {
                'phase': 'deception',
                'target_altitude': max(current_altitude - 2, self.critical_altitude),
                'target_speed': 35,
                'motor_tilt': 30,  # Nose down
                'wiggle_active': True,
                'deception_active': True,
                'deception_nature': 'Descending rapidly, may be damaged'
            }

        elif self.phase == 'sprint':
            return {
                'phase': 'sprint',
                'target_altitude': 400,  # Continue low
                'target_speed': 55,  # Maximum speed
                'motor_tilt': 75,  # Nearly horizontal dive
                'wiggle_active': True,
                'wiggle_amplitude': 1.5,  # Increased unpredictability
                'deception_active': False,
                'sprint_mode': True
            }

        else:  # post-strike
            return {
                'phase': 'withdrawal',
                'target_altitude': 200,
                'target_speed': 45,
                'motor_tilt': 0,
                'wiggle_active': True
            }

    def generate_attack_profile(self, time_vector: np.ndarray) -> Dict:
        """
        Generate full Ghost Dive attack profile over time
        """
        altitudes = []
        speeds = []
        phases = []
        motor_tilts = []
        wiggles = []

        current_alt = 1000
        current_speed = 40

        for t in time_vector:
            # Simulate approach
            if t < 10:  # Infiltration
                phase = 'infiltration'
                target_alt = 1000
                target_speed = 40
            elif t < 20:  # Deception phase
                phase = 'deception'
                target_alt = max(1000 - (t-10)*50, 500)
                target_speed = 35
            else:  # Sprint phase
                phase = 'sprint'
                target_alt = 400
                target_speed = 55

            # Smooth transitions
            current_alt += (target_alt - current_alt) * 0.1
            current_speed += (target_speed - current_speed) * 0.1

            altitudes.append(current_alt)
            speeds.append(current_speed)
            phases.append(phase)

            # Motor tilt based on phase
            if phase == 'infiltration':
                motor_tilts.append(0)
            elif phase == 'deception':
                motor_tilts.append(30)
            else:
                motor_tilts.append(75)

            # Wiggle pattern
            w = 15*np.sin(2*np.pi*3.5*t) if phase != 'infiltration' else 0
            wiggles.append(w)

        return {
            'time': time_vector,
            'altitude': np.array(altitudes),
            'speed': np.array(speeds),
            'phase': phases,
            'motor_tilt': np.array(motor_tilts),
            'wiggle': np.array(wiggles)
        }


# =============================================================================
# MAIN ANALYSIS AND VISUALIZATION
# =============================================================================

def run_covariance_analysis():
    """Run covariance drift analysis for 6km GPS-denied sortie"""
    print("=" * 60)
    print("COVARIANCE DRIFT ANALYSIS - 6km GPS-Denied Sortie")
    print("=" * 60)

    ekf = ExtendedKalmanFilter()
    analyzer = DriftAnalyzer(ekf)

    # Simulate sortie at high altitude (worst case for VIO)
    print("\n[Scenario] High Altitude (>500m), GPS-Denied:")
    results_high = analyzer.simulate_6km_sortie(
        gps_denied=True,
        high_altitude=True
    )

    print(f"  Mission Duration: {results_high['mission_duration_s']:.1f} seconds")
    print(f"  Distance: {results_high['distance_m']}m")
    print(f"  Final Drift (3σ): {results_high['final_drift_m']:.2f} meters")
    print(f"  Drift Rate: {results_high['drift_rate_m_per_min']:.2f} m/min")

    # Low altitude comparison
    print("\n[Scenario] Low Altitude (<300m), GPS-Denied:")
    results_low = analyzer.simulate_6km_sortie(
        gps_denied=True,
        high_altitude=False
    )
    print(f"  Drift Rate: {results_low['drift_rate_m_per_min']:.2f} m/min")
    print(f"  Improvement: {(1 - results_low['drift_rate_m_per_min']/results_high['drift_rate_m_per_min'])*100:.0f}%")

    # Ideal conditions
    print("\n[Scenario] All Sensors Available, Low Altitude:")
    results_ideal = analyzer.simulate_6km_sortie(
        gps_denied=False,
        high_altitude=False
    )
    print(f"  Drift Rate: {results_ideal['drift_rate_m_per_min']:.2f} m/min")

    return results_high, results_low, results_ideal


def plot_covariance_results(results_high, results_low, results_ideal):
    """Generate covariance drift visualization"""
    fig, axes = plt.subplots(2, 2, figsize=(14, 10))

    # Drift over time
    ax1 = axes[0, 0]
    t_high = results_high['times'][::100]  # Downsample for plotting
    drift_high = results_high['drifts'][::100]

    ax1.plot(t_high, drift_high, 'r-', label='High Alt (>500m)', linewidth=2)
    ax1.plot(t_high, results_low['drifts'][::100], 'g-', label='Low Alt (<300m)', linewidth=2)
    ax1.plot(t_high, results_ideal['drifts'][::100], 'b-', label='All Sensors', linewidth=2)

    ax1.set_xlabel('Time (seconds)')
    ax1.set_ylabel('Drift (meters, 3σ)')
    ax1.set_title('Position Drift Over Mission Duration')
    ax1.legend()
    ax1.grid(True, alpha=0.3)

    # Covariance ellipse evolution (X-Y plane)
    ax2 = axes[0, 1]
    positions = results_high['positions']
    if len(positions) > 1:
        ax2.plot(positions[:, 0], positions[:, 1], 'r-', label='Flight Path', linewidth=2)
        # Final covariance ellipse
        cov = results_high['covariances'][-1] if 'covariances' in results_high else np.eye(3)
        ax2.scatter(positions[-1, 0], positions[-1, 1], c='red', s=100, marker='x')

        # Draw error ellipse
        theta = np.linspace(0, 2*np.pi, 50)
        ellipse = np.array([np.cos(theta), np.sin(theta)]) * 3 * np.sqrt(np.diag(cov)[:2]).reshape(2, 1)
        ax2.plot(positions[-1, 0] + ellipse[0], positions[-1, 1] + ellipse[1], 'r--', label='3σ Bound')
    ax2.set_xlabel('X Position (m)')
    ax2.set_ylabel('Y Position (m)')
    ax2.set_title('Flight Path with Uncertainty')
    ax2.legend()
    ax2.grid(True, alpha=0.3)
    ax2.set_aspect('equal')

    # Drift by axis
    ax3 = axes[1, 0]
    if 'covariance_xyz' in results_high:
        ax3.plot(t_high, 3*results_high['covariance_xyz'][0, ::100], 'r-', label='X')
        ax3.plot(t_high, 3*results_high['covariance_xyz'][1, ::100], 'g-', label='Y')
        ax3.plot(t_high, 3*results_high['covariance_xyz'][2, ::100], 'b-', label='Z')
    ax3.set_xlabel('Time (seconds)')
    ax3.set_ylabel('Drift per Axis (meters)')
    ax3.set_title('Drift by Position Component')
    ax3.legend()
    ax3.grid(True, alpha=0.3)

    # Summary bar chart
    ax4 = axes[1, 1]
    scenarios = ['High Alt\nGPS-Denied', 'Low Alt\nGPS-Denied', 'All Sensors\nAvailable']
    drifts = [results_high['drift_rate_m_per_min'],
             results_low['drift_rate_m_per_min'],
             results_ideal['drift_rate_m_per_min']]
    colors = ['red', 'orange', 'green']
    bars = ax4.bar(scenarios, drifts, color=colors)
    ax4.set_ylabel('Drift Rate (m/min)')
    ax4.set_title('Drift Rate Comparison')
    ax4.axhline(y=1.0, color='blue', linestyle='--', label='Target <1 m/min')
    for bar, drift in zip(bars, drifts):
        ax4.text(bar.get_x() + bar.get_width()/2, bar.get_height() + 0.1,
                f'{drift:.2f}', ha='center', va='bottom')
    ax4.grid(True, alpha=0.3)

    plt.suptitle('Mother Ship UAV - VIO Covariance Drift Analysis', fontsize=14)
    plt.tight_layout()
    plt.savefig('deliverables/covariance_drift.png',
               dpi=150, bbox_inches='tight')
    plt.close()
    print("\nCovariance drift plot saved.")


def plot_ghost_dive_profile():
    """Generate Ghost Dive attack profile visualization"""
    dive = GhostDiveController()
    times = np.linspace(0, 30, 300)
    profile = dive.generate_attack_profile(times)

    fig, axes = plt.subplots(2, 2, figsize=(14, 10))

    # Altitude profile
    ax1 = axes[0, 0]
    ax1.plot(times, profile['altitude'], 'b-', linewidth=2)
    ax1.axhline(y=500, color='r', linestyle='--', label='Critical Altitude (500m)')
    ax1.fill_between(times, profile['altitude'], 1000, alpha=0.3)

    # Mark phases
    phase_colors = {'infiltration': 'green', 'deception': 'orange', 'sprint': 'red'}
    for i, phase in enumerate(profile['phase']):
        if i == 0 or profile['phase'][i] != profile['phase'][i-1]:
            ax1.axvline(x=times[i], color=phase_colors[phase], linestyle=':', alpha=0.5)

    ax1.set_xlabel('Time (seconds)')
    ax1.set_ylabel('Altitude (meters AGL)')
    ax1.set_title('Ghost Dive - Altitude Profile')
    ax1.legend()
    ax1.grid(True, alpha=0.3)

    # Speed profile
    ax2 = axes[0, 1]
    ax2.plot(times, profile['speed'], 'g-', linewidth=2)
    ax2.axhline(y=40, color='gray', linestyle='--', label='Transit Speed (40 m/s)')
    ax2.set_xlabel('Time (seconds)')
    ax2.set_ylabel('Speed (m/s)')
    ax2.set_title('Ghost Dive - Speed Profile')
    ax2.legend()
    ax2.grid(True, alpha=0.3)

    # Motor tilt
    ax3 = axes[1, 0]
    ax3.plot(times, profile['motor_tilt'], 'm-', linewidth=2)
    ax3.fill_between(times, 0, profile['motor_tilt'], alpha=0.3)
    ax3.set_xlabel('Time (seconds)')
    ax3.set_ylabel('Motor Tilt Angle (°)')
    ax3.set_title('Motor Tilt During Attack Profile')
    ax3.grid(True, alpha=0.3)

    # Wiggle pattern
    ax4 = axes[1, 1]
    ax4.plot(times, profile['wiggle'], 'c-', linewidth=2)
    ax4.fill_between(times, -profile['wiggle'], profile['wiggle'], alpha=0.3)
    ax4.set_xlabel('Time (seconds)')
    ax4.set_ylabel('Lateral Displacement (m)')
    ax4.set_title('Anti-Intercept Wiggle Pattern')
    ax4.grid(True, alpha=0.3)

    plt.suptitle('Mother Ship UAV - Ghost Dive Attack Profile', fontsize=14)
    plt.tight_layout()
    plt.savefig('/c/Users/harsh/Mother_Ship_Hybrid_UAV/Track3_Autonomy/deliverables/ghost_dive_profile.png',
               dpi=150, bbox_inches='tight')
    plt.close()
    print("Ghost Dive profile plot saved.")


def plot_evasion_pattern():
    """Generate evasion maneuver visualization"""
    evasion = EvasionManeuverController()

    times = np.linspace(0, 2, 500)  # 2 seconds of evasion
    lateral = []
    vertical = []

    for t in times:
        lat, vert = evasion.wiggle_pattern(t)
        lateral.append(lat)
        vertical.append(vert)

    fig, axes = plt.subplots(1, 3, figsize=(15, 5))

    # Lateral position
    ax1 = axes[0]
    ax1.plot(times, lateral, 'b-', linewidth=2)
    ax1.set_xlabel('Time (seconds)')
    ax1.set_ylabel('Lateral Position (m)')
    ax1.set_title('Lateral Wiggle Pattern')
    ax1.grid(True, alpha=0.3)

    # Vertical position
    ax2 = axes[1]
    ax2.plot(times, vertical, 'g-', linewidth=2)
    ax2.set_xlabel('Time (seconds)')
    ax2.set_ylabel('Vertical Position (m)')
    ax2.set_title('Vertical Oscillation')
    ax2.grid(True, alpha=0.3)

    # Trajectory (XY)
    ax3 = axes[2]
    ax3.plot(lateral, vertical, 'r-', linewidth=2)
    ax3.scatter([0], [0], c='green', s=100, marker='o', label='Start')
    ax3.scatter([lateral[-1]], [vertical[-1]], c='red', s=100, marker='x', label='Current')
    ax3.set_xlabel('Lateral (m)')
    ax3.set_ylabel('Vertical (m)')
    ax3.set_title('Evasion Trajectory (2D)')
    ax3.legend()
    ax3.grid(True, alpha=0.3)
    ax3.set_aspect('equal')

    plt.suptitle('Mother Ship UAV - Anti-Intercept Evasion Pattern', fontsize=14)
    plt.tight_layout()
    plt.savefig('/c/Users/harsh/Mother_Ship_Hybrid_UAV/Track3_Autonomy/deliverables/evasion_pattern.png',
               dpi=150, bbox_inches='tight')
    plt.close()
    print("Evasion pattern plot saved.")


def export_ekf_code():
    """Export EKF implementation as C++ header"""
    code = '''// Mother Ship UAV - EKF State Estimator
// Track 3: Flight Dynamics & Autonomy
// Generated: 2026-03-28

#ifndef EKF_STATE_ESTIMATOR_H
#define EKF_STATE_ESTIMATOR_H

#include <eigen3/Eigen/Dense>
#include <cmath>

#define NUM_STATES 16

class EKFStateEstimator {
private:
    // State vector [pos(3), vel(3), att(3), gyro_bias(3), accel_bias(3), scale(1)]
    Eigen::VectorXd x_;
    Eigen::MatrixXd P_;  // State covariance

    // Process noise
    double q_accel_, q_gyro_, q_bias_;

    // Measurement noise
    double r_imu_, r_optical_, r_visual_, r_gps_, r_baro_, r_lidar_;

    // Confidence weights
    double conf_gps_, conf_lidar_, conf_visual_, conf_optical_, conf_baro_;

public:
    EKFStateEstimator() {
        x_ = Eigen::VectorXd::Zero(NUM_STATES);
        P_ = Eigen::MatrixXd::Identity(NUM_STATES, NUM_STATES) * 0.01;

        q_accel_ = 0.1;
        q_gyro_ = 0.01;
        q_bias_ = 0.001;

        r_imu_ = 0.01;
        r_optical_ = 0.1;
        r_visual_ = 0.5;
        r_gps_ = 1.0;
        r_baro_ = 2.0;
        r_lidar_ = 0.3;

        conf_gps_ = 1.0;
        conf_lidar_ = 0.95;
        conf_visual_ = 0.85;
        conf_optical_ = 0.7;
        conf_baro_ = 0.6;
    }

    void predict(const Eigen::Vector3d& gyro,
                 const Eigen::Vector3d& accel,
                 double dt) {
        // Remove bias
        Eigen::Vector3d gyro_c = gyro - x_.segment<3>(9);
        Eigen::Vector3d accel_c = accel - x_.segment<3>(12);

        // Attitude integration
        x_.segment<3>(6) += gyro_c * dt;

        // Rotation matrix (body to world)
        double roll = x_(6), pitch = x_(7), yaw = x_(8);
        Eigen::Matrix3d R;
        R << cos(yaw)*cos(pitch), cos(yaw)*sin(pitch)*sin(roll) - sin(yaw)*cos(roll),
             cos(yaw)*sin(pitch)*cos(roll) + sin(yaw)*sin(roll),
             sin(yaw)*cos(pitch), sin(yaw)*sin(pitch)*sin(roll) + cos(yaw)*cos(roll),
             sin(yaw)*sin(pitch)*cos(roll) - cos(yaw)*sin(roll),
             -sin(pitch), cos(pitch)*sin(roll), cos(pitch)*cos(roll);

        // Gravity
        Eigen::Vector3d g(0, 0, 9.81);

        // Velocity and position update
        x_.segment<3>(3) += (R * accel_c - g) * dt;
        x_.segment<3>(0) += x_.segment<3>(3) * dt;

        // Jacobian (simplified)
        Eigen::MatrixXd F = Eigen::MatrixXd::Identity(NUM_STATES, NUM_STATES);
        F.block<3,3>(3, 6) = R * skew(accel_c) * dt;
        F.block<3,3>(0, 3) = Eigen::Matrix3d::Identity() * dt;

        // Process noise
        Eigen::MatrixXd Q = Eigen::MatrixXd::Zero(NUM_STATES, NUM_STATES);
        Q.block<3,3>(3, 3) = Eigen::Matrix3d::Identity() * q_accel_*q_accel_ * dt;
        Q.block<3,3>(6, 6) = Eigen::Matrix3d::Identity() * q_gyro_*q_gyro_ * dt;
        Q.block<3,3>(9, 9) = Eigen::Matrix3d::Identity() * q_bias_*q_bias_ * dt;
        Q.block<3,3>(12, 12) = Eigen::Matrix3d::Identity() * q_bias_*q_bias_ * dt;

        // Covariance prediction
        P_ = F * P_ * F.transpose() + Q;
    }

    void updateOpticalFlow(double of_dx, double of_dy, double altitude) {
        if (altitude < 0.1) return;

        double pixel_scale = altitude / 1000.0;
        double meas_vx = of_dx / pixel_scale;
        double meas_vy = of_dy / pixel_scale;

        Eigen::Vector2d z(meas_vx, meas_vy);
        Eigen::Vector2d z_pred(x_(3), x_(4));
        Eigen::Vector2d y = z - z_pred;  // Innovation

        Eigen::Matrix<double, 2, NUM_STATES> H;
        H.setZero();
        H(0, 3) = 1;
        H(1, 4) = 1;

        Eigen::Matrix2d R = Eigen::Matrix2d::Identity() *
                          pow(r_optical_ / conf_optical_, 2);

        // Kalman gain
        Eigen::MatrixXd S = H * P_ * H.transpose() + R;
        Eigen::Matrix<N dimensions, NUM_STATES> K = P_ * H.transpose() * S.inverse();

        // Update
        x_ += K * y;
        P_ = (Eigen::MatrixXd::Identity(NUM_STATES, NUM_STATES) - K * H) * P_;
    }

    void updateBarometer(double baro_alt, double confidence) {
        double y = baro_alt - x_(2);  // Innovation

        Eigen::Matrix<double, 1, NUM_STATES> H;
        H.setZero();
        H(0, 2) = 1;

        double R = pow(r_baro_ / confidence, 2);

        double S = (H * P_ * H.transpose())(0,0) + R;
        Eigen::VectorXd K = P_ * H.transpose() / S;

        x_(2) += K(2) * y;
        P_ = (Eigen::MatrixXd::Identity(NUM_STATES, NUM_STATES) - K * H) * P_;
    }

    void updateLiDAR(double lidar_alt, double confidence) {
        double y = lidar_alt - x_(2);

        Eigen::Matrix<double, 1, NUM_STATES> H;
        H.setZero();
        H(0, 2) = 1;

        double R = pow(r_lidar_ / confidence, 2);
        double S = (H * P_ * H.transpose())(0,0) + R;
        Eigen::VectorXd K = P_ * H.transpose() / S;

        x_(2) += K(2) * y;
        P_ = (Eigen::MatrixXd::Identity(NUM_STATES, NUM_STATES) - K * H) * P_;
    }

    void updateGPS(double gps_x, double gps_y, double gps_z, double hdop) {
        Eigen::Vector3d z(gps_x, gps_y, gps_z);
        Eigen::Vector3d z_pred = x_.head<3>();
        Eigen::Vector3d y = z - z_pred;

        Eigen::Matrix<double, 3, NUM_STATES> H;
        H.setZero();
        H.block<3,3>(0, 0) = Eigen::Matrix3d::Identity();

        Eigen::Matrix3d R = Eigen::Matrix3d::Identity() *
                          pow(r_gps_ * hdop / conf_gps_, 2);

        Eigen::MatrixXd S = H * P_ * H.transpose() + R;
        Eigen::MatrixXd K = P_ * H.transpose() * S.inverse();

        x_.head<3>() += K * y;
        P_ = (Eigen::MatrixXd::Identity(NUM_STATES, NUM_STATES) - K * H) * P_;
    }

    // Getters
    Eigen::Vector3d getPosition() const { return x_.head<3>(); }
    Eigen::Vector3d getVelocity() const { return x_.segment<3>(3); }
    Eigen::Vector3d getAttitude() const { return x_.segment<3>(6); }
    double getScale() const { return x_(15); }
    Eigen::MatrixXd getCovariance() const { return P_; }

private:
    Eigen::Matrix3d skew(const Eigen::Vector3d& v) {
        Eigen::Matrix3d S;
        S << 0, -v(2), v(1),
             v(2), 0, -v(0),
            -v(1), v(0), 0;
        return S;
    }
};

#endif // EKF_STATE_ESTIMATOR_H
'''

    with open('/c/Users/harsh/Mother_Ship_Hybrid_UAV/Track3_Autonomy/deliverables/ekf_state_estimator.h', 'w') as f:
        f.write(code)

    print("EKF C++ header exported.")


def main():
    """Main Track 3 analysis"""
    print("=" * 60)
    print("MOTHER SHIP UAV - FLIGHT DYNAMICS & AUTONOMY")
    print("=" * 60)

    # Run covariance analysis
    print("\n[1/4] Running Covariance Drift Analysis...")
    results_high, results_low, results_ideal = run_covariance_analysis()

    # Plot results
    print("\n[2/4] Generating Covariance Drift Plots...")
    plot_covariance_results(results_high, results_low, results_ideal)

    # Ghost Dive profile
    print("\n[3/4] Generating Ghost Dive Attack Profile...")
    plot_ghost_dive_profile()

    # Evasion patterns
    print("\n[4/4] Generating Evasion Pattern Visualization...")
    plot_evasion_pattern()

    # Export EKF code
    print("\n[Extra] Exporting EKF C++ Implementation...")
    export_ekf_code()

    # Export analysis results
    export_data = {
        'drift_analysis': {
            'high_altitude_gps_denied': {
                'drift_rate_m_per_min': results_high['drift_rate_m_per_min'],
                'final_drift_m': results_high['final_drift_m'],
                'scenario': 'Worst case - high altitude GPS-denied'
            },
            'low_altitude_gps_denied': {
                'drift_rate_m_per_min': results_low['drift_rate_m_per_min']
            },
            'all_sensors': {
                'drift_rate_m_per_min': results_ideal['drift_rate_m_per_min']
            }
        },
        'ekf_specification': {
            'state_dimension': 16,
            'states': ['pos_x', 'pos_y', 'pos_z', 'vel_x', 'vel_y', 'vel_z',
                      'roll', 'pitch', 'yaw', 'gyro_bias_x', 'gyro_bias_y', 'gyro_bias_z',
                      'accel_bias_x', 'accel_bias_y', 'accel_bias_z', 'scale'],
            'update_rates_hz': {
                'imu': 1000,
                'optical_flow': 400,
                'visual': 30,
                'barometer': 50,
                'lidar': 20,
                'gps': 10
            }
        },
        'evasion_specification': {
            'wiggle_frequency_hz': 3.5,
            'lateral_amplitude_m': 15,
            'vertical_amplitude_m': 8,
            'pattern_type': 'Lissajous with randomized harmonics'
        },
        'ghost_dive_profile': {
            'infiltration_altitude_m': 1000,
            'critical_altitude_m': 500,
            'sprint_speed_mps': 55,
            'transit_speed_mps': 40
        }
    }

    with open('/c/Users/harsh/Mother_Ship_Hybrid_UAV/Track3_Autonomy/analysis/vio_analysis.json', 'w') as f:
        json.dump(export_data, f, indent=2)

    print("\n" + "=" * 60)
    print("ANALYSIS COMPLETE")
    print("=" * 60)
    print("\nDeliverables:")
    print("  - covariance_drift.png")
    print("  - ghost_dive_profile.png")
    print("  - evasion_pattern.png")
    print("  - ekf_state_estimator.h")
    print("  - vio_analysis.json")


if __name__ == "__main__":
    main()
