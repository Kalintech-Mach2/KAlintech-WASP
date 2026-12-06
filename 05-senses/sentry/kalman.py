"""Constant-velocity Kalman filter in 2D.

State: [x, y, vx, vy]  (metres, metres/second)
Measurement: [x, y] with a full 2x2 covariance R (converted from range/bearing noise).
"""
import numpy as np

H = np.array([[1.0, 0.0, 0.0, 0.0],
              [0.0, 1.0, 0.0, 0.0]])
I4 = np.eye(4)


class CVKalman:
    def __init__(self, x, y, R, q=0.8, v_sigma=2.0):
        """q: process noise (white acceleration spectral density, m^2/s^3).
        v_sigma: initial velocity uncertainty (m/s) because one detection says nothing about speed."""
        self.x = np.array([x, y, 0.0, 0.0], dtype=float)
        self.P = np.zeros((4, 4))
        self.P[:2, :2] = R
        self.P[2, 2] = self.P[3, 3] = v_sigma ** 2
        self.q = q

    @staticmethod
    def F(dt):
        F = np.eye(4)
        F[0, 2] = F[1, 3] = dt
        return F

    def Q(self, dt):
        q = self.q
        a, b, c = dt ** 3 / 3.0, dt ** 2 / 2.0, dt
        return q * np.array([[a, 0, b, 0],
                             [0, a, 0, b],
                             [b, 0, c, 0],
                             [0, b, 0, c]])

    def predict(self, dt):
        F = self.F(dt)
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + self.Q(dt)

    def predicted_state(self, dt):
        """Look ahead without changing the filter."""
        return self.F(dt) @ self.x

    def innovation(self, z, R):
        y = np.asarray(z, float) - H @ self.x
        S = H @ self.P @ H.T + R
        return y, S

    def mahalanobis2(self, z, R):
        y, S = self.innovation(z, R)
        return float(y @ np.linalg.solve(S, y))

    def update(self, z, R):
        y, S = self.innovation(z, R)
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        A = I4 - K @ H
        self.P = A @ self.P @ A.T + K @ R @ K.T   # Joseph form: stays symmetric/positive
        return y, S

    def position_ellipse(self, nsigma=2.0):
        """(semi-major, semi-minor, angle_rad) of the position uncertainty ellipse."""
        vals, vecs = np.linalg.eigh(self.P[:2, :2])
        vals = np.clip(vals, 1e-12, None)
        major = vecs[:, 1]
        return (nsigma * float(np.sqrt(vals[1])), nsigma * float(np.sqrt(vals[0])),
                float(np.arctan2(major[1], major[0])))
