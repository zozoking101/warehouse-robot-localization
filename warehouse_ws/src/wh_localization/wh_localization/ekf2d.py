import numpy as np

def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi

def yaw_of(q):
    # yaw angle from a geometry_msgs quaternion
    return float(np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

class EKF2D:
    # State [x, y, theta, gyro_bias]. Inputs: forward speed v (m/s) and gyro yaw rate (rad/s).
    def __init__(self, x0, P0, q_v, q_w, q_b, r_range, r_bearing, gate=9.21):
        self.x = np.array(x0, float)
        self.P = np.array(P0, float)
        self.q = np.array([q_v**2, q_w**2, q_b**2])   # variances: speed noise, gyro noise, bias random walk
        self.R = np.diag([r_range**2, r_bearing**2])
        self.gate = gate

    def predict(self, v, w_gyro, dt):
        x, y, th, b = self.x
        w = w_gyro - b
        self.x = np.array([x + v*np.cos(th)*dt, y + v*np.sin(th)*dt, wrap(th + w*dt), b])
        F = np.array([[1, 0, -v*np.sin(th)*dt, 0],
                      [0, 1,  v*np.cos(th)*dt, 0],
                      [0, 0, 1, -dt],
                      [0, 0, 0, 1]])
        G = np.array([[np.cos(th)*dt, 0, 0],
                      [np.sin(th)*dt, 0, 0],
                      [0, dt, 0],
                      [0, 0, np.sqrt(dt)]])
        self.P = F @ self.P @ F.T + G @ np.diag(self.q) @ G.T

    def update_landmark(self, z, lm):
        # z = [range, bearing] in the robot frame, lm = [lx, ly] known world position
        x, y, th, _ = self.x
        dx, dy = lm[0] - x, lm[1] - y
        q = dx*dx + dy*dy
        r = np.sqrt(q)
        zhat = np.array([r, wrap(np.arctan2(dy, dx) - th)])
        H = np.array([[-dx/r, -dy/r, 0, 0],
                      [ dy/q, -dx/q, -1, 0]])
        S = H @ self.P @ H.T + self.R
        nu = np.array([z[0] - zhat[0], wrap(z[1] - zhat[1])])
        d2 = float(nu @ np.linalg.solve(S, nu))          # normalised innovation squared (NIS)
        if d2 > self.gate:
            return False, d2
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ nu
        self.x[2] = wrap(self.x[2])
        I = np.eye(4)
        self.P = (I - K @ H) @ self.P @ (I - K @ H).T + K @ self.R @ K.T
        return True, d2

def associate(ekf, z, landmarks, max_dist=1.0):
    # index of the nearest known landmark to the observation, or None
    x, y, th, _ = ekf.x
    wx = x + z[0]*np.cos(th + z[1])
    wy = y + z[0]*np.sin(th + z[1])
    d = np.hypot(landmarks[:, 0] - wx, landmarks[:, 1] - wy)
    i = int(np.argmin(d))
    return i if d[i] < max_dist else None
