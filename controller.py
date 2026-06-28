
# Controller: Linear Quadratic Regulator (LQR)

import numpy as np
from scipy.linalg import solve_continuous_are


class Controller:
    def __init__(self):
        # Physical parameters 
        M    = 1.0      # cart mass  (kg)
        m    = 0.1      # pole mass  (kg)
        L    = 0.6      # pole length (m)
        g    = 9.81     # gravity (m/s^2)
        gear = 100.0    # force = ctrl * gear (Newtons)

        # Effective rotational inertia from hinge
        I   = (4.0 / 3.0) * m * L**2
        den = I * (M + m) - (m * L)**2

        # Linearised state-space  
        A = np.array([
            [0, 1,                          0, 0],
            [0, 0,   -(m**2 * g * L**2) / den, 0],
            [0, 0,                          0, 1],
            [0, 0,   (M+m)*m*g*L        / den, 0],
        ])

        B = np.array([[0],
                      [I / den],
                      [0],
                      [-m * L / den]])

        # LQR cost matrices
        # High Q on pole_angle (500) and cart_pos (50) to maximise survival
        # R small in Newton units (300 N available), but not too small
        Q = np.diag([50.0, 10.0, 500.0, 50.0])
        R = np.array([[0.001]])

        # Riccati equation
        P        = solve_continuous_are(A, B, Q, R)
        K_newton = np.linalg.inv(R) @ B.T @ P

        # Convert to ctrl = force / gear
        self.K = K_newton / gear
        print(f"[LQR] K = {self.K.flatten().round(3)}")

    def act(self, obs) -> float:
        x = np.array(obs, dtype=float)
        u = float((-self.K @ x).flatten()[0])
        return float(np.clip(u, -3.0, 3.0))
