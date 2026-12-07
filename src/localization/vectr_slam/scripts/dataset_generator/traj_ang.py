import numpy as np

def Omega(omega):
    return np.array([[0, -omega[0], -omega[1], -omega[2]],
                     [omega[0], 0, omega[2], -omega[1]],
                     [omega[1], -omega[2], 0, omega[0]],
                     [omega[2], omega[1], -omega[0], 0]])

class TrajectoryAng:
    def __init__(self, q0, omega0, alpha, dts):
        self.q0 = q0
        self.omega0 = omega0
        self.alpha = alpha
        self.dts = dts
        self.N = len(alpha)

        self.states = [None] * (self.N + 1)
        self.states[0] = (q0, omega0)

        for i in range(1, self.N + 1):
            q_prev, omega_prev = self.states[i - 1]
            alpha = self.alpha[i - 1]

            omega = omega_prev + alpha*dts
            omega_avg = 0.5 * (omega_prev + omega)
            transition_mat = np.identity(4)
            if np.linalg.norm(omega_avg) > 0:
                transition_mat = np.cos(np.linalg.norm(omega_avg) * dts / 2) * np.identity(4) + 1/np.linalg.norm(omega_avg) * np.sin(np.linalg.norm(omega_avg) * dts / 2) * Omega(omega_avg)
            q = transition_mat @ q_prev
            q /= np.linalg.norm(q)

            self.states[i] = (q, omega)

    def input(self, t):
        i = int(np.floor(t / self.dts))

        alpha = 0
        if i < self.N:
            alpha = self.alpha[i]

        return alpha

    def state(self, t):
        start_i = int(np.floor(t / self.dts))
        start_t = start_i * self.dts
        dt = t - start_t

        q_init, omega_init = self.states[start_i]

        alpha = 0
        if start_i < self.N:
            alpha = self.alpha[start_i]

        omega = omega_init + alpha*dt
        omega_avg = 0.5 * (omega_init + omega)
        transition_mat = np.identity(4)
        if np.linalg.norm(omega_avg) > 0:
            transition_mat = np.cos(np.linalg.norm(omega_avg) * dt / 2) * np.identity(4) + 1/np.linalg.norm(omega_avg) * np.sin(np.linalg.norm(omega_avg) * dt / 2) * Omega(omega_avg)
        q = transition_mat @ q_init
        q /= np.linalg.norm(q)

        return q, omega

    @classmethod
    def from_ang_vel(cls, q0, omega, dt):
        omega = np.array(omega)
        alpha = (omega[1:] - omega[:-1]) / dt
        return cls(q0, omega[0], alpha, dt)


def q_mult(p, q):
    return np.array([p[0]*q[0] - p[1]*q[1] - p[2]*q[2] - p[3]*q[3],
                     p[0]*q[1] + p[1]*q[0] + p[2]*q[3] - p[3]*q[2],
                     p[0]*q[2] - p[1]*q[3] + p[2]*q[0] + p[3]*q[1],
                     p[0]*q[3] + p[1]*q[2] - p[2]*q[1] + p[3]*q[0]])

def q_to_R(q):
    return np.array([[q[0]**2 + q[1]**2 - q[2]**2 - q[3]**2, 2*(q[1]*q[2] - q[0]*q[3]), 2*(q[1]*q[3] + q[0]*q[2])],
                     [2*(q[1]*q[2] + q[0]*q[3]), q[0]**2 - q[1]**2 + q[2]**2 - q[3]**2, 2*(q[2]*q[3] - q[0]*q[1])],
                     [2*(q[1]*q[3] - q[0]*q[2]), 2*(q[2]*q[3] + q[0]*q[1]), q[0]**2 - q[1]**2 - q[2]**2 + q[3]**2]])
