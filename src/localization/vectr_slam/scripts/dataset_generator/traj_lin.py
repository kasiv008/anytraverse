import numpy as np
import cvxpy as cp

class TrajectoryLin:
    def __init__(self, traj_x, traj_y, traj_z):
        self.traj_x = traj_x
        self.traj_y = traj_y
        self.traj_z = traj_z

    def input(self, t):
        return np.array([self.traj_x.input(t), self.traj_y.input(t), self.traj_z.input(t)])

    def state(self, t):
        return np.array([self.traj_x.state(t), self.traj_y.state(t), self.traj_z.state(t)]).T

    @classmethod
    def min_jerk(cls, p, v0, a0, vN, aN, dt, v_max, a_max, j_max, verbose=False):
        p = p.T
        return cls(*list(Trajectory1D.min_jerk(p[d], v0[d], a0[d], vN[d], aN[d], dt, v_max, a_max, j_max, verbose=verbose) for d in range(3)))

class Trajectory1D:
    def __init__(self, p0, v0, a0, j, dts):
        self.p0 = p0
        self.v0 = v0
        self.a0 = a0
        self.j = j
        self.dts = dts
        self.N = len(j)

        self.states = np.zeros((self.N + 1, 3))
        self.states[0] = np.array([p0, v0, a0])

        for i in range(1, self.N + 1):
            p_prev, v_prev, a_prev = self.states[i - 1]
            j = self.j[i - 1]

            a = a_prev + j*dts
            v = v_prev + a_prev*dts + (1/2)*j*dts**2
            p = p_prev + v_prev*dts + (1/2)*a_prev*dts**2 + (1/6)*j*dts**3

            self.states[i] = np.array([p, v, a])

    def input(self, t):
        i = int(np.floor(t / self.dts))

        j = 0
        if i < self.N:
            j = self.j[i]

        return j

    def state(self, t):
        start_i = int(np.floor(t / self.dts))
        start_t = start_i * self.dts
        dt = t - start_t

        p_init, v_init, a_init = self.states[start_i]

        j = 0
        if start_i < self.N:
            j = self.j[start_i]

        a = a_init + j*dt
        v = v_init + a_init*dt + (1/2)*j*dt**2
        p = p_init + v_init*dt + (1/2)*a_init*dt**2 + (1/6)*j*dt**3

        return p, v, a

    @classmethod
    def min_jerk(cls, p, v0, a0, vN, aN, dt, v_max, a_max, j_max, verbose=False):
        N = p.shape[0] - 1

        def j_coeffs(i):
            c = np.zeros(N + 1)
            c[i] = 1
            return c

        def a_coeffs(i):
            c = np.zeros(N+1)
            c += np.sum(list( (j_coeffs(j)*dt) for j in range(i)), axis=0)
            c[-1] += a0
            return c

        def v_coeffs(i):
            c = np.zeros(N+1)
            c += np.sum(list( (a_coeffs(j)*dt + (1/2)*j_coeffs(j)*dt**2) for j in range(i)), axis=0)
            c[-1] += v0
            return c

        def p_coeffs(i):
            c = np.zeros(N+1)
            c += np.sum(list( (v_coeffs(j)*dt + (1/2)*a_coeffs(j)*dt**2 + (1/6)*j_coeffs(j)*dt**3) for j in range(i)), axis=0)
            c[-1] += p[0]
            return c

        # minimize ||Aj - b||^2 subject to Cj = d, with variable j
        j = cp.Variable(N)

        weight = 1
        A = np.row_stack(list(np.array(list(p_coeffs(i) for i in range(N+1)))))
        set_positions = list(not np.isnan(pos) for pos in p)
        set_positions[0] = False
        set_positions[-1] = False
        b = weight * (p[set_positions] - A[set_positions,-1])
        A = weight * A[set_positions, :-1]

        # add jerk control cost
        A = np.row_stack((A, np.identity(N)))
        b = np.concatenate((b, np.zeros(N)))

        objective = cp.Minimize(cp.sum_squares(A @ j - b))

        C = np.row_stack([p_coeffs(N), v_coeffs(N), a_coeffs(N)])
        boundary_conds = np.array((p[N], vN, aN))
        set_boundary_conds = list(not np.isnan(boundary_cond) for boundary_cond in boundary_conds)
        d = (boundary_conds[set_boundary_conds] - C[set_boundary_conds,-1])
        C1 = C[set_boundary_conds, :-1]
        C2 = C[1:, :-1]
        constraints = [C1 @ j == d, C2 @ j <= np.array([v_max, a_max]), -C2 @ j <= np.array([v_max, a_max]), j <= j_max, -j <= j_max]

        prob = cp.Problem(objective, constraints)
        prob.solve(verbose=verbose)
        return cls(p[0], v0, a0, j.value, dt)
