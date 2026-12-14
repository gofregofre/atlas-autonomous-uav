"""EKF de localització 2D amb landmarks coneguts.

Model de moviment d'odometria (rot1, trans, rot2) i model de mesura
range-bearing. Estat mu = [x, y, theta]^T (vector columna 3x1).
"""
import numpy as np


def angle_wrap(angle):
    """Manté l'angle dins de [-pi, pi)."""
    return (angle + np.pi) % (2.0 * np.pi) - np.pi


def motion_model(mu, trans, rot1, rot2):
    """g(u, mu): nova pose després d'aplicar (rot1, trans, rot2)."""
    x, y, theta = mu[0, 0], mu[1, 0], mu[2, 0]
    return np.array([[x + trans * np.cos(theta + rot1)],
                     [y + trans * np.sin(theta + rot1)],
                     [angle_wrap(theta + rot1 + rot2)]])


def measurement_model(mu, landmark):
    """h(mu): distància i angle relatiu esperats cap a un landmark."""
    dx = landmark[0] - mu[0, 0]
    dy = landmark[1] - mu[1, 0]
    return np.array([[np.hypot(dx, dy)],
                     [angle_wrap(np.arctan2(dy, dx) - mu[2, 0])]])


def motion_jacobians(mu, trans, rot1, rot2, alphas):
    """G = dg/dmu, V = dg/du (u = [rot1, trans, rot2]) i M = soroll de control.

    Tot s'avalua a la theta ESTIMADA mu[2, 0], mai a la theta real.
    """
    a1, a2, a3, a4 = alphas
    s = np.sin(mu[2, 0] + rot1)
    c = np.cos(mu[2, 0] + rot1)

    G = np.array([[1.0, 0.0, -trans * s],
                  [0.0, 1.0, trans * c],
                  [0.0, 0.0, 1.0]])

    V = np.array([[-trans * s, c, 0.0],
                  [trans * c, s, 0.0],
                  [1.0, 0.0, 1.0]])

    M = np.diag([a1 * rot1**2 + a2 * trans**2,
                 a3 * trans**2 + a4 * (rot1**2 + rot2**2),
                 a1 * rot2**2 + a2 * trans**2])

    return G, V, M


def measurement_jacobian(mu, landmark):
    """H = dh/dmu avaluat a la pose estimada."""
    dx = landmark[0] - mu[0, 0]
    dy = landmark[1] - mu[1, 0]
    q = dx**2 + dy**2
    sq = np.sqrt(q)
    return np.array([[-dx / sq, -dy / sq, 0.0],
                     [dy / q, -dx / q, -1.0]])


class EKF:
    """Filtre de Kalman estès per localitzar el robot amb landmarks coneguts."""

    def __init__(self, mu0, sigma0, alphas, Q, R=None):
        self.mu = np.asarray(mu0, dtype=float).reshape(3, 1)
        self.sigma = np.asarray(sigma0, dtype=float).copy()
        self.alphas = alphas
        self.Q = np.asarray(Q, dtype=float)
        self.R = np.zeros((3, 3)) if R is None else np.asarray(R, dtype=float)

    def predict(self, trans, rot1, rot2):
        # Els jacobians s'han de calcular amb mu_{t-1}, ABANS d'actualitzar mu.
        G, V, M = motion_jacobians(self.mu, trans, rot1, rot2, self.alphas)
        self.mu = motion_model(self.mu, trans, rot1, rot2)
        self.sigma = G @ self.sigma @ G.T + V @ M @ V.T + self.R
        return self.mu, self.sigma

    def correct(self, measurements, landmarks):
        I = np.identity(3)
        for z, landmark in zip(measurements, landmarks):
            if np.hypot(landmark[0] - self.mu[0, 0], landmark[1] - self.mu[1, 0]) < 1e-6:
                continue
            H = measurement_jacobian(self.mu, landmark)
            S = H @ self.sigma @ H.T + self.Q
            K = self.sigma @ H.T @ np.linalg.inv(S)

            innovacio = np.asarray(z, dtype=float).reshape(2, 1) - measurement_model(self.mu, landmark)
            innovacio[1, 0] = angle_wrap(innovacio[1, 0])

            self.mu = self.mu + K @ innovacio
            self.mu[2, 0] = angle_wrap(self.mu[2, 0])
            self.sigma = (I - K @ H) @ self.sigma
            self.sigma = 0.5 * (self.sigma + self.sigma.T)
        return self.mu, self.sigma


def covariance_ellipse(mu, sigma, factor_escala=2.448, num_punts=100):
    """Punts (2xN) de l'el·lipse d'incertesa XY (2.448 ~ 95%)."""
    val_propis, vec_propis = np.linalg.eigh(sigma[0:2, 0:2])
    val_propis = np.clip(val_propis, 0.0, None)
    t = np.linspace(0.0, 2.0 * np.pi, num_punts)
    cercle = factor_escala * np.vstack([np.cos(t), np.sin(t)])
    return vec_propis @ np.diag(np.sqrt(val_propis)) @ cercle + mu[0:2, :]
