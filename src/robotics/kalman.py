class Kalman1D:
    """Scalar random walk Kalman filter."""

    def __init__(self, process_var=0.01, measure_var=1.0, estimate=0.0, error_var=1.0):
        self.q, self.r = float(process_var), float(measure_var)
        self.x, self.p = float(estimate), float(error_var)

    def update(self, measurement: float) -> float:
        self.p += self.q
        gain = self.p / (self.p + self.r)
        self.x += gain * (measurement - self.x)
        self.p *= (1.0 - gain)
        return self.x


def _mat_mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(len(b))) for j in range(len(b[0]))] for i in range(len(a))]


def _transpose(a):
    return [list(row) for row in zip(*a)]


class Kalman2D:
    """Constant velocity filter for position in two axes. State is x, y, vx, vy."""

    def __init__(self, process_var=0.1, measure_var=1.0):
        self.q, self.r = float(process_var), float(measure_var)
        self.state = [0.0, 0.0, 0.0, 0.0]
        self.cov = [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]

    def predict(self, dt: float):
        f = [[1, 0, dt, 0], [0, 1, 0, dt], [0, 0, 1, 0], [0, 0, 0, 1]]
        self.state = [sum(f[i][k] * self.state[k] for k in range(4)) for i in range(4)]
        cov = _mat_mul(_mat_mul(f, self.cov), _transpose(f))
        for i in range(4):
            cov[i][i] += self.q
        self.cov = cov
        return tuple(self.state)

    def update(self, mx: float, my: float):
        # Measurement matrix picks x and y. Innovation covariance is 2 by 2.
        s00 = self.cov[0][0] + self.r
        s01 = self.cov[0][1]
        s10 = self.cov[1][0]
        s11 = self.cov[1][1] + self.r
        det = s00 * s11 - s01 * s10
        if abs(det) < 1e-12:
            raise ValueError("singular innovation covariance")
        inv = [[s11 / det, -s01 / det], [-s10 / det, s00 / det]]
        # Gain K = P H^T S^-1, shape 4 by 2.
        gain = [[self.cov[i][0] * inv[0][j] + self.cov[i][1] * inv[1][j] for j in range(2)] for i in range(4)]
        innov = [mx - self.state[0], my - self.state[1]]
        for i in range(4):
            self.state[i] += gain[i][0] * innov[0] + gain[i][1] * innov[1]
        # Covariance P = (I - K H) P
        kh = [[gain[i][0] if j == 0 else gain[i][1] if j == 1 else 0.0 for j in range(4)] for i in range(4)]
        ident = [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]
        self.cov = _mat_mul([[ident[i][j] - kh[i][j] for j in range(4)] for i in range(4)], self.cov)
        return tuple(self.state)

    def step(self, mx: float, my: float, dt: float):
        self.predict(dt)
        return self.update(mx, my)
