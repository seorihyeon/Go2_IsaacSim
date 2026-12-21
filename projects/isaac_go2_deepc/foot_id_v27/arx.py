"""Periodic MIMO ARX around a flat trot. No simulator required for saved-model inference."""

from dataclasses import dataclass
import numpy as np


@dataclass
class Model:
    mean: np.ndarray
    scale: np.ndarray
    input_scale: np.ndarray
    coef: np.ndarray
    order: int
    alpha: float
    inputs: bool

    @property
    def period(self):
        return len(self.mean)

    def save(self, path):
        np.savez(path, **vars(self))

    @classmethod
    def load(cls, path):
        with np.load(path, allow_pickle=False) as z:
            return cls(
                z["mean"],
                z["scale"],
                z["input_scale"],
                z["coef"],
                int(z["order"]),
                float(z["alpha"]),
                bool(z["inputs"]),
            )

    def predict(self, phase, y_history, u_history, u_plan):
        """Predict k+1 ... k+H. Histories end at y[k] and u[k-1], oldest first.
        phase is the 0-based gait bin at k. All offset inputs and foot positions in mm.
        """
        p = self.order
        y = np.asarray(y_history, dtype=float)
        past = np.asarray(u_history, dtype=float)
        plan = np.asarray(u_plan, dtype=float)
        if not isinstance(phase, (int, np.integer)) or not 0 <= phase < self.period:
            raise ValueError("Invalid phase")
        if (
            y.shape != (p, len(self.scale))
            or past.shape != (p - 1, len(self.input_scale))
            or plan.ndim != 2
            or plan.shape[1] != len(self.input_scale)
            or len(plan) == 0
        ):
            raise ValueError("Wrong input/output history or plan dimensions")
        if not all(np.isfinite(a).all() for a in [y, past, plan]):
            raise ValueError("Non-finite model input")
        history = (y - self.mean[(phase + np.arange(1 - p, 1)) % self.period]) / self.scale
        commands = np.concatenate([past, plan]) / self.input_scale
        result = []
        for i in range(len(plan)):
            phi = history[::-1].ravel()
            if self.inputs:
                phi = np.r_[phi, commands[i : i + p][::-1].ravel()]
            nxt = phi @ self.coef[(phase + i) % len(self.coef)]
            result.append(self.mean[(phase + i + 1) % self.period] + self.scale * nxt)
            history = np.vstack([history[1:], nxt])
        return np.asarray(result)

    def cycle_radius(self):
        """Spectral radius of the zero-input state transition over one full period."""
        n = len(self.scale)
        m = n * self.order
        a = np.eye(m)
        for ph in range(self.period):
            a = np.vstack((self.coef[ph % len(self.coef), :m].T @ a, a[:-n]))
        return float(max(abs(np.linalg.eigvals(a))))


def fit(us, ys, period, order, alpha, inputs=True, periodic=True):
    # Each episode starts on phase zero. No transition crosses an episode boundary.
    count, n, nu = us.shape
    ny = ys.shape[-1]
    assert ys.shape[:2] == (count, n + 1) and n % period == 0 and order >= 1
    mean = ys[:, :n].reshape(-1, period, ny).mean(axis=0)
    z = ys - mean[np.arange(n + 1) % period]
    scale = z[:, :n].std(axis=(0, 1))
    input_scale = us.std(axis=(0, 1))
    if np.any(scale < 1e-10) or np.any(input_scale < 1e-10):
        raise ValueError("Unexcited channel")
    z /= scale
    u = us / input_scale
    k = np.arange(order - 1, n)
    cols = [z[:, k - i] for i in range(order)]
    if inputs:
        cols.extend([u[:, k - i] for i in range(order)])
    x = np.concatenate(cols, axis=-1)
    y = z[:, k + 1]
    bins = period if periodic else 1
    coef = []
    for phase in range(bins):
        a = x[:, k % bins == phase].reshape(-1, x.shape[-1])
        b = y[:, k % bins == phase].reshape(-1, ny)
        coef.append(np.linalg.solve(a.T @ a + alpha * len(a) * np.eye(a.shape[1]), a.T @ b))
    return Model(mean, scale, input_scale, np.stack(coef), order, alpha, inputs)


def forecasts(model, u, y, origins, horizon):
    """Batch predictions at overlapping evaluation origins, with no future output access."""
    n = model.order
    start = origins[:, None] - np.arange(n)
    hist = (y[start] - model.mean[start % model.period]) / model.scale
    commands = u / model.input_scale
    preds = []
    for step in range(horizon):
        k = origins + step
        x = hist.reshape(len(k), -1)
        if model.inputs:
            phi = commands[k[:, None] - np.arange(n)].reshape(len(k), -1)
            x = np.column_stack((x, phi))
        nxt = np.einsum("ij,ijk->ik", x, model.coef[k % len(model.coef)])
        hist = np.concatenate([nxt[:, None, :], hist[:, :-1]], axis=1)
        preds.append(model.mean[(k + 1) % model.period] + nxt * model.scale)
    return np.stack(preds, axis=1)
