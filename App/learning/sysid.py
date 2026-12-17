"""MotionPIO AutoFF. The four lower-amplitude runs stay unseen during fitting."""
from __future__ import annotations

from time import perf_counter_ns
import warnings

import numpy as np
from scipy.optimize import least_squares, nnls

from .logs import stats, trace


def samples(data, meta, side, window=31):
    index = meta["index"]
    if type(index) is not int or not 0 <= index < 8 or meta["mode"] != 1 + index % 4 // 2:
        raise ValueError("AutoFF の種別・試行順が不正です")
    sign = 1 - 2 * (index % 2)
    scale = meta["params"]["mm" + side[0].upper()]
    v, a, _, u = trace(data, side, scale, window)
    # A central difference window straddling a step sees both off/on samples.
    active = sign * u > .005
    if np.max(abs(u)) > .2 or np.min(sign * u) < 0 or active.sum() < 50:
        raise ValueError(f"{side} の出力方向・励振量を確認してください")
    start, end = np.flatnonzero(active)[[0, -1]]
    if meta["mode"] == 2 and np.ptp(u[active]) > .002:
        raise ValueError("Step の出力が一定でありません")
    if meta["mode"] == 1 and (np.min(sign * np.diff(u[active])) < -.0011
                              or np.ptp(u[active]) < .005):
        raise ValueError("Ramp の出力が単調増加していません")
    active[:start + window//2] = False
    active[end - window//2:] = False
    mask = active & (abs(v) > 10)
    if mask.sum() < 50 or np.mean(sign * v[mask] > 0) < .98:
        raise ValueError(f"{side} のエンコーダ極性・回転量を確認してください")
    return np.column_stack((np.sign(v), v, a))[mask], u[mask]


def _physical(X, y):
    scale = np.linalg.norm(X, axis=0)
    if np.any(scale == 0):
        raise ValueError("加速・定速の励振が不足しています")
    Z = X / scale
    condition = np.linalg.cond(Z)
    if condition > 100:
        raise ValueError("励振不足で摩擦・速度・加速度を分離できません")
    baseline, _ = nnls(Z, y)
    residual = Z @ baseline - y
    mad = max(.001, 1.4826 * np.median(abs(residual - np.median(residual))))
    fit = least_squares(lambda b: Z @ b - y, baseline, bounds=(0, np.inf),
                        loss="soft_l1", f_scale=mad)
    if not fit.success:
        raise ValueError("ロバスト回帰が収束しません")
    coef = fit.x / scale
    if not np.isfinite(coef).all() or min(coef[1:]) <= 1e-9:
        raise ValueError("kV または kA を正値で同定できません")
    report = dict(condition=float(condition), tau_s=float(coef[2]/coef[1]),
                  nnls=(baseline / scale).tolist(),
                  outlier_fraction=float(np.mean(abs(residual - np.median(residual)) > 4*mad)),
                  train=stats(X @ coef - y))
    return coef, report


def _regressor(name):
    from sklearn.neural_network import MLPRegressor
    from sklearn.ensemble import ExtraTreesRegressor, GradientBoostingRegressor
    from sklearn.gaussian_process import GaussianProcessRegressor
    from sklearn.gaussian_process.kernels import RBF
    from sklearn.pipeline import make_pipeline
    from sklearn.preprocessing import StandardScaler

    reg = {
        "gp": GaussianProcessRegressor(RBF(1.), alpha=.1, optimizer=None, normalize_y=True),
        "trees": ExtraTreesRegressor(n_estimators=24, min_samples_leaf=6, random_state=42),
        "boost": GradientBoostingRegressor(n_estimators=24, max_depth=2, random_state=42),
        "mlp": MLPRegressor((8,), activation="tanh", solver="lbfgs", alpha=.01,
                            max_iter=500, random_state=42),
    }
    return make_pipeline(StandardScaler(), reg[name])


def _stack(runs, limit=None):
    Xs, ys = [], []
    for X, y in runs:
        idx = np.linspace(0, len(y)-1, min(len(y), limit), dtype=int) if limit else slice(None)
        Xs.append(X[idx])
        ys.append(y[idx])
    return np.vstack(Xs), np.concatenate(ys)


def _fit_residual(name, X, y):
    from sklearn.exceptions import ConvergenceWarning

    model = _regressor(name)
    with warnings.catch_warnings():
        warnings.simplefilter("error", ConvergenceWarning)
        try:
            return model.fit(X, y)
        except ConvergenceWarning as exc:
            raise ArithmeticError("残差モデルが収束しません") from exc


def predict_residual(payload: dict, X) -> np.ndarray:
    """Rebuild a bounded offline predictor from numeric data, never unpickle."""
    import sklearn

    if not payload["accepted"] or payload["sklearn"] != sklearn.__version__:
        raise ValueError("未採用のモデルまたは学習環境が異なります")
    x, y = np.asarray(payload["X"], float), np.asarray(payload["y"], float)
    query = np.asarray(X, float)
    if (x.shape != (len(y), 3) or y.ndim != 1 or len(y) > 256
            or not all(np.isfinite(z).all() for z in (query, x, y))):
        raise ValueError("残差モデルの入力が不正です")
    model = _fit_residual(payload["name"], x, y)
    # Apply no correction outside measured velocity/acceleration support.
    supported = np.all((query >= x.min(axis=0)) & (query <= x.max(axis=0)), axis=1)
    return np.where(supported, np.clip(model.predict(query), -.02, .02), 0.)


def _residual(train, test, coef):
    """Select on leave-one-trial-out errors, then evaluate once on holdout."""
    import sklearn

    scores = {}
    for name in ("gp", "trees", "boost", "mlp"):
        errors = []
        try:
            for i, (x, y) in enumerate(train):
                rest = train[:i] + train[i+1:]
                b, _ = _physical(*_stack(rest))
                X, u = _stack(rest, 64)
                reg = _fit_residual(name, X, u - X @ b)
                errors.extend(x @ b + _correction(reg, X, x) - y)
        except (ValueError, ArithmeticError):
            continue
        scores[name] = stats(errors)["rmse"]
    if not scores:
        return dict(accepted=False, cv_rmse={})
    name = min(scores, key=scores.get)
    X, u = _stack(train, 64)
    t, v = _stack(test)
    y = u - X @ coef
    model = _fit_residual(name, X, y)
    start = perf_counter_ns()
    corrected = t @ coef + _correction(model, X, t) - v
    latency = (perf_counter_ns() - start) / (1000*len(v))
    baseline = stats(t @ coef - v)
    improved = stats(corrected)
    accepted = (improved["rmse"] < .95 * baseline["rmse"]
                and improved["p95_abs"] <= baseline["p95_abs"]
                and improved["max_abs"] <= baseline["max_abs"])
    return dict(name=name, cv_rmse=scores, accepted=accepted, holdout=improved,
                batch_us_per_sample=latency, sklearn=sklearn.__version__,
                X=X.tolist(), y=y.tolist())


def _correction(model, X, t):
    supported = np.all((t >= X.min(axis=0)) & (t <= X.max(axis=0)), axis=1)
    return np.where(supported, np.clip(model.predict(t), -.02, .02), 0.)


def identify(logs):
    """List of (metadata, rows) ordered by the AutoFF trial index."""
    from threadpoolctl import threadpool_limits

    if (len(logs) != 8 or len({m["id"] for m, _ in logs}) != 8
            or [m["index"] for m, _ in logs] != list(range(8))
            or len({m["session"] for m, _ in logs}) != 1):
        raise ValueError("AutoFF には同一セッションの独立した 8 本が必要です")
    info, proposal, reasons = {}, {}, []
    for side in ("left", "right"):
        runs = [samples(data, m, side) for m, data in logs]
        for (_, y1), (_, y2) in zip(runs[:4], runs[4:]):
            if abs(max(abs(y2)) - .9 * max(abs(y1))) > .004:
                raise ValueError("AutoFF の検証時振幅が学習時の 90% と一致しません")
        coef, report = _physical(*_stack(runs[:4]))
        X, y = _stack(runs[4:])
        test = stats(X @ coef - y)
        report.update(holdout=test,
                      by_run=[stats(x @ coef - u) for x, u in runs[4:]],
                      ks=float(coef[0]), kv=float(coef[1]), ka=float(coef[2]))
        report["overfit"] = test["rmse"] > max(2*report["train"]["rmse"], .01)
        if report["overfit"] or test["rmse"] > .25 * np.sqrt(np.mean(y*y)):
            reasons.append(side + " の検証誤差が大きすぎます")
        try:
            with threadpool_limits(limits=1):
                report["residual"] = _residual(runs[:4], runs[4:], coef)
        except (ValueError, ArithmeticError) as error:
            report["residual"] = dict(accepted=False, reason=str(error))
        info[side] = report
        for key in ("ks", "kv", "ka"):
            proposal[key + side[0].upper()] = report[key]
    info["left_minus_right"] = {k: info["left"][k] - info["right"][k]
                                for k in ("ks", "kv", "ka", "tau_s")}
    return info, ({} if reasons else proposal), " / ".join(reasons)
