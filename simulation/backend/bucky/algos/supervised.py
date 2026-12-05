from __future__ import annotations

import numpy as np


def make_regressor(kind: str, **kw):
    """Build an (untrained) multi-output regressor."""
    seed = int(kw.get("seed", 0))
    if kind == "tree":
        from sklearn.tree import DecisionTreeRegressor
        return DecisionTreeRegressor(max_depth=kw.get("max_depth", 12), random_state=seed)
    if kind == "forest":
        from sklearn.ensemble import RandomForestRegressor
        return RandomForestRegressor(
            n_estimators=int(kw.get("n_estimators", 100)), max_depth=kw.get("max_depth"),
            random_state=seed, n_jobs=-1)
    if kind == "mlp":
        from sklearn.neural_network import MLPRegressor
        return MLPRegressor(
            hidden_layer_sizes=tuple(kw.get("hidden", (64, 64))),
            max_iter=int(kw.get("max_iter", 300)), random_state=seed)
    raise ValueError(f"unknown supervised kind {kind!r} (tree | forest | mlp)")


def fit_supervised(X, Y, kind: str = "forest", **kw):
    """Fit a regressor mapping observations ``X`` (N, obs) to actions ``Y`` (N, 4)."""
    model = make_regressor(kind, **kw)
    model.fit(np.asarray(X, dtype=np.float32), np.asarray(Y, dtype=np.float32))
    return model


def save_model(model, path: str) -> None:
    import joblib
    joblib.dump(model, path)


def load_model(path: str):
    import joblib
    return joblib.load(path)
