from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Callable

Builder = Callable[..., Any]


@dataclass(frozen=True)
class AlgoSpec:
    name: str
    action_kind: str
    supports_selfplay: bool
    _cls: Callable[[], Any]
    _build: Builder
    env_wrapper: str | None = None

    @property
    def cls(self) -> Any:
        """The underlying SB3(-contrib) algorithm class (imported lazily so importing this module never pulls torch..."""
        return self._cls()

    def build(self, **kwargs) -> Any:
        """Construct a fresh model."""
        return self._build(self.cls, **kwargs)

    def load(self, path: str, *, env=None, device=None, tensorboard_log=None) -> Any:
        kwargs: dict[str, Any] = {}
        if env is not None:
            kwargs["env"] = env
        if device is not None:
            kwargs["device"] = device
        if tensorboard_log is not None:
            kwargs["tensorboard_log"] = tensorboard_log
        return self.cls.load(path, **kwargs)


_REGISTRY: dict[str, AlgoSpec] = {}


def register(spec: AlgoSpec) -> AlgoSpec:
    _REGISTRY[spec.name] = spec
    return spec


def get_spec(algo: str | None) -> AlgoSpec:
    key = (algo or "ppo").lower()
    if key not in _REGISTRY:
        raise KeyError(f"unknown algo {algo!r}; registered: {sorted(_REGISTRY)}")
    return _REGISTRY[key]


def available() -> list[str]:
    return sorted(_REGISTRY)
