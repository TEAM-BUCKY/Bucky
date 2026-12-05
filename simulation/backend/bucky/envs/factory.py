"""Torch-free env factories and a lean multiprocess VecEnv for training."""
from __future__ import annotations

import multiprocessing as mp
from typing import Any, Callable

import cloudpickle
import gymnasium as gym

from bucky.curriculum import get_stage_config


def make_env(stage: str, domain_rand: bool, reward_config=None, env_wrapper: str | None = None,
             action_seed: int | None = None) -> Callable[[], gym.Env]:
    """Return a picklable thunk building the training env for ``stage``."""
    self_play = get_stage_config(stage).opponent_present

    def _init():
        if self_play:
            from bucky.envs.bucky_selfplay import BuckySelfPlayEnv
            env = BuckySelfPlayEnv(stage=stage, domain_rand=domain_rand,
                                   reward_config=reward_config)
        else:
            from bucky.envs.bucky_single import BuckySingleEnv
            env = BuckySingleEnv(stage=stage, domain_rand=domain_rand,
                                 reward_config=reward_config)
        if env_wrapper == "discrete":
            from bucky.envs.discrete_wrapper import DiscreteActionWrapper
            env = DiscreteActionWrapper(env)
        elif env_wrapper == "residual":
            from bucky.envs.residual_wrapper import ResidualActionWrapper
            env = ResidualActionWrapper(env)
        elif env_wrapper == "fsm_hybrid":
            from bucky.envs.fsm_hybrid_wrapper import FSMHybridObsWrapper
            env = FSMHybridObsWrapper(env)
        if action_seed is not None:
            env.action_space.seed(action_seed)
        return env
    return _init


class _Pickled:
    def __init__(self, fn):
        self.fn = fn

    def __getstate__(self):
        return cloudpickle.dumps(self.fn)

    def __setstate__(self, data):
        self.fn = cloudpickle.loads(data)


def _is_wrapped(env: gym.Env, wrapper_class) -> bool:
    while isinstance(env, gym.Wrapper):
        if isinstance(env, wrapper_class):
            return True
        env = env.env
    return False


def _worker(remote, parent_remote, env_fn: _Pickled) -> None:
    parent_remote.close()
    env = env_fn.fn()
    reset_info: dict[str, Any] | None = {}
    while True:
        try:
            cmd, data = remote.recv()
            if cmd == "step":
                observation, reward, terminated, truncated, info = env.step(data)
                done = terminated or truncated
                info["TimeLimit.truncated"] = truncated and not terminated
                if done:
                    info["terminal_observation"] = observation
                    observation, reset_info = env.reset()
                remote.send((observation, reward, done, info, reset_info))
            elif cmd == "reset":
                maybe_options = {"options": data[1]} if data[1] else {}
                observation, reset_info = env.reset(seed=data[0], **maybe_options)
                remote.send((observation, reset_info))
            elif cmd == "render":
                remote.send(env.render())
            elif cmd == "close":
                env.close()
                remote.close()
                break
            elif cmd == "get_spaces":
                remote.send((env.observation_space, env.action_space))
            elif cmd == "env_method":
                method = env.get_wrapper_attr(data[0])
                remote.send(method(*data[1], **data[2]))
            elif cmd == "get_attr":
                remote.send(env.get_wrapper_attr(data))
            elif cmd == "has_attr":
                try:
                    env.get_wrapper_attr(data)
                    remote.send(True)
                except AttributeError:
                    remote.send(False)
            elif cmd == "set_attr":
                remote.send(setattr(env, data[0], data[1]))  # type: ignore[func-returns-value]
            elif cmd == "is_wrapped":
                remote.send(_is_wrapped(env, data))
            else:
                raise NotImplementedError(f"`{cmd}` is not implemented in the worker")
        except (EOFError, KeyboardInterrupt):
            break


def lean_subproc_vec_env(env_fns, start_method: str | None = None):
    """SB3 ``SubprocVecEnv`` whose workers never import torch/SB3 (~10x less memory per worker)."""
    from stable_baselines3.common.vec_env import SubprocVecEnv, VecEnv

    class LeanSubprocVecEnv(SubprocVecEnv):
        def __init__(self, fns, method):
            self.waiting = False
            self.closed = False
            if method is None:
                method = "forkserver" if "forkserver" in mp.get_all_start_methods() else "spawn"
            ctx = mp.get_context(method)
            self.remotes, self.work_remotes = zip(*[ctx.Pipe() for _ in range(len(fns))], strict=True)
            self.processes = []
            for work_remote, remote, fn in zip(self.work_remotes, self.remotes, fns, strict=True):
                p = ctx.Process(target=_worker, args=(work_remote, remote, _Pickled(fn)), daemon=True)
                p.start()
                self.processes.append(p)
                work_remote.close()
            self.remotes[0].send(("get_spaces", None))
            observation_space, action_space = self.remotes[0].recv()
            VecEnv.__init__(self, len(fns), observation_space, action_space)

        def env_is_wrapped(self, wrapper_class, indices=None):
            if wrapper_class.__module__.startswith("stable_baselines3"):
                return [False] * len(self._get_target_remotes(indices))
            return super().env_is_wrapped(wrapper_class, indices)

    return LeanSubprocVecEnv(env_fns, start_method)


def build_vec_env(stage: str, *, n_envs: int, seed: int, domain_rand: bool, reward_config=None,
                  env_wrapper: str | None = None, vec_env: str = "subproc"):
    """Build a monitored VecEnv (``subproc`` = lean multiprocess, ``dummy`` = in-process)."""
    from stable_baselines3.common.vec_env import DummyVecEnv, VecMonitor

    fns = [make_env(stage, domain_rand, reward_config=reward_config, env_wrapper=env_wrapper,
                    action_seed=seed + i) for i in range(n_envs)]
    venv = lean_subproc_vec_env(fns) if vec_env == "subproc" else DummyVecEnv(fns)
    venv.seed(seed)
    return VecMonitor(venv)
