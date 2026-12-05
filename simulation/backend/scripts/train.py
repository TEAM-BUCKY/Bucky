#!/usr/bin/env python
from __future__ import annotations
import argparse
import json
import os
import signal
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(__file__)))

os.environ.setdefault("OMP_NUM_THREADS", "1")
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("MKL_NUM_THREADS", "1")
os.environ.setdefault("NUMEXPR_NUM_THREADS", "1")

from bucky.algos import registry
from bucky.curriculum import FULL_TRAINING_PHASES, Stage, get_stage_config
from bucky.envs.factory import build_vec_env, make_env


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--stage", default="APPROACH_STATIC_BALL",
                        choices=[s.value for s in Stage])
    parser.add_argument("--timesteps", type=int, default=500_000)
    parser.add_argument("--duration", type=float, default=None,
                        help="Wall-clock seconds to train, then stop and save. "
                             "Overrides --timesteps as the stop condition.")
    parser.add_argument("--until", type=float, default=None,
                        help="Absolute epoch time to train until, then stop and save. "
                             "Overrides --timesteps and --duration.")
    parser.add_argument("--n-envs", type=int, default=None,
                        help="Parallel rollout envs. Defaults to the CPU core count "
                             "(clamped to 4..32) when unset, so rollout parallelism "
                             "matches the machine instead of a fixed 16.")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--run-name", default=None)
    parser.add_argument("--no-domain-rand", action="store_true")
    parser.add_argument("--resume-from", default=None,
                        help="Path to a .zip checkpoint to seed weights from "
                             "(continues training in this new run)")
    parser.add_argument("--config", default=None,
                        help="Path to a ModelConfig JSON. When set, its hyperparameters, "
                             "net_arch and reward weights drive the run (and its "
                             "stage/n_envs/seed/domain_rand override the matching flags).")
    parser.add_argument("--stream-url", default=None,
                        help="ws:// URL of the viz hub ingest endpoint (enables live viz)")
    parser.add_argument("--stream-token", default=None,
                        help="Auth token for the stream, sent as the X-Device-Token "
                             "handshake header (keeps it out of the URL/logs).")
    parser.add_argument("--viz", action="store_true",
                        help="Animate the live field in the UI. Off by default: it runs an "
                             "extra in-process 'shadow' rollout on the training thread, so it "
                             "costs throughput. Training metrics/status still stream without it.")
    parser.add_argument("--device", default="cpu", choices=["cpu", "cuda", "auto"],
                        help="Torch device. CPU is fastest for this tiny MLP — the GPU's "
                             "per-step host<->device copies outweigh its compute here. "
                             "'auto' selects cuda when available (opt-in, not the default).")
    parser.add_argument("--compile", action="store_true",
                        help="EXPERIMENTAL: torch.compile the policy. Marginal for this tiny "
                             "MLP and adds warmup; mainly useful on GPU. Verify checkpoint "
                             "save/load and ONNX export still work before relying on it.")
    parser.add_argument("--fed-server", default=None,
                        help="Coordinator API base (…/api) for federated weight sync.")
    parser.add_argument("--fed-token", default=None, help="Token for the fed sync endpoints.")
    parser.add_argument("--fed-group", default=None, help="Distributed-run group id (sync key).")
    parser.add_argument("--fed-every", type=int, default=50_000,
                        help="Steps between federated weight-averaging syncs.")
    parser.add_argument("--fed-shards", type=int, default=1, help="Number of shards in the group.")
    parser.add_argument("--vec-env", default="subproc", choices=["subproc", "dummy"],
                        help="subproc: one torch-free worker process per env (~20 MB each). "
                             "dummy: all envs in the trainer process.")
    parser.add_argument("--eval-freq", type=int, default=10_000,
                        help="Env steps between evaluations.")
    parser.add_argument("--eval-episodes", type=int, default=None,
                        help="Episodes per evaluation (default 20; 10 in opponent stages).")
    parser.add_argument("--eval-envs", type=int, default=8,
                        help="Parallel eval envs (capped by --n-envs and --eval-episodes).")
    parser.add_argument("--torch-threads", type=int, default=1,
                        help="Torch intra-op threads for the learner.")
    parser.add_argument("--no-compile-loss", action="store_true",
                        help="Disable the torch.compile'd quantile loss (DSAC/TQC/QR-DQN).")
    args = parser.parse_args()

    import torch
    from stable_baselines3 import PPO
    from stable_baselines3.common.callbacks import CheckpointCallback, EvalCallback
    from stable_baselines3.common.off_policy_algorithm import OffPolicyAlgorithm
    from bucky.callbacks import StopAtTime

    signal.signal(signal.SIGINT, signal.default_int_handler)

    from bucky.rewards import RewardConfig
    cfg = {}
    if args.config:
        with open(args.config) as f:
            cfg = json.load(f)
        args.stage = cfg.get("stage", args.stage)
        if "n_envs" in cfg:
            args.n_envs = int(cfg["n_envs"])
        args.seed = int(cfg.get("seed", args.seed))
        if "domain_rand" in cfg:
            args.no_domain_rand = not bool(cfg["domain_rand"])
    hyperparams = cfg.get("hyperparams", {})
    net_arch = cfg.get("net_arch", [64, 64])
    reward_config = RewardConfig.from_dict(cfg.get("reward_weights"),
                                           profile=cfg.get("reward_profile", "pws"))
    print(f"reward profile: {reward_config.profile} {reward_config.weight_dict()}")

    algo = cfg.get("algo", "ppo")
    algo_spec = registry.get_spec(algo)
    uses_ppo_hyperparams = issubclass(algo_spec.cls, PPO)
    algo_params = {**(hyperparams if uses_ppo_hyperparams else {}), **cfg.get("algo_params", {})}
    off_policy = issubclass(algo_spec.cls, OffPolicyAlgorithm)
    from sb3_contrib import QRDQN, TQC
    if not args.no_compile_loss and issubclass(algo_spec.cls, (TQC, QRDQN)):
        from bucky.algos import quantile_loss
        quantile_loss.enable_compile()

    if args.n_envs is None:
        args.n_envs = max(4, min(32, os.cpu_count() or 16))
        print(f"n_envs auto-set to {args.n_envs} (CPU cores={os.cpu_count()})")

    run_name = args.run_name or f"{args.stage}_seed{args.seed}"
    log_dir = f"runs/{run_name}"
    ckpt_dir = f"checkpoints/{run_name}"
    os.makedirs(log_dir, exist_ok=True)
    os.makedirs(ckpt_dir, exist_ok=True)

    domain_rand = not args.no_domain_rand
    snapshot_base = f"{ckpt_dir}/opponent_snapshot"
    snapshot_npz = f"{snapshot_base}.npz"

    torch.set_num_threads(max(1, args.torch_threads))
    torch.autograd.set_detect_anomaly(False)

    from stable_baselines3.common.utils import get_device
    device = get_device(args.device)
    if device.type == "cuda":
        torch.set_float32_matmul_precision("high")
        torch.backends.cudnn.benchmark = True
        print("CUDA device active: TF32 matmul + cudnn.benchmark enabled.")

    stream = None
    if args.stream_url:
        from bucky.stream_client import StreamClient
        stream_headers = {"X-Device-Token": args.stream_token} if args.stream_token else None
        stream = StreamClient(args.stream_url, headers=stream_headers)
        stream.start()

    state: dict = {"model": None}

    def hp(key, default):
        return hyperparams.get(key, default)

    def update_meta(status: str) -> None:
        try:
            from pathlib import Path
            from app.models import best_eval, write_meta
            meta = {
                "status": status,
                "timesteps_trained": int(getattr(state["model"], "num_timesteps", 0) or 0),
                "best_eval": best_eval(Path("runs"), run_name),
            }
            if cfg:
                meta.update({"name": cfg.get("name"), "version": cfg.get("version"), "config": cfg})
            write_meta(Path("checkpoints"), run_name, meta)
        except Exception:  # noqa: BLE001
            pass

    def run_phase(stage, *, total_steps, deadline, prev_model, prev_ckpt_path,
                  reset_num_timesteps, is_last):
        stage_cfg = get_stage_config(stage)
        self_play = stage_cfg.opponent_present
        learned_opponent = self_play and not stage_cfg.static_opponent
        wrapper = algo_spec.env_wrapper
        eval_episodes = args.eval_episodes or (10 if self_play else 20)
        n_eval_envs = max(1, min(args.eval_envs, args.n_envs, eval_episodes))
        train_env = build_vec_env(stage, n_envs=args.n_envs, seed=args.seed, domain_rand=domain_rand,
                                  reward_config=reward_config, env_wrapper=wrapper,
                                  vec_env=args.vec_env)
        eval_env = build_vec_env(stage, n_envs=n_eval_envs, seed=args.seed + 1000, domain_rand=False,
                                 reward_config=reward_config, env_wrapper=wrapper,
                                 vec_env=args.vec_env if n_eval_envs > 1 else "dummy")

        stage_ent_coef = get_stage_config(stage).recommended_ent_coef
        cfg_ent = hp("ent_coef", None)
        ent_coef = stage_ent_coef if cfg_ent in (None, 0.01) else cfg_ent

        def build_fresh_model():
            return algo_spec.build(
                env=train_env, params=algo_params, net_arch=net_arch, seed=args.seed,
                device=device, tensorboard_log=log_dir, ent_coef=ent_coef,
            )

        if prev_model is None and args.resume_from:
            print(f"Resuming from {args.resume_from}")
            try:
                model = algo_spec.load(args.resume_from, env=train_env, tensorboard_log=log_dir, device=device)
            except ValueError as e:
                if "spaces do not match" not in str(e):
                    raise
                old_obs = algo_spec.load(args.resume_from, device=device).observation_space.shape[0]
                new_obs = train_env.observation_space.shape[0]
                if old_obs < new_obs:
                    print(f"  obs grew {old_obs}→{new_obs}: expanding input layer (curriculum transfer).")
                    from bucky.selfplay import transfer_weights_expand_obs
                    model = build_fresh_model()
                    transfer_weights_expand_obs(model, args.resume_from, device)
                else:
                    sys.exit(
                        f"\nCannot resume from {args.resume_from}: its observation/action space is "
                        f"incompatible with the current environment (not a simple obs expansion).\n  {e}\n"
                    )
        elif prev_model is None:
            model = build_fresh_model()
        elif prev_model.observation_space.shape[0] == train_env.observation_space.shape[0]:
            prev_model.set_env(train_env)
            model = prev_model
        else:
            from bucky.selfplay import transfer_weights_expand_obs
            model = build_fresh_model()
            copied, padded = transfer_weights_expand_obs(model, prev_ckpt_path, device)
            model.num_timesteps = int(getattr(prev_model, "num_timesteps", 0) or 0)
            print(f"  phase transfer: expanded {padded} input layer(s), copied {copied} tensors.")

        state["model"] = model
        eff = {k: getattr(model, k) for k in ("batch_size", "ent_coef", "learning_rate",
                                               "train_freq", "gradient_steps") if hasattr(model, k)}
        print(f"{algo_spec.name} effective params: {eff}")

        if args.compile:
            mode = "reduce-overhead" if device.type == "cuda" else "default"
            model.policy = torch.compile(model.policy, mode=mode)
            print(f"Policy compiled with torch.compile (mode={mode}).")

        extra_callbacks = []
        if stream is not None:
            from bucky.callbacks import MetricsCallback
            extra_callbacks.append(MetricsCallback(stream))
            if args.viz:
                from bucky.callbacks import LiveVizCallback, SelfPlayVizCallback
                extra_callbacks.insert(0, SelfPlayVizCallback(stream, opponent_path=snapshot_npz)
                                       if self_play else
                                       LiveVizCallback(stream, stage=stage, domain_rand=False))

        if learned_opponent and algo_spec.supports_selfplay:
            from bucky.callbacks import SelfPlaySnapshotCallback
            from bucky.selfplay import export_policy_npz
            pool_size = int(cfg.get("opponent_pool_size", 5))
            from bucky.selfplay import MATCH_COMPATIBLE_OBS_DIMS
            fixed = []
            for name in cfg.get("extra_opponents", []) or []:
                p = name if name.endswith(".npz") else f"checkpoints/{name}/opponent_snapshot.npz"
                if os.path.isfile(p):
                    try:
                        import numpy as _np
                        dim = int(_np.load(p)["h0_W"].shape[1])
                        if dim in MATCH_COMPATIBLE_OBS_DIMS:
                            fixed.append(p)
                        else:
                            print(f"  skip extra opponent {p}: obs-dim {dim} not projectable")
                    except Exception as e:  # noqa: BLE001
                        print(f"  skip extra opponent {p}: {e}")
                else:
                    print(f"  skip extra opponent {p}: missing")
            if fixed:
                print(f"Self-play opponent pool seeded with {len(fixed)} fixed external model(s): {fixed}")
            model.save(snapshot_base)
            export_policy_npz(model, snapshot_npz)
            seed_npz = f"{snapshot_base}_0.npz"
            export_policy_npz(model, seed_npz)
            train_env.env_method("set_opponent_pool", fixed + [seed_npz])
            eval_env.env_method("set_opponent_pool", fixed + [seed_npz])
            extra_callbacks.append(
                SelfPlaySnapshotCallback(snapshot_base, every=max(50_000 // args.n_envs, 1),
                                         pool_size=pool_size, fixed_opponents=fixed)
            )

        callbacks = [
            EvalCallback(eval_env, best_model_save_path=ckpt_dir, log_path=log_dir,
                         eval_freq=max(args.eval_freq // args.n_envs, 1),
                         n_eval_episodes=eval_episodes, deterministic=True),
            *extra_callbacks,
        ]
        if cfg.get("save_step_checkpoints"):
            callbacks.append(CheckpointCallback(save_freq=max(50_000 // args.n_envs, 1),
                                                save_path=ckpt_dir, name_prefix="model"))
        if args.fed_server and args.fed_group:
            from bucky.fedavg import FedSyncCallback
            callbacks.append(FedSyncCallback(
                args.fed_server, args.fed_token or "", args.fed_group, run_name,
                every=args.fed_every, shards=args.fed_shards, weight=args.n_envs, verbose=1,
            ))
        if deadline is not None:
            callbacks.append(StopAtTime(deadline))

        learn_kwargs = {"log_interval": 20} if off_policy else {}
        model.learn(total_timesteps=total_steps, callback=callbacks,
                    progress_bar=sys.stdout.isatty(), reset_num_timesteps=reset_num_timesteps,
                    **learn_kwargs)

        phase_ckpt = None
        if not is_last:
            phase_ckpt = f"{ckpt_dir}/{stage.lower()}_model"
            model.save(phase_ckpt)
        for env in (train_env, eval_env):
            try:
                env.close()
            except Exception:  # noqa: BLE001
                pass
        return model, phase_ckpt

    time_based = args.until is not None or args.duration is not None
    now = time.time()
    window = None
    if time_based:
        end = float(args.until) if args.until is not None else now + float(args.duration)
        window = max(0.0, end - now)

    if args.stage == Stage.FULL_TRAINING.value:
        default_split = [r for _, r in FULL_TRAINING_PHASES]
        split = cfg.get("full_training_split") or default_split
        if len(split) != len(FULL_TRAINING_PHASES):
            print(f"full_training_split has {len(split)} entries but FULL_TRAINING has "
                  f"{len(FULL_TRAINING_PHASES)} phases — using the default split {default_split}.")
            split = default_split
        ssum = float(sum(split)) or 1.0
        ratios = [s / ssum for s in split]
        stages = [st.value for st, _ in FULL_TRAINING_PHASES]
    else:
        ratios = [1.0]
        stages = [args.stage]

    if args.resume_from and len(stages) > 1:
        try:
            ckpt_shape = algo_spec.load(args.resume_from, device="cpu").observation_space.shape
        except Exception as exc:  # noqa: BLE001
            print(f"Could not inspect {args.resume_from} to pick a start phase ({exc}).")
            ckpt_shape = None
        if ckpt_shape is not None:
            def _stage_obs_shape(st):
                env = make_env(st, domain_rand=False, reward_config=reward_config,
                               env_wrapper=algo_spec.env_wrapper)()
                try:
                    return env.observation_space.shape
                finally:
                    env.close()
            shapes = [_stage_obs_shape(st) for st in stages]
            start = next((i for i, s in enumerate(shapes) if s == ckpt_shape), None)
            if start is None:
                start = next((i for i, s in enumerate(shapes) if s[0] > ckpt_shape[0]), 0)
            if start > 0:
                print(f"Resuming a {ckpt_shape[0]}-dim checkpoint: skipping phase(s) "
                      f"{', '.join(stages[:start])} (obs {shapes[0][0]}-dim); continuing from {stages[start]}.")
                stages = stages[start:]
                rsum = sum(ratios[start:]) or 1.0
                ratios = [r / rsum for r in ratios[start:]]

    plan = []
    cum = 0.0
    remaining = args.timesteps
    for i, (stage, r) in enumerate(zip(stages, ratios)):
        is_last = i == len(stages) - 1
        if time_based:
            cum += r
            plan.append((stage, args.timesteps, now + cum * window, i == 0, is_last))
        else:
            steps = remaining if is_last else int(round(args.timesteps * r))
            remaining -= steps
            plan.append((stage, steps, None, i == 0, is_last))

    if stream:
        stream.send({"type": "trainer_status", "phase": "started", "run_name": run_name, "run_type": "train"})
    budget = f"~{window / 60:.1f} min (until time)" if time_based else f"{args.timesteps:,} steps"
    print(f"\nTraining {run_name} | stage={args.stage} | {budget} | {len(plan)} phase(s) | {args.n_envs} envs")

    try:
        prev_model, prev_ckpt = None, None
        for i, (stage, steps, deadline, reset, is_last) in enumerate(plan):
            if len(plan) > 1:
                if stream:
                    stream.send({"type": "trainer_status",
                                 "phase": f"phase {i + 1}/{len(plan)}: {stage}",
                                 "run_name": run_name, "run_type": "train"})
                print(f"\n=== phase {i + 1}/{len(plan)}: {stage} ===")
            prev_model, prev_ckpt = run_phase(
                stage, total_steps=steps, deadline=deadline, prev_model=prev_model,
                prev_ckpt_path=prev_ckpt, reset_num_timesteps=reset, is_last=is_last,
            )
    except (KeyboardInterrupt, EOFError, BrokenPipeError, ConnectionResetError):
        print("\nInterrupted — saving model…")
        save_path = f"{ckpt_dir}/interrupted_model"
        if stream:
            stream.send({"type": "trainer_status", "phase": "saving", "run_name": run_name, "run_type": "train"})
        try:
            if state["model"] is not None:
                state["model"].save(save_path)
                print(f"Saved to {save_path}.zip")
        except Exception as exc:  # noqa: BLE001
            print(f"Could not save on interrupt: {exc}")
        update_meta("interrupted")
        if stream:
            stream.send({"type": "trainer_status", "phase": "interrupted", "run_name": run_name, "run_type": "train"})
    else:
        save_path = f"{ckpt_dir}/final_model"
        state["model"].save(save_path)
        update_meta("done")
        if stream:
            stream.send({"type": "trainer_status", "phase": "done", "run_name": run_name, "run_type": "train"})
        print(f"\nDone. Model saved to {save_path}.zip")
        if stream:
            time.sleep(0.3)
            stream.stop()


if __name__ == "__main__":
    main()
