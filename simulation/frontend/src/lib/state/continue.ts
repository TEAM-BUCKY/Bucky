// "Continue training" helpers for the Models view: build a resume payload from a saved run's
// own config so every algorithm (not just PPO) continues with the settings it was trained with.
import type { LaunchConfig, ModelInfo, StopCondition } from './simulation.svelte.js';

/** One model (all its versions) in the Continue dialog; a group passes several. */
export interface ContinueMember {
	name: string;
	versions: ModelInfo[];
}

export type CheckpointPref = 'best' | 'final' | 'latest';

export const CHECKPOINT_PREFS: { value: CheckpointPref; label: string }[] = [
	{ value: 'best', label: 'Best' },
	{ value: 'final', label: 'Final' },
	{ value: 'latest', label: 'Latest' }
];

/** The checkpoint file to resume from, or null when the run has none. Falls back through
 * best → final → newest so a run missing the preferred file still continues. */
export function pickCheckpoint(model: ModelInfo, pref: CheckpointPref): string | null {
	const cks = model.checkpoints;
	if (cks.length === 0) return null;
	const has = (f: string) => cks.some((c) => c.file === f);
	const newest = [...cks].sort((a, b) => b.mtime - a.mtime)[0].file;
	if (pref === 'latest') return newest;
	const order = pref === 'best' ? ['best_model.zip', 'final_model.zip'] : ['final_model.zip', 'best_model.zip'];
	return order.find(has) ?? newest;
}

/** Next version after every version in ``models``: highest numeric version + 1 (non-numeric
 * versions such as "1b" are ignored), or count + 1 when none is numeric. */
export function nextVersion(models: ModelInfo[]): string {
	const nums = models
		.map((m) => (m.version != null && /^\d+$/.test(m.version) ? parseInt(m.version, 10) : NaN))
		.filter((n) => Number.isFinite(n));
	return String(nums.length ? Math.max(...nums) + 1 : models.length + 1);
}

/** Version-number ordering (numeric where possible), newest first. */
function versionKey(m: ModelInfo): number {
	return m.version != null && /^\d+$/.test(m.version) ? parseInt(m.version, 10) : -1;
}

/** The newest version of a model that has a checkpoint to resume from. */
export function latestResumable(versions: ModelInfo[]): ModelInfo | null {
	const usable = versions.filter((v) => v.checkpoints.length > 0);
	usable.sort((a, b) => versionKey(b) - versionKey(a) || (b.created_at ?? 0) - (a.created_at ?? 0));
	return usable[0] ?? null;
}

/** Whether the run carries the config it was trained with (legacy runs don't). */
export function hasConfig(model: ModelInfo): boolean {
	return !!model.config && typeof model.config === 'object';
}

export interface ContinueOptions {
	checkpoint: string;
	version: string;
	stop: StopCondition;
	target: string;
}

/**
 * A train payload continuing ``model`` from ``opts.checkpoint`` as a new version of the same
 * model. Every training setting is copied from the source run's config; a legacy run without
 * one falls back to PPO and its recorded stage.
 */
export function continuePayload(model: ModelInfo, opts: ContinueOptions): LaunchConfig {
	const c = (model.config ?? {}) as Record<string, unknown>;
	const get = <T>(k: string, fallback: T): T => (c[k] ?? fallback) as T;
	const payload: LaunchConfig = {
		stage: get('stage', model.stage ?? 'FULL_TRAINING'),
		algo: get('algo', model.algo ?? 'ppo'),
		algo_params: get('algo_params', {}),
		timesteps: opts.stop.kind === 'steps' ? opts.stop.value : 200_000,
		n_envs: get('n_envs', 16),
		seed: get('seed', 0),
		domain_rand: get('domain_rand', true),
		stop: opts.stop,
		resume_from: { run: model.run, checkpoint: opts.checkpoint },
		name: model.name,
		version: opts.version,
		target: opts.target
	};
	const split = c.full_training_split as number[] | null | undefined;
	if (split) payload.full_training_split = split;
	if (c.hyperparams) payload.hyperparams = c.hyperparams as LaunchConfig['hyperparams'];
	if (c.net_arch) payload.net_arch = c.net_arch as number[];
	if (c.reward_weights) payload.reward_weights = c.reward_weights as Record<string, number>;
	if (c.reward_profile) payload.reward_profile = c.reward_profile as string;
	if (c.save_step_checkpoints != null) payload.save_step_checkpoints = !!c.save_step_checkpoints;
	const group = (c.group as string | undefined) ?? model.group ?? undefined;
	if (group) payload.group = group;
	return payload;
}
