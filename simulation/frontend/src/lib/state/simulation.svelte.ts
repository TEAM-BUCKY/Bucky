export interface RewardTerms {
	approach: number;
	speed: number;
	ball_to_goal: number;
	possession: number;
	front_alignment: number;
	goal: number;
	goal_against: number;
	out_of_bounds: number;
	lack_of_progress: number;
	defective: number;
	spin: number;
	time_penalty: number;
	action_smoothness: number;
	[key: string]: number;
}

/** Per-robot referee status (match frames). */
export interface RobotStatus {
	removed: boolean;
	suspended: boolean;
	defective: boolean;
	penalty_remaining: number;
}

export interface SimFrame {
	type: 'step';
	mode?: 'train' | 'play';
	robot_pos: [number, number];
	robot_heading: number;
	robot2_pos?: [number, number];
	robot2_heading?: number;
	score?: { a: number; b: number };
	clock?: number;
	half?: number;
	match_over?: boolean;
	status?: { a: RobotStatus; b: RobotStatus };
	events?: string[];
	ball_pos: [number, number];
	kick_ready_a?: number;
	kick_ready_b?: number;
	kicked_a?: boolean;
	kicked_b?: boolean;
	reward_terms: RewardTerms;
	reward_total?: number;
	obs: number[];
	episode: number;
	step: number;
	total_return?: number;
	num_timesteps?: number;
	run?: string;
}

/** A ground-truth physics state (world frame) — a reward-fn state argument (s0 / s1). */
export interface PhysicsStateView {
	robot_pos: [number, number];
	robot_vel: [number, number];
	robot_heading: number;
	robot_omega: number;
	ball_pos: [number, number];
	ball_vel: [number, number];
}

/** A live frame from an evaluation drill. */
export interface EvalStepFrame {
	type: 'eval_step';
	mode?: 'train' | 'play';
	robot_pos: [number, number];
	robot_heading: number;
	robot2_pos?: [number, number];
	robot2_heading?: number;
	ball_pos: [number, number];
	reward_terms: RewardTerms;
	reward_total: number;
	reward_cumulative: RewardTerms;
	reward_inputs?: Record<string, number | boolean | string[]>;
	reward_states?: {
		s0: PhysicsStateView;
		s1: PhysicsStateView;
		action: number[];
		prev_action: number[];
	};
	obs: number[];
	episode: number;
	step: number;
	total_return: number;
	episodes_total: number;
	run?: string;
	device?: string;
}

/** The N-episode aggregate emitted once at the end of an evaluation drill. */
export interface EvalSummary {
	type: 'eval_summary';
	checkpoint: string;
	stage: string;
	n_episodes: number;
	deterministic: boolean;
	opponent?: string;
	return_mean: number;
	return_std: number;
	success_rate: number;
	per_term_mean: Record<string, number>;
	per_term_std: Record<string, number>;
	episode_returns: number[];
	run?: string;
	device?: string;
}

export type TrainingState =
	| 'unknown'
	| 'idle'
	| 'launching'
	| 'running'
	| 'stopping'
	| 'exited';

export type RunType = 'train' | 'match';

export interface TrainingStatus {
	state: TrainingState;
	trainer_connected: boolean;
	run_name?: string;
	run_type?: RunType;
	stage?: string;
	timesteps?: number;
	n_envs?: number;
	seed?: number;
	domain_rand?: boolean;
	phase?: string;
	num_timesteps?: number;
	started_at?: number;
	ended_at?: number;
	stop_kind?: StopKind;
	deadline?: number;
	code?: number;
	message?: string;
}

/** How a training run decides when to stop. */
export type StopKind = 'steps' | 'duration' | 'until';
export interface StopCondition {
	kind: StopKind;
	value: number;
}

/** PPO hyperparameters; any subset may be sent (missing keys keep server defaults). */
export interface Hyperparams {
	learning_rate?: number;
	n_steps?: number;
	batch_size?: number;
	n_epochs?: number;
	gamma?: number;
	gae_lambda?: number;
	clip_range?: number;
	ent_coef?: number;
	vf_coef?: number;
	max_grad_norm?: number;
}

export interface LaunchConfig {
	stage: string;
	algo?: string;
	algo_params?: Record<string, number | string>;
	full_training_split?: number[];
	timesteps: number;
	n_envs: number;
	seed: number;
	domain_rand: boolean;
	stop?: StopCondition;
	resume_from?: { run: string; checkpoint: string };
	name?: string;
	version?: string;
	hyperparams?: Hyperparams;
	net_arch?: number[];
	reward_weights?: Record<string, number>;
	reward_profile?: string;
	save_step_checkpoints?: boolean;
	group?: string;
	target?: string;
	viz?: boolean;
	distributed?: {
		shards?: number;
		sync_every: number;
		devices?: { target: string; n_envs: number }[];
	};
}

/** A queued run waiting to launch (back-to-back, optionally at a scheduled time). */
export interface QueueItem {
	id: string;
	mode: 'train' | 'play';
	config: Record<string, unknown> & { stage?: string; stop?: StopCondition };
	start_at: number | null;
	status: 'pending' | 'running' | 'failed' | 'expired';
	enqueued_at: number;
	message?: string;
	batch?: { id: string; size: number };
}

export interface PolicyRef {
	run: string;
	checkpoint: string;
}

export interface MatchConfig {
	policyA: PolicyRef;
	policyB: PolicyRef;
	seed: number;
	manualRed?: boolean;
}

/** A "play a friend by game code" session this browser is part of. */
export interface GameSession {
	code: string;
	runName: string;
	mode: 'casual' | 'match';
	side: 'a' | 'b' | null;
	sideToken: string;
	spectator: boolean;
	opponentPresent: boolean;
}

export interface RunInfo {
	run: string;
	checkpoints: string[];
}

/** A single checkpoint file within a model run. */
export interface ModelCheckpoint {
	file: string;
	size: number;
	mtime: number;
}

/** An enriched model record for the overview panel (one per run directory). */
export interface ModelInfo {
	run: string;
	name: string;
	version: string | null;
	stage: string | null;
	status: string | null;
	created_at: number | null;
	created_by: string | null;
	timesteps_trained?: number | null;
	parent?: string | null;
	best_eval: number | null;
	has_meta: boolean;
	config?: Record<string, unknown> | null;
	checkpoints: ModelCheckpoint[];
	algo?: string | null;
	group?: string | null;
	group_inferred?: boolean;
}

export interface TournamentStanding {
	label: string;
	played: number;
	wins: number;
	draws: number;
	losses: number;
	goals_for: number;
	goals_against: number;
	goal_diff: number;
	points: number;
	elo: number;
	kicks_per_match: number;
	behaviour?: Record<string, number>;
}

/** Per-entrant scouting report (bucky.eval.scouting.scout). */
export interface TournamentScouting {
	rank: number;
	strengths: string[];
	weaknesses: string[];
	flags: string[];
	beats: string[];
	loses_to: string[];
	draws_with: string[];
}

export interface TournamentPairing {
	a: string;
	b: string;
	goals_a: number;
	goals_b: number;
	wins_a: number;
	wins_b: number;
	draws: number;
	matches: number;
}

export interface TournamentState {
	id: string;
	created_at: number;
	created_by: string | null;
	status: 'running' | 'done' | 'stopped' | 'error';
	config: {
		entrants: { label: string; path: string }[];
		matches_per_pairing: number;
		seed: number;
		max_steps: number;
		workers?: number;
	};
	standings: {
		standings: TournamentStanding[];
		pairings: TournamentPairing[];
		complete: boolean;
		scouting?: Record<string, TournamentScouting>;
	} | null;
	progress: { match: number; total: number; pairing: string } | null;
	error?: string;
}

export interface MetricPoint {
	x: number;
	y: number;
}

/** A registered guest training device. */
export interface DeviceInfo {
	id: string;
	name: string;
	created_at: number;
	last_seen: number | null;
	current_jobs: string[];
	current_job: string | null;
	online: boolean;
	max_slots: number | null;
	reported_cores: number | null;
	reported_capacity: number | null;
	effective_slots: number;
}

/** One in-flight run (local or leased to a device), as listed by the `active_runs` frame. */
export interface ActiveRun {
	run_name: string;
	device: string;
	run_type?: string;
	state?: string;
	phase?: string;
	num_timesteps?: number;
	manual_red?: boolean;
	stage?: string;
	model_name?: string;
	model_version?: string;
	started_at?: number;
	cancel_requested?: boolean;
	stop_kind?: StopKind;
	deadline?: number;
	dist_group?: string;
}

const RETURNS_CAP = 50;
const EVAL_BUFFER_CAP = 6000;
const METRIC_CAP = 400;
const STALE_MS = 5000;
const CREDS_KEY = 'bucky.creds';
const GAME_KEY = 'bucky.game';

/** Resolve the HTTP + WS base URLs from VITE_API_BASE (default same-origin '/api'). */
export function apiBases() {
	const raw = (((import.meta as any).env?.VITE_API_BASE as string | undefined) ?? '/api').replace(
		/\/+$/,
		''
	);
	const origin = typeof window !== 'undefined' ? window.location.origin : '';
	const httpBase = /^https?:\/\//.test(raw) ? raw : origin + raw;
	const wsBase = httpBase.replace(/^http/, 'ws');
	return { httpBase, wsBase };
}

class SimulationState {
	frame = $state<SimFrame | null>(null);
	connected = $state(false);
	error = $state<string | null>(null);
	episodeReturns = $state<number[]>([]);
	status = $state<TrainingStatus>({ state: 'unknown', trainer_connected: false });
	metrics = $state<Record<string, MetricPoint[]>>({});
	runs = $state<RunInfo[]>([]);
	models = $state<ModelInfo[]>([]);
	devices = $state<DeviceInfo[]>([]);
	framesByDevice = $state<Record<string, SimFrame>>({});
	framesByRun = $state<Record<string, SimFrame>>({});
	remoteStatus = $state<Record<string, { phase?: string; num_timesteps?: number; run?: string }>>(
		{}
	);
	selectedDevice = $state<string>('');
	queue = $state<QueueItem[]>([]);
	activeRuns = $state<ActiveRun[]>([]);
	localSlots = $state(1);
	localActive = $state(0);
	lastMessageAt = $state(0);
	now = $state(0);

	username = $state('');
	authError = $state<string | null>(null);
	oauthMode = $state(false);
	oauthOrg = $state('');
	authUser = $state<{ login: string; name: string | null; avatar_url: string | null } | null>(null);
	authReady = $state(false);

	game = $state<GameSession | null>(null);
	gameError = $state<string | null>(null);

	evalRun = $state<string | null>(null);
	evalFrame = $state<EvalStepFrame | null>(null);
	evalFrames = $state<EvalStepFrame[]>([]);
	evalCursor = $state(-1);
	evalPlaying = $state(true);
	evalSummary = $state<EvalSummary | null>(null);
	evalStatus = $state<{ phase?: string; running: boolean }>({ running: false });
	tournament = $state<TournamentState | null>(null);
	evalError = $state<string | null>(null);
	evalSpeed = $state(1);
	private _evalPendingStep = false;

	get evalView(): EvalStepFrame | null {
		return this.evalFrames[this.evalCursor] ?? null;
	}

	get evalAtLiveEdge(): boolean {
		return this.evalCursor >= this.evalFrames.length - 1;
	}

	get evalCumulativeHistory(): MetricPoint[] {
		const cur = this.evalView;
		if (!cur) return [];
		const out: MetricPoint[] = [];
		for (let i = 0; i <= this.evalCursor && i < this.evalFrames.length; i++) {
			const f = this.evalFrames[i];
			if (f.episode === cur.episode) out.push({ x: f.step, y: f.total_return });
		}
		return out;
	}

	private _password = '';
	private ws: WebSocket | null = null;
	private _lastEpisode = 0;
	private _manualClose = false;
	private _reconnectDelay = 500;
	private _reconnectTimer: ReturnType<typeof setTimeout> | null = null;
	private _clock: ReturnType<typeof setInterval> | null = null;

	get live() {
		return this.connected && this.now - this.lastMessageAt < STALE_MS;
	}

	get hasCredentials() {
		if (this.oauthMode) return this.authUser !== null;
		return this.username.length > 0 && this._password.length > 0;
	}

	async refreshAuth() {
		const { httpBase } = apiBases();
		if (typeof window !== 'undefined') {
			const params = new URLSearchParams(window.location.search);
			if (params.get('auth_error') === 'not_member') {
				this.authError = `That GitHub account is not a member of the ${
					params.get('org') || 'required'
				} organization.`;
				params.delete('auth_error');
				params.delete('org');
				const qs = params.toString();
				window.history.replaceState({}, '', window.location.pathname + (qs ? `?${qs}` : ''));
			}
		}
		try {
			const res = await fetch(httpBase + '/auth/me', { credentials: 'include' });
			if (!res.ok) return;
			const j = await res.json();
			this.oauthMode = !!j.oauth;
			this.oauthOrg = j.org ?? '';
			if (this.oauthMode) {
				this.authUser = (j.user as typeof this.authUser) ?? null;
				this.username = j.user?.login ?? '';
			}
			this.authReady = true;
		} catch {
		}
	}

	loginWithGitHub() {
		const { httpBase } = apiBases();
		window.location.href = httpBase + '/auth/login';
	}

	private _authErrorMessage(): string {
		if (this.oauthMode) {
			this.authUser = null;
			return 'Your session expired. Sign in with GitHub again.';
		}
		return 'Invalid username or password.';
	}

	authInit(headers: Record<string, string> = {}): RequestInit {
		return this._authInit(headers);
	}

	private _authInit(headers: Record<string, string> = {}): RequestInit {
		if (this.oauthMode) {
			return { headers, credentials: 'include' };
		}
		return {
			headers: { ...headers, Authorization: 'Basic ' + btoa(`${this.username}:${this._password}`) }
		};
	}

	setCredentials(username: string, password: string) {
		this.username = username.trim();
		this._password = password;
		this.authError = null;
		if (typeof window !== 'undefined') {
			try {
				window.localStorage.setItem(CREDS_KEY, JSON.stringify({ u: this.username, p: password }));
			} catch {
			}
		}
	}

	async logout() {
		if (this.oauthMode) {
			const { httpBase } = apiBases();
			try {
				await fetch(httpBase + '/auth/logout', { method: 'POST', credentials: 'include' });
			} catch {
			}
			this.authUser = null;
			this.username = '';
			this.authError = null;
			return;
		}
		this.username = '';
		this._password = '';
		this.authError = null;
		if (typeof window !== 'undefined') {
			try {
				window.localStorage.removeItem(CREDS_KEY);
			} catch {
			}
		}
	}

	private _loadCredentials() {
		if (this.hasCredentials || typeof window === 'undefined') return;
		try {
			const raw = window.localStorage.getItem(CREDS_KEY);
			if (!raw) return;
			const { u, p } = JSON.parse(raw) as { u: string; p: string };
			if (u && p) {
				this.username = u;
				this._password = p;
			}
		} catch {
		}
	}

	connect() {
		this._loadCredentials();
		this._loadGame();
		void this.refreshAuth();
		this._manualClose = false;
		this._clearReconnect();
		this._closeSocket();

		if (!this._clock) {
			this._clock = setInterval(() => (this.now = Date.now()), 1000);
		}

		const { wsBase } = apiBases();
		const url = `${wsBase}/stream`;
		try {
			const ws = new WebSocket(url);
			this.ws = ws;

			ws.onopen = () => {
				this.connected = true;
				this.error = null;
				this._reconnectDelay = 500;
				this.lastMessageAt = Date.now();
				this.now = Date.now();
			};

			ws.onclose = () => {
				this.connected = false;
				if (!this._manualClose) this._scheduleReconnect();
			};

			ws.onerror = () => {
				this.error = 'Cannot reach the server';
				this.connected = false;
			};

			ws.onmessage = (evt: MessageEvent) => {
				this.lastMessageAt = Date.now();
				this.now = this.lastMessageAt;
				let data: Record<string, unknown>;
				try {
					data = JSON.parse(evt.data as string);
				} catch {
					return;
				}
				this._dispatch(data);
			};
		} catch (e) {
			this.error = String(e);
			this._scheduleReconnect();
		}
	}

	disconnect() {
		this._manualClose = true;
		this._clearReconnect();
		this._closeSocket();
		this.connected = false;
	}

	async launch(config: LaunchConfig) {
		await this._control('/jobs', { mode: 'train', ...config });
	}

	async match(config: MatchConfig) {
		await this._control('/jobs', {
			mode: 'play',
			policy_a: config.policyA,
			policy_b: config.policyB,
			seed: config.seed,
			manual_red: config.manualRed ?? false
		});
	}

	async launchTournament(config: {
		entrants: { run: string; checkpoint?: string; label?: string }[];
		matchesPerPairing: number;
		seed: number;
		maxSteps: number;
		workers?: number;
	}): Promise<string | null> {
		if (!this.hasCredentials) {
			this.authError = 'Log in to run a tournament.';
			return null;
		}
		const { httpBase } = apiBases();
		try {
			const res = await fetch(httpBase + '/tournament', {
				...this._authInit({ 'Content-Type': 'application/json' }),
				method: 'POST',
				body: JSON.stringify({
					entrants: config.entrants,
					matches_per_pairing: config.matchesPerPairing,
					seed: config.seed,
					max_steps: config.maxSteps,
					workers: config.workers ?? 1
				})
			});
			if (!res.ok) return null;
			const j = await res.json();
			return (j?.id as string) ?? null;
		} catch {
			return null;
		}
	}

	async stopTournament(id: string) {
		await this._control(`/tournament/${id}/stop`, {});
	}

	async startEval(config: {
		run: string;
		checkpoint: string;
		stage: string;
		nEpisodes: number;
		seed: number;
		deterministic: boolean;
	}): Promise<string | null> {
		if (!this.hasCredentials) {
			this.evalError = 'Log in to run evaluations.';
			return null;
		}
		this.evalSummary = null;
		this.evalFrame = null;
		this.evalFrames = [];
		this.evalCursor = -1;
		this.evalPlaying = true;
		this.evalSpeed = 1;
		this._evalPendingStep = false;
		const { httpBase } = apiBases();
		try {
			const res = await fetch(httpBase + '/eval', {
				method: 'POST',
				...this._authInit({ 'Content-Type': 'application/json' }),
				body: JSON.stringify({
					run: config.run,
					checkpoint: config.checkpoint,
					stage: config.stage,
					n_episodes: config.nEpisodes,
					seed: config.seed,
					deterministic: config.deterministic
				})
			});
			if (!res.ok) {
				let detail = `Eval failed (${res.status})`;
				try {
					const j = await res.json();
					if (j?.detail) detail = String(j.detail);
				} catch {
				}
				this.evalError = detail;
				return null;
			}
			const j = await res.json();
			this.evalError = null;
			this.evalRun = (j?.run_name as string) ?? null;
			this.evalStatus = { phase: 'launching', running: true };
			return this.evalRun;
		} catch {
			this.evalError = 'Cannot reach the server.';
			return null;
		}
	}

	async stopEval(): Promise<void> {
		await this._control('/eval/stop');
	}

	private async _evalControl(body: { speed?: number; paused?: boolean; step?: number }): Promise<void> {
		if (!this.hasCredentials) return;
		const { httpBase } = apiBases();
		try {
			await fetch(httpBase + '/eval/control', {
				method: 'POST',
				...this._authInit({ 'Content-Type': 'application/json' }),
				body: JSON.stringify(body)
			});
		} catch {
		}
	}

	async setEvalSpeed(speed: number): Promise<void> {
		this.evalSpeed = speed;
		await this._evalControl({ speed });
	}

	async setEvalPlaying(playing: boolean): Promise<void> {
		this.evalPlaying = playing;
		if (playing) this.evalCursor = this.evalFrames.length - 1;
		await this._evalControl({ paused: !playing });
	}

	evalStepBack(): void {
		if (this.evalPlaying) this.setEvalPlaying(false);
		this.evalCursor = Math.max(0, this.evalCursor - 1);
	}

	async evalStepForward(): Promise<void> {
		if (this.evalPlaying) await this.setEvalPlaying(false);
		if (this.evalCursor < this.evalFrames.length - 1) {
			this.evalCursor += 1;
		} else {
			this._evalPendingStep = true;
			await this._evalControl({ step: 1 });
		}
	}

	evalRewind(): void {
		if (this.evalPlaying) this.setEvalPlaying(false);
		const cur = this.evalView;
		if (!cur) return;
		let i = this.evalCursor;
		while (i > 0 && this.evalFrames[i - 1]?.episode === cur.episode) i--;
		this.evalCursor = i;
	}

	evalSeek(index: number): void {
		if (this.evalPlaying) this.setEvalPlaying(false);
		this.evalCursor = Math.max(0, Math.min(this.evalFrames.length - 1, Math.round(index)));
	}

	get manualMatchRun(): string | null {
		const run = this.frame?.run;
		if (this.frame?.mode !== 'play' || !run) return null;
		const active = this.activeRuns.find((r) => r.run_name === run);
		return active?.manual_red ? run : null;
	}

	async pushControl(
		run: string,
		payload: { action?: number[]; redMode?: 'human' | 'ai' }
	): Promise<void> {
		if (!this.hasCredentials || !run) return;
		const body: Record<string, unknown> = { run };
		if (payload.action) body.action = payload.action;
		if (payload.redMode) body.red_mode = payload.redMode;
		const { httpBase } = apiBases();
		try {
			await fetch(httpBase + '/control', {
				method: 'POST',
				...this._authInit({ 'Content-Type': 'application/json' }),
				body: JSON.stringify(body)
			});
		} catch {
		}
	}

	get gameFrame(): SimFrame | null {
		const run = this.game?.runName;
		return run ? (this.framesByRun[run] ?? null) : null;
	}

	get gameRun(): string | null {
		return this.game?.runName ?? null;
	}

	private async _errDetail(res: Response, fallback: string): Promise<string> {
		try {
			const j = await res.json();
			if (j?.detail) return String(j.detail);
		} catch {
		}
		return fallback;
	}

	async createGame(mode: 'casual' | 'match' = 'casual', side: 'a' | 'b' = 'a'): Promise<boolean> {
		const { httpBase } = apiBases();
		try {
			const res = await fetch(httpBase + '/games', {
				method: 'POST',
				headers: { 'Content-Type': 'application/json' },
				body: JSON.stringify({ mode, claim_side: side })
			});
			if (!res.ok) {
				this.gameError = await this._errDetail(res, 'Could not start a game.');
				return false;
			}
			const j = await res.json();
			this.game = {
				code: j.code,
				runName: j.run_name,
				mode: j.mode,
				side: j.your_side ?? null,
				sideToken: j.side_token ?? '',
				spectator: false,
				opponentPresent: false
			};
			this._saveGame();
			this.gameError = null;
			return true;
		} catch {
			this.gameError = 'Cannot reach the server.';
			return false;
		}
	}

	async joinGame(code: string): Promise<boolean> {
		const { httpBase } = apiBases();
		const c = code.trim().toUpperCase();
		if (!c) {
			this.gameError = 'Enter a game code.';
			return false;
		}
		try {
			const res = await fetch(httpBase + `/games/${encodeURIComponent(c)}/join`, {
				method: 'POST',
				headers: { 'Content-Type': 'application/json' },
				body: JSON.stringify({})
			});
			if (!res.ok) {
				this.gameError = await this._errDetail(res, 'Could not join that game.');
				return false;
			}
			const j = await res.json();
			this.game = {
				code: c,
				runName: j.run_name,
				mode: j.mode,
				side: j.your_side ?? null,
				sideToken: j.side_token ?? '',
				spectator: !!j.spectator,
				opponentPresent: !!j.opponent_present
			};
			this._saveGame();
			this.gameError = null;
			return true;
		} catch {
			this.gameError = 'Cannot reach the server.';
			return false;
		}
	}

	async leaveGame(): Promise<void> {
		const g = this.game;
		this.game = null;
		this._clearGame();
		if (!g || g.spectator || !g.side) return;
		const { httpBase } = apiBases();
		try {
			await fetch(httpBase + `/games/${encodeURIComponent(g.code)}/leave`, {
				method: 'POST',
				headers: { 'Content-Type': 'application/json' },
				body: JSON.stringify({ side: g.side, token: g.sideToken })
			});
		} catch {
		}
	}

	async refreshGame(): Promise<void> {
		const g = this.game;
		if (!g) return;
		const { httpBase } = apiBases();
		try {
			const res = await fetch(httpBase + `/games/${encodeURIComponent(g.code)}`);
			if (res.status === 404) {
				this.game = null;
				this._clearGame();
				this.gameError = 'The game has ended.';
				return;
			}
			if (!res.ok) return;
			const j = await res.json();
			if (g.side) {
				const opp = g.side === 'a' ? 'b' : 'a';
				this.game = { ...g, opponentPresent: !!j.slots?.[opp]?.claimed };
			}
		} catch {
		}
	}

	async pushGameControl(payload: { action?: number[]; mode?: 'human' | 'ai' }): Promise<void> {
		const g = this.game;
		if (!g || g.spectator || !g.side) return;
		const body: Record<string, unknown> = { side: g.side, token: g.sideToken };
		if (payload.action) body.action = payload.action;
		if (payload.mode) body.mode = payload.mode;
		const { httpBase } = apiBases();
		try {
			await fetch(httpBase + `/games/${encodeURIComponent(g.code)}/control`, {
				method: 'POST',
				headers: { 'Content-Type': 'application/json' },
				body: JSON.stringify(body)
			});
		} catch {
		}
	}

	private _saveGame() {
		if (typeof window === 'undefined' || !this.game) return;
		try {
			window.localStorage.setItem(GAME_KEY, JSON.stringify(this.game));
		} catch {
		}
	}

	private _clearGame() {
		if (typeof window === 'undefined') return;
		try {
			window.localStorage.removeItem(GAME_KEY);
		} catch {
		}
	}

	private _loadGame() {
		if (this.game || typeof window === 'undefined') return;
		try {
			const raw = window.localStorage.getItem(GAME_KEY);
			if (!raw) return;
			this.game = JSON.parse(raw) as GameSession;
			void this.refreshGame();
		} catch {
		}
	}

	async kill() {
		await this._control('/jobs/stop');
	}

	async stopRun(runName: string) {
		await this._control(`/jobs/${encodeURIComponent(runName)}/stop`);
	}

	get canLaunchLocal(): boolean {
		return this.localActive < this.localSlots;
	}

	async enqueue(config: LaunchConfig | MatchConfig, startAt: number | null = null) {
		const isMatch = 'policyA' in config;
		const body: Record<string, unknown> = isMatch
			? {
					mode: 'play',
					policy_a: (config as MatchConfig).policyA,
					policy_b: (config as MatchConfig).policyB,
					seed: (config as MatchConfig).seed
				}
			: { mode: 'train', ...(config as LaunchConfig) };
		body.start_at = startAt;
		await this._control('/queue', body);
	}

	async queueBatch(configs: LaunchConfig[], startAt: number | null = null): Promise<boolean> {
		return this._control('/queue/batch', {
			items: configs.map((c) => ({ mode: 'train', ...c })),
			start_at: startAt
		});
	}

	async dequeue(id: string) {
		await this._control(`/queue/${id}`, undefined, 'DELETE');
	}

	async clearQueue() {
		await this._control('/queue/clear');
	}

	async createModel(config: LaunchConfig) {
		await this.launch(config);
	}

	async queueModel(config: LaunchConfig, startAt: number | null = null) {
		await this.enqueue(config, startAt);
	}

	async deleteModel(run: string) {
		await this._control(`/models/${encodeURIComponent(run)}`, undefined, 'DELETE');
	}

	async deleteCheckpoint(run: string, checkpoint: string) {
		await this._control(
			`/models/${encodeURIComponent(run)}/${encodeURIComponent(checkpoint)}`,
			undefined,
			'DELETE'
		);
	}

	async pruneStepCheckpoints(run: string) {
		await this._control(`/models/${encodeURIComponent(run)}/prune-steps`);
	}

	async downloadModel(run: string, checkpoint: string) {
		if (!this.hasCredentials) {
			this.authError = 'Log in to download models.';
			return;
		}
		const { httpBase } = apiBases();
		const path = `/models/${encodeURIComponent(run)}/${encodeURIComponent(checkpoint)}/download`;
		try {
			const res = await fetch(httpBase + path, this._authInit());
			if (res.status === 401) {
				this.authError = this._authErrorMessage();
				return;
			}
			if (!res.ok) {
				this.status = { ...this.status, message: `Download failed (${res.status})` };
				return;
			}
			const blob = await res.blob();
			const url = URL.createObjectURL(blob);
			const a = document.createElement('a');
			a.href = url;
			a.download = `${run}_${checkpoint}`;
			document.body.appendChild(a);
			a.click();
			a.remove();
			URL.revokeObjectURL(url);
			this.authError = null;
		} catch {
			this.status = { ...this.status, message: 'Cannot reach the server.' };
		}
	}

	private async _control(
		path: string,
		body?: Record<string, unknown>,
		method: 'POST' | 'DELETE' = 'POST'
	): Promise<boolean> {
		if (!this.hasCredentials) {
			this.authError = 'Log in to control training.';
			return false;
		}
		const { httpBase } = apiBases();
		try {
			const res = await fetch(httpBase + path, {
				method,
				...this._authInit({ 'Content-Type': 'application/json' }),
				body: method === 'DELETE' ? undefined : JSON.stringify(body ?? {})
			});
			if (res.status === 401) {
				this.authError = this._authErrorMessage();
				return false;
			}
			if (res.status === 503) {
				this.status = { ...this.status, message: 'Control is disabled on the server.' };
				return false;
			}
			if (!res.ok) {
				let detail = `Request failed (${res.status})`;
				try {
					const j = await res.json();
					if (j?.detail) detail = String(j.detail);
				} catch {
				}
				this.status = { ...this.status, message: detail };
				return false;
			}
			this.authError = null;
			return true;
		} catch {
			this.status = { ...this.status, message: 'Cannot reach the server.' };
			return false;
		}
	}

	async registerDevice(name: string): Promise<string | null> {
		if (!this.hasCredentials) {
			this.authError = 'Log in to register devices.';
			return null;
		}
		const { httpBase } = apiBases();
		try {
			const res = await fetch(httpBase + '/devices', {
				method: 'POST',
				...this._authInit({ 'Content-Type': 'application/json' }),
				body: JSON.stringify({ name })
			});
			if (res.status === 401) {
				this.authError = this._authErrorMessage();
				return null;
			}
			if (!res.ok) {
				this.status = { ...this.status, message: `Register failed (${res.status})` };
				return null;
			}
			this.authError = null;
			const j = await res.json();
			return (j?.token as string) ?? null;
		} catch {
			this.status = { ...this.status, message: 'Cannot reach the server.' };
			return null;
		}
	}

	async revokeDevice(id: string) {
		await this._control(`/devices/${encodeURIComponent(id)}`, undefined, 'DELETE');
	}

	async setDeviceSlots(id: string, maxSlots: number | null) {
		return this._control(`/devices/${encodeURIComponent(id)}/slots`, { max_slots: maxSlots });
	}

	async rotateDeviceToken(id: string): Promise<string | null> {
		if (!this.hasCredentials) {
			this.authError = 'Log in to manage devices.';
			return null;
		}
		const { httpBase } = apiBases();
		try {
			const res = await fetch(httpBase + `/devices/${encodeURIComponent(id)}/token`, {
				method: 'POST',
				...this._authInit()
			});
			if (res.status === 401) {
				this.authError = this._authErrorMessage();
				return null;
			}
			if (!res.ok) {
				this.status = { ...this.status, message: `Token rotation failed (${res.status})` };
				return null;
			}
			this.authError = null;
			const j = await res.json();
			return (j?.token as string) ?? null;
		} catch {
			this.status = { ...this.status, message: 'Cannot reach the server.' };
			return null;
		}
	}

	get workerServerUrl(): string {
		return apiBases().httpBase.replace(/\/api$/, '');
	}

	private _dispatch(data: Record<string, unknown>) {
		switch (data.type) {
			case 'step':
				this._onStep(data as unknown as SimFrame);
				break;
			case 'status':
				this.status = data as unknown as TrainingStatus;
				break;
			case 'metrics':
				this._onMetrics(data as { num_timesteps: number; values: Record<string, number> });
				break;
			case 'runs':
				if (Array.isArray(data.runs)) this.runs = data.runs as RunInfo[];
				break;
			case 'models':
				if (Array.isArray(data.models)) this.models = data.models as ModelInfo[];
				break;
			case 'tournament_status':
				this.tournament = (data.tournament as TournamentState | null) ?? null;
				break;
			case 'devices':
				if (Array.isArray(data.devices)) this.devices = data.devices as DeviceInfo[];
				break;
			case 'remote_status': {
				const dev = data.device as string;
				if (dev)
					this.remoteStatus = {
						...this.remoteStatus,
						[dev]: {
							phase: data.phase as string | undefined,
							num_timesteps: data.num_timesteps as number | undefined,
							run: data.run as string | undefined
						}
					};
				break;
			}
			case 'queue':
				if (Array.isArray(data.items)) this.queue = data.items as QueueItem[];
				break;
			case 'active_runs':
				if (Array.isArray(data.runs)) this.activeRuns = data.runs as ActiveRun[];
				if (typeof data.local_slots === 'number') this.localSlots = data.local_slots;
				if (typeof data.local_active === 'number') this.localActive = data.local_active;
				break;
			case 'run_exited':
				break;
			case 'heartbeat':
				if (typeof data.trainer_connected === 'boolean') {
					this.status = { ...this.status, trainer_connected: data.trainer_connected };
				}
				break;
			case 'eval_step':
				this._onEvalStep(data as unknown as EvalStepFrame);
				break;
			case 'eval_summary': {
				const s = data as unknown as EvalSummary;
				if (!this.evalRun || s.run === this.evalRun) this.evalSummary = s;
				break;
			}
			case 'eval_status': {
				const ev = data.eval as { run_name?: string; phase?: string } | null;
				this.evalStatus = { phase: ev?.phase, running: !!ev };
				if (ev?.run_name && !this.evalRun) this.evalRun = ev.run_name;
				break;
			}
		}
	}

	private _onEvalStep(data: EvalStepFrame) {
		if (this.evalRun && data.run !== this.evalRun) return;
		this.evalFrame = data;
		const buf = [...this.evalFrames, data];
		if (buf.length > EVAL_BUFFER_CAP) buf.splice(0, buf.length - EVAL_BUFFER_CAP);
		this.evalFrames = buf;
		if (this.evalPlaying || this._evalPendingStep) {
			this.evalCursor = buf.length - 1;
			this._evalPendingStep = false;
		}
	}

	private _onStep(data: SimFrame) {
		const dev = (data as SimFrame & { device?: string }).device ?? 'server';
		this.framesByDevice = { ...this.framesByDevice, [dev]: data };
		if (data.run) this.framesByRun = { ...this.framesByRun, [data.run]: data };

		const target = this.selectedDevice || dev;
		if (dev !== target) return;

		if (data.episode !== this._lastEpisode) {
			if (this.frame && typeof this.frame.total_return === 'number') {
				this.episodeReturns = [
					...this.episodeReturns.slice(-(RETURNS_CAP - 1)),
					this.frame.total_return
				];
			}
			this._lastEpisode = data.episode;
		}
		this.frame = data;
	}

	get streamingDevices(): string[] {
		return Object.keys(this.framesByDevice);
	}

	private _onMetrics(data: { num_timesteps: number; values: Record<string, number> }) {
		const next = { ...this.metrics };
		for (const [key, value] of Object.entries(data.values ?? {})) {
			if (typeof value !== 'number' || Number.isNaN(value)) continue;
			const series = next[key] ? next[key].slice(-(METRIC_CAP - 1)) : [];
			next[key] = [...series, { x: data.num_timesteps, y: value }];
		}
		this.metrics = next;
	}

	private _scheduleReconnect() {
		this._clearReconnect();
		const delay = this._reconnectDelay;
		this._reconnectDelay = Math.min(this._reconnectDelay * 2, 5000);
		this._reconnectTimer = setTimeout(() => this.connect(), delay);
	}

	private _clearReconnect() {
		if (this._reconnectTimer) {
			clearTimeout(this._reconnectTimer);
			this._reconnectTimer = null;
		}
	}

	private _closeSocket() {
		if (this.ws) {
			this.ws.onopen = this.ws.onclose = this.ws.onerror = this.ws.onmessage = null;
			try {
				this.ws.close();
			} catch {
			}
			this.ws = null;
		}
	}
}

export const simulation = new SimulationState();
