<script lang="ts">
	import { onMount } from 'svelte';
	import { simulation } from '$lib/state/simulation.svelte.js';
	import type { SimFrame } from '$lib/state/simulation.svelte.js';
	import { Button } from '$lib/components/ui/button';
	import { Crosshair, Bot, User, Zap } from '@lucide/svelte';

	let {
		fieldEl,
		side = 'b',
		context = 'admin'
	}: { fieldEl: HTMLElement | null; side?: 'a' | 'b'; context?: 'admin' | 'game' } = $props();

	const frame = $derived<SimFrame | null>(
		context === 'game' ? simulation.gameFrame : simulation.frame
	);
	const selfPos = $derived<[number, number] | undefined>(
		side === 'a' ? frame?.robot_pos : frame?.robot2_pos
	);
	const selfHeading = $derived<number | undefined>(
		side === 'a' ? frame?.robot_heading : frame?.robot2_heading
	);

	const SEND_HZ = 30;
	const MAX_OMEGA = 58.18;
	const MAX_LINEAR = 5.236;
	const AIM_KP = 4.0;
	const AIM_TURN_CAP = 2.5;
	const AIM_DEADZONE = 0.05;
	const HUMAN_LINEAR_CAP = 1.5;
	const DRIVE_SCALE = HUMAN_LINEAR_CAP / MAX_LINEAR;
	const SCALE = 1000;

	let selfMode = $state<'human' | 'ai'>('human');

	const keys = new Set<string>();
	let pointerActive = false;
	let pointerX = 0;
	let pointerY = 0;
	let kicking = false;

	const run = $derived(simulation.manualMatchRun);
	const active = $derived(
		context === 'game' ? !!simulation.game && !simulation.game.spectator : !!run
	);
	const kickReady = $derived(
		((side === 'a' ? frame?.kick_ready_a : frame?.kick_ready_b) ?? 1) >= 0.5
	);

	function send(payload: { action?: number[]; mode: 'human' | 'ai' }) {
		if (context === 'game') {
			void simulation.pushGameControl({ action: payload.action, mode: payload.mode });
		} else if (run) {
			void simulation.pushControl(run, { action: payload.action, redMode: payload.mode });
		}
	}

	function clamp(v: number, lo: number, hi: number) {
		return Math.max(lo, Math.min(hi, v));
	}
	function wrapPi(a: number) {
		while (a > Math.PI) a -= 2 * Math.PI;
		while (a < -Math.PI) a += 2 * Math.PI;
		return a;
	}

	function aimHeading(): number | null {
		if (!pointerActive || !fieldEl) return null;
		const svg = fieldEl.querySelector('svg');
		if (!svg || !selfPos) return null;
		const vb = (svg as SVGSVGElement).viewBox.baseVal;
		if (!vb || !vb.width || !vb.height) return null;
		const rect = svg.getBoundingClientRect();
		const scale = Math.min(rect.width / vb.width, rect.height / vb.height);
		if (scale <= 0) return null;
		const offX = (rect.width - vb.width * scale) / 2;
		const offY = (rect.height - vb.height * scale) / 2;
		const vbx = (pointerX - rect.left - offX) / scale;
		const vby = (pointerY - rect.top - offY) / scale;
		const px = (vbx - vb.width / 2) / SCALE;
		const py = (vby - vb.height / 2) / SCALE;
		const rx = selfPos[0];
		const ry = selfPos[1];
		return Math.atan2(py - ry, px - rx);
	}

	function computeAction(): number[] {
		const fwd = ((keys.has('w') ? 1 : 0) - (keys.has('s') ? 1 : 0)) * DRIVE_SCALE;
		const strafe = ((keys.has('a') ? 1 : 0) - (keys.has('d') ? 1 : 0)) * DRIVE_SCALE;

		let omega = 0;
		const target = aimHeading();
		if (target != null && selfHeading != null) {
			const err = wrapPi(target - selfHeading);
			const desiredRad =
				Math.abs(err) < AIM_DEADZONE ? 0 : clamp(err * AIM_KP, -AIM_TURN_CAP, AIM_TURN_CAP);
			omega = desiredRad / MAX_OMEGA;
		} else {
			omega = ((keys.has('q') ? 1 : 0) - (keys.has('e') ? 1 : 0)) * (AIM_TURN_CAP / MAX_OMEGA);
		}

		const kick = kicking || keys.has(' ') ? 1 : 0;
		return [fwd, strafe, omega, kick];
	}

	function toggleMode() {
		selfMode = selfMode === 'human' ? 'ai' : 'human';
		if (active) send({ mode: selfMode });
	}

	function onKeyDown(e: KeyboardEvent) {
		const k = e.key.toLowerCase();
		if (['w', 'a', 's', 'd', 'q', 'e', ' '].includes(k)) {
			keys.add(k);
			e.preventDefault();
		}
	}
	function onKeyUp(e: KeyboardEvent) {
		keys.delete(e.key.toLowerCase());
	}
	function onPointerMove(e: PointerEvent) {
		pointerActive = true;
		pointerX = e.clientX;
		pointerY = e.clientY;
	}
	function onPointerLeave() {
		pointerActive = false;
	}
	function onPointerDown(e: PointerEvent) {
		pointerActive = true;
		pointerX = e.clientX;
		pointerY = e.clientY;
		kicking = true;
	}
	function onPointerUp() {
		kicking = false;
	}

	function holdKey(k: string, down: boolean) {
		if (down) keys.add(k);
		else keys.delete(k);
	}

	onMount(() => {
		window.addEventListener('keydown', onKeyDown);
		window.addEventListener('keyup', onKeyUp);
		window.addEventListener('pointerup', onPointerUp);
		const target = fieldEl;
		target?.addEventListener('pointermove', onPointerMove);
		target?.addEventListener('pointerdown', onPointerDown);
		target?.addEventListener('pointerleave', onPointerLeave);

		const timer = setInterval(() => {
			if (!active) return;
			send({ action: computeAction(), mode: selfMode });
		}, 1000 / SEND_HZ);

		return () => {
			clearInterval(timer);
			window.removeEventListener('keydown', onKeyDown);
			window.removeEventListener('keyup', onKeyUp);
			window.removeEventListener('pointerup', onPointerUp);
			target?.removeEventListener('pointermove', onPointerMove);
			target?.removeEventListener('pointerdown', onPointerDown);
			target?.removeEventListener('pointerleave', onPointerLeave);
		};
	});
</script>

<div class="flex flex-col gap-2 rounded-lg border border-border bg-background/60 p-3">
	<div class="flex items-center justify-between gap-2">
		<span class="flex items-center gap-1.5 font-mono text-[11px] uppercase tracking-wider text-muted-foreground">
			<Crosshair class="size-3.5" />{context === 'game'
				? `Drive ${side === 'a' ? 'blue' : 'red'}`
				: 'Drive red'}
		</span>
		<span
			class="flex items-center gap-1 rounded-full border px-2 py-0.5 font-mono text-[10px] uppercase tracking-wider"
			style="border-color: {kickReady ? '#34d399' : '#64748b'}; color: {kickReady ? '#34d399' : '#94a3b8'}"
			title="Kicker {kickReady ? 'charged' : 'recharging'}"
		>
			<Zap class="size-3" />{kickReady ? 'Kick ready' : 'Charging'}
		</span>
	</div>

	{#if selfMode === 'human'}
		<p class="font-mono text-[10px] text-muted-foreground">Mouse aim · WASD move · Space kick</p>
	{/if}

	<Button variant="outline" size="sm" class="font-mono text-[11px]" onclick={toggleMode}>
		{#if selfMode === 'human'}
			<Bot class="size-3.5" />Hand to AI
		{:else}
			<User class="size-3.5" />Take control
		{/if}
	</Button>

	{#if selfMode === 'human'}
		<div class="mt-1 flex items-center justify-between gap-3">
			<div class="grid grid-cols-3 grid-rows-2 gap-1">
				{#each [['w', '↑', 'col-start-2'], ['a', '←', 'col-start-1 row-start-2'], ['s', '↓', 'col-start-2 row-start-2'], ['d', '→', 'col-start-3 row-start-2']] as [k, label, cls]}
					<button
						class="flex size-9 items-center justify-center rounded-md border border-border bg-input/30 font-mono text-sm text-foreground active:bg-primary/40 {cls}"
						onpointerdown={(e) => { e.preventDefault(); holdKey(k, true); }}
						onpointerup={() => holdKey(k, false)}
						onpointerleave={() => holdKey(k, false)}
					>{label}</button>
				{/each}
			</div>
			<button
				class="flex size-16 items-center justify-center rounded-full border-2 font-mono text-[11px] font-bold uppercase tracking-wider text-foreground active:scale-95"
				style="border-color: {kickReady ? '#34d399' : '#64748b'}"
				onpointerdown={(e) => { e.preventDefault(); kicking = true; }}
				onpointerup={() => (kicking = false)}
				onpointerleave={() => (kicking = false)}
			>Kick</button>
		</div>
	{/if}
</div>
