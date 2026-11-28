<script lang="ts">
	import * as Dialog from '$lib/components/ui/dialog';
	import { Button } from '$lib/components/ui/button';
	import { Input } from '$lib/components/ui/input';
	import { Label } from '$lib/components/ui/label';
	import { Checkbox } from '$lib/components/ui/checkbox';
	import Combobox from '$lib/components/ui/combobox/Combobox.svelte';
	import DateTimePicker from '$lib/components/simulation/DateTimePicker.svelte';
	import { simulation, type ModelInfo, type StopCondition } from '$lib/state/simulation.svelte.js';
	import { ALGOS, STOP_TABS } from '$lib/state/runConfig.svelte.js';
	import {
		CHECKPOINT_PREFS,
		continuePayload,
		hasConfig,
		latestResumable,
		nextVersion,
		pickCheckpoint,
		type CheckpointPref,
		type ContinueMember
	} from '$lib/state/continue.js';
	import { untrack } from 'svelte';
	import { Play, CalendarPlus, Layers } from '@lucide/svelte';

	let {
		open = $bindable(false),
		title,
		members,
		group = false
	}: { open?: boolean; title: string; members: ContinueMember[]; group?: boolean } = $props();

	let pref = $state<CheckpointPref>('best');
	let stopKind = $state<StopCondition['kind']>('steps');
	let steps = $state(1_000_000);
	let durH = $state(2);
	let durM = $state(0);
	let untilEpoch = $state<number | null>(null);
	let startEpoch = $state<number | null>(null);
	let target = $state('any');
	let busy = $state(false);
	/** Model names ticked for a group continue (all resumable members by default). */
	let picked = $state<Record<string, boolean>>({});

	// Each member continues from its newest version that has a checkpoint.
	const rows = $derived(
		members.map((m) => {
			const src = latestResumable(m.versions);
			return {
				name: m.name,
				src,
				checkpoint: src ? pickCheckpoint(src, pref) : null
			};
		})
	);
	// One shared next version over every version in the dialog, so a group stays aligned.
	const version = $derived(nextVersion(members.flatMap((m) => m.versions)));

	// (Re)tick every resumable member when the dialog opens or its members change.
	$effect(() => {
		if (!open) return;
		const list = rows;
		untrack(() => {
			const next: Record<string, boolean> = {};
			for (const r of list) next[r.name] = picked[r.name] ?? !!r.src;
			picked = next;
		});
	});

	const chosen = $derived(rows.filter((r) => r.src && r.checkpoint && picked[r.name]));

	const stop = $derived.by((): StopCondition | null => {
		if (stopKind === 'steps') return steps >= 1 ? { kind: 'steps', value: Math.floor(steps) } : null;
		if (stopKind === 'duration') {
			const secs = (Number(durH) || 0) * 3600 + (Number(durM) || 0) * 60;
			return secs >= 1 ? { kind: 'duration', value: secs } : null;
		}
		return untilEpoch != null && untilEpoch * 1000 > Date.now() ? { kind: 'until', value: untilEpoch } : null;
	});

	const targetItems = $derived([
		{ value: 'any', label: 'Any worker' },
		{ value: 'server', label: 'Server' },
		...simulation.devices.map((d) => ({ value: d.id, label: d.online ? d.name : `${d.name} (offline)` }))
	]);

	const canControl = $derived(simulation.connected && simulation.hasCredentials);
	const valid = $derived(canControl && !!stop && chosen.length > 0 && !busy);
	const trainerBusy = $derived(['launching', 'running', 'stopping'].includes(simulation.status.state));
	const canLaunch = $derived(
		valid && !group && !trainerBusy && (target === 'any' || target === 'server')
	);

	const algoLabel = (a: string | null | undefined) =>
		a ? (ALGOS.find((x) => x.value === a)?.label ?? a) : 'PPO?';

	function payloads() {
		return chosen.map((r) =>
			continuePayload(r.src!, { checkpoint: r.checkpoint!, version, stop: stop!, target })
		);
	}

	async function queue() {
		if (!valid) return;
		busy = true;
		try {
			const ok = group
				? await simulation.queueBatch(payloads(), startEpoch)
				: (await simulation.queueModel(payloads()[0], startEpoch), true);
			if (ok) open = false;
		} finally {
			busy = false;
		}
	}

	async function launch() {
		if (!canLaunch) return;
		busy = true;
		try {
			await simulation.createModel(payloads()[0]);
			open = false;
		} finally {
			busy = false;
		}
	}
</script>

<Dialog.Root bind:open>
	<Dialog.Content class="sm:max-w-md">
		<Dialog.Header>
			<Dialog.Title class="font-mono text-xs font-semibold uppercase tracking-widest">
				Continue {title}
			</Dialog.Title>
			<Dialog.Description class="font-mono text-[11px] leading-relaxed">
				{group ? 'Each model' : 'The model'} continues as <b>v{version}</b> with the algorithm, rewards and
				hyperparameters it was trained with.
			</Dialog.Description>
		</Dialog.Header>

		<div class="flex flex-col gap-3">
			<!-- Source checkpoint -->
			<div class="flex flex-col gap-1">
				<Label class="font-mono text-[10px] uppercase tracking-wider text-muted-foreground">From checkpoint</Label>
				<div class="grid grid-cols-3 gap-1 rounded-md border border-border/70 bg-input/20 p-1">
					{#each CHECKPOINT_PREFS as p (p.value)}
						<Button
							variant={pref === p.value ? 'default' : 'ghost'}
							size="sm"
							class="h-6 font-mono text-[10px] uppercase"
							onclick={() => (pref = p.value)}>{p.label}</Button
						>
					{/each}
				</div>
			</div>

			<!-- Members -->
			<div class="flex flex-col gap-1">
				{#each rows as r (r.name)}
					<div class="flex items-center gap-2 rounded bg-background/40 px-2 py-1">
						{#if group}
							<Checkbox
								id="cont-{r.name}"
								checked={!!picked[r.name]}
								disabled={!r.src}
								onCheckedChange={(v) => (picked[r.name] = v === true)}
							/>
						{/if}
						<Label for="cont-{r.name}" class="min-w-0 flex-1 cursor-pointer truncate font-mono text-[11px]">
							{r.name}
						</Label>
						<span class="shrink-0 font-mono text-[10px] text-muted-foreground">
							{#if r.src}
								{algoLabel(r.src.algo)} · v{r.src.version ?? '?'} → {r.checkpoint?.replace(/\.zip$/, '')}
								{#if !hasConfig(r.src)}<span class="text-amber-500" title="Legacy run: no saved config, PPO defaults are used"> · config unknown</span>{/if}
							{:else}
								no checkpoint
							{/if}
						</span>
					</div>
				{/each}
			</div>

			<!-- Stop -->
			<div class="flex flex-col gap-1">
				<Label class="font-mono text-[10px] uppercase tracking-wider text-muted-foreground">Train for</Label>
				<div class="grid grid-cols-3 gap-1 rounded-md border border-border/70 bg-input/20 p-1">
					{#each STOP_TABS as t (t.value)}
						<Button
							variant={stopKind === t.value ? 'default' : 'ghost'}
							size="sm"
							class="h-6 font-mono text-[10px] uppercase"
							onclick={() => (stopKind = t.value)}>{t.label}</Button
						>
					{/each}
				</div>
				{#if stopKind === 'steps'}
					<Input type="number" min="1" step="100000" class="h-7 font-mono text-xs" bind:value={steps} />
				{:else if stopKind === 'duration'}
					<div class="flex items-center gap-2 font-mono text-[11px] text-muted-foreground">
						<Input type="number" min="0" class="h-7 w-16 font-mono text-xs" bind:value={durH} />h
						<Input type="number" min="0" max="59" class="h-7 w-16 font-mono text-xs" bind:value={durM} />m
						{#if group}<span>each</span>{/if}
					</div>
				{:else}
					<DateTimePicker bind:value={untilEpoch} placeholder="Stop at…" />
					{#if group}
						<span class="font-mono text-[10px] text-muted-foreground">
							Shared fairly across the models when they can't all train at once.
						</span>
					{/if}
				{/if}
			</div>

			<!-- Where / when -->
			<div class="grid grid-cols-2 gap-2">
				<div class="flex flex-col gap-1">
					<Label class="font-mono text-[10px] uppercase tracking-wider text-muted-foreground">Target</Label>
					<Combobox bind:value={target} items={targetItems} size="sm" searchPlaceholder="Search…" />
				</div>
				<div class="flex flex-col gap-1">
					<Label class="font-mono text-[10px] uppercase tracking-wider text-muted-foreground">Start (queue)</Label>
					<DateTimePicker bind:value={startEpoch} placeholder="ASAP" />
				</div>
			</div>

			{#if !simulation.hasCredentials}
				<p class="font-mono text-[11px] text-muted-foreground">Log in to continue training</p>
			{/if}
		</div>

		<Dialog.Footer>
			<Button variant="ghost" size="sm" class="font-mono text-xs" onclick={() => (open = false)}>Cancel</Button>
			{#if group}
				<Button size="sm" class="font-mono text-xs" disabled={!valid} onclick={queue}>
					<Layers class="size-3.5" />Queue {chosen.length} models
				</Button>
			{:else}
				<Button variant="secondary" size="sm" class="font-mono text-xs" disabled={!valid} onclick={queue}>
					<CalendarPlus class="size-3.5" />Queue
				</Button>
				<Button
					size="sm"
					class="font-mono text-xs"
					disabled={!canLaunch}
					title={target !== 'any' && target !== 'server' ? 'Remote targets run via the queue' : ''}
					onclick={launch}
				>
					<Play class="size-3.5" />Launch
				</Button>
			{/if}
		</Dialog.Footer>
	</Dialog.Content>
</Dialog.Root>
