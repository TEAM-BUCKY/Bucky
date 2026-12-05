<script lang="ts">
	import { untrack } from 'svelte';
	import { simulation, type ModelInfo } from '$lib/state/simulation.svelte.js';
	import Combobox from '$lib/components/ui/combobox/Combobox.svelte';

	let {
		run = $bindable(''),
		checkpoint = $bindable(''),
		size = 'sm',
		disabled = false
	}: {
		run?: string;
		checkpoint?: string;
		size?: 'default' | 'sm';
		disabled?: boolean;
	} = $props();

	const byName = $derived.by(() => {
		const map = new Map<string, ModelInfo[]>();
		for (const m of simulation.models) {
			const arr = map.get(m.name) ?? [];
			arr.push(m);
			map.set(m.name, arr);
		}
		return map;
	});
	const nameItems = $derived([...byName.keys()].sort().map((n) => ({ value: n, label: n })));

	const current = $derived(simulation.models.find((m) => m.run === run) ?? null);

	let name = $state('');

	$effect(() => {
		const runName = current?.name;
		if (runName && untrack(() => name) !== runName) name = runName;
	});

	const versions = $derived(name ? (byName.get(name) ?? []) : []);
	const versionItems = $derived(
		versions
			.slice()
			.sort((a, b) => (b.created_at ?? 0) - (a.created_at ?? 0))
			.map((v) => ({ value: v.run, label: v.version ? `v${v.version}` : v.run }))
	);

	$effect(() => {
		if (!name) return;
		const vs = byName.get(name);
		if (!vs || vs.length === 0) return;
		if (!vs.some((v) => v.run === run)) {
			const newest = vs.slice().sort((a, b) => (b.created_at ?? 0) - (a.created_at ?? 0))[0];
			run = newest.run;
		}
	});

	const checkpointItems = $derived(
		(current?.checkpoints ?? []).map((c) => ({ value: c.file, label: c.file }))
	);

	$effect(() => {
		const files = (current?.checkpoints ?? []).map((c) => c.file);
		if (files.length === 0) return;
		if (!files.includes(checkpoint)) {
			checkpoint =
				files.find((f) => f === 'best_model.zip') ??
				files.find((f) => f === 'final_model.zip') ??
				files[0];
		}
	});
</script>

<div class="flex flex-col gap-1.5">
	<Combobox
		bind:value={name}
		items={nameItems}
		{size}
		{disabled}
		placeholder="Model…"
		searchPlaceholder="Search…"
	/>
	<Combobox
		bind:value={run}
		items={versionItems}
		{size}
		disabled={disabled || !name}
		placeholder="Version…"
		searchPlaceholder="Search…"
	/>
	<Combobox
		bind:value={checkpoint}
		items={checkpointItems}
		{size}
		disabled={disabled || !run}
		placeholder="Checkpoint…"
		searchPlaceholder="Search…"
	/>
</div>
