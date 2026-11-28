<script lang="ts">
	import { simulation, type ModelInfo } from '$lib/state/simulation.svelte.js';
	import { ALGOS } from '$lib/state/runConfig.svelte.js';
	import type { ContinueMember } from '$lib/state/continue.js';
	import * as Card from '$lib/components/ui/card';
	import { Input } from '$lib/components/ui/input';
	import { Button } from '$lib/components/ui/button';
	import ConfirmDialog from './ConfirmDialog.svelte';
	import ContinueDialog from './ContinueDialog.svelte';
	import ModelCard, { type PendingAction } from './ModelCard.svelte';
	import { ChevronRight, Eraser, Layers, RotateCw, Trash2 } from '@lucide/svelte';

	let search = $state('');
	let sort = $state<'newest' | 'name'>('newest');
	/** Group names the user has collapsed (groups start open). */
	let collapsed = $state<Record<string, boolean>>({});

	const canControl = $derived(simulation.hasCredentials);

	type ModelEntry = { name: string; versions: ModelInfo[]; group: string | null; inferred: boolean; newest: number };
	type Entry =
		| { kind: 'group'; name: string; models: ModelEntry[]; inferred: boolean; newest: number }
		| ({ kind: 'model' } & ModelEntry);

	const newestOf = (vs: ModelInfo[]) => Math.max(...vs.map((v) => v.created_at ?? 0));

	// Filter, group runs by model name (each run = one version of a model), then models by group.
	const entries = $derived.by((): Entry[] => {
		const q = search.trim().toLowerCase();
		const filtered = simulation.models.filter(
			(m) =>
				!q ||
				m.name.toLowerCase().includes(q) ||
				m.run.toLowerCase().includes(q) ||
				(m.stage ?? '').toLowerCase().includes(q) ||
				(m.group ?? '').toLowerCase().includes(q) ||
				(m.algo ?? '').toLowerCase().includes(q)
		);
		const byName = new Map<string, ModelInfo[]>();
		for (const m of filtered) {
			const arr = byName.get(m.name) ?? [];
			arr.push(m);
			byName.set(m.name, arr);
		}
		const models: ModelEntry[] = [...byName.entries()].map(([name, versions]) => {
			// An explicit group on any version wins over an inferred one.
			const explicit = versions.find((v) => v.group && !v.group_inferred)?.group ?? null;
			const inferred = versions.find((v) => v.group)?.group ?? null;
			return {
				name,
				versions,
				group: explicit ?? inferred,
				inferred: !explicit && !!inferred,
				newest: newestOf(versions)
			};
		});

		const byGroup = new Map<string, ModelEntry[]>();
		for (const m of models) {
			if (!m.group) continue;
			const arr = byGroup.get(m.group) ?? [];
			arr.push(m);
			byGroup.set(m.group, arr);
		}
		const out: Entry[] = [];
		const grouped = new Set<string>();
		for (const [name, members] of byGroup) {
			const inferred = members.every((m) => m.inferred);
			// A lone inferred member (someone just named a model "x-ppo") isn't a group.
			if (inferred && members.length < 2) continue;
			members.sort((a, b) => a.name.localeCompare(b.name));
			members.forEach((m) => grouped.add(m.name));
			out.push({ kind: 'group', name, models: members, inferred, newest: Math.max(...members.map((m) => m.newest)) });
		}
		for (const m of models) if (!grouped.has(m.name)) out.push({ kind: 'model', ...m });
		out.sort((a, b) => (sort === 'name' ? a.name.localeCompare(b.name) : b.newest - a.newest));
		return out;
	});

	const algoLabel = (a: string | null | undefined) => (a ? (ALGOS.find((x) => x.value === a)?.label ?? a) : '?');
	const modelAlgo = (m: ModelEntry) => m.versions.find((v) => v.algo)?.algo ?? null;
	const allVersions = (ms: ModelEntry[]) => ms.flatMap((m) => m.versions);
	const stepCount = (vs: ModelInfo[]) =>
		vs.reduce((n, v) => n + v.checkpoints.filter((c) => c.file.endsWith('_steps.zip')).length, 0);

	// ── confirmation dialog: a pending action runs only if the user confirms ────────
	let confirmOpen = $state(false);
	let pending = $state<PendingAction | null>(null);
	function askConfirm(p: PendingAction) {
		pending = p;
		confirmOpen = true;
	}

	function confirmDeleteGroup(name: string, models: ModelEntry[]) {
		const vs = allVersions(models);
		askConfirm({
			title: 'Delete group',
			description: `Delete every model in "${name}" (${models.length} models, ${vs.length} versions)? Irreversible.`,
			confirmLabel: 'Delete group',
			action: () => vs.forEach((v) => simulation.deleteModel(v.run))
		});
	}
	function confirmPruneGroup(name: string, models: ModelEntry[]) {
		const vs = allVersions(models);
		const n = stepCount(vs);
		askConfirm({
			title: 'Prune step checkpoints',
			description: `Remove ${n} step checkpoint${n === 1 ? '' : 's'} from group "${name}"? Best and final are kept.`,
			confirmLabel: 'Remove',
			action: () => vs.forEach((v) => simulation.pruneStepCheckpoints(v.run))
		});
	}

	// ── continue dialog ──────────────────────────────────────────────────────────
	let contOpen = $state(false);
	let contTitle = $state('');
	let contMembers = $state<ContinueMember[]>([]);
	let contGroup = $state(false);
	function openContinue(title: string, members: ContinueMember[], group: boolean) {
		contTitle = title;
		contMembers = members;
		contGroup = group;
		contOpen = true;
	}
</script>

<div class="flex flex-col gap-4">
	<div class="flex flex-wrap items-center gap-2">
		<Input bind:value={search} placeholder="Search…" class="h-8 max-w-xs font-mono text-xs" />
		<div class="ml-auto flex items-center gap-1 rounded-md border border-border/70 bg-input/20 p-1">
			<Button
				variant={sort === 'newest' ? 'default' : 'ghost'}
				size="sm"
				class="h-6 font-mono text-[10px] uppercase"
				onclick={() => (sort = 'newest')}>Newest</Button
			>
			<Button
				variant={sort === 'name' ? 'default' : 'ghost'}
				size="sm"
				class="h-6 font-mono text-[10px] uppercase"
				onclick={() => (sort = 'name')}>Name</Button
			>
		</div>
	</div>

	{#if entries.length === 0}
		<Card.Root>
			<Card.Content class="py-10 text-center font-mono text-xs text-muted-foreground">
				{simulation.models.length === 0 ? 'No models yet' : 'No matches'}
			</Card.Content>
		</Card.Root>
	{/if}

	{#each entries as entry (`${entry.kind}:${entry.name}`)}
		{#if entry.kind === 'group'}
			{@const open = !collapsed[entry.name]}
			{@const steps = stepCount(allVersions(entry.models))}
			<Card.Root class="border-primary/30">
				<Card.Header class="pb-2 pt-3">
					<div class="flex items-center gap-2">
						<button
							class="flex min-w-0 items-center gap-2 text-left"
							onclick={() => (collapsed[entry.name] = open)}
						>
							<ChevronRight
								class="size-3.5 shrink-0 text-muted-foreground transition-transform {open ? 'rotate-90' : ''}"
							/>
							<Layers class="size-4 text-muted-foreground" />
							<Card.Title class="truncate font-mono text-sm font-semibold">{entry.name}</Card.Title>
						</button>
						<span class="rounded bg-primary/15 px-1 font-mono text-[10px] uppercase text-primary">group</span>
						{#if entry.inferred}
							<span
								class="font-mono text-[10px] text-muted-foreground"
								title="Grouped from the <group>-<algo> names of an older 'Train all' batch"
							>
								inferred
							</span>
						{/if}
						<span class="font-mono text-[10px] text-muted-foreground">
							{entry.models.length} models · {allVersions(entry.models).length} versions
						</span>
						<div class="ml-auto flex items-center gap-1">
							<Button
								variant="secondary"
								size="xs"
								class="font-mono text-[10px]"
								disabled={!canControl}
								title="Continue every model in this group as the next version"
								onclick={() =>
									openContinue(
										entry.name,
										entry.models.map((m) => ({ name: m.name, versions: m.versions })),
										true
									)}
							>
								<RotateCw class="size-3" />Continue all
							</Button>
							{#if steps > 0}
								<Button
									variant="ghost"
									size="xs"
									class="font-mono text-[10px]"
									disabled={!canControl}
									title="Delete *_steps.zip (keeps best + final)"
									onclick={() => confirmPruneGroup(entry.name, entry.models)}
								>
									<Eraser class="size-3" />Prune ({steps})
								</Button>
							{/if}
							<Button
								variant="ghost"
								size="xs"
								class="font-mono text-[10px] text-destructive hover:text-destructive"
								disabled={!canControl}
								onclick={() => confirmDeleteGroup(entry.name, entry.models)}
							>
								<Trash2 class="size-3" />Delete
							</Button>
						</div>
					</div>
					{#if !open}
						<div class="flex flex-wrap gap-1 pl-6 pt-1">
							{#each entry.models as m (m.name)}
								<span class="rounded border border-border/70 px-1 font-mono text-[10px] text-muted-foreground">
									{algoLabel(modelAlgo(m))} · {m.versions.length}v
								</span>
							{/each}
						</div>
					{/if}
				</Card.Header>
				{#if open}
					<Card.Content class="flex flex-col gap-2">
						{#each entry.models as m (m.name)}
							<ModelCard
								name={m.name}
								versions={m.versions}
								nested
								onconfirm={askConfirm}
								oncontinue={() => openContinue(m.name, [{ name: m.name, versions: m.versions }], false)}
							/>
						{/each}
					</Card.Content>
				{/if}
			</Card.Root>
		{:else}
			<ModelCard
				name={entry.name}
				versions={entry.versions}
				onconfirm={askConfirm}
				oncontinue={() => openContinue(entry.name, [{ name: entry.name, versions: entry.versions }], false)}
			/>
		{/if}
	{/each}
</div>

<ConfirmDialog
	bind:open={confirmOpen}
	title={pending?.title ?? ''}
	description={pending?.description ?? ''}
	confirmLabel={pending?.confirmLabel ?? 'Confirm'}
	destructive
	onconfirm={() => pending?.action()}
/>

<ContinueDialog bind:open={contOpen} title={contTitle} members={contMembers} group={contGroup} />
