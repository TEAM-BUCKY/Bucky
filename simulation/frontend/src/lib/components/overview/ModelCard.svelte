<script module lang="ts">
	/** A confirmation the parent shows in its ConfirmDialog before running ``action``. */
	export type PendingAction = {
		title: string;
		description: string;
		confirmLabel: string;
		action: () => void;
	};
</script>

<script lang="ts">
	import { simulation, type ModelInfo } from '$lib/state/simulation.svelte.js';
	import { ALGOS } from '$lib/state/runConfig.svelte.js';
	import * as Card from '$lib/components/ui/card';
	import { Button } from '$lib/components/ui/button';
	import { Download, Trash2, ChevronRight, Cpu, Eraser, RotateCw } from '@lucide/svelte';

	let {
		name,
		versions,
		nested = false,
		onconfirm,
		oncontinue
	}: {
		name: string;
		versions: ModelInfo[];
		/** Rendered inside a group card (lighter chrome). */
		nested?: boolean;
		onconfirm: (p: PendingAction) => void;
		oncontinue: () => void;
	} = $props();

	// run names the user has expanded to reveal individual checkpoints
	let expanded = $state<Record<string, boolean>>({});

	const canControl = $derived(simulation.hasCredentials);
	const resumable = $derived(versions.some((v) => v.checkpoints.length > 0));
	const algo = $derived(versions.find((v) => v.algo)?.algo ?? null);
	const algoLabel = $derived(algo ? (ALGOS.find((a) => a.value === algo)?.label ?? algo) : null);

	function fmtBytes(n: number): string {
		if (n < 1024) return `${n} B`;
		if (n < 1024 * 1024) return `${(n / 1024).toFixed(0)} KB`;
		return `${(n / 1024 / 1024).toFixed(1)} MB`;
	}
	function fmtDate(epoch: number | null): string {
		if (!epoch) return '—';
		return new Date(epoch * 1000).toLocaleString();
	}
	function statusColor(s: string | null): string {
		if (s === 'training') return '#fbbf24';
		if (s === 'done') return '#34d399';
		if (s === 'interrupted') return '#f87171';
		return '#94a3b8';
	}

	/** Number of periodic *_steps.zip snapshots across this model's versions. */
	const steps = $derived(
		versions.reduce((n, v) => n + v.checkpoints.filter((c) => c.file.endsWith('_steps.zip')).length, 0)
	);

	function confirmDeleteModel() {
		onconfirm({
			title: 'Delete model',
			description: `Delete "${name}" (${versions.length} version${versions.length === 1 ? '' : 's'})? Irreversible.`,
			confirmLabel: 'Delete model',
			action: () => versions.forEach((v) => simulation.deleteModel(v.run))
		});
	}
	function confirmPruneSteps() {
		onconfirm({
			title: 'Prune step checkpoints',
			description: `Remove ${steps} step checkpoint${steps === 1 ? '' : 's'} from "${name}"? Best and final are kept.`,
			confirmLabel: 'Remove',
			action: () => versions.forEach((v) => simulation.pruneStepCheckpoints(v.run))
		});
	}
	function confirmDeleteRun(run: string) {
		onconfirm({
			title: 'Delete version',
			description: `Delete "${run}"? Irreversible.`,
			confirmLabel: 'Delete',
			action: () => simulation.deleteModel(run)
		});
	}
	function confirmDeleteCkpt(run: string, file: string) {
		onconfirm({
			title: 'Delete checkpoint',
			description: `Delete "${file}"?`,
			confirmLabel: 'Delete',
			action: () => simulation.deleteCheckpoint(run, file)
		});
	}
</script>

<Card.Root class={nested ? 'border-border/60 bg-input/5 shadow-none' : ''}>
	<Card.Header class="pb-2 pt-3">
		<div class="flex items-center gap-2">
			<Cpu class="size-4 text-muted-foreground" />
			<Card.Title class="font-mono text-sm font-semibold">{name}</Card.Title>
			{#if algoLabel}
				<span class="rounded border border-border/70 px-1 font-mono text-[10px] text-muted-foreground">{algoLabel}</span>
			{/if}
			<span class="font-mono text-[10px] text-muted-foreground">
				{versions.length} version{versions.length === 1 ? '' : 's'}
			</span>
			<div class="ml-auto flex items-center gap-1">
				<Button
					variant="ghost"
					size="xs"
					class="font-mono text-[10px]"
					disabled={!canControl || !resumable}
					title={resumable ? 'Continue training as a new version' : 'No checkpoint to continue from'}
					onclick={oncontinue}
				>
					<RotateCw class="size-3" />Continue
				</Button>
				{#if steps > 0}
					<Button
						variant="ghost"
						size="xs"
						class="font-mono text-[10px]"
						disabled={!canControl}
						title="Delete *_steps.zip (keeps best + final)"
						onclick={confirmPruneSteps}
					>
						<Eraser class="size-3" />Prune ({steps})
					</Button>
				{/if}
				<Button
					variant="ghost"
					size="xs"
					class="font-mono text-[10px] text-destructive hover:text-destructive"
					disabled={!canControl}
					onclick={confirmDeleteModel}
				>
					<Trash2 class="size-3" />Delete
				</Button>
			</div>
		</div>
	</Card.Header>
	<Card.Content class="flex flex-col gap-2">
		{#each versions as m (m.run)}
			<div class="rounded-md border border-border/70 bg-input/10">
				<button
					class="flex w-full items-center gap-2 px-3 py-2 text-left"
					onclick={() => (expanded[m.run] = !expanded[m.run])}
				>
					<ChevronRight
						class="size-3.5 shrink-0 text-muted-foreground transition-transform {expanded[m.run]
							? 'rotate-90'
							: ''}"
					/>
					<span class="font-mono text-xs font-semibold">
						{m.version ? `v${m.version}` : m.run}
					</span>
					<span class="font-mono text-[10px] uppercase" style="color:{statusColor(m.status)}">
						● {m.status ?? 'unknown'}
					</span>
					{#if m.stage}
						<span class="font-mono text-[10px] text-muted-foreground">{m.stage}</span>
					{/if}
					<span class="ml-auto flex items-center gap-3 font-mono text-[10px] text-muted-foreground">
						{#if m.best_eval != null}<span>eval {m.best_eval.toFixed(2)}</span>{/if}
						{#if m.timesteps_trained != null}<span>{m.timesteps_trained.toLocaleString()} steps</span>{/if}
						<span>{m.checkpoints.length} ckpt</span>
					</span>
				</button>

				{#if expanded[m.run]}
					<div class="border-t border-border/50 px-3 py-2">
						<div class="mb-2 flex flex-wrap items-center gap-x-4 gap-y-1 font-mono text-[10px] text-muted-foreground">
							<span>{m.run}</span>
							<span>{fmtDate(m.created_at)}</span>
							{#if m.created_by}<span>by {m.created_by}</span>{/if}
							{#if m.parent}<span>from {m.parent}</span>{/if}
							{#if !m.has_meta}<span class="text-amber-500" title="No metadata">legacy</span>{/if}
						</div>

						{#if m.config}
							<details class="mb-2">
								<summary class="cursor-pointer font-mono text-[10px] uppercase text-muted-foreground">
									config
								</summary>
								<pre class="mt-1 overflow-x-auto rounded bg-background/60 p-2 font-mono text-[10px] leading-tight">{JSON.stringify(
										m.config,
										null,
										2
									)}</pre>
							</details>
						{/if}

						<div class="flex flex-col gap-1">
							{#each m.checkpoints as ck (ck.file)}
								<div class="flex items-center gap-2 rounded bg-background/40 px-2 py-1">
									<span class="font-mono text-[11px]">{ck.file}</span>
									<span class="font-mono text-[10px] text-muted-foreground">{fmtBytes(ck.size)}</span>
									<div class="ml-auto flex items-center gap-1">
										<Button
											variant="ghost"
											size="xs"
											class="font-mono text-[10px]"
											disabled={!canControl}
											onclick={() => simulation.downloadModel(m.run, ck.file)}
										>
											<Download class="size-3" />Download
										</Button>
										<Button
											variant="ghost"
											size="xs"
											class="font-mono text-[10px] text-destructive hover:text-destructive"
											disabled={!canControl}
											onclick={() => confirmDeleteCkpt(m.run, ck.file)}
										>
											<Trash2 class="size-3" />
										</Button>
									</div>
								</div>
							{/each}
						</div>

						<div class="mt-2 flex justify-end">
							<Button
								variant="outline"
								size="xs"
								class="font-mono text-[10px] text-destructive hover:text-destructive"
								disabled={!canControl}
								onclick={() => confirmDeleteRun(m.run)}
							>
								<Trash2 class="size-3" />Delete version
							</Button>
						</div>
					</div>
				{/if}
			</div>
		{/each}
	</Card.Content>
</Card.Root>
