<script lang="ts">
	import dialogs from '$lib/state/dialog.svelte.js';
</script>

{#each dialogs.popups as dialog (dialog.id)}
	{@const Popup = dialog.component}
	{#if Popup}
		<Popup {...dialog.data} close={dialog.close} />
	{/if}
{/each}
