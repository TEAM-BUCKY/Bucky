<script lang="ts">
	import type { Snippet } from 'svelte';
	import { Button } from '$lib/components/ui/button';

	type Pose = { x: number; y: number; theta: number };
	let {
		ball: ballProp,
		allies: alliesProp,
		enemies: enemiesProp,
		rotation = 0,
		showGoalLabels = true,
		showScaleBar = true,
		showCenterCircle = true,
		showHeadingArrows = true,
		showRobotLabels = true,
		showBall = true,
		showPenaltyAreas = true,
		showNeutralSpots = true,
		wallColor = '#1a1a1a',
		neutralColor = '#8c8c8c',
		grassColor = '#009C3B',
		lineColor = 'white',
		penaltyColor = '#0a0a0a',
		ballColor = '#ffa000',
		ownGoalColor = '#2271B3',
		enemyGoalColor = '#E1CC4F',
		neutralSpotColor = 'white',
		allyColor,
		enemyColor,
		robotRadius = 110,
		ballRadius = 21,
		fieldHalfWidth = 610,
		fieldHalfHeight = 915,
		neutralZone = 300,
		wallMargin = 300,
		goalHalfWidth = 225,
		penaltyDepth = 450,
		fit = false,
		kickPulse = 0,
		kickFx = null,
		overlay,
		class: className = '',
		style,
	}: {
		ball?: { x: number; y: number };
		allies?: Pose[];
		enemies?: Pose[];
		rotation?: number;
		showGoalLabels?: boolean;
		showScaleBar?: boolean;
		showCenterCircle?: boolean;
		showHeadingArrows?: boolean;
		showRobotLabels?: boolean;
		showBall?: boolean;
		showPenaltyAreas?: boolean;
		showNeutralSpots?: boolean;
		wallColor?: string;
		neutralColor?: string;
		grassColor?: string;
		lineColor?: string;
		penaltyColor?: string;
		ballColor?: string;
		ownGoalColor?: string;
		enemyGoalColor?: string;
		neutralSpotColor?: string;
		allyColor?: string;
		enemyColor?: string;
		robotRadius?: number;
		ballRadius?: number;
		fieldHalfWidth?: number;
		fieldHalfHeight?: number;
		neutralZone?: number;
		wallMargin?: number;
		goalHalfWidth?: number;
		penaltyDepth?: number;
		fit?: boolean;
		kickPulse?: number;
		kickFx?: { x: number; y: number; color: string } | null;
		overlay?: Snippet;
		class?: string;
		style?: string;
	} = $props();

	let mode = $state<'1v1' | '2v2'>('1v1');
	let effectiveMode = $derived<'1v1' | '2v2'>(
			alliesProp != null ? (alliesProp.length >= 2 ? '2v2' : '1v1') : mode
	);
	let showToggle = $derived(alliesProp == null);

	let R         = $derived(robotRadius);
	let BALL_R    = $derived(ballRadius);
	const GAP_HW  = 25;
	const GAP_D   = 35;
	let ARROW     = $derived(R * 1.5);

	let FW2       = $derived(fieldHalfWidth);
	let FH2       = $derived(fieldHalfHeight);
	let NZ        = $derived(neutralZone);
	let WL        = $derived(wallMargin);
	let GOAL_HW   = $derived(goalHalfWidth);

	let CW2 = $derived(FW2 + NZ + WL);
	let CH2 = $derived(FH2 + NZ + WL);
	let PENALTY_D = $derived(penaltyDepth);

	let NEUTRAL_PTS = $derived([
		{ x: 0, y: 0 },
		{ x: GOAL_HW, y: FH2 - PENALTY_D },
		{ x: -GOAL_HW, y: FH2 - PENALTY_D },
		{ x: GOAL_HW, y: -(FH2 - PENALTY_D) },
		{ x: -GOAL_HW, y: -(FH2 - PENALTY_D) }
	]);

	let rad     = $derived((rotation * Math.PI) / 180);
	let absCos  = $derived(Math.abs(Math.cos(rad)));
	let absSin  = $derived(Math.abs(Math.sin(rad)));
	let vbW     = $derived(CW2 * 2 * absCos + CH2 * 2 * absSin);
	let vbH     = $derived(CW2 * 2 * absSin + CH2 * 2 * absCos);

	let ARROW_POINTS = $derived(`0,${ARROW} -20,${ARROW - 32} 20,${ARROW - 32}`);

	const ALLY_DEFAULTS = [
		{ x:   0, y: -111, theta:  Math.PI / 2, fill: '#3c78dc' },
		{ x:   0, y: -700, theta:  Math.PI / 2, fill: '#2558b0' },
	];
	const ENEMY_DEFAULTS = [
		{ x:   0, y:  690, theta: -Math.PI / 2, fill: '#dc3c3c' },
		{ x: 135, y:  555, theta: -Math.PI / 2, fill: '#a82222' },
	];

	type Robot = { x: number; y: number; rotDeg: number; fill: string; label?: string };

	function toRotDeg(theta: number): number {
		return (theta - Math.PI / 2) * (180 / Math.PI);
	}

	let robots = $derived.by<Robot[]>(() => {
		const allyCount  = alliesProp?.length  ?? (effectiveMode === '2v2' ? 2 : 1);
		const enemyCount = enemiesProp?.length ?? (effectiveMode === '2v2' ? 2 : 1);

		const allies: Robot[] = Array.from({ length: allyCount }, (_, i) => {
			const pose = alliesProp?.[i];
			const def  = ALLY_DEFAULTS[Math.min(i, ALLY_DEFAULTS.length - 1)];
			return {
				x: pose?.x ?? def.x,
				y: pose?.y ?? def.y,
				rotDeg: toRotDeg(pose?.theta ?? def.theta),
				fill: allyColor ?? def.fill,
				label: allyCount > 1 ? String(i + 1) : undefined,
			};
		});

		const enemies: Robot[] = Array.from({ length: enemyCount }, (_, i) => {
			const pose = enemiesProp?.[i];
			const def  = ENEMY_DEFAULTS[Math.min(i, ENEMY_DEFAULTS.length - 1)];
			return {
				x: pose?.x ?? def.x,
				y: pose?.y ?? def.y,
				rotDeg: toRotDeg(pose?.theta ?? def.theta),
				fill: enemyColor ?? def.fill,
				label: enemyCount > 1 ? String(i + 1) : undefined,
			};
		});

		return [...allies, ...enemies];
	});

	let ballX = $derived(ballProp?.x ?? 0);
	let ballY = $derived(ballProp?.y ?? 0);
</script>

<div
	class="overflow-hidden border border-border {fit
		? 'flex h-full w-full items-center justify-center rounded-lg'
		: 'rounded-lg'} {className}"
	{style}
>
	<svg
			viewBox="0 0 {vbW} {vbH}"
			class="block {fit ? 'h-full w-full' : 'w-full h-auto'}"
			role="img"
			aria-label="RoboCup Junior 2026 soccer field reference diagram"
	>
		<defs>
			<clipPath id="rcg">
				<circle cx="0" cy="0" r={R} />
			</clipPath>
		</defs>

		<g transform="translate({vbW / 2}, {vbH / 2}) rotate({rotation}) translate({-CW2}, {-CH2})">

		{#if showGoalLabels}
			<text
					x={CW2} y="150"
					text-anchor="middle"
					fill={enemyGoalColor}
					font-size="50"
					font-family="ui-monospace, monospace"
					font-weight="600"
					letter-spacing="3"
			>ENEMY GOAL</text>
			<text
					x={CW2} y={CH2 * 2 - 90}
					text-anchor="middle"
					fill={ownGoalColor}
					font-size="50"
					font-family="ui-monospace, monospace"
					font-weight="600"
					letter-spacing="3"
			>OWN GOAL</text>
		{/if}

		{#if showScaleBar}
		<g transform="translate({CW2 * 2 - 640}, {CH2 * 2 - 90})">
			<line x1="0"   y1="-10" x2="0"   y2="10" stroke="#aaa" stroke-width="4" />
			<line x1="0"   y1="0"   x2="500" y2="0"  stroke="#aaa" stroke-width="3" />
			<line x1="500" y1="-10" x2="500" y2="10" stroke="#aaa" stroke-width="4" />
			<text
					x="250" y="-22"
					text-anchor="middle"
					fill="#aaa"
					font-size="34"
					font-family="ui-monospace, monospace"
			>50 cm</text>
		</g>
		{/if}

		<g transform="translate({CW2}, {CH2}) scale(1, -1)">

			<rect x={-CW2} y={-CH2} width={CW2 * 2} height={CH2 * 2} fill={wallColor} />

			<rect
					x={-(FW2 + NZ)} y={-(FH2 + NZ)}
					width={(FW2 + NZ) * 2} height={(FH2 + NZ) * 2}
					fill={neutralColor}
			/>

			<rect
					x={-FW2} y={-FH2}
					width={FW2 * 2} height={FH2 * 2}
					fill={grassColor}
					stroke={lineColor}
					stroke-width="12"
			/>

			{#if showPenaltyAreas}
			<rect
					x={-GOAL_HW} y={-FH2}
					width={GOAL_HW * 2} height={PENALTY_D}
					fill={penaltyColor}
			/>
			<rect
					x={-GOAL_HW} y={FH2 - PENALTY_D}
					width={GOAL_HW * 2} height={PENALTY_D}
					fill={penaltyColor}
			/>
			{/if}

			<line x1={-FW2} y1="0" x2={FW2} y2="0" stroke={lineColor} stroke-width="9" />

			{#if showCenterCircle}
			<circle cx="0" cy="0" r="300" fill="none" stroke={lineColor} stroke-width="9" />
			<circle cx="0" cy="0" r="15" fill={lineColor} />
			{/if}

			{#if showNeutralSpots}
				{#each NEUTRAL_PTS as p}
					<circle
							cx={p.x} cy={p.y} r="22"
							fill="none" stroke={neutralSpotColor} stroke-width="4"
							stroke-dasharray="10 7" opacity="0.85"
					/>
					<circle cx={p.x} cy={p.y} r="5" fill={neutralSpotColor} opacity="0.85" />
				{/each}
			{/if}

			<rect
					x={-GOAL_HW} y={-(FH2 + NZ)}
					width={GOAL_HW * 2} height={NZ}
					fill={ownGoalColor}
					fill-opacity="0.28"
					stroke={ownGoalColor}
					stroke-width="10"
			/>
			<line
					x1={-GOAL_HW} y1={-(FH2 + NZ)}
					x2={GOAL_HW}  y2={-(FH2 + NZ)}
					stroke={ownGoalColor} stroke-width="6" stroke-dasharray="20 12"
			/>

			<rect
					x={-GOAL_HW} y={FH2}
					width={GOAL_HW * 2} height={NZ}
					fill={enemyGoalColor}
					fill-opacity="0.28"
					stroke={enemyGoalColor}
					stroke-width="10"
			/>
			<line
					x1={-GOAL_HW} y1={FH2 + NZ}
					x2={GOAL_HW}  y2={FH2 + NZ}
					stroke={enemyGoalColor} stroke-width="6" stroke-dasharray="20 12"
			/>

			{#if overlay}{@render overlay()}{/if}

			{#if showBall}
			<circle
					cx={ballX} cy={ballY} r={BALL_R}
					fill={ballColor}
					stroke="rgba(255,255,255,0.75)"
					stroke-width="6"
			/>
			{/if}

			{#if kickPulse > 0 && kickFx}
				{#key kickPulse}
					<circle class="kick-ring" cx={kickFx.x} cy={kickFx.y} r={BALL_R}
							fill="none" stroke={kickFx.color} stroke-width="11" />
					<circle class="kick-flash" cx={kickFx.x} cy={kickFx.y} r={BALL_R * 1.3}
							fill={kickFx.color} />
				{/key}
			{/if}

			{#each robots as robot}
				<g transform="translate({robot.x}, {robot.y}) rotate({robot.rotDeg})">

					<circle r={R + 6} fill="rgba(0,0,0,0.25)" cx="4" cy="-4" />

					<circle r={R} fill={robot.fill} stroke="white" stroke-width="7" />

					<rect
							x={-GAP_HW} y={R - GAP_D}
							width={GAP_HW * 2} height={GAP_D}
							fill="#111"
							clip-path="url(#rcg)"
					/>

					{#if showHeadingArrows}
						<line x1="0" y1={R + 4} x2="0" y2={ARROW} stroke="white" stroke-width="5" stroke-linecap="round" />
						<polygon points={ARROW_POINTS} fill="white" />
					{/if}

					{#if showRobotLabels && robot.label}
						<g transform="rotate({-robot.rotDeg}) scale(1, -1)">
							<text
									dy="0.38em"
									text-anchor="middle"
									font-size="72"
									fill="white"
									font-weight="bold"
									font-family="ui-monospace, monospace"
									paint-order="stroke"
									stroke="rgba(0,0,0,0.35)"
									stroke-width="10"
									stroke-linejoin="round"
							>{robot.label}</text>
						</g>
					{/if}
				</g>
			{/each}

		</g>
		</g>
	</svg>
</div>

<style>
	.kick-ring,
	.kick-flash {
		transform-box: fill-box;
		transform-origin: center;
		pointer-events: none;
	}
	.kick-ring {
		animation: kick-ring 0.5s ease-out forwards;
	}
	.kick-flash {
		animation: kick-flash 0.32s ease-out forwards;
	}
	@keyframes kick-ring {
		from {
			transform: scale(1);
			opacity: 0.95;
		}
		to {
			transform: scale(6);
			opacity: 0;
		}
	}
	@keyframes kick-flash {
		from {
			transform: scale(1);
			opacity: 0.85;
		}
		to {
			transform: scale(0.4);
			opacity: 0;
		}
	}
</style>


