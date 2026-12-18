import './styles.css';
import { ColonizeSceneManager, type CameraPresetId } from './renderer/scene.ts';
import { ColonizeSimulation } from './simulation.ts';
import type {
  DynamicBrickState,
  ElevationModeId,
  EnvironmentTheme,
  GravityPreset,
  InteractionTool,
  PolicyMode,
} from './types.ts';
import { ColonizeHud } from './ui/hud.ts';

async function bootstrap(): Promise<void> {
  const viewportEl = document.getElementById('viewport')!;
  const hudRootEl = document.getElementById('hud-root')!;

  const sim = new ColonizeSimulation({
    elevationMode: 'LSMS_CRANE',
    policyMode: 'SAFE_COUNTERWEIGHT',
    antiSwayEnabled: true,
    gravityPreset: 'LUNAR',
    roverCount: 4,
    seed: 42,
  });
  await sim.init();

  const sceneMgr = new ColonizeSceneManager(viewportEl);
  let snap = sim.getSnapshot();
  sceneMgr.initForSnapshot(snap);

  let playing = true;
  let speedMult = 3;
  let activeTool: InteractionTool = 'INSPECT';
  let selectedAgentId = snap.lifter.id;
  let selectedBrickSlotId: string | null = null;
  let following = false;

  const syncToolCursor = () => {
    viewportEl.classList.toggle('tool-knockout', activeTool === 'KNOCK_OUT');
    viewportEl.classList.toggle('tool-fault', activeTool === 'FAULT_ROVER');
  };

  const hud = new ColonizeHud(hudRootEl, {
    onTogglePlay() {
      playing = !playing;
      syncHudControls();
    },
    onSetSpeed(mult: number) {
      speedMult = mult;
      syncHudControls();
    },
    onReset() {
      sim.reset();
      snap = sim.getSnapshot();
      sceneMgr.initForSnapshot(snap);
      selectedBrickSlotId = null;
      selectedAgentId = snap.lifter.id;
      following = false;
      sceneMgr.setFollowTarget(null);
      syncHudControls();
      hud.showToast('Simulation reset — 64-brick Corbelled Lunar Vault ready.');
    },
    onSetElevationMode(mode: ElevationModeId) {
      sim.setElevationMode(mode);
      snap = sim.getSnapshot();
      if (selectedAgentId === 'LSMS-CRANE-01' || selectedAgentId === 'CDPR-ROBO-01') {
        selectedAgentId = snap.lifter.id;
      }
      if (following) sceneMgr.setFollowTarget(selectedAgentId);
      syncHudControls();
      hud.showToast(
        mode === 'LSMS_CRANE'
          ? 'Switched to NASA LSMS Slewing Crane (regolith ballast + ZVD input shaper).'
          : 'Switched to Hanging 8-Cable CDPR (NIST RoboCrane / CaRLO tension heatmap).',
      );
    },
    onSetPolicyMode(mode: PolicyMode) {
      sim.setPolicyMode(mode);
      snap = sim.getSnapshot();
      syncHudControls();
      hud.showToast(
        mode === 'SAFE_COUNTERWEIGHT'
          ? 'Policy: Safe Counterweight DAG (places backing buttresses before inward corbels).'
          : 'Policy: Naive Greedy (ignores counterweights — watch Rapier3D gravity tip unbacked corbels!).',
      );
    },
    onRunNaiveCollapseDemo() {
      sim.reset({ policyMode: 'NAIVE_GREEDY', antiSwayEnabled: true });
      snap = sim.getSnapshot();
      sceneMgr.initForSnapshot(snap);
      selectedBrickSlotId = null;
      selectedAgentId = snap.lifter.id;
      speedMult = 8;
      playing = true;
      sceneMgr.setCameraPreset('VAULT_TUNNEL', true);
      syncHudControls();
      hud.showToast('Naive Collapse Demo running at 8× — watch Tier 2 corbels tip into the tunnel!');
    },
    onSetAntiSway(enabled: boolean) {
      sim.setAntiSway(enabled);
      snap = sim.getSnapshot();
      syncHudControls();
      hud.showToast(
        enabled
          ? 'Singer-Seering ZVD Input Shaper ON — lunar vacuum sway suppressed.'
          : 'Anti-Sway OFF — watch uncompensated lunar pendulum swing!',
      );
    },
    onSetGravity(preset: GravityPreset) {
      sim.setGravityPreset(preset);
      snap = sim.getSnapshot();
      syncHudControls();
      hud.showToast(
        preset === 'LUNAR'
          ? 'Gravity set to Lunar South Pole (1.62 m/s²).'
          : 'Gravity set to Earth Tabletop Lab (9.81 m/s²).',
      );
    },
    onSetTheme(theme: EnvironmentTheme) {
      sceneMgr.setEnvironmentTheme(theme);
      syncHudControls();
    },
    onSetRoverCount(count: number) {
      sim.reset({ roverCount: count });
      snap = sim.getSnapshot();
      sceneMgr.initForSnapshot(snap);
      selectedBrickSlotId = null;
      selectedAgentId = snap.lifter.id;
      syncHudControls();
    },
    onSetOverlays(opts) {
      sceneMgr.setOverlayFlags(opts);
    },
    onSetTool(tool: InteractionTool) {
      activeTool = tool;
      syncToolCursor();
      syncHudControls();
    },
    onSelectAgent(agentId: string) {
      selectedAgentId = agentId;
      selectedBrickSlotId = null;
      if (following) sceneMgr.setFollowTarget(agentId);
      syncHudControls();
    },
    onToggleFollow() {
      following = !following;
      sceneMgr.setFollowTarget(following ? selectedAgentId : null);
      syncHudControls();
    },
    onCameraPreset(preset: CameraPresetId) {
      following = false;
      sceneMgr.setCameraPreset(preset, true);
      syncHudControls();
    },
    onKnockOutBrick(slotId: string) {
      if (sim.knockOutBrick(slotId)) {
        hud.showToast(`Knocked out ${slotId} — swarm & lifter will autonomously repair!`);
      }
    },
    onToggleRoverFault(roverId: string) {
      if (sim.toggleRoverFault(roverId)) {
        const r = sim.getSnapshot().rovers.find((x) => x.id === roverId);
        hud.showToast(r?.faulted ? `${roverId} fault injected — teammates bypassing.` : `${roverId} recovered.`);
      }
    },
  });

  const syncHudControls = () => {
    hud.syncControls({
      playing,
      speed: speedMult,
      tool: activeTool,
      following,
      envTheme: sceneMgr.getEnvironmentTheme(),
      snap: sim.getSnapshot(),
    });
  };

  // Pointer click picking (distinguishes clean click from orbit drag!)
  let downX = 0;
  let downY = 0;
  viewportEl.addEventListener('pointerdown', (e) => {
    downX = e.clientX;
    downY = e.clientY;
  });
  viewportEl.addEventListener('pointerup', (e) => {
    if (Math.hypot(e.clientX - downX, e.clientY - downY) > 6) return;
    const hit = sceneMgr.pickAtClientPoint(e.clientX, e.clientY);
    if (!hit) return;

    if (activeTool === 'KNOCK_OUT' && hit.pickKind === 'BRICK' && hit.slotId) {
      if (sim.knockOutBrick(hit.slotId)) {
        hud.showToast(`Knocked out ${hit.slotId} with real Rapier3D impulse — repair queued!`);
      }
    } else if (activeTool === 'FAULT_ROVER' && hit.pickKind === 'ROVER' && hit.agentId) {
      if (sim.toggleRoverFault(hit.agentId)) {
        const r = sim.getSnapshot().rovers.find((x) => x.id === hit.agentId);
        hud.showToast(r?.faulted ? `${hit.agentId} immobilized!` : `${hit.agentId} restored.`);
      }
    } else {
      // INSPECT mode
      if (hit.pickKind === 'BRICK' && hit.slotId) {
        selectedBrickSlotId = hit.slotId;
      } else if (hit.agentId) {
        selectedAgentId = hit.agentId;
        selectedBrickSlotId = null;
        if (following) sceneMgr.setFollowTarget(selectedAgentId);
      }
      syncHudControls();
    }
  });

  syncHudControls();

  // Fixed-timestep 60 Hz physics + 60 FPS WebGL2 render + 10 Hz HUD telemetry refresh
  let lastNow = performance.now();
  let accumulator = 0;
  let hudTimer = 0;
  const fixedDt = 1 / 60;

  const animate = (now: number) => {
    requestAnimationFrame(animate);
    const frameDt = Math.min(0.05, (now - lastNow) / 1000);
    lastNow = now;

    if (playing) {
      accumulator += frameDt * speedMult;
      // Cap substeps per frame to prevent spiral of death at 20x speed
      const maxSteps = Math.min(24, Math.ceil(speedMult * 1.4));
      let steps = 0;
      while (accumulator >= fixedDt && steps < maxSteps) {
        sim.step(fixedDt);
        accumulator -= fixedDt;
        steps++;
      }
      if (steps === maxSteps) accumulator = 0;
    }

    snap = sim.getSnapshot();
    sceneMgr.sync(snap, selectedBrickSlotId ? null : selectedAgentId, frameDt);

    hudTimer += frameDt;
    if (hudTimer >= 0.1) {
      hudTimer = 0;
      const brickObj: DynamicBrickState | null = selectedBrickSlotId
        ? snap.bricks.find((b) => b.slotId === selectedBrickSlotId && !b.collapsed) ??
          snap.bricks.find((b) => b.slotId === selectedBrickSlotId) ??
          null
        : null;
      hud.updateTelemetry(snap, selectedAgentId, brickObj);
    }
  };

  requestAnimationFrame(animate);
}

void bootstrap();
