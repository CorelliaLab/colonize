import './styles.css';
import { CollectiveSceneManager } from './renderer/scene.ts';
import { CollectiveSimulation } from './simulation.ts';
import type { FaultMode, ScenarioId, Vec3 } from './types.ts';
import { CollectiveHud } from './ui/hud.ts';

function resolveInitialScenario(): ScenarioId {
  const hash = window.location.hash.replace(/^#/, '').toUpperCase();
  if (
    hash === 'FLAT_PACK' ||
    hash === 'BATHROOM' ||
    hash === 'WET_WALL' ||
    hash === 'POWER_DROP' ||
    hash === 'SEWAGE_UTILITY'
  ) {
    return hash;
  }
  return 'BATHROOM';
}

function bootstrap(): void {
  const viewportEl = document.getElementById('viewport')!;
  const hudRootEl = document.getElementById('hud-root')!;

  const sim = new CollectiveSimulation(resolveInitialScenario(), 'NONE');
  const sceneMgr = new CollectiveSceneManager(viewportEl);

  let snap = sim.getSnapshot();
  sceneMgr.loadScenario(sim.getBlueprint(), snap);

  let playing = true;
  let speedMult = 2;
  let following = false;
  let selectedRobotId: string | null = snap.robots[0]?.id ?? null;
  let selectedPartId: string | null = null;

  const hud = new CollectiveHud(hudRootEl, {
    onSelectScenario(id: ScenarioId) {
      sim.reset(id, 'NONE');
      snap = sim.getSnapshot();
      sceneMgr.loadScenario(sim.getBlueprint(), snap);
      selectedRobotId = snap.robots[0]?.id ?? null;
      selectedPartId = null;
      following = false;
      playing = true;
      history.replaceState(null, '', `#${id.toLowerCase()}`);
      syncControls();
      hud.showToast(`${snap.scenario.code}: ${snap.scenario.title}`);
    },
    onSelectFaultMode(mode: FaultMode) {
      sim.reset(sim.getScenarioId(), mode);
      snap = sim.getSnapshot();
      sceneMgr.loadScenario(sim.getBlueprint(), snap);
      selectedPartId = null;
      playing = true;
      speedMult = mode === 'NONE' ? 2 : 4;
      syncControls();
      hud.showToast(
        mode === 'NONE'
          ? 'Nominal engineering spec restored.'
          : `Fault Ablation armed (${mode}) — watch SiteOS QA catch & rework!`,
      );
    },
    onTogglePlay() {
      playing = !playing;
      syncControls();
    },
    onSetSpeed(mult: number) {
      speedMult = mult;
      syncControls();
    },
    onReset() {
      sim.reset(sim.getScenarioId(), sim.getFaultMode());
      snap = sim.getSnapshot();
      sceneMgr.loadScenario(sim.getBlueprint(), snap);
      selectedPartId = null;
      following = false;
      syncControls();
      hud.showToast(`Reset ${snap.scenario.shortTitle} — SiteOS DAG restarting.`);
    },
    onSelectRobot(robotId: string) {
      selectedRobotId = robotId;
      selectedPartId = null;
      if (following) sceneMgr.setFollowRobot(robotId);
      syncControls();
    },
    onToggleFollow() {
      following = !following;
      sceneMgr.setFollowRobot(following ? selectedRobotId : null);
      syncControls();
    },
    onCameraPreset(pos: Vec3, target: Vec3) {
      following = false;
      sceneMgr.setCameraView(pos, target, true);
      syncControls();
    },
    onToggleGhosts(enabled: boolean) {
      sceneMgr.setOverlayFlags({ showGhosts: enabled });
    },
    onToggleOverlays(enabled: boolean) {
      sceneMgr.setOverlayFlags({ showOverlays: enabled });
    },
    onTogglePostFx(enabled: boolean) {
      sceneMgr.setPostFxEnabled(enabled);
      syncControls();
    },
  });

  const syncControls = () => {
    hud.syncControls({
      playing,
      speed: speedMult,
      following,
      postFx: sceneMgr.getPostFxEnabled(),
      snap: sim.getSnapshot(),
    });
  };

  // Click-to-inspect any robot or installed architectural/MEP part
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
    if (hit.pickKind === 'ROBOT') {
      selectedRobotId = hit.pickId;
      selectedPartId = null;
      if (following) sceneMgr.setFollowRobot(hit.pickId);
    } else {
      selectedPartId = hit.pickId;
      following = false;
      sceneMgr.setFollowRobot(null);
    }
    syncControls();
  });

  syncControls();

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
      const maxSteps = Math.min(18, Math.ceil(speedMult * 2));
      let steps = 0;
      while (accumulator >= fixedDt && steps < maxSteps) {
        sim.step(fixedDt);
        accumulator -= fixedDt;
        steps++;
      }
      if (steps === maxSteps) accumulator = 0;
    }

    snap = sim.getSnapshot();
    sceneMgr.sync(snap, selectedPartId ? null : selectedRobotId, selectedPartId, frameDt);

    hudTimer += frameDt;
    if (hudTimer >= 0.1) {
      hudTimer = 0;
      const pickedPart = selectedPartId ? snap.parts.find((p) => p.id === selectedPartId) ?? null : null;
      hud.updateTelemetry(snap, selectedRobotId, pickedPart);
    }
  };

  requestAnimationFrame(animate);
}

bootstrap();
