import './styles.css';
import { CAMERA_PRESETS } from './cabinetSpec.ts';
import { FlatpackSceneManager } from './renderer/scene.ts';
import { FlatpackAssemblySimulation } from './simulation.ts';
import type { SimMode, Vec3 } from './types.ts';
import { FlatpackHud } from './ui/hud.ts';

function resolveInitialMode(): SimMode {
  const hash = window.location.hash.replace(/^#/, '').toUpperCase();
  if (hash === 'NOMINAL' || hash === 'NAIVE_COLLAPSE' || hash === 'INLINE_BLOCKED' || hash === 'FULL_RECOVERY') {
    return hash;
  }
  return 'FULL_RECOVERY';
}

async function bootstrap(): Promise<void> {
  const viewportEl = document.getElementById('viewport')!;
  const hudRootEl = document.getElementById('hud-root')!;

  const initialMode = resolveInitialMode();
  const sim = await FlatpackAssemblySimulation.create(initialMode);
  const sceneMgr = new FlatpackSceneManager(viewportEl);

  let playing = true;
  let speedMult = 2;

  const hud = new FlatpackHud(hudRootEl, {
    onSelectMode(mode: SimMode) {
      sim.reset(mode);
      playing = true;
      speedMult = mode === 'NAIVE_COLLAPSE' ? 1 : 2;
      history.replaceState(null, '', `#${mode.toLowerCase()}`);
      syncControls();
      hud.update(sim.getSnapshot());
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
      sim.reset(sim.getMode());
      playing = true;
      syncControls();
      hud.update(sim.getSnapshot());
    },
    onCameraPreset(pos: Vec3, target: Vec3) {
      sceneMgr.setCameraPreset(pos, target, true);
    },
    onToggleOption(opt, val) {
      sceneMgr.setOptions({ [opt]: val });
      if (opt === 'postFx') syncControls();
    },
    onBumpWorkpiece() {
      sim.bumpWorkpiece();
      playing = true;
      syncControls();
      hud.update(sim.getSnapshot());
    },
    onScrambleNextPanel() {
      sim.scrambleNextPanel();
      playing = true;
      syncControls();
      hud.update(sim.getSnapshot());
    },
    onKnockScrew() {
      sim.knockActiveScrew();
      playing = true;
      syncControls();
      hud.update(sim.getSnapshot());
    },
    onToggleBumpMode() {
      sceneMgr.setBumpMode(!sceneMgr.getBumpMode());
      syncControls();
    },
  });

  // Direct 3D Shift+Click (or Click-to-Bump mode) panel shoving!
  sceneMgr.setBumpClickHandler((panelId, dirWorld, hitPoint) => {
    sim.bumpWorkpiece(panelId, dirWorld, hitPoint);
    playing = true;
    syncControls();
    hud.update(sim.getSnapshot());
  });

  const syncControls = () => {
    hud.syncControls({
      playing,
      speed: speedMult,
      mode: sim.getMode(),
      postFx: sceneMgr.getPostFxEnabled(),
      bumpMode: sceneMgr.getBumpMode(),
    });
  };
  syncControls();

  // Keyboard shortcuts for smooth demos (Space = Play/Pause, R = Reset, B/S/K = Disturbances, 1-6 = Camera presets)
  window.addEventListener('keydown', (ev) => {
    if (ev.target instanceof HTMLInputElement || ev.target instanceof HTMLTextAreaElement) return;
    const k = ev.key.toLowerCase();
    if (ev.code === 'Space') {
      ev.preventDefault();
      playing = !playing;
      syncControls();
    } else if (k === 'r') {
      sim.reset(sim.getMode());
      playing = true;
      syncControls();
    } else if (k === 'b') {
      sim.bumpWorkpiece();
      playing = true;
      syncControls();
      hud.update(sim.getSnapshot());
    } else if (k === 's') {
      sim.scrambleNextPanel();
      playing = true;
      syncControls();
      hud.update(sim.getSnapshot());
    } else if (k === 'k') {
      sim.knockActiveScrew();
      playing = true;
      syncControls();
      hud.update(sim.getSnapshot());
    } else if (ev.key >= '1' && ev.key <= '6') {
      const preset = CAMERA_PRESETS[Number(ev.key) - 1];
      if (preset) sceneMgr.setCameraPreset(preset.pos, preset.target, true);
    }
  });

  let lastTs = performance.now();
  let hudAccum = 0;

  const frame = (now: number) => {
    const rawDt = Math.min(0.05, Math.max(0.001, (now - lastTs) / 1000));
    lastTs = now;

    if (playing) {
      sim.step(rawDt * speedMult);
    }

    const snap = sim.getSnapshot();
    sceneMgr.sync(snap, rawDt);

    hudAccum += rawDt;
    if (hudAccum >= 0.08) {
      hudAccum = 0;
      hud.update(snap);
    }

    requestAnimationFrame(frame);
  };

  hud.update(sim.getSnapshot());
  requestAnimationFrame(frame);
}

void bootstrap();
