import './styles.css';
import { FRAMING_CAMERA_PRESETS } from './roomSpec.ts';
import { FramingSceneManager } from './renderer/scene.ts';
import { FramingAssemblySimulation } from './simulation.ts';
import type { FramingSimMode, FramingSnapshot, Vec3 } from './types.ts';
import { FramingHud } from './ui/hud.ts';

declare global {
  interface Window {
    __FRAMING_DEMO__?: {
      getSnapshot: () => FramingSnapshot | null;
      setMode: (m: FramingSimMode) => Promise<void>;
      setSpeed: (s: number) => void;
      setCamera: (idx: number, smooth?: boolean) => void;
      setCameraLookAt: (pos: Vec3, target: Vec3, smooth?: boolean) => void;
      setPostFx: (enabled: boolean) => void;
      setManualRender: (manual: boolean) => void;
      renderManualStep: (simDtSec: number, renderDtSec?: number) => FramingSnapshot | null;
      stepSeconds: (sec: number) => void;
      triggerShove: () => boolean;
    };
  }
}

async function bootstrap(): Promise<void> {
  const app = document.getElementById('app');
  if (!app) return;

  app.innerHTML = `
    <div class="app-shell">
      <div class="viewport-canvas" id="fr-viewport"></div>
      <div class="hud-layer" id="fr-hud"></div>
    </div>
  `;

  const viewport = document.getElementById('fr-viewport')!;
  const hudRoot = document.getElementById('fr-hud')!;

  const sceneMgr = new FramingSceneManager(viewport);

  let mode: FramingSimMode = 'FULL_RECOVERY';
  let playing = true;
  let speed = 2; // Brisk default so every stud, screw, tilt-up, anchor & proof-load plays vividly!
  let shoveMode = false;
  let sim: FramingAssemblySimulation | null = null;
  let latestSnap: FramingSnapshot | null = null;

  const hud = new FramingHud(hudRoot, {
    onSelectMode: (m) => {
      void loadMode(m);
    },
    onTogglePlay: () => {
      playing = !playing;
      syncHudControls();
    },
    onSetSpeed: (mult) => {
      speed = mult;
      syncHudControls();
    },
    onReset: () => {
      void loadMode(mode);
    },
    onCameraPreset: (pos, target) => {
      sceneMgr.flyTo(pos, target);
    },
    onToggleOption: (opt, val) => {
      sceneMgr.setOption(opt, val);
      syncHudControls();
    },
    onShoveFrame: () => {
      sim?.triggerLateralShove({ x: -1, y: 0, z: 0.25 }, undefined, 600);
    },
    onNudgeStud: () => {
      sim?.nudgeNextApronStud();
    },
    onPopScrew: () => {
      sim?.injectFastenerFault();
    },
    onToggleShoveMode: () => {
      shoveMode = !shoveMode;
      sceneMgr.setShoveMode(shoveMode);
      syncHudControls();
    },
  });

  sceneMgr.setShoveClickHandler((dirWorld, hitPoint) => {
    sim?.triggerLateralShove(dirWorld, hitPoint, 600);
  });

  function syncHudControls(): void {
    hud.syncControls({
      playing,
      speed,
      mode,
      postFx: sceneMgr.isPostFxEnabled(),
      shoveMode,
    });
  }

  async function loadMode(nextMode: FramingSimMode): Promise<void> {
    mode = nextMode;
    playing = true;
    sim?.dispose();
    sim = await FramingAssemblySimulation.create(mode);
    latestSnap = sim.getSnapshot();
    sceneMgr.sync(latestSnap, 1 / 60);
    hud.update(latestSnap);
    syncHudControls();
  }

  // Keyboard shortcuts: Space play/pause, R reset, 1-7 cameras, B shove, S nudge stud, K pop screw
  window.addEventListener('keydown', (ev) => {
    if (ev.target instanceof HTMLInputElement || ev.target instanceof HTMLTextAreaElement) return;
    if (ev.code === 'Space') {
      ev.preventDefault();
      playing = !playing;
      syncHudControls();
    } else if (ev.key === 'r' || ev.key === 'R') {
      void loadMode(mode);
    } else if (ev.key === 'b' || ev.key === 'B') {
      sim?.triggerLateralShove({ x: -1, y: 0, z: 0.2 }, undefined, 600);
    } else if (ev.key === 's' || ev.key === 'S') {
      sim?.nudgeNextApronStud();
    } else if (ev.key === 'k' || ev.key === 'K') {
      sim?.injectFastenerFault();
    } else {
      const idx = Number(ev.key) - 1;
      if (idx >= 0 && idx < FRAMING_CAMERA_PRESETS.length) {
        const cam = FRAMING_CAMERA_PRESETS[idx];
        sceneMgr.flyTo(cam.pos, cam.target);
      }
    }
  });

  await loadMode('FULL_RECOVERY');

  let manualRender = false;
  let manualTickRemainder = 0;

  window.__FRAMING_DEMO__ = {
    getSnapshot: () => latestSnap,
    setMode: async (m) => {
      manualTickRemainder = 0;
      await loadMode(m);
    },
    setSpeed: (s) => {
      speed = s;
      syncHudControls();
    },
    setCamera: (idx, smooth = true) => {
      const cam = FRAMING_CAMERA_PRESETS[idx];
      if (cam) sceneMgr.flyTo(cam.pos, cam.target, smooth);
    },
    setCameraLookAt: (pos, target, smooth = true) => {
      sceneMgr.flyTo(pos, target, smooth);
    },
    setPostFx: (enabled) => {
      sceneMgr.setOption('postFx', enabled);
      syncHudControls();
    },
    setManualRender: (manual) => {
      manualRender = manual;
    },
    renderManualStep: (simDtSec, renderDtSec = 1 / 20) => {
      if (!sim) return null;
      const totalTicks = simDtSec * 60 + manualTickRemainder;
      const wholeTicks = Math.floor(totalTicks);
      manualTickRemainder = totalTicks - wholeTicks;
      for (let i = 0; i < wholeTicks; i++) sim.stepFixed();
      latestSnap = sim.getSnapshot();
      sceneMgr.sync(latestSnap, renderDtSec);
      hud.update(latestSnap);
      sceneMgr.render();
      return latestSnap;
    },
    stepSeconds: (sec) => {
      if (!sim) return;
      const ticks = Math.round(sec * 60);
      for (let i = 0; i < ticks; i++) sim.stepFixed();
      latestSnap = sim.getSnapshot();
      sceneMgr.sync(latestSnap, 1 / 60);
      hud.update(latestSnap);
      sceneMgr.render();
    },
    triggerShove: () => Boolean(sim?.triggerLateralShove({ x: -1, y: 0, z: 0 }, undefined, 600)),
  };

  let lastTime = performance.now();
  let hudAccum = 0;

  function frame(now: number): void {
    requestAnimationFrame(frame);
    if (manualRender) {
      lastTime = now;
      return;
    }
    const dt = Math.min(0.05, Math.max(0.001, (now - lastTime) / 1000));
    lastTime = now;

    if (sim) {
      if (playing) {
        sim.update(dt, speed);
      }
      latestSnap = sim.getSnapshot();
      sceneMgr.sync(latestSnap, dt);
      sceneMgr.render();

      hudAccum += dt;
      if (hudAccum >= 0.08) {
        hudAccum = 0;
        hud.update(latestSnap);
      }
    }
  }

  requestAnimationFrame(frame);
}

void bootstrap();
