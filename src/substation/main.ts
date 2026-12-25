import './styles.css';
import { SubstationSceneRenderer } from './renderer/scene.ts';
import { SubstationAssemblySimulation } from './simulation.ts';
import type { SubstationSimMode } from './types.ts';
import { SubstationHud } from './ui/hud.ts';

async function bootstrap(): Promise<void> {
  const viewport = document.getElementById('viewport')!;
  const hudRoot = document.getElementById('hud-root')!;

  const params = new URLSearchParams(window.location.search);
  const initialMode = (params.get('mode') as SubstationSimMode | null) ?? 'FULL_RECOVERY';

  const renderer = new SubstationSceneRenderer(viewport);
  let sim = await SubstationAssemblySimulation.create(initialMode);
  let paused = false;
  let speed = 1;
  let activeMode: SubstationSimMode = initialMode;

  const hud = new SubstationHud(hudRoot, {
    onTogglePause: () => {
      paused = !paused;
      hud.syncButtonStates(paused, renderer.isAutoFollow(), renderer.isFlirMode());
    },
    onSetSpeed: (mult) => {
      speed = mult;
    },
    onReset: async () => {
      sim.dispose();
      sim = await SubstationAssemblySimulation.create(activeMode);
      paused = false;
      renderer.setAutoFollow(true);
      hud.syncButtonStates(paused, renderer.isAutoFollow(), renderer.isFlirMode());
    },
    onChangeMode: async (mode) => {
      activeMode = mode;
      sim.dispose();
      sim = await SubstationAssemblySimulation.create(mode);
      paused = false;
      renderer.setAutoFollow(true);
      hud.syncButtonStates(paused, renderer.isAutoFollow(), renderer.isFlirMode());
    },
    onToggleAutoFollow: () => {
      renderer.setAutoFollow(!renderer.isAutoFollow());
      hud.syncButtonStates(paused, renderer.isAutoFollow(), renderer.isFlirMode());
    },
    onToggleFlir: () => {
      renderer.setFlirMode(!renderer.isFlirMode());
      hud.syncButtonStates(paused, renderer.isAutoFollow(), renderer.isFlirMode());
    },
    onSelectCamera: (id) => {
      renderer.applyCameraPreset(id, true);
      hud.syncButtonStates(paused, renderer.isAutoFollow(), renderer.isFlirMode());
    },
    onInjectHotspot: () => {
      sim.injectLooseBusBoltHotspot();
      renderer.setFlirMode(true);
      renderer.applyCameraPreset('FOCUS_LV_BUSWAY', true);
      hud.syncButtonStates(paused, renderer.isAutoFollow(), renderer.isFlirMode());
    },
    onRepairHotspot: () => {
      sim.repairHotspotBolt();
    },
    onDropLoad: () => {
      sim.dropActiveLoadGravityTest();
      renderer.applyCameraPreset('FOCUS_CENTER_CLOSE', true);
      hud.syncButtonStates(paused, renderer.isAutoFollow(), renderer.isFlirMode());
    },
    onTriggerWindGust: () => {
      sim.triggerWindGust();
    },
    onDropBarricade: () => {
      sim.dropBarricadeInActivePath();
    },
    onPerturbLaydown: () => {
      sim.perturbLaydownYard();
    },
  });

  // Expose lightweight debug hook for automated browser visual QA
  (window as unknown as Record<string, unknown>).__substationDemo = {
    getSnapshot: () => sim.getSnapshot(),
    stepSeconds: (sec: number) => {
      const n = Math.ceil(sec * 60);
      for (let i = 0; i < n; i++) sim.stepFixed();
    },
    setFocus: (id: Parameters<SubstationSceneRenderer['applyCameraPreset']>[0]) => {
      renderer.applyCameraPreset(id, true);
    },
    setFlir: (on: boolean) => {
      renderer.setFlirMode(on);
      hud.syncButtonStates(paused, renderer.isAutoFollow(), renderer.isFlirMode());
    },
    injectHotspot: () => sim.injectLooseBusBoltHotspot(),
    repairHotspot: () => sim.repairHotspotBolt(),
    triggerWindGust: () => sim.triggerWindGust(),
    dropBarricade: () => sim.dropBarricadeInActivePath(),
    perturbLaydown: (seed?: number) => sim.perturbLaydownYard(seed),
    dropLoad: () => sim.dropActiveLoadGravityTest(),
    setMode: async (m: SubstationSimMode) => {
      activeMode = m;
      sim.dispose();
      sim = await SubstationAssemblySimulation.create(m);
    },
  };

  hud.syncButtonStates(paused, renderer.isAutoFollow(), renderer.isFlirMode());

  let lastTs = performance.now();
  let hudAccum = 0;
  const tick = (now: number) => {
    const dt = Math.min(0.05, Math.max(0.001, (now - lastTs) / 1000));
    lastTs = now;
    if (!paused) {
      sim.update(dt, speed);
    }
    const snap = sim.getSnapshot();
    renderer.render(snap, dt);

    hudAccum += dt;
    if (hudAccum >= 0.08) {
      hudAccum = 0;
      hud.update(snap);
      hud.syncButtonStates(paused, renderer.isAutoFollow(), renderer.isFlirMode());
    }
    requestAnimationFrame(tick);
  };

  hud.update(sim.getSnapshot());
  requestAnimationFrame(tick);
}

void bootstrap();
