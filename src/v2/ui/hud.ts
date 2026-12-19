import 'uplot/dist/uPlot.min.css';
import uPlot from 'uplot';
import type { CameraPresetId } from '../renderer/scene.ts';
import type {
  DynamicBrickState,
  ElevationModeId,
  EnvironmentTheme,
  GravityPreset,
  InteractionTool,
  PolicyMode,
  SimSnapshot,
} from '../types.ts';

export interface HudCallbacks {
  onTogglePlay: () => void;
  onSetSpeed: (mult: number) => void;
  onReset: () => void;
  onSetElevationMode: (mode: ElevationModeId) => void;
  onSetPolicyMode: (mode: PolicyMode) => void;
  onRunNaiveCollapseDemo: () => void;
  onSetAntiSway: (enabled: boolean) => void;
  onSetGravity: (preset: GravityPreset) => void;
  onSetTheme: (theme: EnvironmentTheme) => void;
  onSetRoverCount: (count: number) => void;
  onSetOverlays: (opts: { showGhosts?: boolean; showOverlays?: boolean; showLabels?: boolean }) => void;
  onSetTool: (tool: InteractionTool) => void;
  onSelectAgent: (agentId: string) => void;
  onToggleFollow: () => void;
  onCameraPreset: (preset: CameraPresetId) => void;
  onKnockOutBrick: (slotId: string) => void;
  onToggleRoverFault: (roverId: string) => void;
}

/**
 * Aerospace HUD & Click-Any-Agent xSwarm Mind Inspector (Monograph 06):
 *   - Top telemetry & playback bar with Monograph Reader + Legacy v1 links
 *   - Live xSwarm Mind Inspector card (plain-English decision trace + guard checklist + brick inspection)
 *   - Interactive Perturbation dock (Inspect / Knock Out Brick / Toggle Rover Fault) + Camera Presets
 *   - Right Control & Live uPlot Telemetry Drawer (Elevation Mode, Ablations, Dual Studio, Charts)
 */
export class ColonizeHud {
  private root: HTMLElement;
  private cb: HudCallbacks;

  private btnPlay!: HTMLButtonElement;
  private kpiProgress!: HTMLElement;
  private kpiCollapses!: HTMLElement;
  private kpiTilt!: HTMLElement;
  private kpiDynamicLabel!: HTMLElement;
  private kpiDynamicVal!: HTMLElement;
  private kpiShelter!: HTMLElement;

  private mindChips!: HTMLElement;
  private mindContent!: HTMLElement;
  private dockHint!: HTMLElement;
  private rightDrawer!: HTMLElement;
  private btnToggleDrawer!: HTMLButtonElement;
  private toastEl!: HTMLElement;
  private toastTimer = 0;

  private speedButtons = new Map<number, HTMLButtonElement>();
  private toolButtons = new Map<InteractionTool, HTMLButtonElement>();
  private btnFollow!: HTMLButtonElement;
  private btnModeCrane!: HTMLButtonElement;
  private btnModeCdpr!: HTMLButtonElement;
  private btnPolSafe!: HTMLButtonElement;
  private btnPolNaive!: HTMLButtonElement;
  private btnSwayOn!: HTMLButtonElement;
  private btnSwayOff!: HTMLButtonElement;
  private swayRow!: HTMLElement;
  private btnGravLunar!: HTMLButtonElement;
  private btnGravEarth!: HTMLButtonElement;
  private btnEnvLunar!: HTMLButtonElement;
  private btnEnvLab!: HTMLButtonElement;
  private roverSlider!: HTMLInputElement;
  private roverCountVal!: HTMLElement;

  private progressChart!: uPlot;
  private dynamicsChart!: uPlot;
  private dynamicsCaptionTitle!: HTMLElement;

  constructor(root: HTMLElement, callbacks: HudCallbacks) {
    this.root = root;
    this.cb = callbacks;
    this.mountDom();
    this.mountCharts();
  }

  private mountDom(): void {
    this.root.innerHTML = `
      <header class="topbar hud-panel">
        <div class="topbar-left">
          <div class="brand-block">
            <span class="brand-kicker">COLONIZE // VERSION 1.1 ARCHIVE</span>
            <span class="brand-title">Corbelled Lunar Vault Swarm</span>
          </div>
          <button type="button" class="btn primary" id="btn-play">Pause</button>
          <div class="seg-group" id="speed-group">
            <button type="button" class="seg-btn" data-speed="1">1×</button>
            <button type="button" class="seg-btn active" data-speed="3">3×</button>
            <button type="button" class="seg-btn" data-speed="8">8×</button>
            <button type="button" class="seg-btn" data-speed="20">20×</button>
          </div>
          <button type="button" class="btn" id="btn-reset">Reset</button>
        </div>

        <div class="topbar-center">
          <div class="kpi-strip">
            <div class="kpi-pill">
              <span class="kpi-label">Vault Bricks</span>
              <span class="kpi-val" id="kpi-progress">0 / 64</span>
            </div>
            <div class="kpi-pill">
              <span class="kpi-label">Collapses</span>
              <span class="kpi-val ok" id="kpi-collapses">0</span>
            </div>
            <div class="kpi-pill">
              <span class="kpi-label">Max Tilt</span>
              <span class="kpi-val ok" id="kpi-tilt">0.0°</span>
            </div>
            <div class="kpi-pill">
              <span class="kpi-label" id="kpi-dyn-label">Payload Sway</span>
              <span class="kpi-val" id="kpi-dyn-val">0.0°</span>
            </div>
            <div class="kpi-pill">
              <span class="kpi-label">Shelter Pass</span>
              <span class="kpi-val" id="kpi-shelter">PENDING</span>
            </div>
          </div>
        </div>

        <div class="topbar-right">
          <a href="../index.html" class="btn primary" title="Return to latest Colonize v2 Industrialized Collective">← v2</a>
          <a href="../monographs.html#v1/00-index" class="btn" id="link-monographs">v1 Docs</a>
          <a href="./voxel.html" class="btn" title="Archived v1.0 underground voxel moonbase">v1.0 Voxel</a>
          <button type="button" class="btn" id="btn-toggle-drawer">Controls</button>
        </div>
      </header>

      <div class="toast-banner" id="hud-toast"></div>

      <div class="hud-body">
        <div class="left-dock">
          <section class="mind-card hud-panel" aria-label="xSwarm Mind Inspector">
            <div class="mind-header">
              <span class="mind-kicker">xSwarm Mind Inspector</span>
              <button type="button" class="btn" id="btn-follow" style="padding:2px 7px;font-size:10.5px;">Follow Cam</button>
            </div>
            <div class="agent-chips" id="mind-chips"></div>
            <div id="mind-content"></div>
          </section>

          <section class="dock-strip hud-panel" aria-label="Interactive Tools and Cameras">
            <div class="dock-row">
              <button type="button" class="btn active" id="tool-inspect">Inspect</button>
              <button type="button" class="btn" id="tool-knockout">Knock Out Brick</button>
              <button type="button" class="btn" id="tool-fault">Toggle Rover Fault</button>
            </div>
            <div class="dock-hint" id="dock-hint">
              Click any rover, crane/CDPR, or placed brick in 3D to inspect live local perception & Rapier3D statics.
            </div>
            <div class="dock-row">
              <button type="button" class="seg-btn active" data-cam="OVERVIEW">Overview</button>
              <button type="button" class="seg-btn" data-cam="VAULT_TUNNEL">Vault Tunnel</button>
              <button type="button" class="seg-btn" data-cam="TRANSFER_PAD">Transfer Pad</button>
              <button type="button" class="seg-btn" data-cam="LIFTER">Crane / CDPR</button>
              <button type="button" class="seg-btn" data-cam="TOP_DOWN">Top</button>
            </div>
          </section>
        </div>

        <aside class="right-drawer hud-panel" id="right-drawer" aria-label="Simulation Controls and Telemetry">
          <div class="section-block">
            <div class="section-title">
              <span>1. Elevation Paradigm (Zero Climbing)</span>
            </div>
            <div class="mode-grid">
              <button type="button" class="mode-card active" id="btn-mode-crane">
                <strong>LSMS Slewing Crane</strong>
                <span>Flat shuttles + NASA cable-stayed jib & regolith ballast</span>
              </button>
              <button type="button" class="mode-card" id="btn-mode-cdpr">
                <strong>Hanging 8-Cable CDPR</strong>
                <span>NIST RoboCrane / CaRLO 6-DOF live tension heatmap</span>
              </button>
            </div>
          </div>

          <div class="section-block">
            <div class="section-title">
              <span>2. Live Physics Ablations</span>
            </div>
            <div class="control-row">
              <label>Masonry Ordering</label>
              <div class="seg-group">
                <button type="button" class="seg-btn active" id="btn-pol-safe">Safe DAG</button>
                <button type="button" class="seg-btn" id="btn-pol-naive">Naive Greedy</button>
              </div>
            </div>
            <div class="control-row" id="sway-control-row">
              <label>ZVD Anti-Sway Shaper</label>
              <div class="seg-group">
                <button type="button" class="seg-btn active" id="btn-sway-on">ZVD ON</button>
                <button type="button" class="seg-btn" id="btn-sway-off">OFF (Swing!)</button>
              </div>
            </div>
            <div class="control-row">
              <label>Gravity Regime</label>
              <div class="seg-group">
                <button type="button" class="seg-btn active" id="btn-grav-lunar">Lunar 1.62</button>
                <button type="button" class="seg-btn" id="btn-grav-earth">Earth 9.81</button>
              </div>
            </div>
            <button type="button" class="btn warn" id="btn-demo-collapse" style="width:100%;">
              Demo: Watch Naive Counterweight Collapse
            </button>
          </div>

          <div class="section-block">
            <div class="section-title">
              <span>3. Swarm & Studio Environment</span>
            </div>
            <div class="control-row">
              <label>Visual Studio</label>
              <div class="seg-group">
                <button type="button" class="seg-btn active" id="btn-env-lunar">Lunar Pole</button>
                <button type="button" class="seg-btn" id="btn-env-lab">Tabletop Lab</button>
              </div>
            </div>
            <div class="control-row">
              <label>Flat Shuttle Rovers</label>
              <div class="slider-wrap">
                <input type="range" id="slider-rovers" min="2" max="8" step="1" value="4" />
                <span id="rover-count-val" style="font-family:var(--font-mono);width:16px;text-align:right;">4</span>
              </div>
            </div>
            <div class="checkbox-row">
              <label><input type="checkbox" id="chk-ghosts" checked /> Ghosts</label>
              <label><input type="checkbox" id="chk-overlays" checked /> xSwarm Rays</label>
              <label><input type="checkbox" id="chk-labels" checked /> Badges</label>
            </div>
          </div>

          <div class="section-block">
            <div class="section-title">
              <span>4. Live Telemetry (uPlot)</span>
            </div>
            <div class="chart-box">
              <div class="chart-caption">
                <span><i class="legend-dot" style="background:#38bdf8"></i>Stable Bricks</span>
                <span><i class="legend-dot" style="background:#ef4444"></i>Collapses</span>
              </div>
              <div id="chart-progress"></div>
            </div>
            <div class="chart-box">
              <div class="chart-caption">
                <span id="chart-dyn-title"><i class="legend-dot" style="background:#f59e0b"></i>Crane Swing (°)</span>
                <span><i class="legend-dot" style="background:#10b981"></i>Pad Buffer</span>
              </div>
              <div id="chart-dynamics"></div>
            </div>
          </div>
        </aside>
      </div>
    `;

    this.btnPlay = this.root.querySelector('#btn-play')!;
    this.kpiProgress = this.root.querySelector('#kpi-progress')!;
    this.kpiCollapses = this.root.querySelector('#kpi-collapses')!;
    this.kpiTilt = this.root.querySelector('#kpi-tilt')!;
    this.kpiDynamicLabel = this.root.querySelector('#kpi-dyn-label')!;
    this.kpiDynamicVal = this.root.querySelector('#kpi-dyn-val')!;
    this.kpiShelter = this.root.querySelector('#kpi-shelter')!;

    this.mindChips = this.root.querySelector('#mind-chips')!;
    this.mindContent = this.root.querySelector('#mind-content')!;
    this.dockHint = this.root.querySelector('#dock-hint')!;
    this.rightDrawer = this.root.querySelector('#right-drawer')!;
    this.btnToggleDrawer = this.root.querySelector('#btn-toggle-drawer')!;
    this.toastEl = this.root.querySelector('#hud-toast')!;

    this.btnFollow = this.root.querySelector('#btn-follow')!;
    this.btnModeCrane = this.root.querySelector('#btn-mode-crane')!;
    this.btnModeCdpr = this.root.querySelector('#btn-mode-cdpr')!;
    this.btnPolSafe = this.root.querySelector('#btn-pol-safe')!;
    this.btnPolNaive = this.root.querySelector('#btn-pol-naive')!;
    this.btnSwayOn = this.root.querySelector('#btn-sway-on')!;
    this.btnSwayOff = this.root.querySelector('#btn-sway-off')!;
    this.swayRow = this.root.querySelector('#sway-control-row')!;
    this.btnGravLunar = this.root.querySelector('#btn-grav-lunar')!;
    this.btnGravEarth = this.root.querySelector('#btn-grav-earth')!;
    this.btnEnvLunar = this.root.querySelector('#btn-env-lunar')!;
    this.btnEnvLab = this.root.querySelector('#btn-env-lab')!;
    this.roverSlider = this.root.querySelector('#slider-rovers')!;
    this.roverCountVal = this.root.querySelector('#rover-count-val')!;
    this.dynamicsCaptionTitle = this.root.querySelector('#chart-dyn-title')!;

    this.btnPlay.addEventListener('click', () => this.cb.onTogglePlay());
    this.root.querySelector('#btn-reset')!.addEventListener('click', () => this.cb.onReset());

    this.root.querySelectorAll<HTMLButtonElement>('#speed-group button').forEach((b) => {
      const sp = Number(b.dataset.speed);
      this.speedButtons.set(sp, b);
      b.addEventListener('click', () => this.cb.onSetSpeed(sp));
    });

    this.btnToggleDrawer.addEventListener('click', () => {
      this.rightDrawer.classList.toggle('collapsed');
    });

    this.btnFollow.addEventListener('click', () => this.cb.onToggleFollow());

    const wireTool = (id: string, tool: InteractionTool) => {
      const el = this.root.querySelector<HTMLButtonElement>(id)!;
      this.toolButtons.set(tool, el);
      el.addEventListener('click', () => this.cb.onSetTool(tool));
    };
    wireTool('#tool-inspect', 'INSPECT');
    wireTool('#tool-knockout', 'KNOCK_OUT');
    wireTool('#tool-fault', 'FAULT_ROVER');

    this.root.querySelectorAll<HTMLButtonElement>('[data-cam]').forEach((b) => {
      b.addEventListener('click', () => {
        this.root.querySelectorAll('[data-cam]').forEach((x) => x.classList.remove('active'));
        b.classList.add('active');
        this.cb.onCameraPreset(b.dataset.cam as CameraPresetId);
      });
    });

    this.btnModeCrane.addEventListener('click', () => this.cb.onSetElevationMode('LSMS_CRANE'));
    this.btnModeCdpr.addEventListener('click', () => this.cb.onSetElevationMode('HANGING_CDPR'));
    this.btnPolSafe.addEventListener('click', () => this.cb.onSetPolicyMode('SAFE_COUNTERWEIGHT'));
    this.btnPolNaive.addEventListener('click', () => this.cb.onSetPolicyMode('NAIVE_GREEDY'));
    this.btnSwayOn.addEventListener('click', () => this.cb.onSetAntiSway(true));
    this.btnSwayOff.addEventListener('click', () => this.cb.onSetAntiSway(false));
    this.btnGravLunar.addEventListener('click', () => this.cb.onSetGravity('LUNAR'));
    this.btnGravEarth.addEventListener('click', () => this.cb.onSetGravity('EARTH'));
    this.btnEnvLunar.addEventListener('click', () => this.cb.onSetTheme('LUNAR_SOUTH_POLE'));
    this.btnEnvLab.addEventListener('click', () => this.cb.onSetTheme('TABLETOP_LAB'));
    this.root.querySelector('#btn-demo-collapse')!.addEventListener('click', () => this.cb.onRunNaiveCollapseDemo());

    this.roverSlider.addEventListener('input', () => {
      const count = Number(this.roverSlider.value);
      this.roverCountVal.textContent = String(count);
      this.cb.onSetRoverCount(count);
    });

    const chkGhosts = this.root.querySelector<HTMLInputElement>('#chk-ghosts')!;
    const chkOverlays = this.root.querySelector<HTMLInputElement>('#chk-overlays')!;
    const chkLabels = this.root.querySelector<HTMLInputElement>('#chk-labels')!;
    chkGhosts.addEventListener('change', () => this.cb.onSetOverlays({ showGhosts: chkGhosts.checked }));
    chkOverlays.addEventListener('change', () => this.cb.onSetOverlays({ showOverlays: chkOverlays.checked }));
    chkLabels.addEventListener('change', () => this.cb.onSetOverlays({ showLabels: chkLabels.checked }));
  }

  private mountCharts(): void {
    const baseAxis = {
      stroke: '#64748b',
      grid: { stroke: 'rgba(148,163,184,0.12)', width: 1 },
      ticks: { stroke: 'rgba(148,163,184,0.18)', width: 1 },
      font: '10px "JetBrains Mono", monospace',
    };

    this.progressChart = new uPlot(
      {
        width: 280,
        height: 82,
        cursor: { show: false },
        legend: { show: false },
        scales: { x: { time: false }, y: { auto: true } },
        axes: [{ ...baseAxis, show: false }, { ...baseAxis, size: 32 }],
        series: [
          {},
          { stroke: '#38bdf8', width: 2, fill: 'rgba(56,189,248,0.12)' },
          { stroke: '#ef4444', width: 1.8 },
        ],
      },
      [[0], [0], [0]],
      this.root.querySelector<HTMLElement>('#chart-progress')!,
    );

    this.dynamicsChart = new uPlot(
      {
        width: 280,
        height: 82,
        cursor: { show: false },
        legend: { show: false },
        scales: { x: { time: false }, y: { auto: true } },
        axes: [{ ...baseAxis, show: false }, { ...baseAxis, size: 32 }],
        series: [
          {},
          { stroke: '#f59e0b', width: 2, fill: 'rgba(245,158,11,0.12)' },
          { stroke: '#10b981', width: 1.6 },
        ],
      },
      [[0], [0], [0]],
      this.root.querySelector<HTMLElement>('#chart-dynamics')!,
    );
  }

  public showToast(msg: string): void {
    this.toastEl.textContent = msg;
    this.toastEl.classList.add('visible');
    window.clearTimeout(this.toastTimer);
    this.toastTimer = window.setTimeout(() => {
      this.toastEl.classList.remove('visible');
    }, 2800);
  }

  public syncControls(state: {
    playing: boolean;
    speed: number;
    tool: InteractionTool;
    following: boolean;
    envTheme: EnvironmentTheme;
    snap: SimSnapshot;
  }): void {
    const { snap } = state;
    this.btnPlay.textContent = state.playing ? 'Pause' : 'Resume';
    for (const [sp, btn] of this.speedButtons.entries()) {
      btn.classList.toggle('active', sp === state.speed);
    }
    for (const [t, btn] of this.toolButtons.entries()) {
      btn.classList.toggle('active', t === state.tool);
      btn.classList.toggle('danger', t === 'KNOCK_OUT' && t === state.tool);
      btn.classList.toggle('warn', t === 'FAULT_ROVER' && t === state.tool);
    }
    this.dockHint.textContent =
      state.tool === 'INSPECT'
        ? 'Click any rover, crane/CDPR, or placed brick in 3D to inspect live local perception & Rapier3D statics.'
        : state.tool === 'KNOCK_OUT'
          ? 'KNOCK-OUT MODE: Click any placed brick in the vault to apply a real Rapier3D ejection impulse & trigger autonomous repair!'
          : 'FAULT MODE: Click any flat-rolling shuttle rover to immobilize/recover it & watch teammates reroute cleanly.';

    this.btnFollow.classList.toggle('active', state.following);
    this.btnModeCrane.classList.toggle('active', snap.config.elevationMode === 'LSMS_CRANE');
    this.btnModeCdpr.classList.toggle('active', snap.config.elevationMode === 'HANGING_CDPR');
    this.btnPolSafe.classList.toggle('active', snap.config.policyMode === 'SAFE_COUNTERWEIGHT');
    this.btnPolNaive.classList.toggle('active', snap.config.policyMode === 'NAIVE_GREEDY');
    this.btnSwayOn.classList.toggle('active', snap.config.antiSwayEnabled);
    this.btnSwayOff.classList.toggle('active', !snap.config.antiSwayEnabled);
    this.swayRow.style.opacity = snap.config.elevationMode === 'LSMS_CRANE' ? '1' : '0.45';
    this.btnGravLunar.classList.toggle('active', snap.config.gravityPreset === 'LUNAR');
    this.btnGravEarth.classList.toggle('active', snap.config.gravityPreset === 'EARTH');
    this.btnEnvLunar.classList.toggle('active', state.envTheme === 'LUNAR_SOUTH_POLE');
    this.btnEnvLab.classList.toggle('active', state.envTheme === 'TABLETOP_LAB');
    this.roverSlider.value = String(snap.config.roverCount);
    this.roverCountVal.textContent = String(snap.config.roverCount);
  }

  private lastChipSignature = '';
  private mindActionBtn!: HTMLButtonElement;
  private mindActionHandler: (() => void) | null = null;

  public updateTelemetry(
    snap: SimSnapshot,
    selectedAgentId: string,
    selectedBrick: DynamicBrickState | null,
  ): void {
    const m = snap.metrics;
    const isCrane = snap.lifter.mode === 'LSMS_CRANE';

    // Top KPIs
    this.kpiProgress.textContent = `${m.stableCount} / ${m.totalSlots}`;
    this.kpiProgress.className = `kpi-val ${m.stableCount === m.totalSlots ? 'ok' : ''}`;

    this.kpiCollapses.textContent = `${m.totalCollapseEvents}${m.repairsCompleted > 0 ? ` (${m.repairsCompleted} fixed)` : ''}`;
    this.kpiCollapses.className = `kpi-val ${m.totalCollapseEvents === 0 ? 'ok' : 'bad'}`;

    this.kpiTilt.textContent = `${m.maxBrickTiltDeg.toFixed(1)}°`;
    this.kpiTilt.className = `kpi-val ${m.maxBrickTiltDeg < 3.0 ? 'ok' : m.maxBrickTiltDeg < 10 ? 'warn' : 'bad'}`;

    if (isCrane) {
      this.kpiDynamicLabel.textContent = 'Payload Sway';
      this.kpiDynamicVal.textContent = `${m.currentPayloadSwingDeg.toFixed(1)}° (pk ${m.peakPayloadSwingDeg.toFixed(0)}°)`;
      this.kpiDynamicVal.className = `kpi-val ${m.currentPayloadSwingDeg < 2.5 ? 'ok' : m.currentPayloadSwingDeg < 8 ? 'warn' : 'bad'}`;
    } else {
      this.kpiDynamicLabel.textContent = '8-Cable Tension';
      this.kpiDynamicVal.textContent = `${m.minCableTensionN.toFixed(0)}–${m.maxCableTensionN.toFixed(0)} N`;
      this.kpiDynamicVal.className = `kpi-val ${snap.lifter.cdpr.wrenchFeasible ? 'ok' : 'bad'}`;
    }

    this.kpiShelter.textContent = m.driveThroughVerified ? 'PASSED ✓' : m.completed ? 'DRIVING...' : 'BUILDING';
    this.kpiShelter.className = `kpi-val ${m.driveThroughVerified ? 'ok' : ''}`;

    // Persistent Agent Selector Chips (rebuild ONLY when roster IDs change; patch classes/LEDs in-place!)
    const chipItems: Array<{ id: string; hex: number }> = [
      { id: snap.lifter.id, hex: snap.lifter.ledColorHex },
      ...snap.rovers.map((r) => ({ id: r.id, hex: r.ledColorHex })),
    ];
    const sig = chipItems.map((c) => c.id).join(',');
    if (sig !== this.lastChipSignature) {
      this.lastChipSignature = sig;
      this.mindChips.innerHTML = '';
      for (const c of chipItems) {
        const btn = document.createElement('button');
        btn.type = 'button';
        btn.className = 'agent-chip';
        btn.dataset.agent = c.id;
        btn.innerHTML = `<span class="led-dot"></span><span>${c.id}</span>`;
        btn.addEventListener('click', () => this.cb.onSelectAgent(c.id));
        this.mindChips.appendChild(btn);
      }
    }
    this.mindChips.querySelectorAll<HTMLButtonElement>('.agent-chip').forEach((btn, idx) => {
      const c = chipItems[idx];
      if (!c) return;
      btn.classList.toggle('active', !selectedBrick && c.id === selectedAgentId);
      const dot = btn.querySelector<HTMLElement>('.led-dot');
      if (dot) dot.style.background = `#${c.hex.toString(16).padStart(6, '0')}`;
    });

    // Ensure persistent action button exists below mindContent so clicks never drop
    if (!this.mindActionBtn) {
      this.mindActionBtn = document.createElement('button');
      this.mindActionBtn.type = 'button';
      this.mindActionBtn.style.width = '100%';
      this.mindActionBtn.addEventListener('click', () => {
        if (this.mindActionHandler) this.mindActionHandler();
      });
      this.mindContent.parentElement!.appendChild(this.mindActionBtn);
    }

    // Mind Inspector Card Content
    if (selectedBrick) {
      const slot = snap.slots.find((s) => s.id === selectedBrick.slotId);
      this.mindContent.innerHTML = `
        <div class="mind-title-row">
          <span class="mind-agent-name">Brick ${selectedBrick.slotId}</span>
          <span class="state-badge">${selectedBrick.role}</span>
        </div>
        <div class="mind-summary">
          Dynamic Rapier3D sintered basalt block (Tier ${slot ? slot.tier : '?'}). ${selectedBrick.collapsed ? 'COLLAPSED — ejected from socket!' : 'Seated in static equilibrium under gravity.'}
        </div>
        <div class="mind-stats-grid">
          <div class="mini-stat"><span>Tilt</span><span>${selectedBrick.tiltDeg.toFixed(2)}°</span></div>
          <div class="mini-stat"><span>Offset</span><span>${(selectedBrick.displacementM * 100).toFixed(1)} cm</span></div>
          <div class="mini-stat"><span>Mass</span><span>${slot ? slot.massKg.toFixed(1) : '20.0'} kg</span></div>
        </div>
      `;
      this.mindActionBtn.style.display = 'inline-flex';
      this.mindActionBtn.className = 'btn danger';
      this.mindActionBtn.textContent = 'Knock Out This Brick (Impulse)';
      const sid = selectedBrick.slotId;
      this.mindActionHandler = () => this.cb.onKnockOutBrick(sid);
    } else if (selectedAgentId === snap.lifter.id) {
      const L = snap.lifter;
      const t = L.trace;
      const ledCol = `#${t.ledColorHex.toString(16).padStart(6, '0')}`;
      const statsHtml = isCrane
        ? `
          <div class="mini-stat"><span>Swing</span><span>${L.crane.swingMagDeg.toFixed(1)}°</span></div>
          <div class="mini-stat"><span>Tip Safety</span><span>${L.crane.tipSafetyFactor.toFixed(1)}×</span></div>
          <div class="mini-stat"><span>Ballast</span><span>${L.crane.counterweightMassKg} kg</span></div>
        `
        : `
          <div class="mini-stat"><span>Min Tension</span><span>${L.cdpr.minTensionN.toFixed(1)} N</span></div>
          <div class="mini-stat"><span>Max Tension</span><span>${L.cdpr.maxTensionN.toFixed(1)} N</span></div>
          <div class="mini-stat"><span>Residual</span><span>${L.cdpr.wrenchResidualN.toFixed(2)} N</span></div>
        `;

      this.mindContent.innerHTML = `
        <div class="mind-title-row">
          <span class="mind-agent-name"><span class="led-dot" style="background:${ledCol}"></span>${L.id}</span>
          <span class="state-badge">${t.fsmState}</span>
        </div>
        <div class="mind-rule">${t.matchedRuleId}</div>
        <div class="mind-summary">${t.summary}</div>
        <div class="guard-list">
          ${t.guardChecks.map((g) => `<div class="guard-item ${g.passed ? 'pass' : 'fail'}">${g.passed ? '✓' : '✗'} ${g.label}</div>`).join('')}
        </div>
        <div class="mind-stats-grid">${statsHtml}</div>
      `;
      this.mindActionBtn.style.display = 'none';
      this.mindActionHandler = null;
    } else {
      const r = snap.rovers.find((x) => x.id === selectedAgentId) ?? snap.rovers[0];
      if (r) {
        const t = r.trace;
        const ledCol = `#${t.ledColorHex.toString(16).padStart(6, '0')}`;
        this.mindContent.innerHTML = `
          <div class="mind-title-row">
            <span class="mind-agent-name"><span class="led-dot" style="background:${ledCol}"></span>${r.id} (Flat z = 0)</span>
            <span class="state-badge">${t.fsmState}</span>
          </div>
          <div class="mind-rule">${t.matchedRuleId}</div>
          <div class="mind-summary">${t.summary}</div>
          <div class="guard-list">
            ${t.guardChecks.map((g) => `<div class="guard-item ${g.passed ? 'pass' : 'fail'}">${g.passed ? '✓' : '✗'} ${g.label}</div>`).join('')}
          </div>
          <div class="mind-stats-grid">
            <div class="mini-stat"><span>Stim / θ</span><span>${r.obs.demandStimulus.toFixed(2)} / ${r.responseThreshold.toFixed(2)}</span></div>
            <div class="mini-stat"><span>Front ToF</span><span>${r.obs.frontObstacleDistM.toFixed(2)} m</span></div>
            <div class="mini-stat"><span>Delivered</span><span>${r.deliveredCount}</span></div>
          </div>
        `;
        this.mindActionBtn.style.display = 'inline-flex';
        this.mindActionBtn.className = `btn ${r.faulted ? 'primary' : 'warn'}`;
        this.mindActionBtn.textContent = r.faulted ? 'Recover This Rover' : 'Inject Wheel Fault (Disable Rover)';
        const rid = r.id;
        this.mindActionHandler = () => this.cb.onToggleRoverFault(rid);
      }
    }

    // Update live uPlot time-series charts
    const h = snap.history;
    if (h.length >= 2) {
      const xs = h.map((s) => s.timeSec);
      this.progressChart.setData([
        xs,
        h.map((s) => s.placedCount),
        h.map((s) => s.collapsedCount),
      ]);

      this.dynamicsCaptionTitle.innerHTML = isCrane
        ? '<i class="legend-dot" style="background:#f59e0b"></i>Crane Swing (°)'
        : '<i class="legend-dot" style="background:#f59e0b"></i>Max Cable T (N)';
      this.dynamicsChart.setData([
        xs,
        h.map((s) => (isCrane ? s.payloadSwingDeg : s.maxCableTensionN)),
        h.map((s) => s.padOccupancy),
      ]);
    }
  }
}
