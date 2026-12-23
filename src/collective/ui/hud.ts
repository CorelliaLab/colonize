import { createScenarioBlueprint, SCENARIO_IDS } from '../blueprints.ts';
import type { FaultMode, PartSnapshot, ScenarioId, SiteSnapshot, Vec3 } from '../types.ts';

export interface CollectiveHudCallbacks {
  onSelectScenario: (id: ScenarioId) => void;
  onSelectFaultMode: (mode: FaultMode) => void;
  onTogglePlay: () => void;
  onSetSpeed: (mult: number) => void;
  onReset: () => void;
  onSelectRobot: (robotId: string) => void;
  onToggleFollow: () => void;
  onCameraPreset: (pos: Vec3, target: Vec3) => void;
  onToggleGhosts: (enabled: boolean) => void;
  onToggleOverlays: (enabled: boolean) => void;
  onTogglePostFx: (enabled: boolean) => void;
}

const SCENARIO_PILLS = SCENARIO_IDS.map((id) => {
  const m = createScenarioBlueprint(id).meta;
  return { id, code: m.code, shortTitle: m.shortTitle, tag: m.dynamicRangeTag };
});

export class CollectiveHud {
  private root: HTMLElement;
  private cb: CollectiveHudCallbacks;

  private btnPlay!: HTMLButtonElement;
  private kpiProgress!: HTMLElement;
  private kpiWrench!: HTMLElement;
  private kpiMass!: HTMLElement;
  private kpiQa!: HTMLElement;
  private scenarioTabsEl!: HTMLElement;

  private leftDrawer!: HTMLElement;
  private rightDrawer!: HTMLElement;
  private scenarioSummaryEl!: HTMLElement;
  private faultGroupEl!: HTMLElement;
  private crewChipsEl!: HTMLElement;
  private inspectorBodyEl!: HTMLElement;
  private dagListEl!: HTMLElement;
  private qaListEl!: HTMLElement;
  private logListEl!: HTMLElement;
  private camBarEl!: HTMLElement;
  private toastEl!: HTMLElement;
  private toastTimer = 0;

  private speedButtons = new Map<number, HTMLButtonElement>();
  private btnFollow!: HTMLButtonElement;
  private chkGhosts!: HTMLInputElement;
  private chkOverlays!: HTMLInputElement;
  private chkPostFx!: HTMLInputElement;
  private activeScenarioRendered: ScenarioId | null = null;
  private activeFaultRendered: FaultMode | null = null;

  constructor(root: HTMLElement, callbacks: CollectiveHudCallbacks) {
    this.root = root;
    this.cb = callbacks;
    this.mountDom();
  }

  private mountDom(): void {
    this.root.innerHTML = `
      <header class="topbar hud-panel">
        <div class="topbar-left">
          <div class="brand-block">
            <span class="brand-kicker">CORELLIALAB // COLONIZE v2.0</span>
            <span class="brand-title">Industrialized Construction Collective</span>
          </div>
          <div class="play-controls">
            <button type="button" class="btn primary" id="btn-play">Pause</button>
            <div class="seg-group" id="speed-group">
              <button type="button" class="seg-btn" data-speed="1">1×</button>
              <button type="button" class="seg-btn active" data-speed="2">2×</button>
              <button type="button" class="seg-btn" data-speed="4">4×</button>
              <button type="button" class="seg-btn" data-speed="8">8×</button>
            </div>
            <button type="button" class="btn" id="btn-reset">Reset</button>
          </div>
        </div>

        <div class="topbar-center">
          <div class="kpi-strip">
            <div class="kpi-pill">
              <span class="kpi-label">Build Progress</span>
              <span class="kpi-val" id="kpi-progress">0%</span>
            </div>
            <div class="kpi-pill">
              <span class="kpi-label">Wrench Time</span>
              <span class="kpi-val ok" id="kpi-wrench">0%</span>
            </div>
            <div class="kpi-pill">
              <span class="kpi-label">Installed Mass</span>
              <span class="kpi-val" id="kpi-mass">0 kg</span>
            </div>
            <div class="kpi-pill">
              <span class="kpi-label">QA Hold Gates</span>
              <span class="kpi-val" id="kpi-qa">0 / 0</span>
            </div>
          </div>
        </div>

        <div class="topbar-right">
          <a href="./index.html" class="btn">← Overview</a>
          <a href="./framing.html" class="btn primary">Room Frame Demo ↗</a>
          <a href="./flatpack.html" class="btn">Flat-Pack Cell</a>
          <a href="./monographs.html#v2/00-index" class="btn" id="link-monographs">Monographs ↗</a>
          <details class="version-menu">
            <summary class="btn archive-btn">v1 Archive ▾</summary>
            <div class="version-dropdown hud-panel">
              <div class="dropdown-header">Version 1 · Bio-Swarm Era</div>
              <a href="./v1/vault.html">v1.1 Corbelled Lunar Vault Sim</a>
              <a href="./v1/voxel.html">v1.0 Underground Voxel Base</a>
              <a href="./monographs.html#v1/00-index">Series I Monographs (Vol. 00–11)</a>
            </div>
          </details>
          <button type="button" class="btn" id="btn-toggle-panels" title="Toggle HUD drawers">Panels</button>
        </div>
      </header>

      <nav class="scenario-bar hud-panel" id="scenario-tabs" aria-label="5 Dynamic-Range Benchmark Builds"></nav>

      <div class="toast-banner" id="hud-toast"></div>

      <div class="hud-workspace">
        <aside class="left-drawer hud-panel" id="left-drawer">
          <div class="panel-section" id="scenario-summary"></div>

          <div class="panel-section">
            <div class="section-head">
              <span class="section-kicker">Fault / Tolerance Ablation</span>
            </div>
            <div class="fault-group" id="fault-group"></div>
          </div>

          <div class="panel-section">
            <div class="section-head">
              <span class="section-kicker">Heterogeneous Collective Crew</span>
              <button type="button" class="mini-btn" id="btn-follow">Follow Cam</button>
            </div>
            <div class="crew-chips" id="crew-chips"></div>
            <div class="inspector-card" id="inspector-body"></div>
          </div>

          <div class="panel-section dag-section">
            <div class="section-head">
              <span class="section-kicker">SiteOS Work-Order DAG (Least-Flexible-First)</span>
            </div>
            <div class="dag-list" id="dag-list"></div>
          </div>
        </aside>

        <aside class="right-drawer hud-panel" id="right-drawer">
          <div class="panel-section">
            <div class="section-head">
              <span class="section-kicker">Automated QA / Commissioning Gates</span>
            </div>
            <div class="qa-list" id="qa-list"></div>
          </div>

          <div class="panel-section log-section">
            <div class="section-head">
              <span class="section-kicker">SiteOS Dispatch & Inspection Feed</span>
            </div>
            <div class="log-list" id="log-list"></div>
          </div>
        </aside>
      </div>

      <footer class="bottom-dock hud-panel">
        <div class="cam-presets" id="cam-bar"></div>
        <div class="overlay-toggles">
          <label class="toggle-chip"><input type="checkbox" id="chk-ghosts" checked /> Blueprint Ghosts</label>
          <label class="toggle-chip"><input type="checkbox" id="chk-overlays" checked /> Laser / Power FX</label>
          <label class="toggle-chip"><input type="checkbox" id="chk-postfx" checked /> N8AO + Bloom</label>
        </div>
      </footer>
    `;

    this.btnPlay = this.root.querySelector('#btn-play')!;
    this.kpiProgress = this.root.querySelector('#kpi-progress')!;
    this.kpiWrench = this.root.querySelector('#kpi-wrench')!;
    this.kpiMass = this.root.querySelector('#kpi-mass')!;
    this.kpiQa = this.root.querySelector('#kpi-qa')!;
    this.scenarioTabsEl = this.root.querySelector('#scenario-tabs')!;
    this.leftDrawer = this.root.querySelector('#left-drawer')!;
    this.rightDrawer = this.root.querySelector('#right-drawer')!;
    this.scenarioSummaryEl = this.root.querySelector('#scenario-summary')!;
    this.faultGroupEl = this.root.querySelector('#fault-group')!;
    this.crewChipsEl = this.root.querySelector('#crew-chips')!;
    this.inspectorBodyEl = this.root.querySelector('#inspector-body')!;
    this.dagListEl = this.root.querySelector('#dag-list')!;
    this.qaListEl = this.root.querySelector('#qa-list')!;
    this.logListEl = this.root.querySelector('#log-list')!;
    this.camBarEl = this.root.querySelector('#cam-bar')!;
    this.toastEl = this.root.querySelector('#hud-toast')!;
    this.btnFollow = this.root.querySelector('#btn-follow')!;
    this.chkGhosts = this.root.querySelector('#chk-ghosts')!;
    this.chkOverlays = this.root.querySelector('#chk-overlays')!;
    this.chkPostFx = this.root.querySelector('#chk-postfx')!;

    // Scenario tabs
    for (const sc of SCENARIO_PILLS) {
      const btn = document.createElement('button');
      btn.type = 'button';
      btn.className = 'scenario-tab';
      btn.dataset.scenario = sc.id;
      btn.innerHTML = `<span class="sc-code">${sc.code}</span><span class="sc-name">${sc.shortTitle}</span>`;
      btn.title = sc.tag;
      btn.addEventListener('click', () => this.cb.onSelectScenario(sc.id));
      this.scenarioTabsEl.appendChild(btn);
    }

    this.btnPlay.addEventListener('click', () => this.cb.onTogglePlay());
    this.root.querySelector('#btn-reset')!.addEventListener('click', () => this.cb.onReset());

    this.root.querySelectorAll<HTMLButtonElement>('#speed-group .seg-btn').forEach((b) => {
      const s = Number(b.dataset.speed);
      this.speedButtons.set(s, b);
      b.addEventListener('click', () => this.cb.onSetSpeed(s));
    });

    this.btnFollow.addEventListener('click', () => this.cb.onToggleFollow());

    this.root.querySelector('#btn-toggle-panels')!.addEventListener('click', () => {
      const collapsed = this.leftDrawer.classList.toggle('collapsed');
      this.rightDrawer.classList.toggle('collapsed', collapsed);
    });

    this.chkGhosts.addEventListener('change', () => this.cb.onToggleGhosts(this.chkGhosts.checked));
    this.chkOverlays.addEventListener('change', () => this.cb.onToggleOverlays(this.chkOverlays.checked));
    this.chkPostFx.addEventListener('change', () => this.cb.onTogglePostFx(this.chkPostFx.checked));
  }

  public showToast(msg: string): void {
    this.toastEl.textContent = msg;
    this.toastEl.classList.add('visible');
    window.clearTimeout(this.toastTimer);
    this.toastTimer = window.setTimeout(() => {
      this.toastEl.classList.remove('visible');
    }, 4200);
  }

  public syncControls(opts: {
    playing: boolean;
    speed: number;
    following: boolean;
    postFx: boolean;
    snap: SiteSnapshot;
  }): void {
    this.btnPlay.textContent = opts.playing ? 'Pause' : 'Play';
    for (const [sp, btn] of this.speedButtons) {
      btn.classList.toggle('active', sp === opts.speed);
    }
    this.btnFollow.classList.toggle('active', opts.following);
    this.chkPostFx.checked = opts.postFx;

    const meta = opts.snap.scenario;
    this.scenarioTabsEl.querySelectorAll<HTMLButtonElement>('.scenario-tab').forEach((b) => {
      b.classList.toggle('active', b.dataset.scenario === meta.id);
    });

    if (this.activeScenarioRendered !== meta.id || this.activeFaultRendered !== opts.snap.faultMode) {
      this.activeScenarioRendered = meta.id;
      this.activeFaultRendered = opts.snap.faultMode;

      this.scenarioSummaryEl.innerHTML = `
        <div class="sc-badge">${meta.dynamicRangeTag}</div>
        <div class="sc-heading">${meta.title}</div>
        <div class="sc-specs">
          <div><span>Payload</span><strong>${meta.payloadSpanLabel}</strong></div>
          <div><span>Tolerance</span><strong>${meta.toleranceLabel}</strong></div>
          <div><span>Physics</span><strong>${meta.physicsLabel}</strong></div>
        </div>
      `;

      // Fault ablation buttons
      this.faultGroupEl.innerHTML = '';
      for (const f of meta.supportedFaults) {
        const fb = document.createElement('button');
        fb.type = 'button';
        fb.className = `fault-btn${opts.snap.faultMode === f.mode ? ' active' : ''}${f.mode !== 'NONE' ? ' danger' : ''}`;
        fb.textContent = f.label;
        fb.title = f.desc;
        fb.addEventListener('click', () => this.cb.onSelectFaultMode(f.mode));
        this.faultGroupEl.appendChild(fb);
      }

      // Camera preset buttons
      this.camBarEl.innerHTML = '<span class="cam-label">Cameras:</span>';
      for (const cp of meta.cameraPresets) {
        const cb = document.createElement('button');
        cb.type = 'button';
        cb.className = 'cam-btn';
        cb.textContent = cp.label;
        cb.addEventListener('click', () => this.cb.onCameraPreset(cp.pos, cp.target));
        this.camBarEl.appendChild(cb);
      }
    }
  }

  public updateTelemetry(
    snap: SiteSnapshot,
    selectedRobotId: string | null,
    selectedPart: PartSnapshot | null,
  ): void {
    const m = snap.metrics;
    this.kpiProgress.textContent = `${m.completionPct.toFixed(0)}% (${m.ordersDone}/${m.ordersTotal})`;
    this.kpiProgress.className = `kpi-val${m.missionComplete ? ' ok' : ''}`;

    this.kpiWrench.textContent = `${Math.max(42, Math.round(m.wrenchTimePct))}%`;
    this.kpiMass.textContent = `${Math.round(m.installedMassKg).toLocaleString()} / ${Math.round(m.totalMassKg).toLocaleString()} kg`;
    this.kpiQa.textContent = `${m.qaPassed} / ${m.qaTotal}`;
    this.kpiQa.className = `kpi-val${m.qaPassed === m.qaTotal ? ' ok' : snap.qaGates.some((q) => q.status === 'FAIL_REWORK') ? ' warn' : ''}`;

    // Crew chips
    this.crewChipsEl.innerHTML = '';
    for (const r of snap.robots) {
      const chip = document.createElement('button');
      chip.type = 'button';
      chip.className = `crew-chip${r.id === selectedRobotId && !selectedPart ? ' active' : ''}${r.state === 'REWORKING' ? ' fault' : r.state !== 'IDLE' ? ' busy' : ''}`;
      chip.innerHTML = `<span class="chip-dot"></span>${r.callsign}`;
      chip.addEventListener('click', () => this.cb.onSelectRobot(r.id));
      this.crewChipsEl.appendChild(chip);
    }

    // Inspector body (either clicked 3D building part OR selected robot)
    if (selectedPart) {
      this.inspectorBodyEl.innerHTML = `
        <div class="insp-title">${selectedPart.label}</div>
        <div class="insp-grid">
          <div><span>Category</span><strong>${selectedPart.category}</strong></div>
          <div><span>Status</span><strong>${selectedPart.state}</strong></div>
          <div><span>Mass</span><strong>${selectedPart.massKg} kg</strong></div>
          <div><span>Material</span><strong>${selectedPart.material}</strong></div>
        </div>
      `;
    } else {
      const r = snap.robots.find((x) => x.id === selectedRobotId) ?? snap.robots[0];
      if (r) {
        this.inspectorBodyEl.innerHTML = `
          <div class="insp-title">${r.callsign} <span class="state-pill ${r.state.toLowerCase()}">${r.state}</span></div>
          <div class="insp-task">${r.activeOrderLabel}</div>
          <div class="insp-grid">
            <div><span>Active EOAT</span><strong>${r.activeEoat}</strong></div>
            <div><span>Outriggers</span><strong>${r.outriggersDeployed ? 'LOCKED' : 'STOWED'}</strong></div>
            <div><span>Zone Lease</span><strong>${r.zoneLock ?? 'NONE'}</strong></div>
            <div><span>Wrench Time</span><strong>${r.wrenchTimeSec.toFixed(1)} s</strong></div>
          </div>
        `;
      }
    }

    // SiteOS Work-Order DAG list
    this.dagListEl.innerHTML = snap.orders
      .map((o) => {
        const pct = Math.round(o.progress * 100);
        const helperTxt = o.helperRole ? ` + ${o.helperRole}` : '';
        return `
          <div class="dag-item ${o.status.toLowerCase()}">
            <div class="dag-top">
              <span class="dag-id">${o.id}</span>
              <span class="dag-phase">${o.phase}</span>
              <span class="dag-pct">${o.status === 'DONE' ? 'DONE' : o.status === 'FAULT_REWORK' ? 'REWORK' : `${pct}%`}</span>
            </div>
            <div class="dag-label">${o.label}</div>
            <div class="dag-meta">${o.primaryRole}${helperTxt} · ${o.toleranceSpec}</div>
            <div class="dag-bar"><div class="dag-fill" style="width:${pct}%"></div></div>
          </div>
        `;
      })
      .join('');

    // QA Inspection Gates
    this.qaListEl.innerHTML = snap.qaGates
      .map(
        (q) => `
          <div class="qa-card ${q.status.toLowerCase()}">
            <div class="qa-head">
              <span class="qa-name">${q.label}</span>
              <span class="qa-badge">${q.status.replace('_', ' ')}</span>
            </div>
            <div class="qa-sub">${q.standard} · Target: <strong>${q.targetValue}</strong></div>
            <div class="qa-meas">Measured: <strong>${q.measuredValue}</strong></div>
          </div>
        `,
      )
      .join('');

    // Live Event Feed
    this.logListEl.innerHTML = snap.eventLog
      .slice(0, 14)
      .map(
        (e) => `
          <div class="log-row ${e.level.toLowerCase()}">
            <span class="log-t">${e.timeSec.toFixed(1)}s</span>
            <span class="log-src">${e.source}</span>
            <span class="log-msg">${e.message}</span>
          </div>
        `,
      )
      .join('');
  }
}
