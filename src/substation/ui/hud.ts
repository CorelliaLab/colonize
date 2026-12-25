import { SUBSTATION_CAMERA_PRESETS } from '../substationSpec.ts';
import type { CameraFocusId, SubstationSimMode, SubstationSnapshot } from '../types.ts';

export interface SubstationHudCallbacks {
  onTogglePause: () => void;
  onSetSpeed: (mult: number) => void;
  onReset: () => void;
  onChangeMode: (mode: SubstationSimMode) => void;
  onToggleAutoFollow: () => void;
  onToggleFlir: () => void;
  onSelectCamera: (id: CameraFocusId) => void;
  onInjectHotspot: () => void;
  onRepairHotspot: () => void;
  onDropLoad: () => void;
  onTriggerWindGust: () => void;
  onDropBarricade: () => void;
  onPerturbLaydown: () => void;
}

export class SubstationHud {
  private root: HTMLElement;
  private cb: SubstationHudCallbacks;

  private btnWest!: HTMLButtonElement;
  private btnCenter!: HTMLButtonElement;
  private btnEast!: HTMLButtonElement;
  private badgeWest!: HTMLElement;
  private badgeCenter!: HTMLElement;
  private badgeEast!: HTMLElement;
  private btnAutoFollow!: HTMLButtonElement;
  private btnFlir!: HTMLButtonElement;
  private btnToggleDrawer!: HTMLButtonElement;
  private drawerEl!: HTMLElement;

  private storyCard!: HTMLElement;
  private storyPhase!: HTMLElement;
  private storyTime!: HTMLElement;
  private storyTitle!: HTMLElement;
  private storySub!: HTMLElement;
  private storyEe!: HTMLElement;
  private progressFill!: HTMLElement;
  private btnPause!: HTMLButtonElement;
  private speedBtns: HTMLButtonElement[] = [];

  private modeSelect!: HTMLSelectElement;
  private valHv!: HTMLElement;
  private valLv!: HTMLElement;
  private valLoad!: HTMLElement;
  private valPump!: HTMLElement;
  private inrushCanvas!: HTMLCanvasElement;
  private lotoChipsEl!: HTMLElement;
  private netaListEl!: HTMLElement;
  private atlasActEl!: HTMLElement;
  private dexActEl!: HTMLElement;
  private voltActEl!: HTMLElement;
  private physicsStripEl!: HTMLElement;
  private safetySummaryEl!: HTMLElement;
  private logEl!: HTMLElement;

  private drawerOpen = true;

  constructor(root: HTMLElement, cb: SubstationHudCallbacks) {
    this.root = root;
    this.cb = cb;
    this.renderShell();
  }

  private renderShell(): void {
    const camChipsHtml = SUBSTATION_CAMERA_PRESETS.map(
      (p) => `<button type="button" class="cam-chip" data-cam="${p.id}">${p.label}</button>`,
    ).join('');

    this.root.innerHTML = `
      <div class="top-strip">
        <div class="brand-pill hud-interactive">
          <a href="./index.html" class="back-link">← Colonize</a>
          <span class="brand-sep">/</span>
          <span class="brand-title">SERIES IV · SUBSTATION</span>
        </div>

        <div class="station-ribbon hud-interactive" role="group" aria-label="Substation Stations">
          <button type="button" class="station-pill" id="st-west">
            <span class="station-name">1 · WEST · 13.8 kV GEN</span>
            <span class="station-badge" id="st-west-badge">STANDBY</span>
          </button>
          <span class="station-arrow">→</span>
          <button type="button" class="station-pill" id="st-center">
            <span class="station-name">2 · CENTER · 1,500 kVA TX</span>
            <span class="station-badge" id="st-center-badge">STRIPPED</span>
          </button>
          <span class="station-arrow">→</span>
          <button type="button" class="station-pill" id="st-east">
            <span class="station-name">3 · EAST · 480 V LOAD</span>
            <span class="station-badge" id="st-east-badge">OFFLINE</span>
          </button>
        </div>

        <div class="top-actions hud-interactive">
          <button type="button" class="hud-btn active" id="btn-autofollow" title="Automatically glide camera to the station being worked on">Auto-Focus: ON</button>
          <button type="button" class="hud-btn" id="btn-flir" title="Toggle LWIR FLIR Thermal Overlay on bolted busbars & transformer">FLIR</button>
          <a href="./monographs.html#v4/00-index" class="hud-btn" style="text-decoration:none;">Docs ↗</a>
          <button type="button" class="hud-btn" id="btn-drawer">Telemetry ▾</button>
        </div>
      </div>

      <div class="story-dock hud-interactive">
        <div class="story-card" id="story-card">
          <div class="story-kicker">
            <span id="story-phase">PHASE 1 · LOTO & ISOLATION</span>
            <span id="story-time">00:00 · 0%</span>
          </div>
          <div class="story-title" id="story-title">Initializing 3-Robot Substation Crew</div>
          <div class="story-sub" id="story-sub">VOLT-TECH moving to lock out West Generator & East Switchboard.</div>
          <div class="story-ee" id="story-ee">OSHA 1910.269 / NFPA 70E ESWC</div>
          <div class="progress-track"><div class="progress-fill" id="progress-fill" style="width:0%"></div></div>
        </div>

        <div class="controls-row">
          <button type="button" class="hud-btn" id="btn-pause">⏸ Pause</button>
          <button type="button" class="hud-btn active" data-speed="1">1×</button>
          <button type="button" class="hud-btn" data-speed="2">2×</button>
          <button type="button" class="hud-btn" data-speed="4">4×</button>
          <button type="button" class="hud-btn" id="btn-reset">↺ Restart</button>
        </div>

        <div class="cam-row">${camChipsHtml}</div>
      </div>

      <aside class="ee-drawer hud-interactive" id="ee-drawer">
        <div class="ee-panel">
          <div class="panel-head"><span>Simulation Mode &amp; Ablations</span></div>
          <select id="mode-select" class="mode-select">
            <option value="FULL_RECOVERY">Full Build + Autonomous Fault Recovery</option>
            <option value="NOMINAL">Clean Nominal Build (Zero Faults)</option>
            <option value="LOTO_VIOLATION_ARC">Ablation: Skipped LOTO (Arc-Flash Halt)</option>
            <option value="SKIPPED_VACUUM_OIL_FAIL">Ablation: Skipped Vacuum (Wet Oil Fail)</option>
            <option value="MISSING_GROUND_GRID">Ablation: Missing Ground Grid (R_g Fail)</option>
            <option value="SWAPPED_PHASE_ROTATION">Ablation: Swapped Phases (Reverse Pump)</option>
          </select>
        </div>

        <div class="ee-panel">
          <div class="panel-head">
            <span>Live 3-Phase Power &amp; Inrush</span>
            <span id="safety-summary" style="color:#34d399;">0 COL · 0 AFB</span>
          </div>
          <div class="metric-grid">
            <div class="metric-box">
              <div class="metric-lbl">HV Primary (Δ)</div>
              <div class="metric-val" id="val-hv">0.00 kV · 0 A</div>
            </div>
            <div class="metric-box">
              <div class="metric-lbl">LV Secondary (Y)</div>
              <div class="metric-val" id="val-lv">0.0 V · 0 A</div>
            </div>
            <div class="metric-box">
              <div class="metric-lbl">East Facility Load</div>
              <div class="metric-val" id="val-load">0 kW · PF 1.00</div>
            </div>
            <div class="metric-box">
              <div class="metric-lbl">3-Ph Pump &amp; Seq</div>
              <div class="metric-val" id="val-pump">DEAD · 0 RPM</div>
            </div>
          </div>
          <canvas id="inrush-canvas" class="inrush-canvas" width="316" height="54"></canvas>
        </div>

        <div class="ee-panel">
          <div class="panel-head"><span>OSHA 1910.269 LOTO &amp; Oil Process</span></div>
          <div class="loto-chips" id="loto-chips"></div>
        </div>

        <div class="ee-panel">
          <div class="panel-head"><span>ANSI/NETA ATS-2025 (6-Gate QA)</span></div>
          <div class="neta-list" id="neta-list"></div>
        </div>

        <div class="ee-panel">
          <div class="panel-head"><span>3-Robot Crew &amp; Live Physics Perturbations</span></div>
          <div class="crew-list">
            <div class="crew-row"><div class="crew-name atlas">ATLAS-SUB · Heavy Crane (500 kg)</div><div class="crew-act" id="act-atlas">Standby</div></div>
            <div class="crew-row"><div class="crew-name dex">DEX-MECH · Dress-Out &amp; Dead Wiring</div><div class="crew-act" id="act-dex">Standby</div></div>
            <div class="crew-row"><div class="crew-name volt">VOLT-TECH · HV Sparky &amp; NETA Rover</div><div class="crew-act" id="act-volt">Standby</div></div>
          </div>
          <div class="physics-strip" id="physics-strip">38 RB · SWAY 0.0° · 0 A* REROUTES · 0 N</div>
          <div class="fault-btn-grid">
            <button type="button" class="hud-btn perturb" id="btn-wind" title="Apply a real lateral wind impulse to ATLAS's suspended pendulum load">💨 Wind Gust</button>
            <button type="button" class="hud-btn perturb" id="btn-barricade" title="Drop a real 85 kg Rapier3D barricade ahead of the active robot to trigger live A* detouring">🚧 Drop Barricade</button>
            <button type="button" class="hud-btn perturb" id="btn-perturb" title="Physically shift and twist all staged Rapier3D modules on the laydown deck (±14 cm, ±14°)">🎲 Perturb Laydown</button>
            <button type="button" class="hud-btn danger" id="btn-drop-load" title="Release the carried Rapier3D dynamic module into true -9.81 m/s² gravity freefall">💥 Drop Load</button>
            <button type="button" class="hud-btn danger" id="btn-hotspot" title="Loosen Phase-B copper bus bolt to 11.5 N·m (2,200 µΩ) to trigger a live FLIR hotspot">🔥 Loose Bus Bolt</button>
            <button type="button" class="hud-btn" id="btn-repair" title="Dispatch VOLT-TECH to lock out breakers and DEX-MECH via A* to physically re-torque Phase B to 54 N·m">🔧 Dispatch Crew</button>
          </div>
        </div>

        <div class="ee-panel">
          <div class="panel-head"><span>Commissioning Event Log</span></div>
          <div class="event-log" id="event-log"></div>
        </div>
      </aside>
    `;

    this.btnWest = this.root.querySelector('#st-west')!;
    this.btnCenter = this.root.querySelector('#st-center')!;
    this.btnEast = this.root.querySelector('#st-east')!;
    this.badgeWest = this.root.querySelector('#st-west-badge')!;
    this.badgeCenter = this.root.querySelector('#st-center-badge')!;
    this.badgeEast = this.root.querySelector('#st-east-badge')!;
    this.btnAutoFollow = this.root.querySelector('#btn-autofollow')!;
    this.btnFlir = this.root.querySelector('#btn-flir')!;
    this.btnToggleDrawer = this.root.querySelector('#btn-drawer')!;
    this.drawerEl = this.root.querySelector('#ee-drawer')!;

    this.storyCard = this.root.querySelector('#story-card')!;
    this.storyPhase = this.root.querySelector('#story-phase')!;
    this.storyTime = this.root.querySelector('#story-time')!;
    this.storyTitle = this.root.querySelector('#story-title')!;
    this.storySub = this.root.querySelector('#story-sub')!;
    this.storyEe = this.root.querySelector('#story-ee')!;
    this.progressFill = this.root.querySelector('#progress-fill')!;
    this.btnPause = this.root.querySelector('#btn-pause')!;
    this.speedBtns = Array.from(this.root.querySelectorAll<HTMLButtonElement>('[data-speed]'));

    this.modeSelect = this.root.querySelector('#mode-select')!;
    this.valHv = this.root.querySelector('#val-hv')!;
    this.valLv = this.root.querySelector('#val-lv')!;
    this.valLoad = this.root.querySelector('#val-load')!;
    this.valPump = this.root.querySelector('#val-pump')!;
    this.inrushCanvas = this.root.querySelector('#inrush-canvas')!;
    this.lotoChipsEl = this.root.querySelector('#loto-chips')!;
    this.netaListEl = this.root.querySelector('#neta-list')!;
    this.atlasActEl = this.root.querySelector('#act-atlas')!;
    this.dexActEl = this.root.querySelector('#act-dex')!;
    this.voltActEl = this.root.querySelector('#act-volt')!;
    this.physicsStripEl = this.root.querySelector('#physics-strip')!;
    this.safetySummaryEl = this.root.querySelector('#safety-summary')!;
    this.logEl = this.root.querySelector('#event-log')!;

    // Wire events
    this.btnWest.addEventListener('click', () => this.cb.onSelectCamera('FOCUS_WEST_GEN'));
    this.btnCenter.addEventListener('click', () => this.cb.onSelectCamera('FOCUS_CENTER_PAD'));
    this.btnEast.addEventListener('click', () => this.cb.onSelectCamera('FOCUS_EAST_FACILITY'));
    this.btnAutoFollow.addEventListener('click', () => this.cb.onToggleAutoFollow());
    this.btnFlir.addEventListener('click', () => this.cb.onToggleFlir());
    this.btnToggleDrawer.addEventListener('click', () => {
      this.drawerOpen = !this.drawerOpen;
      this.drawerEl.classList.toggle('collapsed', !this.drawerOpen);
      this.btnToggleDrawer.textContent = this.drawerOpen ? 'Telemetry ▾' : 'Telemetry ▸';
    });

    this.btnPause.addEventListener('click', () => this.cb.onTogglePause());
    this.root.querySelector('#btn-reset')!.addEventListener('click', () => this.cb.onReset());
    this.speedBtns.forEach((b) => {
      b.addEventListener('click', () => {
        const spd = Number(b.dataset.speed ?? '1');
        this.cb.onSetSpeed(spd);
        this.speedBtns.forEach((o) => o.classList.toggle('active', o === b));
      });
    });

    this.root.querySelectorAll<HTMLButtonElement>('[data-cam]').forEach((b) => {
      b.addEventListener('click', () => this.cb.onSelectCamera(b.dataset.cam as CameraFocusId));
    });

    this.modeSelect.addEventListener('change', () => {
      this.cb.onChangeMode(this.modeSelect.value as SubstationSimMode);
    });
    this.root.querySelector('#btn-wind')!.addEventListener('click', () => this.cb.onTriggerWindGust());
    this.root.querySelector('#btn-barricade')!.addEventListener('click', () => this.cb.onDropBarricade());
    this.root.querySelector('#btn-perturb')!.addEventListener('click', () => this.cb.onPerturbLaydown());
    this.root.querySelector('#btn-drop-load')!.addEventListener('click', () => this.cb.onDropLoad());
    this.root.querySelector('#btn-hotspot')!.addEventListener('click', () => this.cb.onInjectHotspot());
    this.root.querySelector('#btn-repair')!.addEventListener('click', () => this.cb.onRepairHotspot());
  }

  public syncButtonStates(paused: boolean, autoFollow: boolean, flirOn: boolean): void {
    this.btnPause.textContent = paused ? '▶ Resume' : '⏸ Pause';
    this.btnAutoFollow.classList.toggle('active', autoFollow);
    this.btnAutoFollow.textContent = autoFollow ? 'Auto-Focus: ON' : 'Auto-Focus: OFF';
    this.btnFlir.classList.toggle('flir-on', flirOn);
    this.btnFlir.textContent = flirOn ? 'FLIR: ON' : 'FLIR';
  }

  private drawInrushGraph(snap: SubstationSnapshot): void {
    const ctx = this.inrushCanvas.getContext('2d')!;
    const w = this.inrushCanvas.width;
    const h = this.inrushCanvas.height;
    ctx.clearRect(0, 0, w, h);

    // Subtle baseline & label
    ctx.strokeStyle = 'rgba(148,163,184,0.16)';
    ctx.beginPath();
    ctx.moveTo(0, h - 10);
    ctx.lineTo(w, h - 10);
    ctx.stroke();

    ctx.font = '600 9.5px "JetBrains Mono", monospace';
    ctx.fillStyle = '#94a3b8';
    const trace = snap.electrical.inrushTrace;
    ctx.fillText(
      snap.electrical.inrushActive
        ? `INRUSH PEAK ${snap.electrical.inrushPeakAmps.toFixed(0)} A · 2nd HARM ${snap.electrical.inrush2ndHarmonicPct}%`
        : `PRIMARY CURRENT WAVEFORM (${snap.electrical.iHvAmps.toFixed(1)} A rms)`,
      6,
      12,
    );

    if (trace.length < 2) return;
    const maxA = Math.max(80, ...trace.map((p) => p.iAmps));
    ctx.strokeStyle = snap.electrical.inrushActive ? '#f59e0b' : '#34d399';
    ctx.lineWidth = 1.8;
    ctx.beginPath();
    for (let i = 0; i < trace.length; i++) {
      const x = (i / (trace.length - 1)) * (w - 8) + 4;
      const y = h - 8 - (trace[i].iAmps / maxA) * (h - 24);
      if (i === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    }
    ctx.stroke();
  }

  public update(snap: SubstationSnapshot): void {
    const sw = snap.switchgear;
    const el = snap.electrical;

    // 1. 3-Station Ribbon Highlights & Live Badges
    this.btnWest.classList.toggle('active', snap.activeStation === 'WEST_GEN');
    this.btnCenter.classList.toggle('active', snap.activeStation === 'CENTER_TX');
    this.btnEast.classList.toggle('active', snap.activeStation === 'EAST_FACILITY');

    if (sw.westLotoLocked) {
      this.badgeWest.textContent = 'LOCKED OUT (LOTO)';
      this.badgeWest.className = 'station-badge loto';
    } else if (el.hvBusEnergized) {
      this.badgeWest.textContent = `LIVE 13.80 kV · ${el.iHvAmps.toFixed(0)} A`;
      this.badgeWest.className = 'station-badge amber';
    } else if (sw.genEngineRunning) {
      this.badgeWest.textContent = `RUNNING ${sw.genRpm} RPM`;
      this.badgeWest.className = 'station-badge live';
    } else {
      this.badgeWest.textContent = 'OFF / ISOLATED';
      this.badgeWest.className = 'station-badge';
    }

    if (snap.metrics.missionHaltedReason) {
      this.badgeCenter.textContent = 'INTERLOCK HALT';
      this.badgeCenter.className = 'station-badge loto';
    } else if (el.txPrimaryEnergized) {
      this.badgeCenter.textContent = `ENERGIZED · ${el.loadPct}% LOAD`;
      this.badgeCenter.className = 'station-badge live';
    } else if (sw.ppgGroundClampAttached) {
      this.badgeCenter.textContent = 'ESWC · PPG GROUNDED';
      this.badgeCenter.className = 'station-badge live';
    } else if (snap.metrics.coreModulesMounted === 0 && snap.components['tx_base_skid']?.status === 'STAGED') {
      this.badgeCenter.textContent = 'BARE CONCRETE SLAB';
      this.badgeCenter.className = 'station-badge';
    } else if (snap.metrics.coreModulesMounted < 6) {
      this.badgeCenter.textContent = `CORE & COILS ${snap.metrics.coreModulesMounted}/6`;
      this.badgeCenter.className = 'station-badge amber';
    } else if (snap.metrics.tankPanelsMounted < 5) {
      this.badgeCenter.textContent = `TANK PANELS ${snap.metrics.tankPanelsMounted}/5`;
      this.badgeCenter.className = 'station-badge amber';
    } else {
      this.badgeCenter.textContent = `DRESS ${snap.metrics.radiatorsMounted}/4 RAD · ${snap.metrics.hvBushingsMounted}/3 HV`;
      this.badgeCenter.className = 'station-badge amber';
    }

    if (sw.eastMainLotoLocked) {
      this.badgeEast.textContent = 'LOCKED OUT (NO BACKFEED)';
      this.badgeEast.className = 'station-badge loto';
    } else if (el.activePowerKw > 10) {
      this.badgeEast.textContent = `ONLINE ${el.activePowerKw.toFixed(0)} kW · ${el.pumpRpm} RPM`;
      this.badgeEast.className = 'station-badge live';
    } else if (el.eastBusEnergized) {
      this.badgeEast.textContent = '480Y/277 V READY';
      this.badgeEast.className = 'station-badge amber';
    } else {
      this.badgeEast.textContent = 'DE-ENERGIZED';
      this.badgeEast.className = 'station-badge';
    }

    // 2. Plain-Language Story Card
    this.storyCard.classList.toggle('halted', snap.metrics.missionHaltedReason !== null);
    this.storyCard.classList.toggle('complete', snap.metrics.missionComplete);
    this.storyPhase.textContent = snap.phase.replaceAll('_', ' ');
    const mins = Math.floor(snap.timeSec / 60);
    const secs = Math.floor(snap.timeSec % 60);
    this.storyTime.textContent = `${String(mins).padStart(2, '0')}:${String(secs).padStart(2, '0')} · ${Math.round(snap.phaseProgress * 100)}%`;
    this.storyTitle.textContent = snap.plainStatusTitle;
    this.storySub.textContent = snap.plainStatusSubtitle;
    this.storyEe.textContent = snap.eeStatusDetail;
    this.progressFill.style.width = `${Math.round(snap.phaseProgress * 100)}%`;

    // 3. Electrical Telemetry & Oscillograph
    this.valHv.textContent = `${el.vHvKv.toFixed(2)} kV · ${el.iHvAmps.toFixed(1)} A`;
    this.valHv.className = `metric-val ${el.hvBusEnergized ? 'amber' : ''}`;
    this.valLv.textContent = `${el.vLvLLVolts.toFixed(1)} V · ${el.iLvAmps.toFixed(0)} A`;
    this.valLv.className = `metric-val ${el.txSecondaryEnergized ? 'ok' : ''}`;
    this.valLoad.textContent = `${el.activePowerKw.toFixed(0)} kW · PF ${el.powerFactor.toFixed(2)}`;
    this.valLoad.className = `metric-val ${el.activePowerKw > 50 ? 'ok' : ''}`;
    this.valPump.textContent = `${el.phaseSequence} · ${el.pumpRpm} RPM`;
    this.valPump.className = `metric-val ${el.phaseSequence === 'C-B-A' ? 'fault' : el.pumpRpm > 500 ? 'ok' : ''}`;
    this.drawInrushGraph(snap);

    const colOk =
      snap.metrics.collisionViolations === 0 &&
      snap.metrics.electricalBoundaryViolations === 0 &&
      snap.metrics.ikFallbacks === 0 &&
      snap.metrics.teleportViolations === 0;
    this.safetySummaryEl.textContent = `${snap.metrics.collisionViolations} COL · ${snap.metrics.electricalBoundaryViolations} AFB · MAX ${el.maxJointTempC.toFixed(0)}°C`;
    this.safetySummaryEl.title = `Closed-loop robotics audit: ${snap.metrics.ikFallbacks} IK fallbacks · ${snap.metrics.teleportViolations} teleports · max grasp err ${snap.metrics.maxGraspErrorMm.toFixed(2)} mm · max contact err ${snap.metrics.maxContactErrorMm.toFixed(1)} mm`;
    this.safetySummaryEl.style.color = !colOk || el.maxJointTempC > 65 ? '#f87171' : '#34d399';

    // 4. LOTO & Process Chips
    const ppgCount = sw.ppgPhaseClampsAttached.filter(Boolean).length;
    this.lotoChipsEl.innerHTML = `
      <span class="loto-chip ${sw.westLotoLocked ? 'locked' : 'ok'}">West LOTO: ${sw.westLotoLocked ? 'LOCKED' : 'OPEN'}</span>
      <span class="loto-chip ${sw.eastMainLotoLocked ? 'locked' : 'ok'}">East LOTO: ${sw.eastMainLotoLocked ? 'LOCKED' : 'OPEN'}</span>
      <span class="loto-chip ${sw.eswcVerified ? 'ok' : ''}">ESWC: ${sw.eswcVerified ? 'VERIFIED' : 'WAIT'}</span>
      <span class="loto-chip ${sw.ppgGroundClampAttached ? 'warn' : ''}">PPGs: ${sw.ppgGroundClampAttached ? `GND+${ppgCount}Ph` : 'OFF'}</span>
      <span class="loto-chip ${sw.vacuumHoldPassed ? 'ok' : sw.vacuumPressureTorr < 500 ? 'warn' : ''}">Vac: ${sw.vacuumPressureTorr} Torr</span>
      <span class="loto-chip ${sw.oilFillFrac >= 0.98 ? 'ok' : ''}">Oil MOG: ${Math.round(sw.oilFillFrac * 100)}%</span>
    `;

    // 5. 6-Gate ANSI/NETA Scorecard
    this.netaListEl.innerHTML = snap.netaGates
      .map(
        (g) => `
        <div class="neta-row">
          <div>
            <div class="neta-name">G${g.gate} · ${g.name}</div>
            <div class="neta-meas">${g.measuredText} <span style="opacity:0.65;">(${g.criterionText})</span></div>
          </div>
          <span class="neta-badge ${g.status}">${g.status}</span>
        </div>
      `,
      )
      .join('');

    // 6. Crew Actions, Live Physics Telemetry Strip & Event Log
    this.atlasActEl.textContent = snap.atlas.actionLabel;
    this.dexActEl.textContent = snap.dex.arms.RIGHT.actionLabel;
    this.voltActEl.textContent = snap.volt.actionLabel;

    const pt = snap.physicsTelemetry;
    const forceN = Math.round(Math.max(snap.atlas.hoistLoadForceN, pt.contactForceN));
    const swayBadge = pt.activeAntiSway ? ' · ANTI-SWAY' : pt.laydownPerturbed ? ' · PERTURBED' : '';
    this.physicsStripEl.textContent = `${pt.dynamicBodiesCount} RB · SWAY ${pt.slingTiltDeg.toFixed(1)}° · ${pt.onlineReroutes} A* · ${forceN} N${swayBadge}`;
    this.physicsStripEl.title = `Live Rapier3D physics: ${pt.dynamicBodiesCount} dynamic rigid bodies · sling tilt ${pt.slingTiltDeg.toFixed(2)}° (peak ${pt.slingPeakTiltDeg.toFixed(2)}°) · ${pt.onlineReroutes} online A* reroutes · ${forceN} N live force`;
    this.physicsStripEl.classList.toggle('active-sway', pt.activeAntiSway || pt.windGustActive);

    this.logEl.innerHTML = snap.eventLog
      .slice(0, 12)
      .map((e) => `<div class="log-item ${e.severity}">[${e.timeSec.toFixed(1)}s ${e.tag}] ${e.text}</div>`)
      .join('');
  }
}
