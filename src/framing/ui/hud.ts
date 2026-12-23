import { FRAMING_CAMERA_PRESETS } from '../roomSpec.ts';
import type {
  CoarseToolId,
  FineToolId,
  FramingSimMode,
  FramingSnapshot,
  ProofLoadSample,
  TorqueSample,
  Vec3,
} from '../types.ts';

export interface FramingHudCallbacks {
  onSelectMode: (mode: FramingSimMode) => void;
  onTogglePlay: () => void;
  onSetSpeed: (mult: number) => void;
  onReset: () => void;
  onCameraPreset: (pos: Vec3, target: Vec3) => void;
  onToggleOption: (
    opt: 'showGhosts' | 'showVisionCones' | 'showCapsules' | 'followAction' | 'postFx',
    val: boolean,
  ) => void;
  onShoveFrame: () => void;
  onNudgeStud: () => void;
  onPopScrew: () => void;
  onToggleShoveMode: () => void;
}

const MODE_DEFS: { id: FramingSimMode; label: string; tone?: 'warn' | 'danger' }[] = [
  { id: 'FULL_RECOVERY', label: 'Full Build + Fault Recovery' },
  { id: 'NOMINAL', label: 'Clean Nominal' },
  { id: 'UNBRACED_RACKING', label: 'No Method LIB (Racking)', tone: 'warn' },
  { id: 'UNTIED_CORNERS', label: 'Untied Corners', tone: 'warn' },
  { id: 'EARLY_RELEASE_COLLAPSE', label: 'Early Release (Collapse)', tone: 'danger' },
];

function coarseToolChip(tool: CoarseToolId): string {
  if (tool === 'WALL_SPREADER') return `<span class="tool-chip amber">2-PT SPREADER</span>`;
  if (tool === 'PROOF_LOAD_RAM') return `<span class="tool-chip amber">600 N RAM</span>`;
  return `<span class="tool-chip amber">BEAM GRAPPLE</span>`;
}

function fineToolChip(tool: FineToolId): string {
  if (tool === 'ANCHOR_DRILL_DRIVER') return `<span class="tool-chip teal">TITEN HD DRILL</span>`;
  if (tool === 'ANGLE_STUD_DRIVER') return `<span class="tool-chip">90° ANGLE DRIVER</span>`;
  if (tool === 'SDWS_FRAMING_DRIVER') return `<span class="tool-chip amber">SDWS T25</span>`;
  return `<span class="tool-chip">GRIPPER</span>`;
}

export class FramingHud {
  private root: HTMLElement;
  private cb: FramingHudCallbacks;

  private playBtn!: HTMLButtonElement;
  private shoveToggleBtn!: HTMLButtonElement;
  private modeBtns = new Map<FramingSimMode, HTMLButtonElement>();
  private speedBtns = new Map<number, HTMLButtonElement>();
  private bannerEl!: HTMLElement;
  private progressFillEl!: HTMLElement;
  private progressLabelEl!: HTMLElement;
  private robotsEl!: HTMLElement;
  private stepsEl!: HTMLElement;
  private kpiEl!: HTMLElement;
  private scopeTitleEl!: HTMLElement;
  private scopeSubEl!: HTMLElement;
  private scopeCanvas!: HTMLCanvasElement;
  private scopeLegendEl!: HTMLElement;
  private logEl!: HTMLElement;
  private postFxInput!: HTMLInputElement;

  constructor(root: HTMLElement, cb: FramingHudCallbacks) {
    this.root = root;
    this.cb = cb;
    this.renderShell();
  }

  private renderShell(): void {
    this.root.innerHTML = `
      <div class="hud-card topbar">
        <div class="topbar-group">
          <div class="brand">
            <span class="brand-kicker">CORELLIALAB // SERIES III · COARSE + FINE COLLABORATION</span>
            <span class="brand-title">Freestanding Room Frame Cell (ATLAS-FRAME + DEX-FRAME · Rapier3D)</span>
          </div>
          <div class="mode-pills" id="fr-modes"></div>
        </div>
        <div class="topbar-group">
          <button class="btn primary" id="fr-play">❚❚ Pause</button>
          <div class="seg-group" id="fr-speeds"></div>
          <button class="btn" id="fr-reset">↺ Reset</button>
          <a class="btn" href="./index.html">← Overview</a>
          <a class="btn" href="./flatpack.html">Flat-Pack ↗</a>
          <a class="btn" href="./monographs.html#v3/00-index">Monographs ↗</a>
        </div>
      </div>

      <div class="workspace-row">
        <div class="side-col">
          <div class="hud-card card-section">
            <div class="sec-header">
              <span>Mission Status</span>
              <span id="fr-pct">0% · 0.0s</span>
            </div>
            <div class="progress-track"><div class="progress-fill" id="fr-progress" style="width:0%"></div></div>
            <div class="status-banner" id="fr-banner">Initializing Rapier3D slab physics & dual-robot planner…</div>
          </div>

          <div class="hud-card card-section">
            <div class="sec-header"><span>Dual-Robot Team & Handoff</span></div>
            <div id="fr-robots" style="display:flex;flex-direction:column;gap:5px;"></div>
          </div>

          <div class="hud-card card-section card-scroll" style="flex:1;">
            <div class="sec-header"><span>8-Phase Framing Sequence</span></div>
            <div id="fr-steps" style="display:flex;flex-direction:column;gap:4px;"></div>
          </div>
        </div>

        <div class="center-col">
          <div class="hud-card disturbance-dock">
            <span class="disturb-label">LIVE DISTURBANCES</span>
            <button class="btn disturb" id="fr-shove" title="Apply a live 600 N lateral shove to the standing room frame (Hotkey: B)">⚡ Shove Frame (600 N)</button>
            <button class="btn disturb" id="fr-nudge" title="Offset next apron stud by 12 mm for wrist-cam re-seating (Hotkey: S)">⚡ Nudge Stud</button>
            <button class="btn disturb" id="fr-pop" title="Trigger SDWS screw cam-out & cassette reload on next drive (Hotkey: K)">⚡ Pop Screw</button>
            <button class="btn disturb-toggle" id="fr-click-shove" title="Click any standing wall directly to shove it (or Shift+Click anytime)">🎯 Click-to-Shove</button>
            <span class="disturb-hint">Shift+Click any standing wall</span>
          </div>
        </div>

        <div class="side-col right">
          <div class="hud-card card-section">
            <div class="sec-header"><span>Structural & Zero-Clipping Audit</span></div>
            <div class="kpi-grid" id="fr-kpis"></div>
          </div>

          <div class="hud-card card-section">
            <div class="sec-header">
              <span id="fr-scope-title">Live Fastener Torque T(θ)</span>
              <span id="fr-scope-sub">SDWS 15 N·m / Anchor 55 N·m</span>
            </div>
            <div class="scope-wrap">
              <canvas class="scope-canvas" id="fr-scope" width="302" height="108"></canvas>
              <div class="scope-legend" id="fr-scope-legend">
                <span>Torque N·m</span>
                <span>Zero-Slip Gate</span>
              </div>
            </div>
          </div>

          <div class="hud-card card-section card-scroll" style="flex:1;">
            <div class="sec-header"><span>Closed-Loop Site Telemetry</span></div>
            <div class="event-list" id="fr-log"></div>
          </div>
        </div>
      </div>

      <div class="hud-card bottombar">
        <div class="topbar-group" id="fr-cams"></div>
        <div class="topbar-group">
          <label class="toggle-label"><input type="checkbox" id="opt-ghosts" checked /> Blueprint Ghosts</label>
          <label class="toggle-label"><input type="checkbox" id="opt-vision" checked /> Vision / Laser</label>
          <label class="toggle-label"><input type="checkbox" id="opt-capsules" /> Collision Capsules</label>
          <label class="toggle-label"><input type="checkbox" id="opt-follow" /> Follow Action</label>
          <label class="toggle-label"><input type="checkbox" id="opt-postfx" checked /> N8AO/FX</label>
        </div>
      </div>
    `;

    const modesEl = this.root.querySelector('#fr-modes')!;
    for (const m of MODE_DEFS) {
      const btn = document.createElement('button');
      btn.className = `pill-btn${m.tone ? ' ' + m.tone : ''}`;
      btn.textContent = m.label;
      btn.addEventListener('click', () => this.cb.onSelectMode(m.id));
      modesEl.appendChild(btn);
      this.modeBtns.set(m.id, btn);
    }

    this.playBtn = this.root.querySelector('#fr-play') as HTMLButtonElement;
    this.playBtn.addEventListener('click', () => this.cb.onTogglePlay());

    const speedsEl = this.root.querySelector('#fr-speeds')!;
    for (const mult of [1, 2, 4, 8]) {
      const b = document.createElement('button');
      b.className = 'seg-btn';
      b.textContent = `${mult}×`;
      b.addEventListener('click', () => this.cb.onSetSpeed(mult));
      speedsEl.appendChild(b);
      this.speedBtns.set(mult, b);
    }

    this.root.querySelector('#fr-reset')!.addEventListener('click', () => this.cb.onReset());
    this.root.querySelector('#fr-shove')!.addEventListener('click', () => this.cb.onShoveFrame());
    this.root.querySelector('#fr-nudge')!.addEventListener('click', () => this.cb.onNudgeStud());
    this.root.querySelector('#fr-pop')!.addEventListener('click', () => this.cb.onPopScrew());
    this.shoveToggleBtn = this.root.querySelector('#fr-click-shove') as HTMLButtonElement;
    this.shoveToggleBtn.addEventListener('click', () => this.cb.onToggleShoveMode());

    const camsEl = this.root.querySelector('#fr-cams')!;
    for (const cam of FRAMING_CAMERA_PRESETS) {
      const b = document.createElement('button');
      b.className = 'btn';
      b.textContent = cam.label;
      b.addEventListener('click', () => this.cb.onCameraPreset(cam.pos, cam.target));
      camsEl.appendChild(b);
    }

    const bindOpt = (
      id: string,
      key: 'showGhosts' | 'showVisionCones' | 'showCapsules' | 'followAction' | 'postFx',
    ) => {
      const el = this.root.querySelector(id) as HTMLInputElement;
      el.addEventListener('change', () => this.cb.onToggleOption(key, el.checked));
      return el;
    };
    bindOpt('#opt-ghosts', 'showGhosts');
    bindOpt('#opt-vision', 'showVisionCones');
    bindOpt('#opt-capsules', 'showCapsules');
    bindOpt('#opt-follow', 'followAction');
    this.postFxInput = bindOpt('#opt-postfx', 'postFx');

    this.bannerEl = this.root.querySelector('#fr-banner')!;
    this.progressFillEl = this.root.querySelector('#fr-progress')!;
    this.progressLabelEl = this.root.querySelector('#fr-pct')!;
    this.robotsEl = this.root.querySelector('#fr-robots')!;
    this.stepsEl = this.root.querySelector('#fr-steps')!;
    this.kpiEl = this.root.querySelector('#fr-kpis')!;
    this.scopeTitleEl = this.root.querySelector('#fr-scope-title')!;
    this.scopeSubEl = this.root.querySelector('#fr-scope-sub')!;
    this.scopeCanvas = this.root.querySelector('#fr-scope') as HTMLCanvasElement;
    this.scopeLegendEl = this.root.querySelector('#fr-scope-legend')!;
    this.logEl = this.root.querySelector('#fr-log')!;
  }

  public syncControls(opts: {
    playing: boolean;
    speed: number;
    mode: FramingSimMode;
    postFx: boolean;
    shoveMode: boolean;
  }): void {
    this.playBtn.textContent = opts.playing ? '❚❚ Pause' : '▶ Play';
    for (const [id, btn] of this.modeBtns.entries()) {
      btn.classList.toggle('active', id === opts.mode);
    }
    for (const [s, btn] of this.speedBtns.entries()) {
      btn.classList.toggle('active', s === opts.speed);
    }
    this.postFxInput.checked = opts.postFx;
    this.shoveToggleBtn.classList.toggle('active', opts.shoveMode);
    this.shoveToggleBtn.textContent = opts.shoveMode ? '🎯 Click-to-Shove ON' : '🎯 Click-to-Shove';
  }

  public update(snap: FramingSnapshot): void {
    const m = snap.metrics;
    this.progressFillEl.style.width = `${m.completionPct}%`;
    this.progressLabelEl.textContent = `${m.completionPct}% · ${snap.timeSec.toFixed(1)}s`;

    // Status Banner
    if (m.missionHaltedReason) {
      this.bannerEl.className = 'status-banner danger';
      this.bannerEl.textContent = m.missionHaltedReason;
    } else if (m.missionComplete) {
      this.bannerEl.className = 'status-banner pass';
      this.bannerEl.textContent = `CERTIFIED: 3.66×3.05×2.44 m Room Frame passed 600 N proof-load (δX=${m.proofLoadPeakDriftXMm.toFixed(2)} mm, δZ=${m.proofLoadPeakDriftZMm.toFixed(2)} mm, 0 clips).`;
    } else if (snap.coarse.handoffStage === 'RE_ENGAGE_FAULT' || snap.fine.arms.RIGHT.driverStatus === 'FAULT') {
      this.bannerEl.className = 'status-banner warn';
      this.bannerEl.textContent = `CLOSED-LOOP RECOVERY: ${snap.coarse.handoffStage === 'RE_ENGAGE_FAULT' ? snap.coarse.actionLabel : snap.fine.arms.RIGHT.actionLabel}`;
    } else if (snap.activeDisturbance) {
      this.bannerEl.className = 'status-banner warn';
      this.bannerEl.textContent = `ACTIVE LOAD (${snap.activeDisturbance.kind} · ${snap.activeDisturbance.magnitudeN} N): Monitoring real-time drift & corner seam…`;
    } else {
      this.bannerEl.className = 'status-banner';
      this.bannerEl.textContent = `${snap.coarse.holdingWallId ? snap.coarse.actionLabel : snap.fine.arms.RIGHT.driverStatus !== 'OFF' ? snap.fine.arms.RIGHT.actionLabel : snap.fine.arms.LEFT.actionLabel}`;
    }

    // Dual-Robot Status + 4-Phase Zero-Drop Handoff Pill
    const handoffClass =
      snap.coarse.handoffStage === 'RE_ENGAGE_FAULT'
        ? 'fault'
        : snap.coarse.handoffStage === 'VERIFIED_RELEASE'
          ? 'pass'
          : snap.coarse.handoffStage !== 'IDLE'
            ? 'active'
            : '';

    this.robotsEl.innerHTML = `
      <div class="robot-row atlas">
        <div class="robot-head">
          <span class="robot-name">ATLAS-FRAME (Coarse 300 kg)</span>
          ${coarseToolChip(snap.coarse.chain.activeTool)}
        </div>
        <div class="robot-action">${snap.coarse.actionLabel}</div>
      </div>
      <div class="robot-row dex">
        <div class="robot-head">
          <span class="robot-name">DEX-FRAME (Mast ${snap.fine.mastHeightM.toFixed(2)} m)</span>
          ${fineToolChip(snap.fine.arms.RIGHT.activeTool)}
        </div>
        <div class="robot-action">L: ${snap.fine.arms.LEFT.actionLabel} · R: ${snap.fine.arms.RIGHT.actionLabel}</div>
      </div>
      <div class="handoff-pill ${handoffClass}">
        <span>HANDOFF: ${snap.coarse.handoffStage}</span>
        <span>ATLAS HOLD ${snap.coarse.holdLoadPct}%</span>
      </div>
    `;

    // 11-Step Sequence List
    this.stepsEl.innerHTML = snap.steps
      .map(
        (s) => `
          <div class="step-row ${s.status}">
            <span class="step-dot"></span>
            <span class="step-text" title="${s.detail}">${s.label}</span>
            <span class="step-pct">${Math.round(s.progress * 100)}%</span>
          </div>
        `,
      )
      .join('');

    // KPI Grid
    const clipClass = m.collisionViolations === 0 ? 'ok' : 'danger';
    const proofText =
      m.proofLoadPassed === true
        ? `PASS (${Math.max(m.proofLoadPeakDriftXMm, m.proofLoadPeakDriftZMm).toFixed(2)} mm)`
        : m.proofLoadPassed === false
          ? `FAIL (${Math.max(m.proofLoadPeakDriftXMm, m.proofLoadPeakDriftZMm, m.proofLoadCornerOpenMm).toFixed(1)} mm)`
          : m.proofLoadPeakDriftXMm > 0
            ? `LIVE ${Math.max(m.proofLoadPeakDriftXMm, m.proofLoadPeakDriftZMm).toFixed(2)} mm`
            : 'Pending Ph.7';
    const proofClass = m.proofLoadPassed === true ? 'ok' : m.proofLoadPassed === false ? 'danger' : '';

    this.kpiEl.innerHTML = `
      <div class="kpi-box">
        <span class="kpi-label">Walls Standing</span>
        <span class="kpi-val ${m.wallsStanding === 4 ? 'ok' : ''}">${m.wallsStanding} / 4 (${m.wallsBuilt} framed)</span>
      </div>
      <div class="kpi-box">
        <span class="kpi-label">Members Placed</span>
        <span class="kpi-val ${m.studsPlaced === m.studsTotal ? 'ok' : ''}">${m.studsPlaced} / ${m.studsTotal}</span>
      </div>
      <div class="kpi-box">
        <span class="kpi-label">SDWS Wood Screws</span>
        <span class="kpi-val ${m.sdwsSeated === m.sdwsTotal ? 'ok' : ''}">${m.sdwsSeated} / ${m.sdwsTotal}</span>
      </div>
      <div class="kpi-box">
        <span class="kpi-label">Slab Anchors (Titen HD)</span>
        <span class="kpi-val ${m.slabAnchorsSeated === m.slabAnchorsTotal ? 'ok' : ''}">${m.slabAnchorsSeated} / ${m.slabAnchorsTotal} (drill ${m.slabAnchorsDrilled})</span>
      </div>
      <div class="kpi-box">
        <span class="kpi-label">Corners & Top Laps</span>
        <span class="kpi-val ${m.cornersTied === 4 ? 'ok' : ''}">${m.cornersTied}/4 · ${m.topPlateLapsSeated}/8 laps</span>
      </div>
      <div class="kpi-box">
        <span class="kpi-label">Kickers / Door Bar</span>
        <span class="kpi-val">${m.kickerBracesActive} active · ${m.thresholdTieBarRemoved ? 'Door Open' : 'Bar Locked'}</span>
      </div>
      <div class="kpi-box">
        <span class="kpi-label">60 Hz Clipping Guard</span>
        <span class="kpi-val ${clipClass}">${m.collisionViolations} clips · ${m.minClearanceMm.toFixed(0)} mm</span>
      </div>
      <div class="kpi-box">
        <span class="kpi-label">600 N Proof-Load</span>
        <span class="kpi-val ${proofClass}">${proofText}</span>
      </div>
    `;

    // Live Oscilloscope: Proof-Load Hysteresis once Phase 7 begins, otherwise Torque-Angle Fastener Trace
    if (snap.proofLoadTrace.length > 0) {
      this.scopeTitleEl.textContent = '600 N Proof-Load F(δ) Hysteresis';
      this.scopeSubEl.textContent = `Res ${m.proofLoadResidualMm.toFixed(2)} mm · Gap ${m.proofLoadCornerOpenMm.toFixed(2)} mm`;
      this.scopeLegendEl.innerHTML = `<span style="color:#38bdf8;white-space:nowrap">— -X ${m.proofLoadPeakDriftXMm.toFixed(2)}mm</span><span style="color:#f59e0b;white-space:nowrap">— +Z ${m.proofLoadPeakDriftZMm.toFixed(2)}mm</span><span style="color:#ef4444;white-space:nowrap">┆ H/240 10.2mm</span>`;
      this.drawProofLoadScope(snap.proofLoadTrace);
    } else {
      this.scopeTitleEl.textContent = 'Fastener Torque Telemetry';
      this.scopeSubEl.textContent = `Faults Recov: ${m.faultsRecovered} · Drops: ${snap.droppedFasteners.length}`;
      this.scopeLegendEl.innerHTML = `<span style="color:#38bdf8">■ SDWS (~15.5 N·m)</span><span style="color:#14b8a6">■ Slab Anchor (55 N·m)</span><span style="color:#ef4444">■ Fault</span>`;
      this.drawTorqueScope(snap.torqueTrace);
    }

    // Event Trace
    this.logEl.innerHTML = snap.eventLog
      .slice(0, 18)
      .map(
        (ev) => `
          <div class="ev-item ${ev.level}">
            <strong>[${ev.timeSec.toFixed(1)}s ${ev.source}]</strong> ${ev.message}
          </div>
        `,
      )
      .join('');
  }

  private drawProofLoadScope(trace: ProofLoadSample[]): void {
    const ctx = this.scopeCanvas.getContext('2d');
    if (!ctx) return;
    const W = this.scopeCanvas.width;
    const H = this.scopeCanvas.height;
    ctx.clearRect(0, 0, W, H);
    ctx.fillStyle = '#070c16';
    ctx.fillRect(0, 0, W, H);

    const maxDrift = Math.max(12, ...trace.map((p) => p.driftMm * 1.15));
    const padL = 28;
    const padR = 10;
    const padT = 10;
    const padB = 16;
    const plotW = W - padL - padR;
    const plotH = H - padT - padB;

    const mapX = (d: number) => padL + Math.min(1, d / maxDrift) * plotW;
    const mapY = (f: number) => padT + plotH * (1 - Math.min(1, f / 650));

    // Grid
    ctx.strokeStyle = 'rgba(148,163,184,0.14)';
    ctx.lineWidth = 1;
    for (const f of [200, 400, 600]) {
      const y = mapY(f);
      ctx.beginPath();
      ctx.moveTo(padL, y);
      ctx.lineTo(W - padR, y);
      ctx.stroke();
    }

    // Red dashed H/240 = 10.2 mm code drift limit!
    const xLim = mapX(10.2);
    ctx.strokeStyle = 'rgba(239, 68, 68, 0.72)';
    ctx.setLineDash([4, 3]);
    ctx.beginPath();
    ctx.moveTo(xLim, padT);
    ctx.lineTo(xLim, H - padB);
    ctx.stroke();
    ctx.setLineDash([]);

    // Plot +X (cyan) and +Z (amber) hysteresis curves
    for (const [axis, color] of [
      ['+X', '#38bdf8'],
      ['+Z', '#f59e0b'],
    ] as const) {
      const pts = trace.filter((p) => p.axis === axis);
      if (pts.length < 2) continue;
      ctx.strokeStyle = color;
      ctx.lineWidth = 2;
      ctx.beginPath();
      pts.forEach((p, idx) => {
        const x = mapX(p.driftMm);
        const y = mapY(p.forceN);
        if (idx === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      });
      ctx.stroke();
    }

    ctx.fillStyle = '#94a3b8';
    ctx.font = '600 8.5px JetBrains Mono, monospace';
    ctx.fillText('600N', 2, mapY(600) + 3);
    ctx.fillText('0N', 10, H - padB + 3);
    ctx.fillText(`0`, padL, H - 4);
    ctx.fillText(`${maxDrift.toFixed(0)}mm`, W - 32, H - 4);
  }

  private drawTorqueScope(trace: TorqueSample[]): void {
    const ctx = this.scopeCanvas.getContext('2d');
    if (!ctx) return;
    const W = this.scopeCanvas.width;
    const H = this.scopeCanvas.height;
    ctx.clearRect(0, 0, W, H);
    ctx.fillStyle = '#070c16';
    ctx.fillRect(0, 0, W, H);

    const padL = 24;
    const padB = 14;
    const padT = 10;
    const plotW = W - padL - 8;
    const plotH = H - padT - padB;

    // 15.5 N·m SDWS and 55 N·m Anchor guide lines
    ctx.strokeStyle = 'rgba(148,163,184,0.16)';
    ctx.lineWidth = 1;
    for (const tVal of [15.5, 55]) {
      const y = padT + plotH * (1 - tVal / 65);
      ctx.beginPath();
      ctx.moveTo(padL, y);
      ctx.lineTo(W - 8, y);
      ctx.stroke();
    }

    const recent = trace.slice(-48);
    if (recent.length > 0) {
      const barW = Math.max(3, plotW / 48 - 1.5);
      recent.forEach((s, i) => {
        const x = padL + (i / 48) * plotW;
        const barH = Math.max(2, (Math.min(65, s.torqueNm) / 65) * plotH);
        const y = padT + plotH - barH;
        ctx.fillStyle =
          s.fault !== 'NONE' ? '#ef4444' : s.torqueNm > 35 ? '#14b8a6' : '#38bdf8';
        ctx.fillRect(x, y, barW, barH);
      });
    }

    ctx.fillStyle = '#94a3b8';
    ctx.font = '600 8.5px JetBrains Mono, monospace';
    ctx.fillText('55', 6, padT + plotH * (1 - 55 / 65) + 3);
    ctx.fillText('16', 6, padT + plotH * (1 - 15.5 / 65) + 3);
    ctx.fillText('Recent Seated Fasteners (N·m)', padL, H - 3);
  }
}
