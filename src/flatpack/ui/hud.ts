import { CAMERA_PRESETS } from '../cabinetSpec.ts';
import type { FlatpackSnapshot, SimMode, ToolId, TorqueSample, Vec3 } from '../types.ts';

export interface FlatpackHudCallbacks {
  onSelectMode: (mode: SimMode) => void;
  onTogglePlay: () => void;
  onSetSpeed: (mult: number) => void;
  onReset: () => void;
  onCameraPreset: (pos: Vec3, target: Vec3) => void;
  onToggleOption: (
    opt: 'showGhosts' | 'showVisionCones' | 'showCapsules' | 'followActiveTool' | 'postFx',
    val: boolean,
  ) => void;
  onBumpWorkpiece: () => void;
  onScrambleNextPanel: () => void;
  onKnockScrew: () => void;
  onToggleBumpMode: () => void;
}

const MODE_DEFS: { id: SimMode; label: string; tone?: 'warn' | 'danger' }[] = [
  { id: 'FULL_RECOVERY', label: 'Full Build + Fault Recovery' },
  { id: 'NOMINAL', label: 'Clean Nominal' },
  { id: 'NAIVE_COLLAPSE', label: 'Naive Stack (Collapse)', tone: 'danger' },
  { id: 'INLINE_BLOCKED', label: 'Inline-Only (Corner Block)', tone: 'warn' },
];

function toolBadgeHtml(tool: ToolId): string {
  if (tool === 'INLINE_DRIVER') return `<span class="tool-chip inline">INLINE DRIVER</span>`;
  if (tool === 'RIGHT_ANGLE_DRIVER') return `<span class="tool-chip angle">90° ANGLE DRIVER</span>`;
  return `<span class="tool-chip">PARALLEL GRIPPER</span>`;
}

export class FlatpackHud {
  private root: HTMLElement;
  private cb: FlatpackHudCallbacks;

  private playBtn!: HTMLButtonElement;
  private knockBtn!: HTMLButtonElement;
  private clickBumpBtn!: HTMLButtonElement;
  private modeBtns = new Map<SimMode, HTMLButtonElement>();
  private speedBtns = new Map<number, HTMLButtonElement>();
  private bannerEl!: HTMLElement;
  private progressFillEl!: HTMLElement;
  private progressLabelEl!: HTMLElement;
  private armsEl!: HTMLElement;
  private stepsEl!: HTMLElement;
  private kpiEl!: HTMLElement;
  private accessEl!: HTMLElement;
  private scopeCanvas!: HTMLCanvasElement;
  private scopeLegendEl!: HTMLElement;
  private logEl!: HTMLElement;
  private postFxInput!: HTMLInputElement;

  constructor(root: HTMLElement, cb: FlatpackHudCallbacks) {
    this.root = root;
    this.cb = cb;
    this.renderShell();
  }

  private renderShell(): void {
    this.root.innerHTML = `
      <div class="hud-card topbar">
        <div class="topbar-group">
          <div class="brand">
            <span class="brand-kicker">CORELLIALAB // BIMANUAL ASSEMBLY PROOF</span>
            <span class="brand-title">Flat-Pack Cabinet Cell (7-DOF + Toolbelt + Rapier3D)</span>
          </div>
          <div class="mode-pills" id="fp-modes"></div>
        </div>
        <div class="topbar-group">
          <button class="btn primary" id="fp-play">❚❚ Pause</button>
          <div class="seg-group" id="fp-speeds"></div>
          <button class="btn" id="fp-reset">↺ Reset</button>
          <a class="btn" href="./index.html">← Overview</a>
          <a class="btn" href="./framing.html">Room Frame ↗</a>
          <a class="btn" href="./monographs.html#v2/06-flatpack-demo">Monographs ↗</a>
        </div>
      </div>

      <div class="workspace-row">
        <div class="side-col">
          <div class="hud-card card-section">
            <div class="sec-header">
              <span>Execution Status</span>
              <span id="fp-pct">0.0% · 0.0s</span>
            </div>
            <div class="progress-track"><div class="progress-fill" id="fp-progress" style="width:0%"></div></div>
            <div class="status-banner" id="fp-banner">Initializing Rapier3D physics & 7-DOF planner…</div>
          </div>

          <div class="hud-card card-section">
            <div class="sec-header"><span>Bimanual 7-DOF Torso & Toolbelt</span></div>
            <div id="fp-arms" style="display:flex;flex-direction:column;gap:6px;"></div>
          </div>

          <div class="hud-card card-section card-scroll" style="flex:1;">
            <div class="sec-header"><span>Subassembly Sequence (ASP)</span></div>
            <div id="fp-steps" style="display:flex;flex-direction:column;gap:4px;"></div>
          </div>
        </div>

        <div class="center-col">
          <div class="hud-card disturbance-dock">
            <span class="disturb-label">LIVE DISTURBANCES</span>
            <button class="btn disturb" id="fp-bump" title="Shove held panel, clamped carcass, or finished cabinet (Hotkey: B)">⚡ Bump Workpiece</button>
            <button class="btn disturb" id="fp-scramble" title="Slide & spin next staged panel for AprilTag visual servoing (Hotkey: S)">⚡ Scramble Panel</button>
            <button class="btn disturb" id="fp-knock" title="Pop active screw off driver bit mid-rundown or arm next screw (Hotkey: K)">⚡ Knock Screw</button>
            <button class="btn disturb-toggle" id="fp-click-bump" title="Click any 3D panel directly to shove it (or hold Shift+Click anytime)">🎯 Click-to-Bump</button>
            <span class="disturb-hint">Shift+Click any panel</span>
          </div>
        </div>

        <div class="side-col right">
          <div class="hud-card card-section">
            <div class="sec-header"><span>Hardware-Readiness Proof</span></div>
            <div class="kpi-grid" id="fp-kpis"></div>
            <div id="fp-access"></div>
          </div>

          <div class="hud-card card-section">
            <div class="sec-header">
              <span>Live Torque-Angle T(θ) & Fz</span>
              <span id="fp-scope-screw">—</span>
            </div>
            <div class="scope-wrap">
              <canvas class="scope-canvas" id="fp-scope" width="286" height="104"></canvas>
              <div class="scope-legend" id="fp-scope-legend">
                <span>T(θ) N·m</span>
                <span>Target 3.4–4.2 N·m</span>
              </div>
            </div>
          </div>

          <div class="hud-card card-section card-scroll" style="flex:1;">
            <div class="sec-header"><span>Closed-Loop Controller Trace</span></div>
            <div class="event-list" id="fp-log"></div>
          </div>
        </div>
      </div>

      <div class="hud-card bottombar">
        <div class="topbar-group" id="fp-cams"></div>
        <div class="topbar-group">
          <label class="toggle-label"><input type="checkbox" id="opt-ghosts" checked /> Ghosts</label>
          <label class="toggle-label"><input type="checkbox" id="opt-vision" checked /> Wrist-Cam FOV</label>
          <label class="toggle-label"><input type="checkbox" id="opt-capsules" /> Collision Capsules</label>
          <label class="toggle-label"><input type="checkbox" id="opt-follow" /> Follow Tool</label>
          <label class="toggle-label"><input type="checkbox" id="opt-postfx" checked /> N8AO/FX</label>
        </div>
      </div>
    `;

    const modesEl = this.root.querySelector('#fp-modes')!;
    for (const m of MODE_DEFS) {
      const btn = document.createElement('button');
      btn.className = `pill-btn${m.tone ? ' ' + m.tone : ''}`;
      btn.textContent = m.label;
      btn.addEventListener('click', () => this.cb.onSelectMode(m.id));
      modesEl.appendChild(btn);
      this.modeBtns.set(m.id, btn);
    }

    this.playBtn = this.root.querySelector('#fp-play') as HTMLButtonElement;
    this.playBtn.addEventListener('click', () => this.cb.onTogglePlay());

    const speedsEl = this.root.querySelector('#fp-speeds')!;
    for (const mult of [0.5, 1, 2, 4]) {
      const b = document.createElement('button');
      b.className = 'seg-btn';
      b.textContent = `${mult}×`;
      b.addEventListener('click', () => this.cb.onSetSpeed(mult));
      speedsEl.appendChild(b);
      this.speedBtns.set(mult, b);
    }

    this.root.querySelector('#fp-reset')!.addEventListener('click', () => this.cb.onReset());

    this.root.querySelector('#fp-bump')!.addEventListener('click', () => this.cb.onBumpWorkpiece());
    this.root.querySelector('#fp-scramble')!.addEventListener('click', () => this.cb.onScrambleNextPanel());
    this.knockBtn = this.root.querySelector('#fp-knock') as HTMLButtonElement;
    this.knockBtn.addEventListener('click', () => this.cb.onKnockScrew());
    this.clickBumpBtn = this.root.querySelector('#fp-click-bump') as HTMLButtonElement;
    this.clickBumpBtn.addEventListener('click', () => this.cb.onToggleBumpMode());

    const camsEl = this.root.querySelector('#fp-cams')!;
    for (const cam of CAMERA_PRESETS) {
      const b = document.createElement('button');
      b.className = 'btn';
      b.textContent = cam.label;
      b.addEventListener('click', () => this.cb.onCameraPreset(cam.pos, cam.target));
      camsEl.appendChild(b);
    }

    const bindOpt = (
      id: string,
      key: 'showGhosts' | 'showVisionCones' | 'showCapsules' | 'followActiveTool' | 'postFx',
    ) => {
      const el = this.root.querySelector(id) as HTMLInputElement;
      el.addEventListener('change', () => this.cb.onToggleOption(key, el.checked));
      return el;
    };
    bindOpt('#opt-ghosts', 'showGhosts');
    bindOpt('#opt-vision', 'showVisionCones');
    bindOpt('#opt-capsules', 'showCapsules');
    bindOpt('#opt-follow', 'followActiveTool');
    this.postFxInput = bindOpt('#opt-postfx', 'postFx');

    this.bannerEl = this.root.querySelector('#fp-banner')!;
    this.progressFillEl = this.root.querySelector('#fp-progress')!;
    this.progressLabelEl = this.root.querySelector('#fp-pct')!;
    this.armsEl = this.root.querySelector('#fp-arms')!;
    this.stepsEl = this.root.querySelector('#fp-steps')!;
    this.kpiEl = this.root.querySelector('#fp-kpis')!;
    this.accessEl = this.root.querySelector('#fp-access')!;
    this.scopeCanvas = this.root.querySelector('#fp-scope') as HTMLCanvasElement;
    this.scopeLegendEl = this.root.querySelector('#fp-scope-legend')!;
    this.logEl = this.root.querySelector('#fp-log')!;
  }

  public syncControls(opts: {
    playing: boolean;
    speed: number;
    mode: SimMode;
    postFx: boolean;
    bumpMode: boolean;
  }): void {
    this.playBtn.textContent = opts.playing ? '❚❚ Pause' : '▶ Play';
    for (const [id, btn] of this.modeBtns.entries()) {
      btn.classList.toggle('active', id === opts.mode);
    }
    for (const [s, btn] of this.speedBtns.entries()) {
      btn.classList.toggle('active', s === opts.speed);
    }
    this.postFxInput.checked = opts.postFx;
    this.clickBumpBtn.classList.toggle('active', opts.bumpMode);
    this.clickBumpBtn.textContent = opts.bumpMode ? '🎯 Click-to-Bump ON' : '🎯 Click-to-Bump';
  }

  public update(snap: FlatpackSnapshot): void {
    const m = snap.metrics;
    this.progressFillEl.style.width = `${m.completionPct}%`;
    this.progressLabelEl.textContent = `${m.completionPct.toFixed(0)}% · ${snap.timeSec.toFixed(1)}s`;

    // Sync armed Screw Knock indicator
    this.knockBtn.classList.toggle('armed', snap.manualScrewFaultArmed);
    this.knockBtn.textContent = snap.manualScrewFaultArmed ? '⚡ Knock Armed!' : '⚡ Knock Screw';
    this.knockBtn.disabled = Boolean(m.missionComplete || m.missionHaltedReason);

    // Status banner
    if (m.missionHaltedReason) {
      this.bannerEl.className = 'status-banner danger';
      this.bannerEl.textContent = m.missionHaltedReason;
    } else if (snap.activeDisturbance) {
      const d = snap.activeDisturbance;
      this.bannerEl.className = 'status-banner warn';
      const desc =
        d.kind === 'HELD_IMPEDANCE'
          ? `IMPEDANCE RECOIL (${d.magnitudeN} N on ${d.panelId}): Compliant arm damping external shock back to datum…`
          : d.kind === 'CARCASS_SHOVE'
            ? `CARCASS SHOVE (${d.magnitudeN} N on ${d.panelId}): Head Stereo Cam re-localizing shifted datum frame…`
            : d.kind === 'STAGED_SCRAMBLE'
              ? `PANEL SCRAMBLED (${d.magnitudeN} N on ${d.panelId}): Wrist-Cam AprilTag visual servoing tracking live pose…`
              : d.kind === 'SCREW_KNOCK'
                ? `LIVE SCREW KNOCK (${d.magnitudeN} N): Screw popped off bit — reloading spare M5 from magazine…`
                : `RIGIDITY SHOVE TEST (${d.magnitudeN} N): 16-joint unclamped cabinet sliding solid & upright!`;
      this.bannerEl.textContent = desc;
    } else if (m.missionComplete) {
      this.bannerEl.className = 'status-banner ok';
      this.bannerEl.textContent = `CERTIFIED: 6/6 panels flush (≤${m.maxSeatedSeamGapMm.toFixed(1)}mm), ${m.verifiedGrasps} DFAA grasps (0 air-pinch), ${m.collisionViolations} collisions.`;
    } else if (snap.lastSeamCheck && !snap.lastSeamCheck.passed) {
      this.bannerEl.className = 'status-banner warn';
      this.bannerEl.textContent = `SEAM-GAP RECOVERY: Edge-on cam caught ${snap.lastSeamCheck.gapMm.toFixed(1)}mm gap on ${snap.lastSeamCheck.panelA}↔${snap.lastSeamCheck.panelB} — pressing flush before fastening…`;
    } else if (snap.headCam.active) {
      this.bannerEl.className = 'status-banner ok';
      this.bannerEl.textContent = `MULTI-VIEW QA: ${snap.headCam.label} (${snap.headCam.status})`;
    } else if (snap.activeFastenerFault !== 'NONE') {
      this.bannerEl.className = 'status-banner warn';
      this.bannerEl.textContent =
        snap.activeFastenerFault === 'SCREW_POP_OUT'
          ? `POP-OUT RECOVERY: Ejected ${snap.activeScrewId} onto bench — reloading spare M5 from waist magazine…`
          : `CAM-OUT RECOVERY: Bit slip on ${snap.activeScrewId} — backing off for spiral re-seat (+34 N preload)…`;
    } else {
      this.bannerEl.className = 'status-banner';
      const active = snap.steps.find((s) => s.status === 'ACTIVE' || s.status === 'RECOVERING');
      this.bannerEl.textContent = active ? active.label : 'Running bimanual subassembly sequence…';
    }

    // Arm L & R cards
    const renderArm = (arm: FlatpackSnapshot['arms']['LEFT']) => {
      const heldText =
        arm.holdingPanelIds.length > 0
          ? `DFAA Lock (${(arm.jawGapM * 1000).toFixed(0)}mm): ${arm.engagedFeatureId ?? arm.holdingPanelIds.join('+')}`
          : arm.loadedScrewId
            ? `Bit loaded: ${arm.loadedScrewId} (${arm.spindleRpm.toFixed(0)} RPM)`
            : arm.wristCam.active
              ? `Wrist-Cam: ${arm.wristCam.status} (${arm.wristCam.errorMm.toFixed(2)}mm)`
              : arm.activeTool === 'PARALLEL_GRIPPER'
                ? `Jaws open: ${(arm.jawGapM * 1000).toFixed(0)}mm · Free`
                : 'Free / Transit';
      return `
        <div class="arm-box">
          <div class="arm-top">
            <span class="arm-name ${arm.armId === 'LEFT' ? 'left' : 'right'}">ARM ${arm.armId}</span>
            ${toolBadgeHtml(arm.activeTool)}
          </div>
          <div class="arm-action">${arm.actionLabel}</div>
          <div class="kpi-sub">${heldText}</div>
        </div>
      `;
    };
    this.armsEl.innerHTML = renderArm(snap.arms.LEFT) + renderArm(snap.arms.RIGHT);

    // Steps list
    this.stepsEl.innerHTML = snap.steps
      .map((s) => {
        const icon =
          s.status === 'DONE'
            ? '✓'
            : s.status === 'ACTIVE'
              ? '●'
              : s.status === 'RECOVERING'
                ? '↻'
                : s.status === 'FAILED'
                  ? '✕'
                  : '·';
        return `
          <div class="step-item ${s.status}">
            <div class="step-dot">${icon}</div>
            <div>
              <div class="step-title">${s.label}</div>
              <div class="step-detail">${s.detail}</div>
            </div>
          </div>
        `;
      })
      .join('');

    // Proof KPIs
    const clipOk = m.collisionViolations === 0;
    const graspOk = m.invalidGrasps === 0;
    const seamOk = m.maxSeatedSeamGapMm <= 1.5;
    const gravOk = m.gravityStable;
    this.kpiEl.innerHTML = `
      <div class="kpi-tile ${clipOk ? 'ok' : 'danger'}">
        <div class="kpi-label">Zero-Clipping Check</div>
        <div class="kpi-value">${m.collisionViolations} Violations</div>
        <div class="kpi-sub">Clearance: ${m.minClearanceMm >= 0 ? '+' : ''}${m.minClearanceMm.toFixed(1)} mm</div>
      </div>
      <div class="kpi-tile ${graspOk && seamOk ? 'ok' : 'danger'}">
        <div class="kpi-label">DFAA Grasps & Seams</div>
        <div class="kpi-value">${m.verifiedGrasps} OK · ${m.invalidGrasps} Air</div>
        <div class="kpi-sub">Max Seam: ${m.maxSeatedSeamGapMm.toFixed(1)} mm (≤1.5)</div>
      </div>
      <div class="kpi-tile ${gravOk ? 'ok' : 'danger'}">
        <div class="kpi-label">Physics & Clamps</div>
        <div class="kpi-value">${m.screwsSeated}/${m.screwsTotal} · ${gravOk ? 'STABLE' : 'COLLAPSED'}</div>
        <div class="kpi-sub">${m.activeRapierJoints} Joints · Clamps ${snap.platenClampsEngaged ? 'ON' : 'OFF'}</div>
      </div>
      <div class="kpi-tile ${m.disturbancesRecovered > 0 ? 'ok' : ''}">
        <div class="kpi-label">QA & Disturbances</div>
        <div class="kpi-value">${m.verificationsPassed} QA · ${m.disturbancesRecovered}/${m.disturbancesInjected} Dist</div>
        <div class="kpi-sub">Pop:${m.popOutsDetected} · Cam:${m.camOutsDetected} · Seam:${m.seamFaultsRecovered}</div>
      </div>
    `;

    // Multi-view seam verification + interior corner tool access proof badges
    const badges: string[] = [];
    if (snap.lastSeamCheck) {
      const sc = snap.lastSeamCheck;
      const modeLbl = sc.method === 'ROTATE_TO_HEAD_CAM' ? 'Head Stereo' : 'Edge-On Cam';
      badges.push(`
        <div class="status-banner ${sc.passed ? 'ok' : 'warn'}" style="font-size:10.5px;">
          ${modeLbl} (${sc.panelA}↔${sc.panelB}): ${sc.gapMm.toFixed(2)} mm → ${sc.passed ? 'PASS ≤1.5mm' : 'FAULT >1.5mm'}
        </div>
      `);
    }
    if (snap.lastToolCheck) {
      const tc = snap.lastToolCheck;
      badges.push(`
        <div class="status-banner ${tc.feasible ? 'ok' : 'danger'}" style="font-size:10.5px;">
          Corner Check (${tc.screwId}): ${tc.testedTool} → ${
            tc.feasible
              ? `CLEAR (+${tc.clearanceMm.toFixed(1)} mm)`
              : `BLOCKED (${tc.clearanceMm.toFixed(1)} mm vs ${tc.blockedBy})`
          }
        </div>
      `);
    }
    this.accessEl.innerHTML = badges.join('');

    // Torque-Angle Oscilloscope
    const screwLabel = this.root.querySelector('#fp-scope-screw')!;
    screwLabel.textContent = snap.activeScrewId ? `${snap.activeScrewId} (${snap.activeFastenerFault === 'NONE' ? 'OK' : snap.activeFastenerFault})` : 'IDLE';
    this.drawTorqueScope(snap.torqueTrace);

    // Event log
    this.logEl.innerHTML = snap.eventLog
      .slice(0, 18)
      .map(
        (e) =>
          `<div class="event-row ${e.level}"><span class="event-time">[${e.timeSec.toFixed(1)}s]</span><strong>${e.source}:</strong> ${e.message}</div>`,
      )
      .join('');
  }

  private drawTorqueScope(samples: TorqueSample[]): void {
    const ctx = this.scopeCanvas.getContext('2d');
    if (!ctx) return;
    const w = this.scopeCanvas.width;
    const h = this.scopeCanvas.height;

    ctx.clearRect(0, 0, w, h);
    ctx.fillStyle = '#060a12';
    ctx.fillRect(0, 0, w, h);

    // Grid lines
    ctx.strokeStyle = 'rgba(148,163,184,0.14)';
    ctx.lineWidth = 1;
    for (let i = 1; i <= 4; i++) {
      const y = h - (i / 5) * h;
      ctx.beginPath();
      ctx.moveTo(0, y);
      ctx.lineTo(w, y);
      ctx.stroke();
    }

    // Green target torque seating band (3.4 .. 4.4 N·m out of 5.0 N·m full scale)
    const yTop = h - (4.4 / 5.0) * h;
    const yBot = h - (3.4 / 5.0) * h;
    ctx.fillStyle = 'rgba(16, 185, 129, 0.14)';
    ctx.fillRect(0, yTop, w, yBot - yTop);

    if (samples.length === 0) {
      ctx.fillStyle = '#64748b';
      ctx.font = '10px JetBrains Mono, monospace';
      ctx.fillText('Awaiting DC nutrunner rundown…', 12, h / 2 + 3);
      this.scopeLegendEl.innerHTML = `<span>T(θ) N·m</span><span>Target 3.4–4.2 N·m</span>`;
      return;
    }

    // Plot Axial Force Fz (0..50 N) as subtle dashed amber curve
    ctx.strokeStyle = 'rgba(245, 158, 11, 0.55)';
    ctx.lineWidth = 1.3;
    ctx.beginPath();
    samples.forEach((pt, idx) => {
      const x = (pt.angleDeg / 1440) * (w - 12) + 6;
      const y = h - (Math.min(50, pt.axialForceN) / 50) * (h - 10) - 5;
      if (idx === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    });
    ctx.stroke();

    // Plot Torque T(θ) (0..5 N·m) as crisp bright cyan curve
    ctx.strokeStyle = '#38bdf8';
    ctx.lineWidth = 2;
    ctx.beginPath();
    samples.forEach((pt, idx) => {
      const x = (pt.angleDeg / 1440) * (w - 12) + 6;
      const y = h - (Math.min(5.0, pt.torqueNm) / 5.0) * (h - 10) - 5;
      if (idx === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    });
    ctx.stroke();

    // Mark fault points (Pop-Out / Cam-Out) with red rings!
    for (const pt of samples) {
      if (pt.fault !== 'NONE') {
        const x = (pt.angleDeg / 1440) * (w - 12) + 6;
        const y = h - (Math.min(5.0, pt.torqueNm) / 5.0) * (h - 10) - 5;
        ctx.fillStyle = '#ef4444';
        ctx.beginPath();
        ctx.arc(x, y, 4, 0, Math.PI * 2);
        ctx.fill();
      }
    }

    const last = samples[samples.length - 1];
    this.scopeLegendEl.innerHTML = `
      <span style="color:#38bdf8">T: ${last.torqueNm.toFixed(2)} N·m</span>
      <span style="color:#f59e0b">Fz: ${last.axialForceN.toFixed(1)} N</span>
      <span>θ: ${last.angleDeg.toFixed(0)}°</span>
    `;
  }
}
