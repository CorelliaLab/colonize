// Interactive Mission Control UI controller for the Colonize lunar swarm simulator.

import { ROLES, ROLE_META } from '../src/constants.js';
import { MoonbaseSim } from '../src/sim.js';
import { exportAsciiSlices, exportWarpCraftPayload } from '../src/warpcraft_export.js';
import { VoxelCutawayRenderer } from './renderer3d.js';

export function mountColonizeApp(root = document) {
  const canvas = root.getElementById('viewport3d');
  const labelCanvas = root.getElementById('labelOverlay');
  const roleChartCanvas = root.getElementById('roleChart');

  let seed = 42;
  let numAgents = 28;
  let playing = true;
  let speed = 3; // ticks per animation frame

  let sim = new MoonbaseSim({ seed, numAgents });
  const renderer = new VoxelCutawayRenderer(canvas, labelCanvas);

  // Sync canvas sky theme cleanly with light/dark mode if present
  function syncTheme() {
    const isLight = document.documentElement.classList.contains('light');
    renderer.options.darkSky = !isLight;
    renderer.meshDirty = true;
    drawRoleChart();
  }
  window.addEventListener('themechange', syncTheme);

  // UI elements
  const btnPlay = root.getElementById('btnPlay');
  const btnReset = root.getElementById('btnReset');
  const btnFast = root.getElementById('btnFast');
  const selSpeed = root.getElementById('selSpeed');
  const inpSeed = root.getElementById('inpSeed');
  const rngAgents = root.getElementById('rngAgents');
  const lblAgents = root.getElementById('lblAgents');
  const selCutaway = root.getElementById('selCutaway');
  const sliceWrap = root.getElementById('sliceWrap');
  const rngSlice = root.getElementById('rngSlice');
  const lblSlice = root.getElementById('lblSlice');
  const chkLabels = root.getElementById('chkLabels');
  const btnExportJson = root.getElementById('btnExportJson');
  const btnExportAscii = root.getElementById('btnExportAscii');

  function resetSim(newSeed = seed, newAgents = numAgents) {
    seed = Number(newSeed) || 42;
    numAgents = Number(newAgents) || 28;
    sim = new MoonbaseSim({ seed, numAgents });
    renderer.meshDirty = true;
    updateTelemetry();
  }

  btnPlay?.addEventListener('click', () => {
    playing = !playing;
    btnPlay.textContent = playing ? 'Pause' : 'Play';
  });

  btnReset?.addEventListener('click', () => {
    resetSim(Number(inpSeed?.value || 42) + 1, numAgents);
    if (inpSeed) inpSeed.value = String(seed);
  });

  inpSeed?.addEventListener('change', () => {
    resetSim(Number(inpSeed.value || 42), numAgents);
  });

  btnFast?.addEventListener('click', () => {
    // Fast-forward up to 2200 ticks to inspect the completed pressurized base immediately
    let guard = 0;
    while (sim.completedTick === null && guard < 260) {
      sim.step(10);
      guard++;
    }
    if (sim.completedTick === null) sim.step(30);
    renderer.meshDirty = true;
    updateTelemetry();
  });

  selSpeed?.addEventListener('change', () => {
    speed = Number(selSpeed.value) || 3;
  });

  rngAgents?.addEventListener('input', () => {
    if (lblAgents) lblAgents.textContent = `${rngAgents.value} bots`;
  });
  rngAgents?.addEventListener('change', () => {
    resetSim(seed, Number(rngAgents.value));
  });

  selCutaway?.addEventListener('change', () => {
    renderer.options.cutawayMode = selCutaway.value;
    if (sliceWrap) sliceWrap.style.display = selCutaway.value === 'slice' ? 'flex' : 'none';
    renderer.meshDirty = true;
  });

  rngSlice?.addEventListener('input', () => {
    renderer.options.sliceY = Number(rngSlice.value);
    if (lblSlice) lblSlice.textContent = `Y=${rngSlice.value}`;
    renderer.meshDirty = true;
  });

  chkLabels?.addEventListener('change', () => {
    renderer.options.showLabels = chkLabels.checked;
  });

  // Camera preset buttons
  root.querySelectorAll('[data-cam]').forEach((btn) => {
    btn.addEventListener('click', () => {
      renderer.setCameraPreset(btn.dataset.cam);
      root.querySelectorAll('[data-cam]').forEach((b) => b.classList.remove('active'));
      btn.classList.add('active');
    });
  });

  // Overlay mode buttons
  root.querySelectorAll('[data-overlay]').forEach((btn) => {
    btn.addEventListener('click', () => {
      renderer.options.overlay = btn.dataset.overlay;
      renderer.meshDirty = true;
      root.querySelectorAll('[data-overlay]').forEach((b) => b.classList.remove('active'));
      btn.classList.add('active');
    });
  });

  function downloadBlob(filename, text, mime) {
    const blob = new Blob([text], { type: mime });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = filename;
    a.click();
    setTimeout(() => URL.revokeObjectURL(url), 1000);
  }

  btnExportJson?.addEventListener('click', () => {
    const payload = exportWarpCraftPayload(sim);
    downloadBlob(`colonize_seed${sim.seed}_t${sim.tick}_warpcraft.json`, JSON.stringify(payload), 'application/json');
  });

  btnExportAscii?.addEventListener('click', () => {
    const txt = exportAsciiSlices(sim);
    downloadBlob(`colonize_seed${sim.seed}_t${sim.tick}_ascii.txt`, txt, 'text/plain');
  });

  function setCheck(id, ok, detail) {
    const el = root.getElementById(id);
    if (!el) return;
    const dot = el.querySelector('.dot');
    const val = el.querySelector('.val');
    if (dot) {
      dot.style.background = ok ? '#10b981' : '#f59e0b';
    }
    if (val) val.textContent = detail;
  }

  function drawRoleChart() {
    if (!roleChartCanvas) return;
    const ctx = roleChartCanvas.getContext('2d');
    const dpr = Math.min(2, window.devicePixelRatio || 1);
    const cw = Math.max(120, roleChartCanvas.clientWidth || 280);
    const ch = Math.max(70, roleChartCanvas.clientHeight || 96);
    if (roleChartCanvas.width !== Math.floor(cw * dpr) || roleChartCanvas.height !== Math.floor(ch * dpr)) {
      roleChartCanvas.width = Math.floor(cw * dpr);
      roleChartCanvas.height = Math.floor(ch * dpr);
    }
    const W = roleChartCanvas.width;
    const H = roleChartCanvas.height;
    ctx.clearRect(0, 0, W, H);

    const hist = sim.history;
    if (!hist || hist.length < 2) return;

    const totalAgents = Math.max(1, sim.agents.length);
    const dx = W / Math.max(1, hist.length - 1);

    // Draw stacked area chart of dynamic role proportions
    const cumBottom = new Float32Array(hist.length);
    for (let ri = 0; ri < ROLES.length; ri++) {
      const role = ROLES[ri];
      ctx.beginPath();
      for (let i = 0; i < hist.length; i++) {
        const yTop = H * (1 - (cumBottom[i] + (hist[i].roleCounts[role] || 0)) / totalAgents);
        const x = i * dx;
        if (i === 0) ctx.moveTo(x, yTop);
        else ctx.lineTo(x, yTop);
      }
      for (let i = hist.length - 1; i >= 0; i--) {
        const yBot = H * (1 - cumBottom[i] / totalAgents);
        ctx.lineTo(i * dx, yBot);
      }
      ctx.closePath();
      ctx.fillStyle = ROLE_META[role].color;
      ctx.globalAlpha = 0.85;
      ctx.fill();
      for (let i = 0; i < hist.length; i++) {
        cumBottom[i] += hist[i].roleCounts[role] || 0;
      }
    }
    ctx.globalAlpha = 1.0;
  }

  function updateTelemetry() {
    const p = sim.getProgress();
    const sys = p.systems;

    const elTick = root.getElementById('statTick');
    const elProg = root.getElementById('statProg');
    const elBar = root.getElementById('progBarFill');
    const elBadge = root.getElementById('missionStatus');

    if (elTick) elTick.textContent = `T+${p.tick}`;
    if (elProg) elProg.textContent = `${p.pct.toFixed(1)}% (${p.done}/${p.total})`;
    if (elBar) elBar.style.width = `${Math.min(100, p.pct)}%`;
    if (elBadge) {
      if (sys?.ready?.allPassed && p.done === p.total) {
        elBadge.textContent = `ONLINE @ T+${sim.completedTick ?? p.tick}`;
        elBadge.style.color = '#10b981';
      } else {
        const activeCount = p.unlockedWaves.filter(Boolean).length;
        elBadge.textContent = `BUILDING · WAVE ${activeCount}/8`;
        elBadge.style.color = '#f59e0b';
      }
    }

    if (sys) {
      setCheck('chkAir', sys.ready.airtight, `${sys.air.sealedRooms}/${sys.air.totalRooms} sealed`);
      setCheck('chkIso', sys.ready.isolated, sys.air.isolationPassed ? '5/5 isolated' : 'sealing doors');
      setCheck('chkO2', sys.ready.breathable, `${sys.air.breathableRooms}/${sys.air.totalRooms} breathable`);
      setCheck(
        'chkPower',
        sys.ready.electrical,
        `${sys.electrical.poweredDevices}/${sys.electrical.totalDevices} · +${sys.electrical.netKW} kW`
      );
      setCheck(
        'chkPlumb',
        sys.ready.plumbing,
        `${sys.plumbing.connectedFixtures}/${sys.plumbing.totalFixtures} wet → waste`
      );
      setCheck(
        'chkLight',
        sys.ready.lighting,
        `${sys.lighting.litRooms}/${sys.lighting.totalRooms} rooms (${sys.lighting.poweredLights}/${sys.lighting.totalLights})`
      );

      // Update compact room list
      const roomList = root.getElementById('roomList');
      if (roomList) {
        let html = '';
        for (const r of sys.air.rooms) {
          const col = r.breathable ? '#10b981' : r.sealed ? '#f59e0b' : '#64748b';
          const status = r.breathable ? `O2 ${r.o2Pct}%` : r.sealed ? 'Sealed' : `${r.excavatedPct}% dug`;
          html += `<div class="room-row"><span class="room-name"><span class="mini-dot" style="background:${col}"></span>${r.name}</span><span class="mono">${status}</span></div>`;
        }
        roomList.innerHTML = html;
      }
    }

    // Inventory & ISRU foraging counters
    const elReg = root.getElementById('invReg');
    const elMet = root.getElementById('invMet');
    const elIce = root.getElementById('invIce');
    const elCmp = root.getElementById('invCmp');
    const elDepot = root.getElementById('depotStatus');
    if (elReg) elReg.textContent = `${p.inventory.regolith} (+${sim.stats.excavatedRegolith} dug)`;
    if (elMet) elMet.textContent = `${p.inventory.metal} (+${p.foraged.metal} mined)`;
    if (elIce) elIce.textContent = `${p.inventory.ice} (+${p.foraged.ice} mined)`;
    if (elCmp) elCmp.textContent = `${p.inventory.components} cores`;
    if (elDepot) elDepot.textContent = p.storageOnline ? 'Storage Depot Active' : 'Lander Dropoff';

    // Role counts & total switches
    const counts = {};
    for (const r of ROLES) counts[r] = 0;
    let switches = 0;
    for (const a of sim.agents) {
      counts[a.role]++;
      switches += a.roleSwitches;
    }
    const roleLegend = root.getElementById('roleLegend');
    if (roleLegend) {
      roleLegend.innerHTML = ROLES.map(
        (r) =>
          `<span class="role-chip"><span class="mini-dot" style="background:${ROLE_META[r].color}"></span>${ROLE_META[r].label.split(' ')[0]} <b>${counts[r]}</b></span>`
      ).join('');
    }
    const elSw = root.getElementById('statSwitches');
    if (elSw) elSw.textContent = `${switches} switches`;

    drawRoleChart();
  }

  // Expose live inspection hook for automated verification
  window.__colonize = {
    getSim: () => sim,
    getRenderer: () => renderer,
    fastForward: () => btnFast?.click(),
    setOverlay: (ov) => {
      renderer.options.overlay = ov;
      renderer.meshDirty = true;
    },
    setCutaway: (mode, sliceY) => {
      renderer.options.cutawayMode = mode;
      if (sliceY !== undefined) renderer.options.sliceY = sliceY;
      renderer.meshDirty = true;
    },
  };

  syncTheme();
  updateTelemetry();

  let frame = 0;
  function loop() {
    if (playing && !(sim.completedTick !== null && sim.tick > sim.completedTick + 80)) {
      sim.step(speed);
    }
    renderer.render(sim);
    frame++;
    if (frame % 6 === 0) updateTelemetry();
    requestAnimationFrame(loop);
  }
  requestAnimationFrame(loop);
}
