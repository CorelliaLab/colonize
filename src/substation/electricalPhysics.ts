import {
  DETC_TAP_FACTORS,
  NOMINAL_PHASE_TURNS_RATIO,
  RATED_I_HV_FLA,
  RATED_KVA,
  RATED_V_HV_KV,
  RATED_V_LV_LL,
  RATED_Z_PU,
} from './substationSpec.ts';
import type { ElectricalTelemetry, JointThermalState, SwitchgearAndLotoState, Vec3 } from './types.ts';

export interface ElectricalStepInputs {
  dt: number;
  simTimeSec: number;
  sw: SwitchgearAndLotoState;
  joints: Record<string, JointThermalState>;
  cadweldsDone: number;
  hvSpansInstalled: boolean;
  hvDroppersInstalled: boolean;
  lvShuntsInstalled: boolean;
  swappedPhaseWiring: boolean;
  porcelainFractured: boolean;
}

const AMBIENT_TEMP_C = 24.0;

/**
 * Contact resistance (micro-ohms) as a realistic nonlinear function of bolted torque ratio.
 * Properly torqued NEMA 4-hole Belleville copper bus joint (54 N·m) ≈ 16 µΩ.
 * Severely under-torqued joint (~12 N·m) jumps to ~2,450 µΩ -> >135 °C FLIR thermal hotspot!
 */
export function computeJointMicroOhms(torqueNm: number, targetTorqueNm: number, seated: boolean): number {
  if (!seated) return 9500;
  const ratio = Math.max(0.1, Math.min(1.2, torqueNm / Math.max(1, targetTorqueNm)));
  if (ratio >= 0.92) return 16 + (1.0 - Math.min(1, ratio)) * 45;
  // Loose/under-compressed Belleville washer contact constriction resistance spike
  const deficit = 1.0 - ratio;
  return 18 + Math.round(3600 * deficit * deficit);
}

/**
 * Coupled Quasi-Static 3-Phase Electrical, Dielectric, Grounding & Thermal Physics Engine.
 * Drives live voltage/current propagation, 6-10x magnetizing inrush, oil ASTM D877 breakdown,
 * IEEE 80 ground resistance / touch voltage, I^2 R joint heating (FLIR), and A-B-C motor rotation.
 */
export class SubstationElectricalEngine {
  private prevTxEnergized = false;
  private inrushElapsedSec = 99;
  private inrushPeakAmps = 0;
  private pumpRpm = 0;
  private lightsFrac = 0;
  private buchholzGasCm3 = 0;
  private buchholzTrip = false;
  private relay87TTrip = false;
  private arcFlashActive = false;
  private arcFlashPos: Vec3 = { x: -2.35, y: 3.6, z: 0 };
  private inrushTrace: { t: number; iAmps: number; h2Pct: number }[] = [];
  private reversePhaseTripped = false;

  public reset(): void {
    this.prevTxEnergized = false;
    this.inrushElapsedSec = 99;
    this.inrushPeakAmps = 0;
    this.pumpRpm = 0;
    this.lightsFrac = 0;
    this.buchholzGasCm3 = 0;
    this.buchholzTrip = false;
    this.relay87TTrip = false;
    this.arcFlashActive = false;
    this.inrushTrace = [];
    this.reversePhaseTripped = false;
  }

  public triggerArcFlash(pos: Vec3): void {
    this.arcFlashActive = true;
    this.arcFlashPos = { ...pos };
  }

  public isReversePhaseTripped(): boolean {
    return this.reversePhaseTripped;
  }

  public step(inp: ElectricalStepInputs): ElectricalTelemetry {
    const { dt, simTimeSec, sw, joints } = inp;

    // 1. IEEE 80 Ground Grid Resistance (6/6 Cadwelds -> 2.8 Ohm; 0/6 Cadwelds -> 68 Ohm!)
    const groundResistanceOhm =
      inp.cadweldsDone >= 6
        ? 2.8
        : inp.cadweldsDone === 0
          ? 68.0
          : Number((68.0 - inp.cadweldsDone * 10.6).toFixed(1));
    // Projected pad touch voltage under a 1,200 A phase-to-ground fault (~0.35 mesh factor)
    const projectedTouchVolts = Number(Math.min(4800, 1200 * groundResistanceOhm * 0.018).toFixed(0));

    // 2. Insulation Resistance (Megger), Polarization Index (IEEE 43) & Oil Dielectric (ASTM D877)
    const vacuumClean = sw.vacuumHoldPassed && sw.vacuumPressureTorr <= 1.05 && sw.airBleedDone;
    const oilFilled = sw.oilFillFrac >= 0.96;
    const oilDielectricKv = !oilFilled ? 8.0 : vacuumClean ? 42.5 : 16.2;
    const oilPowerFactorPct = !oilFilled ? 3.8 : vacuumClean ? 0.24 : 1.95;
    const insulationResistanceMohm = inp.porcelainFractured
      ? 12
      : !oilFilled
        ? 420
        : vacuumClean
          ? 4850
          : 260;
    const polarizationIndex = inp.porcelainFractured ? 1.02 : vacuumClean && oilFilled ? 2.68 : 1.16;

    // 3. Transformer Turns Ratio (TTR) from DETC off-circuit tap selector
    const tapFactor = DETC_TAP_FACTORS[sw.detcTapIndex] ?? 1.0;
    const ttrMeasuredRatio = Number((NOMINAL_PHASE_TURNS_RATIO * tapFactor).toFixed(3));
    const ttrErrorPct = Number(((tapFactor - 1.0) * 100).toFixed(2));

    // 4. DLRO max electrical bus/crimp joint resistance
    let dlroMaxMicroOhm = 16;
    for (const j of Object.values(joints)) {
      if (j.id.startsWith('belleville_') || j.id.startsWith('hv_crimp_')) {
        j.contactMicroOhm = computeJointMicroOhms(j.torqueNm, j.targetTorqueNm, j.seated);
        if (j.contactMicroOhm > dlroMaxMicroOhm) dlroMaxMicroOhm = j.contactMicroOhm;
      }
    }

    // 5. Circuit Connectivity & Energization Graph
    const genVoltageReady = sw.genEngineRunning && sw.genRpm >= 1700;
    const hvBusEnergized =
      genVoltageReady &&
      sw.westBreakerRackedIn &&
      sw.westBreakerClosed &&
      inp.hvSpansInstalled &&
      !this.relay87TTrip &&
      !this.buchholzTrip;

    const anyPpgOnLine =
      sw.ppgPhaseClampsAttached[0] || sw.ppgPhaseClampsAttached[1] || sw.ppgPhaseClampsAttached[2];

    // Closing 13.8 kV onto attached PPGs instantaneously trips 87T/50 overcurrent with arc flash!
    if (hvBusEnergized && anyPpgOnLine) {
      this.relay87TTrip = true;
      this.arcFlashActive = true;
      this.arcFlashPos = { x: -2.6, y: 4.45, z: 0 };
    }

    const txPrimaryEnergized =
      hvBusEnergized &&
      !anyPpgOnLine &&
      sw.goabBladeClosedFrac >= 0.95 &&
      inp.hvDroppersInstalled &&
      !this.relay87TTrip &&
      !this.buchholzTrip;

    // Energizing wet / un-vacuumed oil (BDV < 25 kV) or fractured porcelain trips Buchholz / 87T!
    if (txPrimaryEnergized && (oilDielectricKv < 25 || inp.porcelainFractured)) {
      this.buchholzGasCm3 = Math.min(450, this.buchholzGasCm3 + dt * 280);
      if (this.buchholzGasCm3 > 180) {
        this.buchholzTrip = true;
        this.relay87TTrip = true;
      }
    }

    // Detect rising edge of Primary Energization -> trigger realistic 6-10x Magnetizing Inrush!
    if (txPrimaryEnergized && !this.prevTxEnergized) {
      this.inrushElapsedSec = 0;
      this.inrushPeakAmps = RATED_I_HV_FLA * 7.8; // ~489.5 A peak (7.8x FLA!)
      this.inrushTrace = [];
    } else if (!txPrimaryEnergized) {
      this.inrushElapsedSec = 99;
    }
    this.prevTxEnergized = txPrimaryEnergized;

    const txSecondaryEnergized = txPrimaryEnergized && inp.lvShuntsInstalled;
    const eastBusEnergized = txSecondaryEnergized && sw.eastMainBreakerClosed;

    // 6. East Facility Staged Load Physics (277 V Lights + 480 V 3-Phase Dewatering Pump Skid)
    const lightsCommand = eastBusEnergized && sw.feederF1LightsClosed ? 1 : 0;
    this.lightsFrac += (lightsCommand - this.lightsFrac) * Math.min(1, dt * 10);

    const phaseSeq: 'A-B-C' | 'C-B-A' | 'DEAD' = !txSecondaryEnergized
      ? 'DEAD'
      : inp.swappedPhaseWiring
        ? 'C-B-A'
        : 'A-B-C';

    const pumpPowered = eastBusEnergized && sw.feederF2PumpClosed && !this.reversePhaseTripped;
    const targetRpm = pumpPowered ? (phaseSeq === 'C-B-A' ? -1800 : 1800) : 0;
    const rampRate = pumpPowered ? 540 : 720; // realistic 3.3s soft-starter ramp!
    if (this.pumpRpm < targetRpm) {
      this.pumpRpm = Math.min(targetRpm, this.pumpRpm + rampRate * dt);
    } else if (this.pumpRpm > targetRpm) {
      this.pumpRpm = Math.max(targetRpm, this.pumpRpm - rampRate * dt);
    }

    // Reverse-phase pump protection relay trips once swapped-phase motor clearly spins backward past -420 RPM!
    if (phaseSeq === 'C-B-A' && this.pumpRpm <= -420) {
      this.reversePhaseTripped = true;
    }

    const pumpSpeedFrac = Math.min(1, Math.abs(this.pumpRpm) / 1800);
    const pumpPressurePsi = this.pumpRpm > 0 ? Number((84.0 * pumpSpeedFrac * pumpSpeedFrac).toFixed(1)) : 0;

    // 7. Real Power Flow, Impedance Voltage Drop & Magnetizing Inrush Waveform
    const kwLights = 85.0 * this.lightsFrac;
    // Soft-start inrush + steady load for 2x 250 HP dewatering pump & cooling fans (~555 kW running)
    const kwPump = pumpPowered ? 110 + 445 * pumpSpeedFrac : 0;
    const activePowerKw = eastBusEnergized ? Number((kwLights + kwPump).toFixed(1)) : 0;
    const powerFactor =
      activePowerKw < 1 ? 1.0 : kwPump > 10 ? Number((0.98 * (kwLights / activePowerKw) + 0.91 * (kwPump / activePowerKw)).toFixed(2)) : 0.98;
    const apparentPowerKva = activePowerKw > 0.1 ? Number((activePowerKw / powerFactor).toFixed(1)) : 0;
    const loadPct = Number(((apparentPowerKva / RATED_KVA) * 100).toFixed(1));

    const vHvKv = hvBusEnergized ? RATED_V_HV_KV : 0;
    // Voltage regulation across 5.75% impedance + DETC tap ratio
    const zDropFrac = (apparentPowerKva / RATED_KVA) * RATED_Z_PU * 0.48;
    const vLvLLVolts = txSecondaryEnergized
      ? Number(((RATED_V_LV_LL / tapFactor) * (1 - zDropFrac)).toFixed(1))
      : 0;
    const vLvLNVolts = txSecondaryEnergized ? Number((vLvLLVolts / Math.sqrt(3)).toFixed(1)) : 0;

    const iLvAmps =
      eastBusEnergized && vLvLLVolts > 10
        ? Number(((apparentPowerKva * 1000) / (Math.sqrt(3) * vLvLLVolts)).toFixed(1))
        : 0;

    // Magnetizing inrush decay (tau = 0.28 s)
    let inrushActive = false;
    let inrush2ndHarmonicPct = 0;
    let inrushWaveSample = 0;
    let iHvSteady = txPrimaryEnergized ? 0.78 + iLvAmps / (28.75 * tapFactor) : 0;
    if (this.inrushElapsedSec < 1.35 && txPrimaryEnergized) {
      this.inrushElapsedSec += dt;
      inrushActive = this.inrushElapsedSec < 0.95;
      const env = Math.exp(-this.inrushElapsedSec / 0.28);
      // Display-friendly carrier cycle so HUD oscillograph shows unmistakable asymmetric peaks
      const omega = 2 * Math.PI * 7.5;
      const asym = Math.max(0, Math.sin(omega * this.inrushElapsedSec) + 0.34 * Math.sin(2 * omega * this.inrushElapsedSec));
      inrushWaveSample = Number((this.inrushPeakAmps * env * asym + iHvSteady).toFixed(1));
      inrush2ndHarmonicPct = Number((26.5 * env).toFixed(1));
      iHvSteady = Math.max(iHvSteady, inrushWaveSample);
      this.inrushTrace.push({ t: Number(simTimeSec.toFixed(2)), iAmps: inrushWaveSample, h2Pct: inrush2ndHarmonicPct });
      if (this.inrushTrace.length > 72) this.inrushTrace.shift();
    } else if (txPrimaryEnergized) {
      inrushWaveSample = Number((iHvSteady * (1 + 0.04 * Math.sin(simTimeSec * 14))).toFixed(1));
      if (this.inrushTrace.length < 72 || Math.floor(simTimeSec * 15) !== Math.floor((simTimeSec - dt) * 15)) {
        this.inrushTrace.push({ t: Number(simTimeSec.toFixed(2)), iAmps: inrushWaveSample, h2Pct: 1.2 });
        if (this.inrushTrace.length > 72) this.inrushTrace.shift();
      }
    }

    // 8. Bolted Joint Joule Heating Thermal Model (P = I^2 R -> feeds FLIR Thermal View!)
    let maxJointTempC = AMBIENT_TEMP_C;
    for (const j of Object.values(joints)) {
      const isLvBus = j.id.startsWith('belleville_');
      const isHvLug = j.id.startsWith('hv_crimp_');
      const currentA = isLvBus ? iLvAmps : isHvLug ? iHvSteady : 0;
      const rOhms = j.contactMicroOhm * 1e-6;
      const powerW = currentA * currentA * rOhms;
      // Thermal conductance hA = 1.9 W/°C for compact bolted copper lug; fast demo thermal constant
      const targetTemp = AMBIENT_TEMP_C + Math.min(185, powerW * 0.42 + (txPrimaryEnergized ? 5.2 : 0));
      j.tempC = Number((j.tempC + (targetTemp - j.tempC) * Math.min(1, dt * 1.4)).toFixed(1));
      j.hotspotFault = j.tempC > 65.0 || (j.seated && j.contactMicroOhm > 250);
      if (j.tempC > maxJointTempC) maxJointTempC = j.tempC;
    }

    const txCoreHumIntensity = txPrimaryEnergized ? (inrushActive ? 1.0 : 0.45 + 0.35 * (loadPct / 100)) : 0;

    return {
      hvBusEnergized,
      txPrimaryEnergized,
      txSecondaryEnergized,
      eastBusEnergized,
      vHvKv,
      iHvAmps: Number(iHvSteady.toFixed(1)),
      vLvLLVolts,
      vLvLNVolts,
      iLvAmps,
      activePowerKw,
      apparentPowerKva,
      powerFactor,
      loadPct,
      inrushPeakAmps: Number(this.inrushPeakAmps.toFixed(1)),
      inrushActive,
      inrush2ndHarmonicPct,
      inrushWaveSample,
      inrushTrace: this.inrushTrace.slice(),
      groundResistanceOhm,
      projectedTouchVolts,
      insulationResistanceMohm,
      polarizationIndex,
      oilDielectricKv,
      oilPowerFactorPct,
      dlroMaxMicroOhm,
      ttrMeasuredRatio,
      ttrErrorPct,
      buchholzGasCm3: Number(this.buchholzGasCm3.toFixed(0)),
      buchholzTripLatched: this.buchholzTrip,
      relay87TTripLatched: this.relay87TTrip,
      phaseSequence: phaseSeq,
      pumpRpm: Number(this.pumpRpm.toFixed(0)),
      pumpPressurePsi,
      lightsIntensityFrac: Number(this.lightsFrac.toFixed(2)),
      arcFlashActive: this.arcFlashActive,
      arcFlashPos: { ...this.arcFlashPos },
      maxJointTempC: Number(maxJointTempC.toFixed(1)),
      txCoreHumIntensity: Number(txCoreHumIntensity.toFixed(2)),
    };
  }
}
