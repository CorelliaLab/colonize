import * as THREE from 'three';
import type { AtlasSubSnapshot, DexArmSnapshot, DexMechSnapshot, Vec3, VoltTechSnapshot } from '../types.ts';
import type { SubstationMaterials } from './materials.ts';

const UP = new THREE.Vector3(0, 1, 0);

function orientSegmentMesh(mesh: THREE.Object3D, a: Vec3, b: Vec3, radiusScale = 1): void {
  const va = new THREE.Vector3(a.x, a.y, a.z);
  const vb = new THREE.Vector3(b.x, b.y, b.z);
  const dir = vb.clone().sub(va);
  const len = dir.length();
  if (len < 1e-4) {
    mesh.visible = false;
    return;
  }
  mesh.visible = true;
  mesh.position.copy(va).add(vb).multiplyScalar(0.5);
  mesh.quaternion.setFromUnitVectors(UP, dir.normalize());
  mesh.scale.set(radiusScale, len, radiusScale);
}

/**
 * 3-Robot Substation Fleet Visuals:
 * 1. ATLAS-SUB (Heavy Articulated Mobile Crane Rig, 500 kg SWL)
 * 2. DEX-MECH (Mobile-Mast Dual 7-DOF Precision Assembler + Cadweld Flash)
 * 3. VOLT-TECH (Insulated Fiberglass HV Switching & ANSI/NETA Commissioning Rover w/ ASTM F711 FRP Hot-Stick)
 */
export class SubstationRobotsVisual {
  public readonly root = new THREE.Group();

  // ATLAS-SUB meshes
  private atlasBase = new THREE.Group();
  private atlasOutriggers: THREE.Mesh[] = [];
  private atlasTurret = new THREE.Mesh();
  private atlasBoom = new THREE.Mesh();
  private atlasStick = new THREE.Mesh();
  private atlasHook = new THREE.Mesh();
  private atlasSpreader = new THREE.Group();
  private atlasJawL!: THREE.Mesh;
  private atlasJawR!: THREE.Mesh;
  private atlasClampLedMat!: THREE.MeshStandardMaterial;

  // DEX-MECH meshes
  private dexBase = new THREE.Group();
  private dexMast = new THREE.Mesh();
  private dexTorso = new THREE.Group();
  private dexHead = new THREE.Mesh();
  private dexArmL: {
    upper: THREE.Mesh;
    fore: THREE.Mesh;
    tool: THREE.Mesh;
    elbow: THREE.Mesh;
    wrist: THREE.Mesh;
    tipGroup: THREE.Group;
    jawA: THREE.Mesh;
    jawB: THREE.Mesh;
  };
  private dexArmR: {
    upper: THREE.Mesh;
    fore: THREE.Mesh;
    tool: THREE.Mesh;
    elbow: THREE.Mesh;
    wrist: THREE.Mesh;
    tipGroup: THREE.Group;
    spindleTip: THREE.Mesh;
    spindleGlowMat: THREE.MeshStandardMaterial;
  };
  private cadweldLight: THREE.PointLight;
  private cadweldHalo: THREE.Mesh;

  // VOLT-TECH meshes (Dedicated Insulated HV Electrician / NETA Specialist!)
  private voltBase = new THREE.Group();
  private voltStickLower = new THREE.Mesh();
  private voltStickUpper = new THREE.Mesh();
  private voltStickHead = new THREE.Group();
  private voltLdlGlow: THREE.PointLight;
  private voltArmUpper = new THREE.Mesh();
  private voltArmFore = new THREE.Mesh();
  private voltArmGrip = new THREE.Group();
  private voltFlirCone: THREE.Mesh;
  private voltNetaLines: THREE.Line[] = [];

  constructor(mats: SubstationMaterials) {
    // =========================================================================
    // 1. ATLAS-SUB (Yellow / Charcoal Heavy Substation Crane)
    // =========================================================================
    const chassis = new THREE.Mesh(new THREE.BoxGeometry(1.48, 0.56, 1.88), mats.darkSteel);
    chassis.position.y = 0.48;
    chassis.castShadow = true;
    chassis.receiveShadow = true;
    this.atlasBase.add(chassis);

    const deck = new THREE.Mesh(new THREE.BoxGeometry(1.56, 0.16, 1.92), mats.atlasYellow);
    deck.position.y = 0.82;
    deck.castShadow = true;
    this.atlasBase.add(deck);

    // 4 heavy tires resting squarely on y = 0.0
    const wheelGeo = new THREE.CylinderGeometry(0.32, 0.32, 0.24, 18);
    wheelGeo.rotateZ(Math.PI / 2);
    for (const sx of [-0.76, 0.76]) {
      for (const sz of [-0.62, 0.62]) {
        const w = new THREE.Mesh(wheelGeo, mats.darkSteel);
        w.position.set(sx, 0.32, sz);
        w.castShadow = true;
        this.atlasBase.add(w);
      }
    }
    // 4 hydraulic leveling outrigger legs
    for (const sx of [-0.95, 0.95]) {
      for (const sz of [-0.88, 0.88]) {
        const leg = new THREE.Mesh(new THREE.BoxGeometry(0.14, 0.44, 0.14), mats.safetyYellow);
        leg.position.set(sx, 0.22, sz);
        leg.castShadow = true;
        this.atlasBase.add(leg);
        this.atlasOutriggers.push(leg);
      }
    }
    this.root.add(this.atlasBase);

    this.atlasTurret = new THREE.Mesh(new THREE.CylinderGeometry(0.42, 0.48, 0.68, 18), mats.atlasYellow);
    this.atlasTurret.castShadow = true;
    this.root.add(this.atlasTurret);

    this.atlasBoom = new THREE.Mesh(new THREE.BoxGeometry(0.24, 1, 0.26), mats.atlasYellow);
    this.atlasBoom.castShadow = true;
    this.root.add(this.atlasBoom);

    this.atlasStick = new THREE.Mesh(new THREE.BoxGeometry(0.18, 1, 0.2), mats.darkSteel);
    this.atlasStick.castShadow = true;
    this.root.add(this.atlasStick);

    this.atlasHook = new THREE.Mesh(new THREE.CylinderGeometry(0.05, 0.05, 1, 10), mats.darkSteel);
    this.root.add(this.atlasHook);

    // Articulated ATLAS-SUB Heavy Spreader Beam + Twin Hydraulic Grapple Jaws + Clamp Status LED (centered at FK TCP!)
    const spBeam = new THREE.Mesh(new THREE.BoxGeometry(0.76, 0.09, 0.22), mats.safetyYellow);
    spBeam.position.y = 0.06;
    spBeam.castShadow = true;
    this.atlasJawL = new THREE.Mesh(new THREE.BoxGeometry(0.07, 0.22, 0.18), mats.darkSteel);
    this.atlasJawL.position.set(-0.28, -0.05, 0);
    this.atlasJawR = new THREE.Mesh(new THREE.BoxGeometry(0.07, 0.22, 0.18), mats.darkSteel);
    this.atlasJawR.position.set(0.28, -0.05, 0);
    this.atlasClampLedMat = new THREE.MeshStandardMaterial({
      color: '#64748b',
      emissive: '#64748b',
      emissiveIntensity: 0.4,
    });
    const led = new THREE.Mesh(new THREE.BoxGeometry(0.14, 0.045, 0.24), this.atlasClampLedMat);
    led.position.y = 0.06;
    this.atlasSpreader.add(spBeam, this.atlasJawL, this.atlasJawR, led);
    this.root.add(this.atlasSpreader);

    // =========================================================================
    // 2. DEX-MECH (Cobalt / Graphite Mobile-Mast Dual 7-DOF Assembler)
    // =========================================================================
    const dexCh = new THREE.Mesh(new THREE.BoxGeometry(0.76, 0.3, 0.88), mats.darkSteel);
    dexCh.position.y = 0.24;
    dexCh.castShadow = true;
    this.dexBase.add(dexCh);

    const dexTrim = new THREE.Mesh(new THREE.BoxGeometry(0.8, 0.09, 0.92), mats.dexCobalt);
    dexTrim.position.y = 0.42;
    this.dexBase.add(dexTrim);

    const dexWheelGeo = new THREE.CylinderGeometry(0.12, 0.12, 0.12, 14);
    dexWheelGeo.rotateZ(Math.PI / 2);
    for (const sx of [-0.39, 0.39]) {
      for (const sz of [-0.28, 0.28]) {
        const w = new THREE.Mesh(dexWheelGeo, mats.darkSteel);
        w.position.set(sx, 0.12, sz);
        this.dexBase.add(w);
      }
    }
    this.root.add(this.dexBase);

    this.dexMast = new THREE.Mesh(new THREE.CylinderGeometry(0.09, 0.11, 1, 14), mats.galvanizedSteel);
    this.dexMast.castShadow = true;
    this.root.add(this.dexMast);

    const torsoBox = new THREE.Mesh(new THREE.BoxGeometry(0.56, 0.44, 0.3), mats.dexCobalt);
    torsoBox.castShadow = true;
    this.dexTorso.add(torsoBox);
    // Waist toolbelt bar
    const belt = new THREE.Mesh(new THREE.BoxGeometry(0.62, 0.08, 0.36), mats.darkSteel);
    belt.position.y = -0.24;
    this.dexTorso.add(belt);
    this.root.add(this.dexTorso);

    this.dexHead = new THREE.Mesh(new THREE.BoxGeometry(0.24, 0.16, 0.18), mats.darkSteel);
    const visor = new THREE.Mesh(
      new THREE.BoxGeometry(0.19, 0.06, 0.02),
      new THREE.MeshStandardMaterial({ color: '#38bdf8', emissive: '#38bdf8', emissiveIntensity: 0.7 }),
    );
    visor.position.set(0, 0.01, 0.095);
    this.dexHead.add(visor);
    this.root.add(this.dexHead);

    // Left arm: articulated 2-finger parallel gripper right at FK TCP!
    {
      const upper = new THREE.Mesh(new THREE.CylinderGeometry(0.048, 0.054, 1, 12), mats.dexCobalt);
      const fore = new THREE.Mesh(new THREE.CylinderGeometry(0.04, 0.046, 1, 12), mats.voltShellWhite);
      const tool = new THREE.Mesh(new THREE.CylinderGeometry(0.028, 0.036, 1, 10), mats.darkSteel);
      const elbow = new THREE.Mesh(new THREE.SphereGeometry(0.062, 12, 10), mats.darkSteel);
      const wrist = new THREE.Mesh(new THREE.SphereGeometry(0.048, 10, 8), mats.darkSteel);
      const tipGroup = new THREE.Group();
      const palm = new THREE.Mesh(new THREE.BoxGeometry(0.13, 0.045, 0.03), mats.darkSteel);
      palm.position.z = -0.05;
      const jawA = new THREE.Mesh(new THREE.BoxGeometry(0.022, 0.04, 0.095), mats.safetyYellow);
      jawA.position.set(-0.048, 0, -0.01);
      const jawB = new THREE.Mesh(new THREE.BoxGeometry(0.022, 0.04, 0.095), mats.safetyYellow);
      jawB.position.set(0.048, 0, -0.01);
      tipGroup.add(palm, jawA, jawB);
      upper.castShadow = true;
      fore.castShadow = true;
      this.root.add(upper, fore, tool, elbow, wrist, tipGroup);
      this.dexArmL = { upper, fore, tool, elbow, wrist, tipGroup, jawA, jawB };
    }

    // Right arm: precision torque wrench / Cadweld igniter / 12-ton crimper head right at FK TCP!
    {
      const upper = new THREE.Mesh(new THREE.CylinderGeometry(0.048, 0.054, 1, 12), mats.dexCobalt);
      const fore = new THREE.Mesh(new THREE.CylinderGeometry(0.04, 0.046, 1, 12), mats.voltShellWhite);
      const tool = new THREE.Mesh(new THREE.CylinderGeometry(0.032, 0.04, 1, 10), mats.safetyYellow);
      const elbow = new THREE.Mesh(new THREE.SphereGeometry(0.062, 12, 10), mats.darkSteel);
      const wrist = new THREE.Mesh(new THREE.SphereGeometry(0.048, 10, 8), mats.darkSteel);
      const tipGroup = new THREE.Group();
      const spindleGlowMat = new THREE.MeshStandardMaterial({
        color: '#cbd5e1',
        emissive: '#38bdf8',
        emissiveIntensity: 0.0,
        metalness: 0.8,
        roughness: 0.25,
      });
      const spindleTip = new THREE.Mesh(new THREE.CylinderGeometry(0.028, 0.028, 0.075, 6), spindleGlowMat);
      spindleTip.rotation.x = Math.PI / 2;
      spindleTip.position.z = -0.02;
      tipGroup.add(spindleTip);
      upper.castShadow = true;
      fore.castShadow = true;
      this.root.add(upper, fore, tool, elbow, wrist, tipGroup);
      this.dexArmR = { upper, fore, tool, elbow, wrist, tipGroup, spindleTip, spindleGlowMat };
    }

    // Exothermic Cadweld aluminothermic flash point light & halo!
    this.cadweldLight = new THREE.PointLight('#ff9e3d', 0, 7.5, 1.8);
    this.cadweldHalo = new THREE.Mesh(
      new THREE.SphereGeometry(0.18, 14, 12),
      new THREE.MeshBasicMaterial({ color: '#fff2b2', transparent: true, opacity: 0.92 }),
    );
    this.cadweldHalo.visible = false;
    this.root.add(this.cadweldLight, this.cadweldHalo);

    // =========================================================================
    // 3. VOLT-TECH (Insulated Fiberglass HV Electrician & NETA Rover!)
    // =========================================================================
    const vHull = new THREE.Mesh(new THREE.BoxGeometry(0.76, 0.44, 0.98), mats.voltShellWhite);
    vHull.position.y = 0.44;
    vHull.castShadow = true;
    vHull.receiveShadow = true;
    this.voltBase.add(vHull);

    const vStripe = new THREE.Mesh(new THREE.BoxGeometry(0.8, 0.11, 1.01), mats.voltAmber);
    vStripe.position.y = 0.52;
    this.voltBase.add(vStripe);

    // Onboard ANSI/NETA diagnostic pack & FLIR head mast
    const netaBox = new THREE.Mesh(new THREE.BoxGeometry(0.46, 0.24, 0.42), mats.darkSteel);
    netaBox.position.set(0, 0.78, -0.18);
    this.voltBase.add(netaBox);

    const flirPost = new THREE.Mesh(new THREE.CylinderGeometry(0.035, 0.04, 0.72, 10), mats.voltShellWhite);
    flirPost.position.set(-0.24, 0.96, 0.22);
    this.voltBase.add(flirPost);

    const flirCam = new THREE.Mesh(new THREE.BoxGeometry(0.16, 0.12, 0.18), mats.darkSteel);
    flirCam.position.set(-0.24, 1.35, 0.25);
    const flirLens = new THREE.Mesh(
      new THREE.CylinderGeometry(0.038, 0.038, 0.04, 12),
      new THREE.MeshStandardMaterial({ color: '#f97316', emissive: '#f97316', emissiveIntensity: 0.55 }),
    );
    flirLens.rotation.x = Math.PI / 2;
    flirLens.position.set(0, 0, 0.09);
    flirCam.add(flirLens);
    this.voltBase.add(flirCam);

    // High-clearance crushed-rock bogie wheels resting squarely on y = 0.0
    const vWheelGeo = new THREE.CylinderGeometry(0.19, 0.19, 0.14, 16);
    vWheelGeo.rotateZ(Math.PI / 2);
    for (const sx of [-0.42, 0.42]) {
      for (const sz of [-0.32, 0.32]) {
        const w = new THREE.Mesh(vWheelGeo, mats.darkSteel);
        w.position.set(sx, 0.19, sz);
        w.castShadow = true;
        this.voltBase.add(w);
      }
    }
    this.root.add(this.voltBase);

    // ASTM F711 Dielectric-Orange Telescoping Fiberglass Hot-Stick Boom + Brass Universal Head!
    this.voltStickLower = new THREE.Mesh(new THREE.CylinderGeometry(0.042, 0.05, 1, 12), mats.safetyOrangeFrp);
    this.voltStickUpper = new THREE.Mesh(new THREE.CylinderGeometry(0.026, 0.034, 1, 12), mats.safetyOrangeFrp);
    const stickBody = new THREE.Mesh(new THREE.CylinderGeometry(0.035, 0.04, 0.14, 10), mats.brass);
    const stickHook = new THREE.Mesh(new THREE.TorusGeometry(0.055, 0.014, 8, 14, Math.PI * 1.35), mats.safetyYellow);
    stickHook.position.y = 0.05;
    this.voltStickHead.add(stickBody, stickHook);
    this.voltStickLower.castShadow = true;
    this.voltStickUpper.castShadow = true;
    this.root.add(this.voltStickLower, this.voltStickUpper, this.voltStickHead);

    this.voltLdlGlow = new THREE.PointLight('#22c55e', 0, 4.0);
    this.root.add(this.voltLdlGlow);

    // 6-DOF FRP-Jacketed LOTO / Breaker Arm + Insulated 2-Finger Gripper!
    this.voltArmUpper = new THREE.Mesh(new THREE.CylinderGeometry(0.04, 0.046, 1, 10), mats.voltAmber);
    this.voltArmFore = new THREE.Mesh(new THREE.CylinderGeometry(0.034, 0.04, 1, 10), mats.voltShellWhite);
    const vPalm = new THREE.Mesh(new THREE.BoxGeometry(0.11, 0.06, 0.08), mats.lotoRed);
    const vFingL = new THREE.Mesh(new THREE.BoxGeometry(0.022, 0.04, 0.08), mats.safetyYellow);
    vFingL.position.set(-0.04, 0, 0.06);
    const vFingR = new THREE.Mesh(new THREE.BoxGeometry(0.022, 0.04, 0.08), mats.safetyYellow);
    vFingR.position.set(0.04, 0, 0.06);
    this.voltArmGrip.add(vPalm, vFingL, vFingR);
    this.root.add(this.voltArmUpper, this.voltArmFore, this.voltArmGrip);

    // Translucent FLIR scan beam cone
    const coneGeo = new THREE.ConeGeometry(0.55, 1.0, 18, 1, true);
    coneGeo.translate(0, -0.5, 0);
    this.voltFlirCone = new THREE.Mesh(
      coneGeo,
      new THREE.MeshBasicMaterial({
        color: '#f97316',
        transparent: true,
        opacity: 0.14,
        side: THREE.DoubleSide,
        depthWrite: false,
      }),
    );
    this.voltFlirCone.visible = false;
    this.root.add(this.voltFlirCone);

    // Three temporary NETA diagnostic test leads (red, yellow, blue) clipped onto transformer terminals in Phase 7
    const leadColors = ['#ef4444', '#facc15', '#38bdf8'];
    for (const col of leadColors) {
      const geo = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3(0, 1, 0)]);
      const line = new THREE.Line(geo, new THREE.LineBasicMaterial({ color: col }));
      line.visible = false;
      this.voltNetaLines.push(line);
      this.root.add(line);
    }
  }

  private syncDexArmBase(
    vis: { upper: THREE.Mesh; fore: THREE.Mesh; tool: THREE.Mesh; elbow: THREE.Mesh; wrist: THREE.Mesh; tipGroup: THREE.Group },
    arm: DexArmSnapshot,
  ): void {
    orientSegmentMesh(vis.upper, arm.shoulderPos, arm.elbowPos);
    orientSegmentMesh(vis.fore, arm.elbowPos, arm.wristPos);
    orientSegmentMesh(vis.tool, arm.flangePose.pos, arm.tcpPose.pos);
    vis.elbow.position.set(arm.elbowPos.x, arm.elbowPos.y, arm.elbowPos.z);
    vis.wrist.position.set(arm.wristPos.x, arm.wristPos.y, arm.wristPos.z);
    vis.tipGroup.position.set(arm.tcpPose.pos.x, arm.tcpPose.pos.y, arm.tcpPose.pos.z);
    vis.tipGroup.quaternion.set(arm.flangePose.quat.x, arm.flangePose.quat.y, arm.flangePose.quat.z, arm.flangePose.quat.w);
  }

  public update(atlas: AtlasSubSnapshot, dex: DexMechSnapshot, volt: VoltTechSnapshot, animTime: number): void {
    // 1. ATLAS-SUB
    this.atlasBase.position.set(atlas.basePos.x, atlas.basePos.y, atlas.basePos.z);
    this.atlasBase.rotation.y = atlas.baseYaw;
    for (const leg of this.atlasOutriggers) {
      leg.scale.y = atlas.outriggersDeployed ? 1.0 : 0.4;
      leg.position.y = atlas.outriggersDeployed ? 0.22 : 0.35;
    }
    this.atlasTurret.position.set(atlas.basePos.x, atlas.basePos.y + 1.15, atlas.basePos.z);
    this.atlasTurret.rotation.y = atlas.baseYaw + atlas.q[0];
    orientSegmentMesh(this.atlasBoom, atlas.turretPos, atlas.elbowPos);
    orientSegmentMesh(this.atlasStick, atlas.elbowPos, atlas.wristPos);
    orientSegmentMesh(this.atlasHook, atlas.wristPos, atlas.tcpPose.pos);
    this.atlasSpreader.position.set(atlas.tcpPose.pos.x, atlas.tcpPose.pos.y, atlas.tcpPose.pos.z);
    this.atlasSpreader.quaternion.set(atlas.tcpPose.quat.x, atlas.tcpPose.quat.y, atlas.tcpPose.quat.z, atlas.tcpPose.quat.w);
    const atlasClamped = atlas.holdingComponentId !== null;
    this.atlasJawL.position.x = atlasClamped ? -0.17 : -0.32;
    this.atlasJawR.position.x = atlasClamped ? 0.17 : 0.32;
    this.atlasClampLedMat.color.set(atlasClamped ? '#22c55e' : '#64748b');
    this.atlasClampLedMat.emissive.set(atlasClamped ? '#22c55e' : '#64748b');
    this.atlasClampLedMat.emissiveIntensity = atlasClamped ? 1.0 : 0.25;

    // 2. DEX-MECH
    this.dexBase.position.set(dex.basePos.x, dex.basePos.y, dex.basePos.z);
    this.dexBase.rotation.y = dex.baseYaw;
    orientSegmentMesh(
      this.dexMast,
      { x: dex.basePos.x, y: dex.basePos.y + 0.36, z: dex.basePos.z },
      { x: dex.basePos.x, y: dex.basePos.y + dex.mastHeightM + 0.14, z: dex.basePos.z },
    );
    this.dexTorso.position.set(dex.torsoPos.x, dex.torsoPos.y, dex.torsoPos.z);
    this.dexTorso.rotation.y = dex.baseYaw;
    this.dexHead.position.set(dex.headPos.x, dex.headPos.y, dex.headPos.z);
    this.dexHead.rotation.y = dex.baseYaw;

    this.syncDexArmBase(this.dexArmL, dex.arms.LEFT);
    const leftClamped = dex.arms.LEFT.holdingComponentId !== null;
    this.dexArmL.jawA.position.x = leftClamped ? -0.028 : -0.055;
    this.dexArmL.jawB.position.x = leftClamped ? 0.028 : 0.055;

    this.syncDexArmBase(this.dexArmR, dex.arms.RIGHT);
    const rStatus = dex.arms.RIGHT.driverStatus;
    if (rStatus === 'DRIVING') {
      this.dexArmR.spindleTip.rotation.y = animTime * 22;
      this.dexArmR.spindleGlowMat.emissive.set('#38bdf8');
      this.dexArmR.spindleGlowMat.emissiveIntensity = 0.85;
    } else if (rStatus === 'CRIMPING' || rStatus === 'WELDING') {
      this.dexArmR.spindleGlowMat.emissive.set('#f97316');
      this.dexArmR.spindleGlowMat.emissiveIntensity = 1.1;
    } else {
      this.dexArmR.spindleGlowMat.emissiveIntensity = 0.0;
    }

    if (dex.cadweldFlashActive) {
      const flicker = 0.75 + 0.25 * Math.sin(animTime * 42);
      this.cadweldLight.position.set(dex.cadweldFlashPos.x, dex.cadweldFlashPos.y + 0.12, dex.cadweldFlashPos.z);
      this.cadweldLight.intensity = 9.5 * flicker;
      this.cadweldHalo.position.copy(this.cadweldLight.position);
      this.cadweldHalo.scale.setScalar(0.8 + 0.55 * flicker);
      this.cadweldHalo.visible = true;
    } else {
      this.cadweldLight.intensity = 0;
      this.cadweldHalo.visible = false;
    }

    // 3. VOLT-TECH
    this.voltBase.position.set(volt.basePos.x, volt.basePos.y, volt.basePos.z);
    this.voltBase.rotation.y = volt.baseYaw;
    orientSegmentMesh(this.voltStickLower, volt.stickPivotPos, volt.stickMidPos);
    orientSegmentMesh(this.voltStickUpper, volt.stickMidPos, volt.stickTipPos);
    this.voltStickHead.position.set(volt.stickTipPos.x, volt.stickTipPos.y, volt.stickTipPos.z);

    if (volt.liveDeadLiveState === 'PROVE_LIVE_1' || volt.liveDeadLiveState === 'PROVE_LIVE_2') {
      this.voltLdlGlow.color.set('#ef4444');
      this.voltLdlGlow.intensity = 3.5;
      this.voltLdlGlow.position.set(volt.stickTipPos.x, volt.stickTipPos.y, volt.stickTipPos.z);
    } else if (volt.liveDeadLiveState === 'TEST_DEAD') {
      this.voltLdlGlow.color.set('#22c55e');
      this.voltLdlGlow.intensity = 2.6;
      this.voltLdlGlow.position.set(volt.stickTipPos.x, volt.stickTipPos.y, volt.stickTipPos.z);
    } else {
      this.voltLdlGlow.intensity = 0;
    }

    orientSegmentMesh(this.voltArmUpper, volt.armShoulderPos, volt.armElbowPos);
    orientSegmentMesh(this.voltArmFore, volt.armElbowPos, volt.armTipPos);
    this.voltArmGrip.position.set(volt.armTipPos.x, volt.armTipPos.y, volt.armTipPos.z);
    this.voltArmGrip.rotation.y = volt.baseYaw + volt.armQ[0];

    if (volt.flirScanning) {
      const origin = new THREE.Vector3(volt.basePos.x, volt.basePos.y + 1.35, volt.basePos.z);
      const tgt = new THREE.Vector3(volt.flirTarget.x, volt.flirTarget.y, volt.flirTarget.z);
      const dir = tgt.clone().sub(origin);
      const dist = dir.length();
      this.voltFlirCone.visible = dist > 0.2;
      this.voltFlirCone.position.copy(origin);
      this.voltFlirCone.quaternion.setFromUnitVectors(new THREE.Vector3(0, -1, 0), dir.normalize());
      this.voltFlirCone.scale.set(1, dist, 1);
    } else {
      this.voltFlirCone.visible = false;
    }

    // NETA diagnostic test leads clipped onto H1, H2, H3 turrets during Phase 7
    const leadTargets = [
      new THREE.Vector3(-0.58, 3.64, -0.52),
      new THREE.Vector3(-0.58, 3.64, 0.0),
      new THREE.Vector3(-0.58, 3.64, 0.52),
    ];
    for (let i = 0; i < 3; i++) {
      const line = this.voltNetaLines[i];
      if (volt.netaLeadsConnected) {
        line.visible = true;
        const p0 = new THREE.Vector3(volt.basePos.x, volt.basePos.y + 0.85, volt.basePos.z);
        const p2 = leadTargets[i];
        const p1 = p0.clone().lerp(p2, 0.5);
        p1.y = Math.min(p0.y, p2.y) + 0.4;
        const curve = new THREE.QuadraticBezierCurve3(p0, p1, p2);
        line.geometry.dispose();
        line.geometry = new THREE.BufferGeometry().setFromPoints(curve.getPoints(16));
      } else {
        line.visible = false;
      }
    }
  }
}
