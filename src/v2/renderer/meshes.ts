import * as THREE from 'three';
import { CDPR_HALF_SPAN_X, CDPR_HALF_SPAN_Z, CDPR_MAST_HEIGHT } from '../cdprSolver.ts';
import { CRANE_BASE_POS, CRANE_MAST_HEIGHT, QUARRY_POS, TRANSFER_PAD_SLOTS_POS } from '../simulation.ts';
import type { BrickRole, CdprVisualState, CraneVisualState, ShuttleRoverState, TransferPadSlotState, Vec3 } from '../types.ts';
import {
  createAgentLabelSprite,
  createBrickSideTexture,
  createBrickTopTexture,
  createHazardStripeTexture,
} from './textures.ts';

export class BrickMaterialLibrary {
  private materials: Record<BrickRole, THREE.MeshStandardMaterial[]>;

  constructor() {
    const makeMats = (role: BrickRole) => {
      const topTex = createBrickTopTexture(role);
      const sideTex = createBrickSideTexture(role);
      const sideMat = new THREE.MeshStandardMaterial({
        map: sideTex,
        roughness: 0.82,
        metalness: 0.08,
      });
      const topMat = new THREE.MeshStandardMaterial({
        map: topTex,
        roughness: 0.78,
        metalness: 0.08,
      });
      // BoxGeometry material order: +x, -x, +y (top), -y (bottom), +z, -z
      return [sideMat, sideMat, topMat, sideMat, sideMat, sideMat];
    };

    this.materials = {
      FOUNDATION: makeMats('FOUNDATION'),
      BUTTRESS: makeMats('BUTTRESS'),
      CORBEL: makeMats('CORBEL'),
      KEYSTONE: makeMats('KEYSTONE'),
    };
  }

  public createBrickMesh(size: Vec3, role: BrickRole, slotId?: string): THREE.Group {
    const group = new THREE.Group();
    const bodyGeo = new THREE.BoxGeometry(size.x, size.y - 0.012, size.z);
    const bodyMesh = new THREE.Mesh(bodyGeo, this.materials[role]);
    bodyMesh.castShadow = true;
    bodyMesh.receiveShadow = true;
    bodyMesh.userData = slotId ? { pickKind: 'BRICK', slotId } : {};
    group.add(bodyMesh);

    // Dual subtle interlocking chamfer bosses on top face (Monograph 05 brick co-design!)
    const bossGeo = new THREE.CylinderGeometry(0.055, 0.072, 0.022, 6);
    const bossMat = this.materials[role][0];
    for (const dz of [-size.z * 0.28, size.z * 0.28]) {
      const boss = new THREE.Mesh(bossGeo, bossMat);
      boss.position.set(0, size.y * 0.5 - 0.002, dz);
      boss.castShadow = true;
      boss.userData = slotId ? { pickKind: 'BRICK', slotId } : {};
      group.add(boss);
    }

    return group;
  }
}

export interface ShuttleRoverRig {
  group: THREE.Group;
  wheels: THREE.Mesh[];
  forkGroup: THREE.Group;
  carriedBrickMesh: THREE.Group;
  ledRingMat: THREE.MeshStandardMaterial;
  label: THREE.Sprite;
  update: (state: ShuttleRoverState, showLabel: boolean) => void;
}

/**
 * Builds an articulated Colonize-S1 Flat-Rolling Shuttle Rover (Monograph 11, ~$82 COTS MVP):
 * 4 knobby rolling wheels, low-CoG titanium deck, front vertical pallet fork, 12-LED state ring,
 * and forward VL53L5CX ToF sensor head. Never climbs — optimized for crisp flat-ground foraging!
 */
export function createShuttleRoverRig(
  roverId: string,
  brickMats: BrickMaterialLibrary,
): ShuttleRoverRig {
  const group = new THREE.Group();
  const tagPick = (obj: THREE.Object3D) => {
    obj.traverse((c) => {
      c.userData = { pickKind: 'ROVER', agentId: roverId };
    });
  };

  const chassisMat = new THREE.MeshStandardMaterial({
    color: 0x1e293b,
    roughness: 0.45,
    metalness: 0.62,
  });
  const trimMat = new THREE.MeshStandardMaterial({
    color: 0xe2e8f0,
    roughness: 0.38,
    metalness: 0.35,
  });
  const wheelMat = new THREE.MeshStandardMaterial({
    color: 0x0f172a,
    roughness: 0.88,
    metalness: 0.15,
  });
  const hubMat = new THREE.MeshStandardMaterial({
    color: 0x94a3b8,
    roughness: 0.35,
    metalness: 0.78,
  });

  // Main low-slung rover deck (forward is +X in local rover frame!)
  const body = new THREE.Mesh(new THREE.BoxGeometry(0.46, 0.11, 0.34), chassisMat);
  body.position.set(-0.02, 0.135, 0);
  body.castShadow = true;
  body.receiveShadow = true;
  group.add(body);

  // Upper white aerospace thermal shell & battery hump
  const shell = new THREE.Mesh(new THREE.BoxGeometry(0.32, 0.06, 0.26), trimMat);
  shell.position.set(-0.05, 0.215, 0);
  shell.castShadow = true;
  group.add(shell);

  // Forward VL53L5CX ToF sensor visor
  const sensorVisor = new THREE.Mesh(
    new THREE.BoxGeometry(0.04, 0.05, 0.14),
    new THREE.MeshStandardMaterial({ color: 0x0ea5e9, emissive: 0x0284c7, emissiveIntensity: 0.6, roughness: 0.2 }),
  );
  sensorVisor.position.set(0.22, 0.155, 0);
  group.add(sensorVisor);

  // 12-LED Status Halo Ring around top deck
  const ledRingMat = new THREE.MeshStandardMaterial({
    color: 0x38bdf8,
    emissive: 0x38bdf8,
    emissiveIntensity: 1.5,
    roughness: 0.25,
  });
  const ledRing = new THREE.Mesh(new THREE.TorusGeometry(0.11, 0.016, 10, 24), ledRingMat);
  ledRing.rotation.x = Math.PI / 2;
  ledRing.position.set(-0.05, 0.255, 0);
  group.add(ledRing);

  // 4 Rugged Rolling Wheels
  const wheels: THREE.Mesh[] = [];
  const wheelGeo = new THREE.CylinderGeometry(0.08, 0.08, 0.065, 16);
  const wheelOffsets: Array<[number, number]> = [
    [0.14, -0.20],
    [0.14, 0.20],
    [-0.16, -0.20],
    [-0.16, 0.20],
  ];
  for (const [wx, wz] of wheelOffsets) {
    const w = new THREE.Mesh(wheelGeo, wheelMat);
    w.rotation.x = Math.PI / 2;
    w.position.set(wx, 0.08, wz);
    w.castShadow = true;
    const hub = new THREE.Mesh(new THREE.CylinderGeometry(0.038, 0.038, 0.072, 6), hubMat);
    w.add(hub);
    group.add(w);
    wheels.push(w);
  }

  // Front Articulated Pallet Fork Mast + Tines
  const mast = new THREE.Mesh(new THREE.BoxGeometry(0.035, 0.24, 0.20), hubMat);
  mast.position.set(0.23, 0.19, 0);
  group.add(mast);

  const forkGroup = new THREE.Group();
  forkGroup.position.set(0.24, 0.05, 0);
  const tineGeo = new THREE.BoxGeometry(0.28, 0.018, 0.04);
  const tineMat = new THREE.MeshStandardMaterial({ color: 0xf59e0b, roughness: 0.4, metalness: 0.55 });
  for (const fz of [-0.075, 0.075]) {
    const tine = new THREE.Mesh(tineGeo, tineMat);
    tine.position.set(0.14, 0, fz);
    tine.castShadow = true;
    forkGroup.add(tine);
  }
  const carriedBrickMesh = brickMats.createBrickMesh({ x: 0.34, y: 0.20, z: 0.44 }, 'FOUNDATION');
  carriedBrickMesh.position.set(0.18, 0.11, 0);
  carriedBrickMesh.visible = false;
  forkGroup.add(carriedBrickMesh);
  group.add(forkGroup);

  const label = createAgentLabelSprite(roverId);
  label.position.set(0, 0.52, 0);
  group.add(label);

  tagPick(group);

  return {
    group,
    wheels,
    forkGroup,
    carriedBrickMesh,
    ledRingMat,
    label,
    update(state: ShuttleRoverState, showLabel: boolean) {
      group.position.set(state.pos.x, 0, state.pos.z);
      // Note: headingRad is atan2(vz, vx); in Three.js Y-up, rotating +X toward (+X, +Z) is rotation.y = -headingRad
      group.rotation.y = -state.headingRad;
      for (const w of wheels) {
        w.rotation.z = -state.wheelSpinRad;
      }
      forkGroup.position.y = state.forkHeightM;
      carriedBrickMesh.visible = state.carryingBrick;

      ledRingMat.color.setHex(state.ledColorHex);
      ledRingMat.emissive.setHex(state.ledColorHex);
      ledRingMat.emissiveIntensity = state.faulted ? 2.4 : 1.4;
      label.visible = showLabel;
    },
  };
}

export interface LsmsCraneRig {
  group: THREE.Group;
  update: (
    crane: CraneVisualState,
    carrying: boolean,
    carriedRole: BrickRole | null,
    carriedSize: Vec3 | null,
    ledHex: number,
    visible: boolean,
    showLabel: boolean,
  ) => void;
}

/**
 * Builds an articulated NASA Langley LSMS-inspired Slewing Cable-Stayed Lunar Crane:
 * - Anchored hexagonal base + 4 outriggers
 * - Slewing kingpost mast with diagonal steel tension tendons
 * - Rear In-Situ Regolith Ballast Counterweight Hopper (Monograph 10 Section 2.2!)
 * - Sliding radial trolley + swinging hoist cable + 3-prong brick gripper
 */
export function createLsmsCraneRig(brickMats: BrickMaterialLibrary): LsmsCraneRig {
  const group = new THREE.Group();
  group.position.set(CRANE_BASE_POS.x, 0, CRANE_BASE_POS.z);

  const metalDark = new THREE.MeshStandardMaterial({ color: 0x263143, roughness: 0.48, metalness: 0.68 });
  const metalAlloy = new THREE.MeshStandardMaterial({ color: 0xdbe3ee, roughness: 0.35, metalness: 0.55 });
  const accentGold = new THREE.MeshStandardMaterial({ color: 0xeab308, roughness: 0.38, metalness: 0.62 });
  const cableMat = new THREE.MeshStandardMaterial({ color: 0xcbd5e1, roughness: 0.35, metalness: 0.85 });

  // Fixed Hexagonal Base + 4 Outrigger Legs
  const baseHub = new THREE.Mesh(new THREE.CylinderGeometry(0.42, 0.52, 0.34, 6), metalDark);
  baseHub.position.y = 0.17;
  baseHub.castShadow = true;
  baseHub.receiveShadow = true;
  group.add(baseHub);

  for (let i = 0; i < 4; i++) {
    const a = (i * Math.PI) / 2 + Math.PI / 4;
    const leg = new THREE.Mesh(new THREE.BoxGeometry(0.95, 0.10, 0.12), accentGold);
    leg.position.set(Math.cos(a) * 0.55, 0.14, Math.sin(a) * 0.55);
    leg.rotation.y = -a;
    leg.castShadow = true;
    group.add(leg);

    const foot = new THREE.Mesh(new THREE.CylinderGeometry(0.14, 0.18, 0.08, 8), metalDark);
    foot.position.set(Math.cos(a) * 0.96, 0.04, Math.sin(a) * 0.96);
    foot.receiveShadow = true;
    group.add(foot);
  }

  // Slewing Turret Group (rotates about Y axis by -slewYawRad so +X aims along boom!)
  const turret = new THREE.Group();
  group.add(turret);

  const slewRing = new THREE.Mesh(new THREE.CylinderGeometry(0.36, 0.38, 0.18, 24), accentGold);
  slewRing.position.y = 0.42;
  turret.add(slewRing);

  // Vertical Mast Column + Kingpost Spire
  const mast = new THREE.Mesh(new THREE.BoxGeometry(0.24, CRANE_MAST_HEIGHT, 0.24), metalAlloy);
  mast.position.y = 0.45 + CRANE_MAST_HEIGHT * 0.5;
  mast.castShadow = true;
  turret.add(mast);

  const spire = new THREE.Mesh(new THREE.CylinderGeometry(0.04, 0.10, 0.85, 6), accentGold);
  spire.position.y = CRANE_MAST_HEIGHT + 0.55;
  turret.add(spire);

  // Status Beacon Ring at Mast Peak
  const beaconMat = new THREE.MeshStandardMaterial({
    color: 0x22d3ee,
    emissive: 0x22d3ee,
    emissiveIntensity: 1.8,
  });
  const beacon = new THREE.Mesh(new THREE.TorusGeometry(0.16, 0.025, 10, 20), beaconMat);
  beacon.rotation.x = Math.PI / 2;
  beacon.position.y = CRANE_MAST_HEIGHT + 0.92;
  turret.add(beacon);

  // Horizontal Jib Boom (+X reach = 4.35 m, rear counterweight tail = -1.45 m)
  const jib = new THREE.Mesh(new THREE.BoxGeometry(5.80, 0.16, 0.18), metalAlloy);
  jib.position.set(1.45, CRANE_MAST_HEIGHT - 0.08, 0);
  jib.castShadow = true;
  turret.add(jib);

  // Diagonal Steel Stay Tendons (Kingpost Peak -> Boom Tip & Tail!)
  const addTendon = (p1: THREE.Vector3, p2: THREE.Vector3) => {
    const dir = new THREE.Vector3().subVectors(p2, p1);
    const len = dir.length();
    const cyl = new THREE.Mesh(new THREE.CylinderGeometry(0.014, 0.014, len, 6), cableMat);
    cyl.position.copy(p1).add(p2).multiplyScalar(0.5);
    cyl.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir.normalize());
    turret.add(cyl);
  };
  const peak = new THREE.Vector3(0, CRANE_MAST_HEIGHT + 0.90, 0);
  addTendon(peak, new THREE.Vector3(4.10, CRANE_MAST_HEIGHT, 0));
  addTendon(peak, new THREE.Vector3(2.25, CRANE_MAST_HEIGHT, 0));
  addTendon(peak, new THREE.Vector3(-1.30, CRANE_MAST_HEIGHT, 0));

  // Rear In-Situ Regolith Ballast Counterweight Hopper (filled with lunar basalt!)
  const ballastBox = new THREE.Mesh(new THREE.BoxGeometry(0.68, 0.42, 0.56), metalDark);
  ballastBox.position.set(-1.18, CRANE_MAST_HEIGHT - 0.25, 0);
  ballastBox.castShadow = true;
  turret.add(ballastBox);

  const regolithMound = new THREE.Mesh(
    new THREE.ConeGeometry(0.28, 0.20, 7),
    new THREE.MeshStandardMaterial({ color: 0x575d68, roughness: 0.95 }),
  );
  regolithMound.position.set(-1.18, CRANE_MAST_HEIGHT + 0.04, 0);
  turret.add(regolithMound);

  // Radial Sliding Trolley Carriage
  const trolley = new THREE.Mesh(new THREE.BoxGeometry(0.32, 0.14, 0.26), accentGold);
  trolley.position.set(2.0, CRANE_MAST_HEIGHT - 0.18, 0);
  trolley.castShadow = true;
  turret.add(trolley);

  // World-space hoist cable + swinging gripper group (so pendulum angles align directly with world XZ!)
  const cableMesh = new THREE.Mesh(new THREE.CylinderGeometry(0.014, 0.014, 1.0, 8), cableMat);
  group.add(cableMesh);

  const gripperGroup = new THREE.Group();
  const clawHead = new THREE.Mesh(new THREE.BoxGeometry(0.30, 0.09, 0.30), accentGold);
  clawHead.position.y = 0.17;
  clawHead.castShadow = true;
  gripperGroup.add(clawHead);

  for (const sx of [-0.14, 0.14]) {
    const jaw = new THREE.Mesh(new THREE.BoxGeometry(0.03, 0.16, 0.18), metalDark);
    jaw.position.set(sx, 0.07, 0);
    gripperGroup.add(jaw);
  }
  const carriedHolder = new THREE.Group();
  gripperGroup.add(carriedHolder);
  group.add(gripperGroup);

  const label = createAgentLabelSprite('LSMS-CRANE-01');
  label.position.set(0, CRANE_MAST_HEIGHT + 1.32, 0);
  group.add(label);

  group.traverse((c) => {
    c.userData = { pickKind: 'LIFTER', agentId: 'LSMS-CRANE-01' };
  });

  let activeCarriedKey = '';
  const upVec = new THREE.Vector3(0, 1, 0);
  const pA = new THREE.Vector3();
  const pB = new THREE.Vector3();
  const dirVec = new THREE.Vector3();

  return {
    group,
    update(crane, carrying, carriedRole, carriedSize, ledHex, visible, showLabel) {
      group.visible = visible;
      if (!visible) return;

      turret.rotation.y = -crane.slewYawRad;
      trolley.position.x = Math.max(0.45, Math.min(4.25, crane.trolleyRadiusM));
      beaconMat.color.setHex(ledHex);
      beaconMat.emissive.setHex(ledHex);
      label.visible = showLabel;

      // Local positions relative to CRANE_BASE_POS
      pA.set(crane.hookPos.x - CRANE_BASE_POS.x, crane.hookPos.y, crane.hookPos.z - CRANE_BASE_POS.z);
      pB.set(crane.payloadPos.x - CRANE_BASE_POS.x, crane.payloadPos.y, crane.payloadPos.z - CRANE_BASE_POS.z);

      dirVec.subVectors(pB, pA);
      const len = Math.max(0.08, dirVec.length());
      cableMesh.position.copy(pA).add(pB).multiplyScalar(0.5);
      cableMesh.scale.set(1, len, 1);
      cableMesh.quaternion.setFromUnitVectors(upVec, dirVec.clone().normalize());

      gripperGroup.position.copy(pB);
      gripperGroup.rotation.set(crane.swingAngleZRad, 0, -crane.swingAngleXRad);

      const nextKey = carrying && carriedRole && carriedSize
        ? `${carriedRole}:${carriedSize.x.toFixed(2)}:${carriedSize.z.toFixed(2)}`
        : '';
      if (nextKey !== activeCarriedKey) {
        activeCarriedKey = nextKey;
        carriedHolder.clear();
        if (carrying && carriedRole && carriedSize) {
          const bm = brickMats.createBrickMesh(carriedSize, carriedRole);
          carriedHolder.add(bm);
        }
      }
    },
  };
}

export interface CdprRig {
  group: THREE.Group;
  update: (
    cdpr: CdprVisualState,
    carrying: boolean,
    carriedRole: BrickRole | null,
    carriedSize: Vec3 | null,
    ledHex: number,
    visible: boolean,
    showLabel: boolean,
  ) => void;
}

/**
 * Builds the 8-Cable Hanging CDPR (NIST RoboCrane / CaRLO masonry parallel robot):
 * 4 corner aluminum truss towers with winch drums, 8 live tension-heatmap cables,
 * and a lightweight 6-DOF suspended hexagonal gripper carriage.
 */
export function createCdprRig(brickMats: BrickMaterialLibrary): CdprRig {
  const group = new THREE.Group();

  const mastMat = new THREE.MeshStandardMaterial({ color: 0xcbd5e1, roughness: 0.42, metalness: 0.65 });
  const baseMat = new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.55, metalness: 0.62 });
  const accentMat = new THREE.MeshStandardMaterial({ color: 0x38bdf8, roughness: 0.32, metalness: 0.5 });

  const corners: Array<[number, number]> = [
    [-CDPR_HALF_SPAN_X, -CDPR_HALF_SPAN_Z],
    [CDPR_HALF_SPAN_X, -CDPR_HALF_SPAN_Z],
    [CDPR_HALF_SPAN_X, CDPR_HALF_SPAN_Z],
    [-CDPR_HALF_SPAN_X, CDPR_HALF_SPAN_Z],
  ];

  for (const [cx, cz] of corners) {
    // Footing + motorized winch drum at base
    const foot = new THREE.Mesh(new THREE.BoxGeometry(0.46, 0.16, 0.46), baseMat);
    foot.position.set(cx, 0.08, cz);
    foot.castShadow = true;
    foot.receiveShadow = true;
    group.add(foot);

    const winch = new THREE.Mesh(new THREE.CylinderGeometry(0.11, 0.11, 0.22, 12), accentMat);
    winch.rotation.z = Math.PI / 2;
    winch.position.set(cx, 0.26, cz);
    group.add(winch);

    // Slender corner aluminum tower mast
    const tower = new THREE.Mesh(new THREE.CylinderGeometry(0.065, 0.095, CDPR_MAST_HEIGHT, 6), mastMat);
    tower.position.set(cx, CDPR_MAST_HEIGHT * 0.5, cz);
    tower.castShadow = true;
    group.add(tower);

    // Top pulley sheave cap
    const cap = new THREE.Mesh(new THREE.BoxGeometry(0.22, 0.16, 0.22), accentMat);
    cap.position.set(cx, CDPR_MAST_HEIGHT, cz);
    group.add(cap);
  }

  // 8 Dynamic Tension-Colored Cables
  const cableMeshes: THREE.Mesh[] = [];
  const cableMats: THREE.MeshStandardMaterial[] = [];
  const cableGeo = new THREE.CylinderGeometry(0.011, 0.011, 1.0, 6);
  for (let i = 0; i < 8; i++) {
    const mat = new THREE.MeshStandardMaterial({
      color: 0x10b981,
      emissive: 0x10b981,
      emissiveIntensity: 0.45,
      roughness: 0.35,
      metalness: 0.5,
    });
    const m = new THREE.Mesh(cableGeo, mat);
    group.add(m);
    cableMeshes.push(m);
    cableMats.push(mat);
  }

  // Lightweight 6-DOF RoboCrane Hexagonal Carriage
  const carriageGroup = new THREE.Group();
  const frameRing = new THREE.Mesh(new THREE.CylinderGeometry(0.32, 0.32, 0.16, 6), baseMat);
  frameRing.position.y = 0.22;
  frameRing.castShadow = true;
  carriageGroup.add(frameRing);

  const ledMat = new THREE.MeshStandardMaterial({ color: 0x22d3ee, emissive: 0x22d3ee, emissiveIntensity: 1.6 });
  const ledRing = new THREE.Mesh(new THREE.TorusGeometry(0.28, 0.02, 10, 24), ledMat);
  ledRing.rotation.x = Math.PI / 2;
  ledRing.position.y = 0.31;
  carriageGroup.add(ledRing);

  const carriedHolder = new THREE.Group();
  carriageGroup.add(carriedHolder);

  const label = createAgentLabelSprite('CDPR-ROBO-01');
  label.position.set(0, 0.65, 0);
  carriageGroup.add(label);

  group.add(carriageGroup);
  group.traverse((c) => {
    c.userData = { pickKind: 'LIFTER', agentId: 'CDPR-ROBO-01' };
  });

  let activeCarriedKey = '';
  const upVec = new THREE.Vector3(0, 1, 0);
  const pA = new THREE.Vector3();
  const pB = new THREE.Vector3();
  const dirVec = new THREE.Vector3();

  return {
    group,
    update(cdpr, carrying, carriedRole, carriedSize, ledHex, visible, showLabel) {
      group.visible = visible;
      if (!visible) return;

      carriageGroup.position.set(cdpr.carriagePos.x, cdpr.carriagePos.y, cdpr.carriagePos.z);
      ledMat.color.setHex(ledHex);
      ledMat.emissive.setHex(ledHex);
      label.visible = showLabel;

      for (let i = 0; i < Math.min(8, cdpr.cables.length); i++) {
        const c = cdpr.cables[i];
        pA.set(c.anchorPos.x, c.anchorPos.y, c.anchorPos.z);
        pB.set(c.attachPos.x, c.attachPos.y + 0.18, c.attachPos.z);
        dirVec.subVectors(pB, pA);
        const len = Math.max(0.05, dirVec.length());
        const mesh = cableMeshes[i];
        mesh.position.copy(pA).add(pB).multiplyScalar(0.5);
        mesh.scale.set(1, len, 1);
        mesh.quaternion.setFromUnitVectors(upVec, dirVec.clone().normalize());

        // Live Cable Tension Heatmap: emerald nominal -> amber moderate-high -> crimson slack/peak
        const ratio = c.tensionN / Math.max(1, c.maxTensionN);
        const col = c.slack || ratio > 0.78 ? 0xef4444 : ratio > 0.42 ? 0xf59e0b : 0x10b981;
        cableMats[i].color.setHex(col);
        cableMats[i].emissive.setHex(col);
      }

      const nextKey = carrying && carriedRole && carriedSize
        ? `${carriedRole}:${carriedSize.x.toFixed(2)}:${carriedSize.z.toFixed(2)}`
        : '';
      if (nextKey !== activeCarriedKey) {
        activeCarriedKey = nextKey;
        carriedHolder.clear();
        if (carrying && carriedRole && carriedSize) {
          carriedHolder.add(brickMats.createBrickMesh(carriedSize, carriedRole));
        }
      }
    },
  };
}

export interface SiteInfrastructureRig {
  group: THREE.Group;
  updatePad: (padSlots: TransferPadSlotState[]) => void;
}

/**
 * Builds the Stigmergic Ground Transfer Pad (3 docking slots with glowing demand beacons)
 * and the South-East Sintered Regolith Quarry Stockpile.
 */
export function createSiteInfrastructure(brickMats: BrickMaterialLibrary): SiteInfrastructureRig {
  const group = new THREE.Group();

  // 1. Stigmergic Ground Transfer Pad Platform (centered at x = 0, z = 2.30)
  const padSlab = new THREE.Mesh(
    new THREE.BoxGeometry(2.35, 0.03, 0.92),
    new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.72, metalness: 0.32 }),
  );
  padSlab.position.set(0, 0.015, 2.30);
  padSlab.receiveShadow = true;
  group.add(padSlab);

  const stripeTex = createHazardStripeTexture();
  const stripeFront = new THREE.Mesh(
    new THREE.BoxGeometry(2.38, 0.035, 0.08),
    new THREE.MeshStandardMaterial({ map: stripeTex, roughness: 0.6 }),
  );
  stripeFront.position.set(0, 0.02, 2.75);
  group.add(stripeFront);

  const slotBricks: THREE.Group[] = [];
  const slotBeacons: THREE.MeshStandardMaterial[] = [];

  for (let i = 0; i < TRANSFER_PAD_SLOTS_POS.length; i++) {
    const p = TRANSFER_PAD_SLOTS_POS[i];
    const beaconMat = new THREE.MeshStandardMaterial({
      color: 0xf59e0b,
      emissive: 0xf59e0b,
      emissiveIntensity: 1.4,
    });
    const beacon = new THREE.Mesh(new THREE.BoxGeometry(0.46, 0.02, 0.05), beaconMat);
    beacon.position.set(p.x, 0.036, p.z + 0.36);
    group.add(beacon);
    slotBeacons.push(beaconMat);

    const stagedBrick = brickMats.createBrickMesh({ x: 0.44, y: 0.24, z: 0.60 }, 'FOUNDATION');
    stagedBrick.position.set(p.x, 0.145, p.z);
    stagedBrick.visible = false;
    group.add(stagedBrick);
    slotBricks.push(stagedBrick);
  }

  // 2. South-East Quarry Sintered Brick Stockpile
  const quarryPad = new THREE.Mesh(
    new THREE.BoxGeometry(1.75, 0.04, 1.45),
    new THREE.MeshStandardMaterial({ color: 0x2a3240, roughness: 0.85 }),
  );
  quarryPad.position.set(QUARRY_POS.x, 0.02, QUARRY_POS.z);
  quarryPad.receiveShadow = true;
  group.add(quarryPad);

  const stackRoles: BrickRole[] = ['FOUNDATION', 'BUTTRESS', 'CORBEL', 'KEYSTONE'];
  for (let row = 0; row < 2; row++) {
    for (let col = 0; col < 3; col++) {
      for (let tier = 0; tier < 2; tier++) {
        const b = brickMats.createBrickMesh(
          { x: 0.42, y: 0.22, z: 0.56 },
          stackRoles[(row * 3 + col + tier) % stackRoles.length],
        );
        b.position.set(
          QUARRY_POS.x - 0.50 + col * 0.50,
          0.14 + tier * 0.225,
          QUARRY_POS.z - 0.32 + row * 0.64,
        );
        group.add(b);
      }
    }
  }

  // Subtle pad boundary markings around the Vault build area
  const padOutline = new THREE.LineLoop(
    new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(-1.72, 0.015, -1.45),
      new THREE.Vector3(1.72, 0.015, -1.45),
      new THREE.Vector3(1.72, 0.015, 1.45),
      new THREE.Vector3(-1.72, 0.015, 1.45),
    ]),
    new THREE.LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.45 }),
  );
  group.add(padOutline);

  return {
    group,
    updatePad(padSlots: TransferPadSlotState[]) {
      for (let i = 0; i < Math.min(slotBricks.length, padSlots.length); i++) {
        const ps = padSlots[i];
        slotBricks[i].visible = ps.occupied;
        const col = ps.occupied ? 0x10b981 : ps.reservedByRoverId ? 0x38bdf8 : 0xf59e0b;
        slotBeacons[i].color.setHex(col);
        slotBeacons[i].emissive.setHex(col);
      }
    },
  };
}
