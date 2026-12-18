import * as THREE from 'three';
import type { BrickSlot, LifterState, ShuttleRoverState, SlotState } from '../types.ts';

/**
 * Diegetic 3D xSwarm Mind Inspector Overlay (Monograph 06):
 *   - Translucent wireframe blueprint ghosts for unbuilt vault slots (bright cyan on active target!)
 *   - Selected Rover: ground halo + forward VL53L5CX ToF sensor fan + 3D trajectory arc to target
 *   - Overhead Lifter: vertical plumb-line laser + live pendulum sway displacement bar
 */
export class XSwarmOverlay {
  public readonly group = new THREE.Group();

  private ghostMeshes = new Map<string, THREE.LineSegments>();
  private ghostMatIdle = new THREE.LineBasicMaterial({ color: 0x38bdf8, transparent: true, opacity: 0.16 });
  private ghostMatActive = new THREE.LineBasicMaterial({ color: 0xf59e0b, transparent: true, opacity: 0.92 });
  private ghostMatCollapsed = new THREE.LineBasicMaterial({ color: 0xef4444, transparent: true, opacity: 0.85 });

  // Selected rover overlays
  private roverHalo: THREE.Mesh;
  private tofFan: THREE.Mesh;
  private tofFanMat: THREE.MeshBasicMaterial;
  private pathArc: THREE.Line;

  // Lifter plumb-line + sway indicator
  private plumbLine: THREE.Line;
  private swayLine: THREE.Line;
  private swayLineMat: THREE.LineBasicMaterial;
  private targetRing: THREE.Mesh;

  constructor() {
    // Selection ring around inspected rover
    const haloGeo = new THREE.RingGeometry(0.38, 0.46, 32);
    haloGeo.rotateX(-Math.PI / 2);
    this.roverHalo = new THREE.Mesh(
      haloGeo,
      new THREE.MeshBasicMaterial({ color: 0x38bdf8, side: THREE.DoubleSide, transparent: true, opacity: 0.85 }),
    );
    this.roverHalo.position.y = 0.025;
    this.roverHalo.visible = false;
    this.group.add(this.roverHalo);

    // Forward VL53L5CX ToF sensor wedge (+/-28 deg, 1.55 m range)
    const fanShape = new THREE.Shape();
    fanShape.moveTo(0, 0);
    const halfFov = (28 * Math.PI) / 180;
    const range = 1.55;
    for (let i = 0; i <= 14; i++) {
      const a = -halfFov + (i / 14) * halfFov * 2;
      fanShape.lineTo(Math.cos(a) * range, Math.sin(a) * range);
    }
    fanShape.closePath();
    const fanGeo = new THREE.ShapeGeometry(fanShape);
    fanGeo.rotateX(Math.PI / 2);
    this.tofFanMat = new THREE.MeshBasicMaterial({
      color: 0x38bdf8,
      transparent: true,
      opacity: 0.18,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    this.tofFan = new THREE.Mesh(fanGeo, this.tofFanMat);
    this.tofFan.position.y = 0.14;
    this.tofFan.visible = false;
    this.group.add(this.tofFan);

    // Trajectory arc from selected rover to its local target
    this.pathArc = new THREE.Line(
      new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]),
      new THREE.LineBasicMaterial({ color: 0x34d399, transparent: true, opacity: 0.8 }),
    );
    this.pathArc.visible = false;
    this.group.add(this.pathArc);

    // Vertical laser plumb line from trolley/carriage down to floor/socket
    this.plumbLine = new THREE.Line(
      new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]),
      new THREE.LineBasicMaterial({ color: 0x22d3ee, transparent: true, opacity: 0.45 }),
    );
    this.group.add(this.plumbLine);

    // Horizontal pendulum sway vector from plumb-point to actual swinging payload
    this.swayLineMat = new THREE.LineBasicMaterial({ color: 0xf97316, transparent: true, opacity: 0.95 });
    this.swayLine = new THREE.Line(
      new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]),
      this.swayLineMat,
    );
    this.group.add(this.swayLine);

    // Target socket ring on ground/course under lifter target
    const trGeo = new THREE.RingGeometry(0.18, 0.25, 24);
    trGeo.rotateX(-Math.PI / 2);
    this.targetRing = new THREE.Mesh(
      trGeo,
      new THREE.MeshBasicMaterial({ color: 0xf59e0b, side: THREE.DoubleSide, transparent: true, opacity: 0.72 }),
    );
    this.targetRing.visible = false;
    this.group.add(this.targetRing);
  }

  public initBlueprintGhosts(slots: BrickSlot[]): void {
    for (const m of this.ghostMeshes.values()) {
      this.group.remove(m);
      m.geometry.dispose();
    }
    this.ghostMeshes.clear();

    for (const s of slots) {
      const box = new THREE.BoxGeometry(s.size.x, s.size.y, s.size.z);
      const edges = new THREE.EdgesGeometry(box);
      box.dispose();
      const seg = new THREE.LineSegments(edges, this.ghostMatIdle);
      seg.position.set(s.pos.x, s.pos.y, s.pos.z);
      this.group.add(seg);
      this.ghostMeshes.set(s.id, seg);
    }
  }

  public update(
    slots: BrickSlot[],
    slotStates: Record<string, SlotState>,
    selectedRover: ShuttleRoverState | null,
    lifter: LifterState,
    showGhosts: boolean,
    showOverlays: boolean,
  ): void {
    // 1. Blueprint ghost slots
    for (const s of slots) {
      const seg = this.ghostMeshes.get(s.id);
      if (!seg) continue;
      const st = slotStates[s.id];
      const isTarget = lifter.targetSlotId === s.id;
      if (st === 'PLACED') {
        seg.visible = false;
      } else if (st === 'COLLAPSED') {
        seg.visible = showGhosts || showOverlays;
        seg.material = this.ghostMatCollapsed;
      } else if (isTarget) {
        seg.visible = showGhosts || showOverlays;
        seg.material = this.ghostMatActive;
      } else {
        seg.visible = showGhosts;
        seg.material = this.ghostMatIdle;
      }
    }

    // 2. Selected rover ToF sensor fan + destination arc
    if (selectedRover && showOverlays) {
      this.roverHalo.visible = true;
      this.roverHalo.position.set(selectedRover.pos.x, 0.025, selectedRover.pos.z);

      this.tofFan.visible = !selectedRover.faulted;
      this.tofFan.position.set(selectedRover.pos.x, 0.14, selectedRover.pos.z);
      this.tofFan.rotation.y = -selectedRover.headingRad;
      const blocked = selectedRover.obs.frontObstacleDistM < 0.9;
      this.tofFanMat.color.setHex(blocked ? 0xef4444 : 0x38bdf8);

      const goal = selectedRover.targetPos;
      if (goal && !selectedRover.faulted) {
        const pts: THREE.Vector3[] = [];
        for (let i = 0; i <= 16; i++) {
          const t = i / 16;
          const x = selectedRover.pos.x + (goal.x - selectedRover.pos.x) * t;
          const z = selectedRover.pos.z + (goal.z - selectedRover.pos.z) * t;
          const y = 0.22 + Math.sin(t * Math.PI) * 0.42;
          pts.push(new THREE.Vector3(x, y, z));
        }
        this.pathArc.geometry.setFromPoints(pts);
        this.pathArc.visible = true;
      } else {
        this.pathArc.visible = false;
      }
    } else {
      this.roverHalo.visible = false;
      this.tofFan.visible = false;
      this.pathArc.visible = false;
    }

    // 3. Overhead lifter plumb-line laser + crane sway displacement vector
    if (showOverlays) {
      if (lifter.mode === 'LSMS_CRANE') {
        const hk = lifter.crane.hookPos;
        const pl = lifter.crane.payloadPos;
        this.plumbLine.visible = true;
        this.plumbLine.geometry.setFromPoints([
          new THREE.Vector3(hk.x, hk.y, hk.z),
          new THREE.Vector3(hk.x, 0.03, hk.z),
        ]);

        const showSway = lifter.crane.swingMagDeg > 1.0;
        this.swayLine.visible = showSway;
        if (showSway) {
          this.swayLine.geometry.setFromPoints([
            new THREE.Vector3(hk.x, pl.y, hk.z),
            new THREE.Vector3(pl.x, pl.y, pl.z),
          ]);
          this.swayLineMat.color.setHex(lifter.crane.swingMagDeg > 5.0 ? 0xef4444 : 0xf59e0b);
        }
        this.targetRing.visible = true;
        this.targetRing.position.set(hk.x, 0.03, hk.z);
      } else {
        const cp = lifter.cdpr.carriagePos;
        this.plumbLine.visible = true;
        this.plumbLine.geometry.setFromPoints([
          new THREE.Vector3(cp.x, cp.y, cp.z),
          new THREE.Vector3(cp.x, 0.03, cp.z),
        ]);
        this.swayLine.visible = false;
        this.targetRing.visible = true;
        this.targetRing.position.set(cp.x, 0.03, cp.z);
      }
    } else {
      this.plumbLine.visible = false;
      this.swayLine.visible = false;
      this.targetRing.visible = false;
    }
  }
}
