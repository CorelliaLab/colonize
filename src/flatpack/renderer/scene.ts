import CameraControls from 'camera-controls';
import { N8AOPostPass } from 'n8ao';
import {
  BloomEffect,
  EffectComposer,
  EffectPass,
  RenderPass,
  SMAAEffect,
  SMAAPreset,
  ToneMappingEffect,
  ToneMappingMode,
} from 'postprocessing';
import * as THREE from 'three';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js';
import {
  BENCH_CENTER,
  BENCH_DEPTH,
  BENCH_THICKNESS,
  BENCH_WIDTH,
  BENCH_Y,
  CABINET_PANELS,
  CABINET_SCREWS,
  CAMERA_PRESETS,
  CORNER_BRACKETS,
  PLATEN_CENTER,
  PLATEN_DEPTH,
  PLATEN_HEIGHT,
  PLATEN_WIDTH,
  TOOLBELT_SLOTS,
} from '../cabinetSpec.ts';
import type { FlatpackSnapshot, PanelId, ScrewId, Vec3 } from '../types.ts';
import { createAprilTagTexture, FlatpackMaterials } from './materials.ts';
import {
  buildArmVisual,
  buildBimanualTorso,
  syncArmVisual,
  type ArmVisualHandle,
  type TorsoVisualHandle,
} from './robotVisuals.ts';

CameraControls.install({ THREE });

interface PanelVisual {
  root: THREE.Group;
  bodyMesh: THREE.Mesh;
  baseMat: THREE.Material;
}

interface ScrewVisual {
  root: THREE.Group;
}

export class FlatpackSceneManager {
  private container: HTMLElement;
  private renderer: THREE.WebGLRenderer;
  private composer: EffectComposer | null = null;
  private usePostFx = true;

  private scene: THREE.Scene;
  private camera: THREE.PerspectiveCamera;
  private controls: CameraControls;
  private mats: FlatpackMaterials;

  private torso!: TorsoVisualHandle;
  private armVisuals!: { LEFT: ArmVisualHandle; RIGHT: ArmVisualHandle };
  private panelVisuals = new Map<PanelId, PanelVisual>();
  private ghostMeshes = new Map<PanelId, THREE.Mesh>();
  private screwVisuals = new Map<ScrewId, ScrewVisual>();
  private droppedMeshes = new Map<string, THREE.Group>();
  private droppedGroup = new THREE.Group();

  private violationMarker: THREE.Mesh;
  private showGhosts = true;
  private showVisionCones = true;
  private showCapsules = false;
  private followActiveTool = false;

  private resizeObs: ResizeObserver;
  private animTime = 0;

  constructor(container: HTMLElement) {
    this.container = container;
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color('#dbe4ee');
    this.scene.fog = new THREE.FogExp2('#dbe4ee', 0.055);

    const w = Math.max(320, container.clientWidth);
    const h = Math.max(240, container.clientHeight);

    this.camera = new THREE.PerspectiveCamera(40, w / h, 0.04, 40);
    const hero = CAMERA_PRESETS[0];
    this.camera.position.set(hero.pos.x, hero.pos.y, hero.pos.z);

    this.renderer = new THREE.WebGLRenderer({
      antialias: true,
      powerPreference: 'high-performance',
      stencil: false,
    });
    this.renderer.setSize(w, h);
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
    this.renderer.toneMappingExposure = 1.04;
    container.appendChild(this.renderer.domElement);

    const pmrem = new THREE.PMREMGenerator(this.renderer);
    this.scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
    this.scene.environmentIntensity = 0.72;
    pmrem.dispose();

    // Studio robotics lab lighting
    const hemi = new THREE.HemisphereLight('#f1f5f9', '#64748b', 0.82);
    this.scene.add(hemi);

    const keyLight = new THREE.DirectionalLight('#fff8eb', 2.25);
    keyLight.position.set(2.4, 4.2, 2.8);
    keyLight.castShadow = true;
    keyLight.shadow.mapSize.set(2048, 2048);
    keyLight.shadow.camera.near = 0.5;
    keyLight.shadow.camera.far = 12;
    keyLight.shadow.camera.left = -2.2;
    keyLight.shadow.camera.right = 2.2;
    keyLight.shadow.camera.top = 2.2;
    keyLight.shadow.camera.bottom = -2.2;
    keyLight.shadow.bias = -0.0004;
    keyLight.shadow.normalBias = 0.015;
    this.scene.add(keyLight);

    const fillLight = new THREE.DirectionalLight('#bae6fd', 0.72);
    fillLight.position.set(-2.6, 2.4, -1.8);
    this.scene.add(fillLight);

    this.mats = new FlatpackMaterials();
    this.buildWorkshopEnvironment();
    this.buildRobot();
    this.buildCabinetPanelsAndGhosts();
    this.buildScrews();
    this.scene.add(this.droppedGroup);

    // Pulsing red sphere highlighting any collision violation or blocked-corner interference point
    this.violationMarker = new THREE.Mesh(
      new THREE.SphereGeometry(0.036, 16, 14),
      new THREE.MeshBasicMaterial({ color: '#ef4444', transparent: true, opacity: 0.72 }),
    );
    this.violationMarker.visible = false;
    this.scene.add(this.violationMarker);

    this.controls = new CameraControls(this.camera, this.renderer.domElement);
    this.controls.dampingFactor = 0.08;
    this.controls.minDistance = 0.42;
    this.controls.maxDistance = 5.5;
    this.controls.maxPolarAngle = Math.PI * 0.49;
    void this.controls.setLookAt(
      hero.pos.x,
      hero.pos.y,
      hero.pos.z,
      hero.target.x,
      hero.target.y,
      hero.target.z,
      false,
    );

    this.initPostFx(w, h);
    this.resizeObs = new ResizeObserver(() => this.handleResize());
    this.resizeObs.observe(container);
  }

  private initPostFx(w: number, h: number): void {
    try {
      const gl = this.renderer.getContext();
      const dbg = gl.getExtension('WEBGL_debug_renderer_info');
      const gpu = dbg ? String(gl.getParameter(dbg.UNMASKED_RENDERER_WEBGL) ?? '') : '';
      const isSoftware = /swiftshader|llvmpipe|software|mesa offscreen|basic render/i.test(gpu);

      const composer = new EffectComposer(this.renderer, {
        frameBufferType: THREE.HalfFloatType,
        multisampling: 0,
      });
      composer.addPass(new RenderPass(this.scene, this.camera));

      const n8ao = new N8AOPostPass(this.scene, this.camera, w, h);
      n8ao.configuration.aoRadius = 0.28;
      n8ao.configuration.distanceFalloff = 1.2;
      n8ao.configuration.intensity = 1.8;
      n8ao.configuration.halfRes = true;
      n8ao.configuration.gammaCorrection = false;
      n8ao.setQualityMode('Performance');
      composer.addPass(n8ao);

      const bloom = new BloomEffect({ mipmapBlur: true, luminanceThreshold: 1.1, intensity: 0.35 });
      const smaa = new SMAAEffect({ preset: SMAAPreset.MEDIUM });
      const toneMap = new ToneMappingEffect({ mode: ToneMappingMode.ACES_FILMIC });
      composer.addPass(new EffectPass(this.camera, bloom, smaa, toneMap));

      this.composer = composer;
      this.usePostFx = !isSoftware;
    } catch {
      this.composer = null;
      this.usePostFx = false;
    }
  }

  private handleResize(): void {
    const w = Math.max(320, this.container.clientWidth);
    const h = Math.max(240, this.container.clientHeight);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(w, h);
    this.composer?.setSize(w, h);
  }

  private buildWorkshopEnvironment(): void {
    // Clean robotics lab epoxy floor
    const floor = new THREE.Mesh(new THREE.PlaneGeometry(18, 18), this.mats.floorLab);
    floor.rotation.x = -Math.PI / 2;
    floor.receiveShadow = true;
    this.scene.add(floor);

    const floorGrid = new THREE.GridHelper(12, 24, '#94a3b8', '#cbd5e1');
    floorGrid.position.y = 0.002;
    (floorGrid.material as THREE.Material).transparent = true;
    (floorGrid.material as THREE.Material).opacity = 0.45;
    this.scene.add(floorGrid);

    // Industrial steel-frame metrology workbench
    const benchTop = new THREE.Mesh(
      new THREE.BoxGeometry(BENCH_WIDTH, BENCH_THICKNESS, BENCH_DEPTH),
      this.mats.benchTop,
    );
    benchTop.position.set(BENCH_CENTER.x, BENCH_CENTER.y, BENCH_CENTER.z);
    benchTop.castShadow = true;
    benchTop.receiveShadow = true;
    this.scene.add(benchTop);

    const legH = BENCH_Y - BENCH_THICKNESS;
    for (const lx of [-BENCH_WIDTH / 2 + 0.08, BENCH_WIDTH / 2 - 0.08]) {
      for (const lz of [BENCH_CENTER.z - BENCH_DEPTH / 2 + 0.08, BENCH_CENTER.z + BENCH_DEPTH / 2 - 0.08]) {
        const leg = new THREE.Mesh(new RoundedBoxGeometry(0.065, legH, 0.065, 2, 0.006), this.mats.benchLeg);
        leg.position.set(lx, legH / 2, lz);
        leg.castShadow = true;
        leg.receiveShadow = true;
        this.scene.add(leg);
      }
    }
    // Lower crossbar
    const bar = new THREE.Mesh(new THREE.BoxGeometry(BENCH_WIDTH - 0.2, 0.045, 0.045), this.mats.benchLeg);
    bar.position.set(0, 0.22, BENCH_CENTER.z);
    this.scene.add(bar);

    // Raised 40mm CNC-anodized assembly datum platen at center (gives bottom-edge inline driver +24mm bench clearance!)
    const platen = new THREE.Mesh(
      new RoundedBoxGeometry(PLATEN_WIDTH, PLATEN_HEIGHT, PLATEN_DEPTH, 2, 0.004),
      this.mats.platenAnodized,
    );
    platen.position.set(PLATEN_CENTER.x, PLATEN_CENTER.y, PLATEN_CENTER.z);
    platen.castShadow = true;
    platen.receiveShadow = true;
    this.scene.add(platen);

    // Precision brass alignment corner pins on platen top edges
    const pinMat = this.mats.driverYellow;
    for (const px of [-PLATEN_WIDTH / 2 + 0.018, PLATEN_WIDTH / 2 - 0.018]) {
      for (const pz of [-PLATEN_DEPTH / 2 + 0.018, PLATEN_DEPTH / 2 - 0.018]) {
        const pin = new THREE.Mesh(new THREE.CylinderGeometry(0.006, 0.006, 0.005, 12), pinMat);
        pin.position.set(PLATEN_CENTER.x + px, BENCH_Y + PLATEN_HEIGHT + 0.001, PLATEN_CENTER.z + pz);
        this.scene.add(pin);
      }
    }
  }

  private buildRobot(): void {
    this.torso = buildBimanualTorso(this.mats);
    this.scene.add(this.torso.root);

    this.armVisuals = {
      LEFT: buildArmVisual('LEFT', this.mats),
      RIGHT: buildArmVisual('RIGHT', this.mats),
    };
    this.scene.add(this.armVisuals.LEFT.root, this.armVisuals.RIGHT.root);
  }

  private buildCabinetPanelsAndGhosts(): void {
    for (const spec of CABINET_PANELS) {
      const root = new THREE.Group();
      const baseMat = spec.id === 'back' ? this.mats.backBoard : this.mats.birchWood;
      const bodyMesh = new THREE.Mesh(
        new RoundedBoxGeometry(spec.size.x, spec.size.y, spec.size.z, 2, 0.0025),
        baseMat,
      );
      bodyMesh.castShadow = true;
      bodyMesh.receiveShadow = true;
      root.add(bodyMesh);

      // Visible AprilTag fiducial sticker on each panel (placed on the largest face!)
      const tagTex = createAprilTagTexture(spec.aprilTagId);
      const tagMat = new THREE.MeshBasicMaterial({ map: tagTex });
      const tagMesh = new THREE.Mesh(new THREE.PlaneGeometry(0.056, 0.056), tagMat);
      if (spec.id === 'side_l') {
        tagMesh.rotation.y = -Math.PI / 2;
        tagMesh.position.set(-spec.size.x / 2 - 0.0008, 0.10, 0.0);
      } else if (spec.id === 'side_r') {
        tagMesh.rotation.y = Math.PI / 2;
        tagMesh.position.set(spec.size.x / 2 + 0.0008, 0.10, 0.0);
      } else if (spec.id === 'back') {
        tagMesh.rotation.y = Math.PI;
        tagMesh.position.set(0, 0.06, -spec.size.z / 2 - 0.0008);
      } else {
        tagMesh.rotation.x = -Math.PI / 2;
        tagMesh.position.set(0, spec.size.y / 2 + 0.0008, 0);
      }
      root.add(tagMesh);

      // Countersunk dark pilot holes rendered directly onto each entry panel!
      for (const sc of CABINET_SCREWS) {
        if (sc.entryPanelId !== spec.id) continue;
        // Skip bracket screws here (those holes live on the steel L-brackets!)
        if (sc.requiredTool === 'RIGHT_ANGLE_DRIVER') continue;
        const hole = new THREE.Mesh(new THREE.CylinderGeometry(0.0052, 0.0042, 0.0025, 14), this.mats.pilotHoleDark);
        const dir = new THREE.Vector3(sc.entryLocalAxis.x, sc.entryLocalAxis.y, sc.entryLocalAxis.z).normalize();
        hole.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir);
        hole.position.set(sc.entryLocalPos.x, sc.entryLocalPos.y, sc.entryLocalPos.z);
        root.add(hole);
      }

      // Attach physical steel interior corner L-brackets rigidly to `side_r`!
      for (const brk of CORNER_BRACKETS) {
        if (brk.hostPanelId !== spec.id) continue;
        const bGroup = new THREE.Group();
        // Horizontal flange resting on `base` (takes downward screw S11/S12!)
        const hFlange = new THREE.Mesh(new THREE.BoxGeometry(brk.size.x, 0.004, brk.size.z), this.mats.steelBrushed);
        hFlange.position.set(brk.localPos.x, -0.197, brk.localPos.z);
        // Vertical flange bolted to inner face of `side_r`
        const vFlange = new THREE.Mesh(new THREE.BoxGeometry(0.004, brk.size.y, brk.size.z), this.mats.steelBrushed);
        vFlange.position.set(-spec.size.x / 2 - 0.0025, brk.localPos.y, brk.localPos.z);
        // Pilot hole ring on horizontal flange at x = -0.048
        const bHole = new THREE.Mesh(new THREE.CylinderGeometry(0.005, 0.005, 0.0055, 12), this.mats.pilotHoleDark);
        bHole.position.set(-0.048, -0.197, brk.localPos.z);
        bGroup.add(hFlange, vFlange, bHole);
        root.add(bGroup);
      }

      this.scene.add(root);
      this.panelVisuals.set(spec.id, { root, bodyMesh, baseMat });

      // Translucent target blueprint ghost wireframe at final cabinet pose
      const gMesh = new THREE.Mesh(new THREE.BoxGeometry(spec.size.x, spec.size.y, spec.size.z), this.mats.ghostWire);
      gMesh.position.set(spec.finalPose.pos.x, spec.finalPose.pos.y, spec.finalPose.pos.z);
      gMesh.quaternion.set(
        spec.finalPose.quat.x,
        spec.finalPose.quat.y,
        spec.finalPose.quat.z,
        spec.finalPose.quat.w,
      );
      this.scene.add(gMesh);
      this.ghostMeshes.set(spec.id, gMesh);
    }
  }

  private makeScrewMesh(lengthM: number, radiusM: number, dropped = false): THREE.Group {
    const g = new THREE.Group();
    const mat = dropped ? this.mats.screwDroppedGlow : this.mats.screwSteel;
    // Screw axis runs along local +Z from head (-length/2) to tip (+length/2)
    const shaft = new THREE.Mesh(new THREE.CylinderGeometry(radiusM, radiusM * 0.72, lengthM, 10), mat);
    shaft.rotation.x = Math.PI / 2;
    const head = new THREE.Mesh(new THREE.CylinderGeometry(radiusM * 1.9, radiusM * 1.4, 0.0045, 12), mat);
    head.rotation.x = Math.PI / 2;
    head.position.z = -lengthM * 0.5;
    const torxSlot = new THREE.Mesh(new THREE.CylinderGeometry(radiusM * 0.9, radiusM * 0.9, 0.002, 6), this.mats.robotDark);
    torxSlot.rotation.x = Math.PI / 2;
    torxSlot.position.z = -lengthM * 0.5 - 0.002;
    g.add(shaft, head, torxSlot);
    return g;
  }

  private buildScrews(): void {
    for (const sc of CABINET_SCREWS) {
      const root = this.makeScrewMesh(sc.lengthM, sc.radiusM, false);
      root.visible = false;
      this.scene.add(root);
      this.screwVisuals.set(sc.id, { root });
    }
  }

  public setCameraPreset(pos: Vec3, target: Vec3, animate = true): void {
    this.followActiveTool = false;
    void this.controls.setLookAt(pos.x, pos.y, pos.z, target.x, target.y, target.z, animate);
  }

  public setOptions(opts: {
    showGhosts?: boolean;
    showVisionCones?: boolean;
    showCapsules?: boolean;
    followActiveTool?: boolean;
    postFx?: boolean;
  }): void {
    if (opts.showGhosts !== undefined) this.showGhosts = opts.showGhosts;
    if (opts.showVisionCones !== undefined) this.showVisionCones = opts.showVisionCones;
    if (opts.showCapsules !== undefined) this.showCapsules = opts.showCapsules;
    if (opts.followActiveTool !== undefined) this.followActiveTool = opts.followActiveTool;
    if (opts.postFx !== undefined) this.usePostFx = opts.postFx && this.composer !== null;
  }

  public getPostFxEnabled(): boolean {
    return this.usePostFx;
  }

  public sync(snap: FlatpackSnapshot, frameDt: number): void {
    this.animTime += frameDt;

    // 1. Head gaze smoothly tracks active work point
    this.torso.headGroup.lookAt(snap.headLookTarget.x, snap.headLookTarget.y, snap.headLookTarget.z);

    // 2. Waist toolbelt holsters visibly hide docked tools when equipped onto an arm!
    for (const slot of TOOLBELT_SLOTS) {
      if (slot.toolId === 'SCREW_MAGAZINE') continue;
      const obj = this.torso.holsterToolMeshes[slot.id];
      if (obj) obj.visible = Boolean(snap.holsterOccupied[slot.id]);
    }

    // 3. Sync both 7-DOF articulated arms, toolheads, jaws, spindles, vision cones & capsules
    syncArmVisual(this.armVisuals.LEFT, snap.arms.LEFT, this.showVisionCones, this.showCapsules);
    syncArmVisual(this.armVisuals.RIGHT, snap.arms.RIGHT, this.showVisionCones, this.showCapsules);

    // 4. Sync 6 real Rapier3D dynamic cabinet panels
    for (const p of snap.panels) {
      const pv = this.panelVisuals.get(p.id);
      if (pv) {
        pv.root.position.set(p.pos.x, p.pos.y, p.pos.z);
        pv.root.quaternion.set(p.quat.x, p.quat.y, p.quat.z, p.quat.w);
        pv.bodyMesh.material = p.faultHighlighted ? this.mats.faultHighlight : pv.baseMat;
      }
      const gm = this.ghostMeshes.get(p.id);
      if (gm) {
        gm.visible = this.showGhosts && p.status !== 'FASTENED';
      }
    }

    // 5. Sync 16 physical screws (hidden while in magazine; visible on magnetic bit, engaging, driving & seated!)
    for (const sc of snap.screws) {
      const sv = this.screwVisuals.get(sc.id);
      if (!sv) continue;
      sv.root.visible = sc.state !== 'MAGAZINE' && sc.state !== 'POPPED_OUT';
      if (sv.root.visible) {
        sv.root.position.set(sc.pos.x, sc.pos.y, sc.pos.z);
        sv.root.quaternion.set(sc.quat.x, sc.quat.y, sc.quat.z, sc.quat.w);
      }
    }

    // 6. Sync real dynamic dropped/popped-out screws bouncing/resting on the workbench!
    const liveDropIds = new Set(snap.droppedScrews.map((d) => d.id));
    for (const [id, mesh] of this.droppedMeshes.entries()) {
      if (!liveDropIds.has(id)) {
        this.droppedGroup.remove(mesh);
        this.droppedMeshes.delete(id);
      }
    }
    for (const d of snap.droppedScrews) {
      let mesh = this.droppedMeshes.get(d.id);
      if (!mesh) {
        mesh = this.makeScrewMesh(d.lengthM, d.radiusM, true);
        this.droppedGroup.add(mesh);
        this.droppedMeshes.set(d.id, mesh);
      }
      mesh.position.set(d.pos.x, d.pos.y, d.pos.z);
      mesh.quaternion.set(d.quat.x, d.quat.y, d.quat.z, d.quat.w);
    }

    // 7. Highlight any active collision violation point (or blocked corner interference!)
    if (snap.collision.violations.length > 0) {
      const v = snap.collision.violations[0];
      this.violationMarker.position.set(v.point.x, v.point.y, v.point.z);
      this.violationMarker.scale.setScalar(0.9 + Math.sin(this.animTime * 10) * 0.25);
      this.violationMarker.visible = true;
    } else if (snap.mode === 'INLINE_BLOCKED' && snap.metrics.missionHaltedReason) {
      this.violationMarker.position.set(0.222, 1.11, 0.06);
      this.violationMarker.scale.setScalar(1.0 + Math.sin(this.animTime * 10) * 0.3);
      this.violationMarker.visible = true;
    } else {
      this.violationMarker.visible = false;
    }

    // 8. Optional follow camera
    if (this.followActiveTool) {
      const tgt = snap.headLookTarget;
      void this.controls.moveTo(tgt.x, tgt.y, tgt.z, true);
    }

    this.controls.update(frameDt);
    if (this.usePostFx && this.composer) {
      this.composer.render(frameDt);
    } else {
      this.renderer.render(this.scene, this.camera);
    }
  }

  public dispose(): void {
    this.resizeObs.disconnect();
    this.controls.dispose();
    this.composer?.dispose();
    this.renderer.dispose();
  }
}
