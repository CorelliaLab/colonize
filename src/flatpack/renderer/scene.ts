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
  ASSEMBLY_Y,
  BENCH_CENTER,
  BENCH_DEPTH,
  BENCH_THICKNESS,
  BENCH_WIDTH,
  BENCH_Y,
  CABINET_PANELS,
  CABINET_SCREWS,
  CAMERA_PRESETS,
  CORNER_BRACKETS,
  DFAA_POCKET_WIDTH,
  DFAA_RIB_LEN,
  DFAA_RIB_WIDTH,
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
  syncHeadCamVisual,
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
  private platenClampJaws: THREE.Group[] = [];
  private platenClampLedMat!: THREE.MeshStandardMaterial;
  private panelVisuals = new Map<PanelId, PanelVisual>();
  private ghostMeshes = new Map<PanelId, THREE.Mesh>();
  private screwVisuals = new Map<ScrewId, ScrewVisual>();
  private droppedMeshes = new Map<string, THREE.Group>();
  private droppedGroup = new THREE.Group();

  private violationMarker: THREE.Mesh;
  private disturbanceGroup: THREE.Group;
  private disturbanceArrow: THREE.Group;
  private disturbanceRingA: THREE.Mesh;
  private disturbanceRingB: THREE.Mesh;
  private disturbanceArrowMat: THREE.MeshStandardMaterial;
  private disturbanceRingMatA: THREE.MeshBasicMaterial;
  private disturbanceRingMatB: THREE.MeshBasicMaterial;

  private bumpMode = false;
  private bumpClickHandler: ((panelId: PanelId, dirWorld: Vec3, hitPoint: Vec3) => void) | null = null;
  private raycaster = new THREE.Raycaster();
  private pointerDownPos: { x: number; y: number } | null = null;
  private onPointerDownBound: (ev: PointerEvent) => void;
  private onPointerUpBound: (ev: PointerEvent) => void;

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

    // Clean industrial 3D force-impulse telemetry vector + expanding shockwave rings (no props!)
    this.disturbanceGroup = new THREE.Group();
    this.disturbanceGroup.visible = false;
    this.disturbanceArrowMat = new THREE.MeshStandardMaterial({
      color: '#f59e0b',
      emissive: '#f59e0b',
      emissiveIntensity: 2.1,
      roughness: 0.25,
      metalness: 0.2,
      transparent: true,
      opacity: 0.96,
      depthWrite: false,
    });
    this.disturbanceArrow = new THREE.Group();
    // Arrow points along local +Y, terminating cleanly at origin (tip touches impact point!)
    const shaft = new THREE.Mesh(new THREE.CylinderGeometry(0.0075, 0.0075, 0.145, 14), this.disturbanceArrowMat);
    shaft.position.y = -0.118;
    const head = new THREE.Mesh(new THREE.ConeGeometry(0.022, 0.048, 16), this.disturbanceArrowMat);
    head.position.y = -0.024;
    this.disturbanceArrow.add(shaft, head);

    this.disturbanceRingMatA = new THREE.MeshBasicMaterial({
      color: '#fbbf24',
      transparent: true,
      opacity: 0.9,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    this.disturbanceRingMatB = new THREE.MeshBasicMaterial({
      color: '#f97316',
      transparent: true,
      opacity: 0.65,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    this.disturbanceRingA = new THREE.Mesh(new THREE.TorusGeometry(0.045, 0.0038, 10, 32), this.disturbanceRingMatA);
    this.disturbanceRingA.rotation.x = Math.PI / 2;
    this.disturbanceRingB = new THREE.Mesh(new THREE.TorusGeometry(0.068, 0.0026, 10, 32), this.disturbanceRingMatB);
    this.disturbanceRingB.rotation.x = Math.PI / 2;
    this.disturbanceGroup.add(this.disturbanceArrow, this.disturbanceRingA, this.disturbanceRingB);
    this.scene.add(this.disturbanceGroup);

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

    this.onPointerDownBound = (ev: PointerEvent) => this.handlePointerDown(ev);
    this.onPointerUpBound = (ev: PointerEvent) => this.handlePointerUp(ev);
    this.renderer.domElement.addEventListener('pointerdown', this.onPointerDownBound);
    this.renderer.domElement.addEventListener('pointerup', this.onPointerUpBound);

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

    // Retractable Pneumatic Datum Platen Edge Clamps (mounted on front +Z face of platen so zero interference with gables/back!)
    this.platenClampLedMat = new THREE.MeshStandardMaterial({
      color: '#475569',
      emissive: '#475569',
      emissiveIntensity: 0.2,
      roughness: 0.3,
    });
    const frontEdgeZ = PLATEN_CENTER.z + PLATEN_DEPTH / 2;
    for (const cx of [-0.14, 0.14]) {
      // Fixed pneumatic actuator block bolted to front edge of datum platen
      const actuator = new THREE.Mesh(new RoundedBoxGeometry(0.052, 0.036, 0.032, 2, 0.004), this.mats.robotDark);
      actuator.position.set(cx, BENCH_Y + PLATEN_HEIGHT * 0.5, frontEdgeZ + 0.016);
      actuator.castShadow = true;
      actuator.receiveShadow = true;
      const led = new THREE.Mesh(new THREE.BoxGeometry(0.032, 0.005, 0.004), this.platenClampLedMat);
      led.position.set(cx, BENCH_Y + PLATEN_HEIGHT * 0.5 + 0.01, frontEdgeZ + 0.033);
      this.scene.add(actuator, led);

      // Animated L-shaped anodized clamp jaw that slides inward (-Z) over the base/top panel lip when clamped!
      const jaw = new THREE.Group();
      const stem = new THREE.Mesh(new THREE.BoxGeometry(0.024, 0.028, 0.012), this.mats.steelBrushed);
      stem.position.set(0, ASSEMBLY_Y + 0.012, 0.012);
      const lip = new THREE.Mesh(new RoundedBoxGeometry(0.028, 0.008, 0.026, 2, 0.002), this.mats.armAccentLeft);
      lip.position.set(0, ASSEMBLY_Y + 0.024, 0.001);
      jaw.add(stem, lip);
      jaw.position.set(cx, 0, frontEdgeZ + 0.026);
      this.scene.add(jaw);
      this.platenClampJaws.push(jaw);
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
    const pocketCavityMat = new THREE.MeshStandardMaterial({
      color: '#16110d',
      roughness: 0.94,
      metalness: 0.06,
    });

    for (const spec of CABINET_PANELS) {
      const root = new THREE.Group();
      root.userData.panelId = spec.id;
      const baseMat = spec.id === 'back' ? this.mats.backBoard : this.mats.birchWood;
      const bodyMesh = new THREE.Mesh(
        new RoundedBoxGeometry(spec.size.x, spec.size.y, spec.size.z, 2, 0.0025),
        baseMat,
      );
      bodyMesh.castShadow = true;
      bodyMesh.receiveShadow = true;
      root.add(bodyMesh);

      // Visible AprilTag fiducial sticker on each panel (spaced cleanly clear of DFAA grasp pockets!)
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
      } else if (spec.id === 'shelf') {
        tagMesh.rotation.x = -Math.PI / 2;
        tagMesh.position.set(0.03, spec.size.y / 2 + 0.0008, 0.08);
      } else {
        tagMesh.rotation.x = -Math.PI / 2;
        tagMesh.position.set(0.15, spec.size.y / 2 + 0.0008, 0.06);
      }
      root.add(tagMesh);

      // Engineered DFAA Grasp Features machined directly into every flat-pack panel!
      for (const feat of spec.graspFeatures) {
        const fGroup = new THREE.Group();
        const nVec = new THREE.Vector3(feat.localNormal.x, feat.localNormal.y, feat.localNormal.z).normalize();
        const xVec = new THREE.Vector3(
          feat.localPinchAxis.x,
          feat.localPinchAxis.y,
          feat.localPinchAxis.z,
        ).normalize();
        const yVec = new THREE.Vector3().crossVectors(nVec, xVec).normalize();
        const basis = new THREE.Matrix4().makeBasis(xVec, yVec, nVec);
        fGroup.quaternion.setFromRotationMatrix(basis);
        fGroup.position.set(feat.localPos.x, feat.localPos.y, feat.localPos.z);

        if (feat.kind === 'POCKET_RIB') {
          // Outer CNC anodized bezel framing the 78×42mm twin-pocket cutout (flush -> stacks flat!)
          const bezel = new THREE.Mesh(
            new THREE.BoxGeometry(DFAA_POCKET_WIDTH + 0.008, DFAA_RIB_LEN + 0.008, 0.0012),
            this.mats.robotJoint,
          );
          bezel.position.z = 0.0002;
          fGroup.add(bezel);

          // Twin dark CNC-milled finger cavities flanking the central 16mm steel-lined bridge rib
          const cavityW = (DFAA_POCKET_WIDTH - DFAA_RIB_WIDTH) * 0.5;
          const cavityOffset = (DFAA_RIB_WIDTH + cavityW) * 0.5;
          for (const sign of [-1, 1]) {
            const cav = new THREE.Mesh(
              new THREE.BoxGeometry(cavityW, DFAA_RIB_LEN, 0.0014),
              pocketCavityMat,
            );
            cav.position.set(sign * cavityOffset, 0, 0.0005);
            fGroup.add(cav);
          }

          // Central 16mm machined steel-lined bridge rib gripped bilaterally by the orange gripper pads!
          const rib = new THREE.Mesh(
            new THREE.BoxGeometry(DFAA_RIB_WIDTH, DFAA_RIB_LEN, 0.0022),
            this.mats.steelBrushed,
          );
          rib.position.z = 0.0007;
          fGroup.add(rib);

          // Subtle orange high-visibility grasp datum edges at exact ±8.0mm jaw contact walls
          for (const sign of [-1, 1]) {
            const wall = new THREE.Mesh(
              new THREE.BoxGeometry(0.0014, DFAA_RIB_LEN, 0.0024),
              this.mats.driverYellow,
            );
            wall.position.set(sign * (DFAA_RIB_WIDTH * 0.5 - 0.0007), 0, 0.0008);
            fGroup.add(wall);
          }
        } else {
          // EDGE_STRADDLE: machined brushed-steel bilateral edge-clamp collar straddling the 20mm gable edge!
          const cap = new THREE.Mesh(
            new THREE.BoxGeometry(feat.ribWidthM + 0.0016, 0.046, 0.0014),
            this.mats.steelBrushed,
          );
          cap.position.z = 0.0003;
          fGroup.add(cap);
          for (const sign of [-1, 1]) {
            const cheek = new THREE.Mesh(
              new THREE.BoxGeometry(0.0012, 0.046, feat.insertDepthM),
              this.mats.steelBrushed,
            );
            cheek.position.set(sign * (feat.ribWidthM * 0.5 + 0.0005), 0, -feat.insertDepthM * 0.5);
            const stripe = new THREE.Mesh(
              new THREE.BoxGeometry(0.0014, 0.046, 0.003),
              this.mats.driverYellow,
            );
            stripe.position.set(sign * (feat.ribWidthM * 0.5 + 0.0006), 0, -feat.insertDepthM + 0.002);
            fGroup.add(cheek, stripe);
          }
        }
        root.add(fGroup);
      }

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
        // Horizontal flange resting flush (0.2mm) on `base` (takes downward screw S11/S12!)
        const hFlange = new THREE.Mesh(new THREE.BoxGeometry(brk.size.x, 0.004, brk.size.z), this.mats.steelBrushed);
        hFlange.position.set(brk.localPos.x, -0.1978, brk.localPos.z);
        // Vertical flange bolted to inner face of `side_r`
        const vFlange = new THREE.Mesh(new THREE.BoxGeometry(0.004, brk.size.y, brk.size.z), this.mats.steelBrushed);
        vFlange.position.set(-spec.size.x / 2 - 0.0025, brk.localPos.y, brk.localPos.z);
        // Pilot hole ring on horizontal flange at x = -0.048
        const bHole = new THREE.Mesh(new THREE.CylinderGeometry(0.005, 0.005, 0.0055, 12), this.mats.pilotHoleDark);
        bHole.position.set(-0.048, -0.1978, brk.localPos.z);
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

  public setBumpClickHandler(
    cb: ((panelId: PanelId, dirWorld: Vec3, hitPoint: Vec3) => void) | null,
  ): void {
    this.bumpClickHandler = cb;
  }

  public setBumpMode(enabled: boolean): void {
    this.bumpMode = enabled;
    this.container.classList.toggle('bump-mode', enabled);
  }

  public getBumpMode(): boolean {
    return this.bumpMode;
  }

  private handlePointerDown(ev: PointerEvent): void {
    if (ev.button !== 0) return;
    if (!this.bumpMode && !ev.shiftKey) {
      this.pointerDownPos = null;
      return;
    }
    this.pointerDownPos = { x: ev.clientX, y: ev.clientY };
  }

  private handlePointerUp(ev: PointerEvent): void {
    if (ev.button !== 0 || !this.pointerDownPos || !this.bumpClickHandler) return;
    const down = this.pointerDownPos;
    this.pointerDownPos = null;
    if (!this.bumpMode && !ev.shiftKey) return;
    if (Math.hypot(ev.clientX - down.x, ev.clientY - down.y) > 6) return;

    const rect = this.renderer.domElement.getBoundingClientRect();
    if (rect.width <= 0 || rect.height <= 0) return;
    const ndc = new THREE.Vector2(
      ((ev.clientX - rect.left) / rect.width) * 2 - 1,
      -((ev.clientY - rect.top) / rect.height) * 2 + 1,
    );
    this.raycaster.setFromCamera(ndc, this.camera);
    const roots = [...this.panelVisuals.values()].map((pv) => pv.root);
    const hits = this.raycaster.intersectObjects(roots, true);
    if (hits.length === 0) return;

    const hit = hits[0];
    let obj: THREE.Object3D | null = hit.object;
    let panelId: PanelId | null = null;
    while (obj) {
      if (obj.userData && typeof obj.userData.panelId === 'string') {
        panelId = obj.userData.panelId as PanelId;
        break;
      }
      obj = obj.parent;
    }
    if (!panelId) return;

    const dx = hit.point.x - this.camera.position.x;
    const dz = hit.point.z - this.camera.position.z;
    const horizLen = Math.hypot(dx, dz);
    const dirWorld: Vec3 =
      horizLen > 0.05
        ? { x: dx / horizLen, y: 0, z: dz / horizLen }
        : { x: 0.78, y: 0, z: -0.62 };
    this.bumpClickHandler(panelId, dirWorld, {
      x: hit.point.x,
      y: hit.point.y,
      z: hit.point.z,
    });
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

    // 1. Head gaze smoothly tracks active work point + Head Stereo Cam inspection frustum!
    this.torso.headGroup.lookAt(snap.headLookTarget.x, snap.headLookTarget.y, snap.headLookTarget.z);
    syncHeadCamVisual(this.torso, snap.headCam, this.showVisionCones);

    // 1b. Animate pneumatic datum platen edge clamps (slide inward over front lip when clamped, retract cleanly when free!)
    const frontEdgeZ = PLATEN_CENTER.z + PLATEN_DEPTH / 2;
    const targetClampZ = snap.platenClampsEngaged ? frontEdgeZ + 0.008 : frontEdgeZ + 0.030;
    const lerpAlpha = Math.min(1, frameDt * 12);
    for (const jaw of this.platenClampJaws) {
      jaw.position.z += (targetClampZ - jaw.position.z) * lerpAlpha;
    }
    const clampCol = snap.platenClampsEngaged ? '#10b981' : '#475569';
    this.platenClampLedMat.color.set(clampCol);
    this.platenClampLedMat.emissive.set(clampCol);
    this.platenClampLedMat.emissiveIntensity = snap.platenClampsEngaged ? 1.6 : 0.15;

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

    // 7b. Sync glowing amber 3D force-impulse vector arrow + expanding shockwave rings (no hockey stick!)
    if (snap.activeDisturbance) {
      const dist = snap.activeDisturbance;
      const dur = Math.max(0.1, dist.expiresSec - dist.timeSec);
      const u = Math.max(0, Math.min(1, (snap.timeSec - dist.timeSec) / dur));
      const fade = 1 - u * u;
      const dirVec = new THREE.Vector3(dist.dir.x, dist.dir.y, dist.dir.z).normalize();
      const strikeLead = (1 - Math.min(1, u * 3.8)) * -0.055;
      this.disturbanceGroup.visible = true;
      this.disturbanceGroup.position.set(dist.point.x, dist.point.y, dist.point.z);
      this.disturbanceGroup.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dirVec);
      this.disturbanceArrow.position.set(0, strikeLead, 0);
      const scaleArrow = 0.85 + Math.min(0.45, dist.magnitudeN / 60);
      this.disturbanceArrow.scale.set(1, scaleArrow, 1);
      this.disturbanceArrowMat.opacity = Math.max(0, fade * 0.96);

      const rScaleA = 0.5 + u * 2.1;
      const rScaleB = 0.35 + u * 2.75;
      this.disturbanceRingA.scale.set(rScaleA, rScaleA, 1);
      this.disturbanceRingB.scale.set(rScaleB, rScaleB, 1);
      this.disturbanceRingMatA.opacity = Math.max(0, (1 - u) * 0.92);
      this.disturbanceRingMatB.opacity = Math.max(0, (1 - u) * 0.62);
    } else {
      this.disturbanceGroup.visible = false;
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
    this.renderer.domElement.removeEventListener('pointerdown', this.onPointerDownBound);
    this.renderer.domElement.removeEventListener('pointerup', this.onPointerUpBound);
    this.resizeObs.disconnect();
    this.controls.dispose();
    this.composer?.dispose();
    this.renderer.dispose();
  }
}
