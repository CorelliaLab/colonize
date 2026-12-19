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
import { Sky } from 'three/addons/objects/Sky.js';
import type { ScenarioBlueprint, SiteSnapshot, Vec3 } from '../types.ts';
import {
  buildPartVisual,
  buildRobotVisual,
  solveTwoLinkArmIK,
  type PartVisualHandle,
  type RobotVisualHandle,
} from './assets.ts';
import { createBimFloorPrintTexture, MaterialLibrary } from './materials.ts';

CameraControls.install({ THREE });

export interface PickResult {
  pickKind: 'ROBOT' | 'PART';
  pickId: string;
}

export class CollectiveSceneManager {
  private container: HTMLElement;
  private renderer: THREE.WebGLRenderer;
  private composer: EffectComposer | null = null;
  private n8aoPass: N8AOPostPass | null = null;
  private usePostFx = true;

  private scene: THREE.Scene;
  private camera: THREE.PerspectiveCamera;
  private controls: CameraControls;
  private mats: MaterialLibrary;

  private sunLight: THREE.DirectionalLight;
  private hemiLight: THREE.HemisphereLight;
  private sky: Sky;

  private worldGroup = new THREE.Group();
  private partsGroup = new THREE.Group();
  private ghostGroup = new THREE.Group();
  private robotsGroup = new THREE.Group();
  private fxGroup = new THREE.Group();

  private partHandles = new Map<string, PartVisualHandle>();
  private robotHandles = new Map<string, RobotVisualHandle>();
  private ghostMeshes = new Map<string, THREE.Mesh>();

  private activeBlueprint: ScenarioBlueprint | null = null;
  private showGhosts = true;
  private showOverlays = true;
  private followRobotId: string | null = null;
  private selectedRing: THREE.Mesh;

  // Messy Concrete Visuals (Build 2)
  private concreteMesh: THREE.Mesh | null = null;
  private concreteMat: THREE.MeshStandardMaterial | null = null;
  private concreteTopGeo: THREE.PlaneGeometry | null = null;
  private concreteScreedMesh: THREE.Group | null = null;
  private bimFloorDecal: THREE.Mesh | null = null;
  private pourDroplets: THREE.InstancedMesh | null = null;

  // Messy Earthwork Excavation Visuals (Build 5)
  private excavTerrainMesh: THREE.Mesh | null = null;
  private excavGeo: THREE.PlaneGeometry | null = null;
  private spoilMesh: THREE.Mesh | null = null;
  private gravelBedMesh: THREE.Mesh | null = null;
  private gradeLaserPlane: THREE.Mesh | null = null;
  private dirtClods: THREE.InstancedMesh | null = null;

  // Dynamic Hydraulics, Electrical Pulses & LiDAR Cloud
  private fluidInstanced: THREE.InstancedMesh;
  private powerPulseInstanced: THREE.InstancedMesh;
  private scanPointsMesh: THREE.Points | null = null;
  private wirePullMeshes = new Map<string, THREE.Mesh>();

  private raycaster = new THREE.Raycaster();
  private dummyObj = new THREE.Object3D();
  private tmpColor = new THREE.Color();
  private resizeObs: ResizeObserver;
  private animTime = 0;

  constructor(container: HTMLElement) {
    this.container = container;
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color('#c8dff2');
    this.scene.fog = new THREE.FogExp2('#cadcf0', 0.014);

    const w = Math.max(320, container.clientWidth);
    const h = Math.max(240, container.clientHeight);

    this.camera = new THREE.PerspectiveCamera(44, w / h, 0.1, 140);
    this.camera.position.set(5.4, 3.85, 5.2);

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
    this.renderer.toneMappingExposure = 1.05;
    container.appendChild(this.renderer.domElement);

    // Environment IBL (RoomEnvironment gives metallic fittings & robot joints crisp studio speculars)
    const pmrem = new THREE.PMREMGenerator(this.renderer);
    const envTex = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
    this.scene.environment = envTex;
    this.scene.environmentIntensity = 0.65;
    pmrem.dispose();

    // Preetham Atmospheric Sky
    this.sky = new Sky();
    this.sky.scale.setScalar(120);
    const skyU = this.sky.material.uniforms;
    skyU['turbidity'].value = 4.2;
    skyU['rayleigh'].value = 1.4;
    skyU['mieCoefficient'].value = 0.004;
    skyU['mieDirectionalG'].value = 0.78;
    const sunPos = new THREE.Vector3().setFromSphericalCoords(1, THREE.MathUtils.degToRad(54), THREE.MathUtils.degToRad(38));
    skyU['sunPosition'].value.copy(sunPos);
    this.scene.add(this.sky);

    // Key Sun Light + Soft Fill Hemisphere
    this.hemiLight = new THREE.HemisphereLight('#d9eeff', '#7c6a55', 0.78);
    this.scene.add(this.hemiLight);

    this.sunLight = new THREE.DirectionalLight('#fff6e5', 2.45);
    this.sunLight.position.copy(sunPos).multiplyScalar(22);
    this.sunLight.castShadow = true;
    this.sunLight.shadow.mapSize.set(2048, 2048);
    this.sunLight.shadow.camera.near = 2;
    this.sunLight.shadow.camera.far = 55;
    this.sunLight.shadow.camera.left = -12;
    this.sunLight.shadow.camera.right = 12;
    this.sunLight.shadow.camera.top = 12;
    this.sunLight.shadow.camera.bottom = -12;
    this.sunLight.shadow.bias = -0.0005;
    this.sunLight.shadow.normalBias = 0.025;
    this.scene.add(this.sunLight);

    // Back rim directional fill for crisp skeletal stud edge separation
    const rimLight = new THREE.DirectionalLight('#bae6fd', 0.65);
    rimLight.position.set(-14, 10, -12);
    this.scene.add(rimLight);

    this.mats = new MaterialLibrary();

    this.scene.add(this.worldGroup, this.ghostGroup, this.partsGroup, this.robotsGroup, this.fxGroup);

    // Selection ring indicator
    this.selectedRing = new THREE.Mesh(
      new THREE.RingGeometry(0.68, 0.78, 36),
      new THREE.MeshBasicMaterial({
        color: '#38bdf8',
        side: THREE.DoubleSide,
        transparent: true,
        opacity: 0.85,
      }),
    );
    this.selectedRing.rotation.x = -Math.PI / 2;
    this.selectedRing.visible = false;
    this.fxGroup.add(this.selectedRing);

    // Instanced fluid droplets (blue flowing / red-amber pooled)
    this.fluidInstanced = new THREE.InstancedMesh(
      new THREE.SphereGeometry(0.036, 10, 8),
      new THREE.MeshStandardMaterial({
        color: '#ffffff',
        emissive: '#0284c7',
        emissiveIntensity: 0.75,
        roughness: 0.15,
      }),
      64,
    );
    this.fluidInstanced.count = 0;
    this.fxGroup.add(this.fluidInstanced);

    // Instanced live electrical current pulse beads
    this.powerPulseInstanced = new THREE.InstancedMesh(
      new THREE.SphereGeometry(0.028, 8, 8),
      new THREE.MeshStandardMaterial({
        color: '#fde047',
        emissive: '#f59e0b',
        emissiveIntensity: 2.2,
        roughness: 0.1,
      }),
      36,
    );
    this.powerPulseInstanced.count = 0;
    this.fxGroup.add(this.powerPulseInstanced);

    // Smooth Orbit/Pan/Zoom Camera Controls
    this.controls = new CameraControls(this.camera, this.renderer.domElement);
    this.controls.dampingFactor = 0.08;
    this.controls.maxPolarAngle = Math.PI * 0.485;
    this.controls.minDistance = 1.6;
    this.controls.maxDistance = 32;

    // Initialize pmndrs/postprocessing + N8AO pipeline with graceful fallback
    this.initPostProcessing(w, h);

    this.resizeObs = new ResizeObserver(() => this.handleResize());
    this.resizeObs.observe(container);
  }

  private initPostProcessing(w: number, h: number): void {
    try {
      const gl = this.renderer.getContext();
      const dbg = gl.getExtension('WEBGL_debug_renderer_info');
      const gpuName = dbg ? String(gl.getParameter(dbg.UNMASKED_RENDERER_WEBGL) ?? '') : '';
      const isSoftwareGpu = /swiftshader|llvmpipe|software|mesa offscreen|basic render/i.test(gpuName);

      const composer = new EffectComposer(this.renderer, {
        frameBufferType: THREE.HalfFloatType,
        multisampling: 0,
      });
      composer.addPass(new RenderPass(this.scene, this.camera));

      const n8ao = new N8AOPostPass(this.scene, this.camera, w, h);
      n8ao.configuration.aoRadius = 0.65;
      n8ao.configuration.distanceFalloff = 1.1;
      n8ao.configuration.intensity = 2.1;
      n8ao.configuration.halfRes = true;
      n8ao.configuration.gammaCorrection = false;
      n8ao.setQualityMode('Performance');
      composer.addPass(n8ao);

      const bloom = new BloomEffect({
        mipmapBlur: true,
        luminanceThreshold: 1.05,
        intensity: 0.45,
      });
      const smaa = new SMAAEffect({ preset: SMAAPreset.MEDIUM });
      const toneMap = new ToneMappingEffect({ mode: ToneMappingMode.ACES_FILMIC });
      composer.addPass(new EffectPass(this.camera, bloom, smaa, toneMap));

      this.composer = composer;
      this.n8aoPass = n8ao;
      // Enable full N8AO + Bloom by default on hardware GPUs; start lightweight on software rasterizers
      this.usePostFx = !isSoftwareGpu;
    } catch {
      this.composer = null;
      this.n8aoPass = null;
      this.usePostFx = false;
    }
  }

  private handleResize(): void {
    const w = Math.max(320, this.container.clientWidth);
    const h = Math.max(240, this.container.clientHeight);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(w, h);
    if (this.composer) {
      this.composer.setSize(w, h);
    }
  }

  public setPostFxEnabled(enabled: boolean): void {
    this.usePostFx = enabled && this.composer !== null;
  }

  public getPostFxEnabled(): boolean {
    return this.usePostFx;
  }

  public setOverlayFlags(opts: { showGhosts?: boolean; showOverlays?: boolean }): void {
    if (opts.showGhosts !== undefined) this.showGhosts = opts.showGhosts;
    if (opts.showOverlays !== undefined) this.showOverlays = opts.showOverlays;
  }

  public setFollowRobot(robotId: string | null): void {
    this.followRobotId = robotId;
  }

  public setCameraView(pos: Vec3, target: Vec3, animate = true): void {
    this.followRobotId = null;
    void this.controls.setLookAt(pos.x, pos.y, pos.z, target.x, target.y, target.z, animate);
  }

  /** Rebuild the entire 3D environment, messy media meshes, laydown yard, parts & robots for a scenario */
  public loadScenario(blueprint: ScenarioBlueprint, snap: SiteSnapshot): void {
    this.activeBlueprint = blueprint;
    this.followRobotId = null;

    // Clear previous scenario groups
    this.clearGroup(this.worldGroup);
    this.clearGroup(this.ghostGroup);
    this.clearGroup(this.partsGroup);
    this.clearGroup(this.robotsGroup);
    this.partHandles.clear();
    this.robotHandles.clear();
    this.ghostMeshes.clear();

    for (const m of this.wirePullMeshes.values()) this.fxGroup.remove(m);
    this.wirePullMeshes.clear();
    if (this.scanPointsMesh) {
      this.fxGroup.remove(this.scanPointsMesh);
      this.scanPointsMesh = null;
    }

    this.concreteMesh = null;
    this.concreteMat = null;
    this.concreteTopGeo = null;
    this.concreteScreedMesh = null;
    this.bimFloorDecal = null;
    this.pourDroplets = null;
    this.excavTerrainMesh = null;
    this.excavGeo = null;
    this.spoilMesh = null;
    this.gravelBedMesh = null;
    this.gradeLaserPlane = null;
    this.dirtClods = null;

    // 1. Build ground, environment lighting, laydown yard, EOAT rack & survey tripods
    this.buildEnvironment(blueprint);

    // 2. Build messy concrete bay if present (Build 2)
    if (blueprint.concreteBay) {
      this.buildConcreteVisuals(blueprint);
    }

    // 3. Build deformable earthwork terrain if present (Build 5)
    if (blueprint.excavationSpec) {
      this.buildExcavationVisuals(blueprint);
    }

    // 4. Build parts & translucent BIM blueprint ghost silhouettes
    for (const part of snap.parts) {
      const handle = buildPartVisual(part, this.mats);
      this.partHandles.set(part.id, handle);
      this.partsGroup.add(handle.root);

      const bpPart = blueprint.parts.find((b) => b.id === part.id);
      if (bpPart && !bpPart.preExisting && !bpPart.stripOnOrderId && bpPart.kind !== 'TUBE_PATH') {
        const gMesh = new THREE.Mesh(
          new THREE.BoxGeometry(bpPart.size.x, bpPart.size.y, bpPart.size.z),
          this.mats.ghostMaterial,
        );
        gMesh.position.set(bpPart.pos.x, bpPart.pos.y, bpPart.pos.z);
        if (bpPart.rot) gMesh.rotation.set(bpPart.rot.x, bpPart.rot.y, bpPart.rot.z);
        this.ghostGroup.add(gMesh);
        this.ghostMeshes.set(part.id, gMesh);
      }
    }

    // 5. Build heterogeneous robot collective
    for (const r of snap.robots) {
      const rHandle = buildRobotVisual(r, this.mats);
      this.robotHandles.set(r.id, rHandle);
      this.robotsGroup.add(rHandle.root);
      this.robotsGroup.add(rHandle.laserLine);
      if (rHandle.hoistCable) this.robotsGroup.add(rHandle.hoistCable);
      if (rHandle.hookGroup) this.robotsGroup.add(rHandle.hookGroup);
      if (rHandle.screedBar) this.robotsGroup.add(rHandle.screedBar);
    }

    // 6. Optional LiDAR scan point cloud buffer
    if (blueprint.scanTarget) {
      this.buildScanPointCloud(blueprint.scanTarget.center, blueprint.scanTarget.size);
    }

    // 7. Reset camera to scenario hero angle
    const defCam = blueprint.meta.defaultCamera;
    void this.controls.setLookAt(
      defCam.pos.x,
      defCam.pos.y,
      defCam.pos.z,
      defCam.target.x,
      defCam.target.y,
      defCam.target.z,
      false,
    );
  }

  private clearGroup(g: THREE.Group): void {
    while (g.children.length > 0) {
      const child = g.children[0];
      g.remove(child);
    }
  }

  private buildEnvironment(bp: ScenarioBlueprint): void {
    const kind = bp.meta.environmentKind;
    const isFactory = kind === 'FACTORY_CELL';
    const isHybrid = kind === 'DUAL_HYBRID';

    this.sky.visible = !isFactory;
    this.scene.background = new THREE.Color(isFactory ? '#dfe7f0' : '#c8dff2');
    this.scene.fog = new THREE.FogExp2(isFactory ? '#dfe7f0' : '#cadcf0', isFactory ? 0.018 : 0.013);

    if (!bp.excavationSpec) {
      // Standard ground plane (outdoor compacted soil OR clean factory epoxy floor)
      const ground = new THREE.Mesh(
        new THREE.PlaneGeometry(64, 64),
        isFactory ? this.mats.groundFactory : this.mats.groundOutdoor,
      );
      ground.rotation.x = -Math.PI / 2;
      ground.receiveShadow = true;
      this.worldGroup.add(ground);
    }

    if (isHybrid) {
      // Split Factory Clean Bay (West) vs Outdoor Field Pad (East) for Build 3 Wet-Wall!
      const factoryFloor = new THREE.Mesh(new THREE.BoxGeometry(6.8, 0.04, 7.6), this.mats.groundFactory);
      factoryFloor.position.set(-3.6, 0.02, 0);
      factoryFloor.receiveShadow = true;
      this.worldGroup.add(factoryFloor);

      // Factory safety yellow border stripe & overhead gantry portal frame
      const border = new THREE.Mesh(new THREE.BoxGeometry(0.16, 0.045, 7.6), this.mats.hazardMaterial);
      border.position.set(-0.2, 0.025, 0);
      this.worldGroup.add(border);

      const portalMat = this.mats.get('STEEL_DARK');
      for (const px of [-6.6, -0.5]) {
        for (const pz of [-3.4, 3.4]) {
          const post = new THREE.Mesh(new RoundedBoxGeometry(0.18, 4.4, 0.18, 2, 0.02), portalMat);
          post.position.set(px, 2.2, pz);
          post.castShadow = true;
          this.worldGroup.add(post);
        }
      }
      const beamN = new THREE.Mesh(new RoundedBoxGeometry(6.3, 0.22, 0.22, 2, 0.02), this.mats.get('STEEL_YELLOW'));
      beamN.position.set(-3.55, 4.35, -3.4);
      const beamS = beamN.clone();
      beamS.position.z = 3.4;
      this.worldGroup.add(beamN, beamS);
    }

    // Subtle metric site coordinate grid overlay on flat ground (omitted over deformable excavation pits)
    if (!bp.excavationSpec) {
      const grid = new THREE.GridHelper(28, 28, '#64748b', '#94a3b8');
      grid.position.y = 0.012;
      (grid.material as THREE.Material).transparent = true;
      (grid.material as THREE.Material).opacity = isFactory ? 0.22 : 0.16;
      this.worldGroup.add(grid);
    }

    // Laydown Yard & EOAT Tool-Changer Rack (visually proves where materials & tools come from!)
    const yardX = isFactory ? 2.55 : isHybrid ? -5.8 : bp.meta.id === 'SEWAGE_UTILITY' ? 5.6 : 6.1;
    const yardPad = new THREE.Mesh(
      new THREE.BoxGeometry(2.6, 0.03, 5.4),
      new THREE.MeshStandardMaterial({ color: '#475569', roughness: 0.85 }),
    );
    yardPad.position.set(yardX, 0.015, 0);
    yardPad.receiveShadow = true;
    this.worldGroup.add(yardPad);

    const yardStripe = new THREE.Mesh(new THREE.BoxGeometry(0.12, 0.035, 5.4), this.mats.hazardMaterial);
    yardStripe.position.set(yardX - 1.3, 0.018, 0);
    this.worldGroup.add(yardStripe);

    // EOAT Quick-Changer Tool Rack + spare pallets
    const rackGroup = new THREE.Group();
    rackGroup.position.set(yardX, 0, -2.2);
    const rPostL = new THREE.Mesh(new THREE.BoxGeometry(0.08, 1.35, 0.08), this.mats.get('STEEL_DARK'));
    rPostL.position.set(-0.55, 0.68, 0);
    const rPostR = rPostL.clone();
    rPostR.position.x = 0.55;
    const rBar = new THREE.Mesh(new THREE.BoxGeometry(1.22, 0.09, 0.1), this.mats.get('STEEL_YELLOW'));
    rBar.position.set(0, 1.25, 0);
    rackGroup.add(rPostL, rPostR, rBar);
    for (let t = 0; t < 4; t++) {
      const toolHead = new THREE.Mesh(
        new RoundedBoxGeometry(0.14, 0.22, 0.14, 2, 0.02),
        t % 2 === 0 ? this.mats.get('STEEL_GALV') : this.mats.get('STEEL_YELLOW'),
      );
      toolHead.position.set(-0.36 + t * 0.24, 1.08, 0);
      rackGroup.add(toolHead);
    }
    this.worldGroup.add(rackGroup);

    // Wood staging pallets in laydown yard
    for (const pz of [-0.6, 0.9, 2.0]) {
      const pallet = new THREE.Mesh(new RoundedBoxGeometry(1.15, 0.12, 0.95, 2, 0.01), this.mats.get('WOOD_FORM'));
      pallet.position.set(yardX, 0.08, pz);
      pallet.castShadow = true;
      pallet.receiveShadow = true;
      this.worldGroup.add(pallet);
    }

    // Two Tripod-Mounted Robotic Total Stations (Shared Site Metrology Monuments)
    const tripodSpots = isFactory
      ? [new THREE.Vector3(-2.1, 0, -1.6)]
      : [new THREE.Vector3(-4.2, 0, 3.8), new THREE.Vector3(4.5, 0, -4.1)];
    for (const tp of tripodSpots) {
      const tripod = new THREE.Group();
      tripod.position.copy(tp);
      for (let i = 0; i < 3; i++) {
        const ang = (i * Math.PI * 2) / 3;
        const leg = new THREE.Mesh(new THREE.CylinderGeometry(0.018, 0.015, 1.38, 8), this.mats.get('STEEL_YELLOW'));
        leg.position.set(Math.cos(ang) * 0.22, 0.65, Math.sin(ang) * 0.22);
        leg.rotation.z = Math.cos(ang) * 0.28;
        leg.rotation.x = -Math.sin(ang) * 0.28;
        tripod.add(leg);
      }
      const head = new THREE.Mesh(new RoundedBoxGeometry(0.18, 0.24, 0.16, 2, 0.02), this.mats.get('STEEL_DARK'));
      head.position.set(0, 1.38, 0);
      const lens = new THREE.Mesh(
        new THREE.CylinderGeometry(0.035, 0.035, 0.08, 12),
        new THREE.MeshStandardMaterial({ color: '#06b6d4', emissive: '#06b6d4', emissiveIntensity: 1.4 }),
      );
      lens.rotation.x = Math.PI / 2;
      lens.position.set(0, 1.4, 0.09);
      tripod.add(head, lens);
      this.worldGroup.add(tripod);
    }
  }

  private buildConcreteVisuals(bp: ScenarioBlueprint): void {
    const bay = bp.concreteBay!;
    // Subdivided wet-to-cured concrete slab mesh!
    this.concreteTopGeo = new THREE.PlaneGeometry(bay.sizeX, bay.sizeZ, 24, 20);
    this.concreteTopGeo.rotateX(-Math.PI / 2);

    this.concreteMat = new THREE.MeshStandardMaterial({
      color: '#525b64',
      roughness: 0.18,
      metalness: 0.08,
    });
    const slabGroup = new THREE.Group();
    const topSurface = new THREE.Mesh(this.concreteTopGeo, this.concreteMat);
    topSurface.receiveShadow = true;
    topSurface.castShadow = true;
    // Solid skirt box underneath so slab edges are solid concrete once forms strip
    const skirt = new THREE.Mesh(
      new THREE.BoxGeometry(bay.sizeX, bay.thickness, bay.sizeZ),
      this.concreteMat,
    );
    skirt.position.set(0, -bay.thickness / 2 - 0.004, 0);
    skirt.receiveShadow = true;
    skirt.castShadow = true;
    topSurface.add(skirt);

    this.concreteMesh = topSurface;
    this.concreteMesh.position.set(bay.center.x, 0.01, bay.center.z);
    this.concreteMesh.visible = false;
    slabGroup.add(this.concreteMesh);

    // Dusty-style BIM Floor Layout Print decal sitting 3mm above cured slab
    const bimTex = createBimFloorPrintTexture();
    this.bimFloorDecal = new THREE.Mesh(
      new THREE.PlaneGeometry(bay.sizeX - 0.06, bay.sizeZ - 0.06),
      new THREE.MeshBasicMaterial({
        map: bimTex,
        transparent: true,
        opacity: 0.92,
        depthWrite: false,
      }),
    );
    this.bimFloorDecal.rotation.x = -Math.PI / 2;
    this.bimFloorDecal.position.set(bay.center.x, bay.thickness + 0.004, bay.center.z);
    this.bimFloorDecal.visible = false;
    slabGroup.add(this.bimFloorDecal);

    // Vibratory aluminum screed rail sweeping across concrete formwork
    this.concreteScreedMesh = new THREE.Group();
    const beam = new THREE.Mesh(
      new RoundedBoxGeometry(0.11, 0.1, bay.sizeZ + 0.24, 2, 0.015),
      this.mats.get('STEEL_GALV'),
    );
    const motor = new THREE.Mesh(new RoundedBoxGeometry(0.24, 0.22, 0.28, 2, 0.025), this.mats.get('STEEL_YELLOW'));
    motor.position.set(0, 0.14, 0);
    this.concreteScreedMesh.add(beam, motor);
    this.concreteScreedMesh.position.set(bay.center.x - bay.sizeX / 2, bay.thickness + 0.05, bay.center.z);
    this.concreteScreedMesh.visible = false;
    slabGroup.add(this.concreteScreedMesh);

    // Animated falling wet-concrete pour droplets from chute
    this.pourDroplets = new THREE.InstancedMesh(
      new THREE.SphereGeometry(0.055, 8, 8),
      new THREE.MeshStandardMaterial({ color: '#58626b', roughness: 0.18 }),
      22,
    );
    this.pourDroplets.count = 0;
    slabGroup.add(this.pourDroplets);

    this.worldGroup.add(slabGroup);
  }

  private buildExcavationVisuals(bp: ScenarioBlueprint): void {
    const ex = bp.excavationSpec!;
    // Build TRUE open-void cutaway ground around the excavation zone (zero flat plane ever crossing the pit or trench!)
    const pitMinX = ex.pitCenter.x - ex.pitSize.x / 2; // ~1.08
    const pitMaxX = ex.pitCenter.x + ex.pitSize.x / 2; // ~4.88
    const pitHalfZ = ex.pitSize.z / 2; // ~1.075
    const trMinX = ex.trenchStart.x - 0.12; // ~-2.12
    const trHalfZ = ex.trenchWidth / 2; // ~0.49

    const surfMat = this.mats.groundOutdoor;
    const wallMat = new THREE.MeshStandardMaterial({ color: '#473423', roughness: 0.96, metalness: 0.02 });
    const plugMat = new THREE.MeshStandardMaterial({ color: '#6b553f', roughness: 0.98, metalness: 0.01 });

    const addGroundSlab = (x0: number, x1: number, z0: number, z1: number) => {
      const w = x1 - x0;
      const d = z1 - z0;
      if (w <= 0.01 || d <= 0.01) return;
      const m = new THREE.Mesh(new THREE.BoxGeometry(w, 0.08, d), surfMat);
      m.position.set((x0 + x1) / 2, -0.04, (z0 + z1) / 2);
      m.receiveShadow = true;
      this.worldGroup.add(m);
    };

    // Surrounding ground slabs leaving an exact T-shaped open void for the trench + septic pit!
    addGroundSlab(-24, trMinX, -20, 20); // West of trench (under concrete shelter)
    addGroundSlab(pitMaxX, 24, -20, 20); // East of septic pit (under laydown yard)
    addGroundSlab(trMinX, pitMinX, -20, -trHalfZ); // North of sewer trench
    addGroundSlab(trMinX, pitMinX, trHalfZ, 20); // South of sewer trench
    addGroundSlab(pitMinX, pitMaxX, -20, -pitHalfZ); // North of septic pit
    addGroundSlab(pitMinX, pitMaxX, pitHalfZ, 20); // South of septic pit

    // Crisp vertical dark-soil interior pit & trench liner walls + deep earthen floor
    const pitD = ex.pitSize.y;
    const trD = 0.62;
    const addWall = (x: number, y: number, z: number, sx: number, sy: number, sz: number) => {
      const w = new THREE.Mesh(new THREE.BoxGeometry(sx, sy, sz), wallMat);
      w.position.set(x, y, z);
      w.receiveShadow = true;
      this.worldGroup.add(w);
    };
    // Septic pit walls & sub-floor
    addWall(ex.pitCenter.x, -pitD / 2, -pitHalfZ - 0.04, ex.pitSize.x + 0.08, pitD, 0.08);
    addWall(ex.pitCenter.x, -pitD / 2, pitHalfZ + 0.04, ex.pitSize.x + 0.08, pitD, 0.08);
    addWall(pitMaxX + 0.04, -pitD / 2, 0, 0.08, pitD, ex.pitSize.z + 0.08);
    addWall(pitMinX - 0.04, -pitD / 2, -(pitHalfZ + trHalfZ) / 2, 0.08, pitD, pitHalfZ - trHalfZ);
    addWall(pitMinX - 0.04, -pitD / 2, (pitHalfZ + trHalfZ) / 2, 0.08, pitD, pitHalfZ - trHalfZ);
    addWall(pitMinX - 0.04, -(pitD + trD) / 2, 0, 0.08, pitD - trD, trHalfZ * 2);
    addWall(ex.pitCenter.x, -pitD - 0.04, 0, ex.pitSize.x + 0.16, 0.08, ex.pitSize.z + 0.16);

    // Sloped sewer trench walls & sub-floor
    const trLen = pitMinX - trMinX;
    const trMidX = (trMinX + pitMinX) / 2;
    addWall(trMidX, -trD / 2, -trHalfZ - 0.04, trLen + 0.08, trD, 0.08);
    addWall(trMidX, -trD / 2, trHalfZ + 0.04, trLen + 0.08, trD, 0.08);
    addWall(trMinX - 0.04, -trD / 2, 0, 0.08, trD, ex.trenchWidth + 0.08);
    addWall(trMidX, -trD - 0.04, 0, trLen + 0.12, 0.08, ex.trenchWidth + 0.16);

    // Dynamic excavated soil fill plug inside pit + trench (visibly lowers away as TERRA-CIV digs!)
    const plugGroup = new THREE.Group();
    const pitPlug = new THREE.Mesh(new THREE.BoxGeometry(ex.pitSize.x, pitD, ex.pitSize.z), plugMat);
    pitPlug.position.set(ex.pitCenter.x, -pitD / 2, 0);
    pitPlug.receiveShadow = true;
    const trPlug = new THREE.Mesh(new THREE.BoxGeometry(trLen, trD, ex.trenchWidth), plugMat);
    trPlug.position.set(trMidX, -trD / 2, 0);
    trPlug.receiveShadow = true;
    plugGroup.add(pitPlug, trPlug);
    this.excavTerrainMesh = plugGroup as unknown as THREE.Mesh;
    this.excavGeo = null;
    this.worldGroup.add(plugGroup);

    // Timber trench-shoring rim curbs framing the open septic pit edge
    const rimMat = this.mats.get('WOOD_FORM');
    const rimN = new THREE.Mesh(new THREE.BoxGeometry(ex.pitSize.x + 0.36, 0.1, 0.14), rimMat);
    rimN.position.set(ex.pitCenter.x, 0.05, -pitHalfZ - 0.1);
    const rimS = rimN.clone();
    rimS.position.z = pitHalfZ + 0.1;
    const rimE = new THREE.Mesh(new THREE.BoxGeometry(0.14, 0.1, ex.pitSize.z + 0.36), rimMat);
    rimE.position.set(pitMaxX + 0.1, 0.05, 0);
    this.worldGroup.add(rimN, rimS, rimE);

    // Conical displaced soil spoil berm growing cleanly away from all robot lanes
    this.spoilMesh = new THREE.Mesh(
      new THREE.ConeGeometry(1.45, 1.15, 24),
      new THREE.MeshStandardMaterial({ color: '#543e2a', roughness: 0.98 }),
    );
    this.spoilMesh.position.set(ex.spoilCenter.x, 0.01, ex.spoilCenter.z);
    this.spoilMesh.scale.set(0.05, 0.05, 0.05);
    this.spoilMesh.castShadow = true;
    this.spoilMesh.receiveShadow = true;
    this.worldGroup.add(this.spoilMesh);

    // Crushed gravel bedding layer lining both pit floor & sloped sewer trench floor
    const gravelGroup = new THREE.Group();
    const pitBed = new THREE.Mesh(
      new THREE.BoxGeometry(ex.pitSize.x - 0.08, 0.16, ex.pitSize.z - 0.08),
      this.mats.get('GRAVEL'),
    );
    pitBed.position.set(ex.pitCenter.x, -pitD + 0.08, ex.pitCenter.z);
    pitBed.receiveShadow = true;
    const trenchBed = new THREE.Mesh(
      new THREE.BoxGeometry(trLen + 0.04, 0.12, ex.trenchWidth - 0.06),
      this.mats.get('GRAVEL'),
    );
    trenchBed.position.set(trMidX, -trD + 0.08, 0);
    trenchBed.rotation.z = -0.021;
    trenchBed.receiveShadow = true;
    gravelGroup.add(pitBed, trenchBed);
    gravelGroup.visible = false;
    this.gravelBedMesh = gravelGroup as unknown as THREE.Mesh;
    this.worldGroup.add(gravelGroup);

    // Glowing emerald 2.08% Rotary Laser Grade Reference Plane down the sewer trench!
    const trenchLen = Math.abs(ex.trenchEnd.x - ex.trenchStart.x) + 1.0;
    this.gradeLaserPlane = new THREE.Mesh(
      new THREE.PlaneGeometry(trenchLen, 0.85),
      new THREE.MeshBasicMaterial({
        color: '#10b981',
        transparent: true,
        opacity: 0.28,
        side: THREE.DoubleSide,
        depthWrite: false,
      }),
    );
    this.gradeLaserPlane.rotation.x = -Math.PI / 2;
    this.gradeLaserPlane.rotation.y = 0;
    this.gradeLaserPlane.rotation.z = -0.021;
    this.gradeLaserPlane.position.set((ex.trenchStart.x + ex.trenchEnd.x) / 2, -0.22, 0);
    this.gradeLaserPlane.visible = false;
    this.worldGroup.add(this.gradeLaserPlane);

    // Falling dirt clod particles during active digging
    this.dirtClods = new THREE.InstancedMesh(
      new THREE.DodecahedronGeometry(0.065, 0),
      new THREE.MeshStandardMaterial({ color: '#4d3826', roughness: 0.96 }),
      20,
    );
    this.dirtClods.count = 0;
    this.worldGroup.add(this.dirtClods);
  }

  private buildScanPointCloud(center: Vec3, size: Vec3): void {
    const pts: number[] = [];
    const total = 420;
    for (let i = 0; i < total; i++) {
      const u = (i * 0.6180339887) % 1;
      const v = ((i * 0.3819660113) % 1);
      const face = i % 4;
      let x = center.x + (u - 0.5) * size.x;
      let y = Math.max(0.08, center.y + (v - 0.5) * size.y);
      let z = center.z + (u - 0.5) * size.z;
      if (face === 0) z = center.z - size.z / 2 - 0.04;
      else if (face === 1) z = center.z + size.z / 2 + 0.04;
      else if (face === 2) x = center.x - size.x / 2 - 0.04;
      else x = center.x + size.x / 2 + 0.04;
      pts.push(x, y, z);
    }
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.Float32BufferAttribute(pts, 3));
    geo.setDrawRange(0, 0);
    const mat = new THREE.PointsMaterial({
      color: '#22d3ee',
      size: 0.065,
      transparent: true,
      opacity: 0.88,
    });
    this.scanPointsMesh = new THREE.Points(geo, mat);
    this.fxGroup.add(this.scanPointsMesh);
  }

  public sync(snap: SiteSnapshot, selectedRobotId: string | null, selectedPartId: string | null, frameDt: number): void {
    this.animTime += frameDt;
    const bp = this.activeBlueprint;
    if (!bp) return;

    // 1. Sync parts, articulation, energization & blueprint ghosts
    for (const p of snap.parts) {
      const h = this.partHandles.get(p.id);
      const g = this.ghostMeshes.get(p.id);
      if (h) {
        h.root.visible = p.state !== 'STRIPPED';
        h.root.position.set(p.pos.x, p.pos.y, p.pos.z);
        h.root.rotation.set(p.rot.x, p.rot.y, p.rot.z);

        // Hinged door / cabinet articulation!
        if (h.doorLeafPivot) {
          const jitter = p.faultFlagged ? Math.sin(this.animTime * 42) * 0.035 : 0;
          h.doorLeafPivot.rotation.y = p.articulationAngle + jitter;
        }

        // Live Electrical Work Lights & Exhaust Fan!
        if (h.lightLensMat && h.pointLight) {
          h.lightLensMat.emissiveIntensity = p.energized ? 2.6 : 0.05;
          h.pointLight.intensity = p.energized ? 5.2 : 0;
        }
        if (h.fanBlade && p.energized) {
          h.fanBlade.rotation.y += frameDt * 18;
        }
        if (h.statusLedMat) {
          if (p.energized) {
            h.statusLedMat.color.set('#10b981');
            h.statusLedMat.emissive.set('#10b981');
            h.statusLedMat.emissiveIntensity = 1.6 + Math.sin(this.animTime * 6) * 0.35;
          } else {
            h.statusLedMat.color.set('#475569');
            h.statusLedMat.emissiveIntensity = 0;
          }
        }

        // Fault ablation visual pulse highlight
        const faultMat = this.mats.faultMaterial;
        const baseMat = this.mats.get(p.material);
        for (const m of h.primaryMeshes) {
          if (p.faultFlagged) {
            m.material = faultMat;
          } else if (m.material === faultMat) {
            m.material = baseMat;
          }
        }
      }
      if (g) {
        g.visible = this.showGhosts && p.state !== 'INSTALLED' && p.state !== 'STRIPPED';
      }
    }

    // 2. Sync heterogeneous robot fleet + analytical IK + crane cables + outriggers + laser beams
    for (const r of snap.robots) {
      const rh = this.robotHandles.get(r.id);
      if (!rh) continue;
      rh.root.position.set(r.pos.x, r.pos.y, r.pos.z);
      rh.root.rotation.y = r.yaw;

      // Deploy / retract hydraulic outriggers visibly
      for (const leg of rh.outriggers) {
        leg.position.y = r.outriggersDeployed ? 0.17 : 0.36;
      }

      // Beacon activity pulse
      const busy = r.state !== 'IDLE';
      rh.beaconMat.emissiveIntensity =
        r.state === 'REWORKING'
          ? 2.4
          : busy
            ? 1.1 + Math.sin(this.animTime * 8) * 0.5
            : 0.25;
      rh.beaconMat.emissive.set(r.state === 'REWORKING' ? '#ef4444' : '#38bdf8');

      // Spinning LiDAR head on SURVEY-KIT
      if (rh.lidarHead) {
        rh.lidarHead.rotation.y += frameDt * (busy ? 10 : 2.5);
      }

      // Articulated IK for each chassis archetype!
      const tgt = r.effectorTarget;
      const worldShoulder = new THREE.Vector3();

      if (r.role === 'ATLAS_CRANE') {
        const dx = tgt.x - r.pos.x;
        const dz = tgt.z - r.pos.z;
        const turretWorldYaw = Math.atan2(dx, dz);
        rh.turret.rotation.y = turretWorldYaw - r.yaw;

        const horiz = Math.min(7.4, Math.max(1.8, Math.hypot(dx, dz)));
        const boomLen = 7.4;
        const elevAngle = Math.acos(Math.min(0.95, horiz / boomLen));
        rh.boomPivot.rotation.x = -Math.max(0.28, Math.min(1.15, elevAngle));

        const tipY = r.pos.y + 1.37 + Math.sin(Math.abs(rh.boomPivot.rotation.x)) * boomLen;
        const tipX = r.pos.x + Math.sin(turretWorldYaw) * Math.cos(rh.boomPivot.rotation.x) * boomLen;
        const tipZ = r.pos.z + Math.cos(turretWorldYaw) * Math.cos(rh.boomPivot.rotation.x) * boomLen;

        if (rh.hoistCable && rh.hookGroup) {
          const hookY = Math.max(0.45, Math.min(tipY - 0.35, tgt.y + 0.4));
          const cableLen = Math.max(0.25, tipY - hookY);
          rh.hoistCable.position.set(tipX, hookY + cableLen / 2, tipZ);
          rh.hoistCable.scale.set(1, cableLen, 1);
          rh.hookGroup.position.set(tipX, hookY, tipZ);
          rh.hookGroup.rotation.y = turretWorldYaw;
          rh.hoistCable.visible = true;
          rh.hookGroup.visible = true;
        }
      } else if (r.role === 'TERRA_CIV' || r.role === 'FRAME_MAC') {
        const dx = tgt.x - r.pos.x;
        const dz = tgt.z - r.pos.z;
        const turretWorldYaw = Math.atan2(dx, dz);
        rh.turret.rotation.y = turretWorldYaw - r.yaw;
        rh.boomPivot.getWorldPosition(worldShoulder);
        const L1 = r.role === 'TERRA_CIV' ? 2.15 : 1.42;
        const L2 = r.role === 'TERRA_CIV' ? 1.68 : 1.28;
        solveTwoLinkArmIK(rh.boomPivot, rh.stickPivot, worldShoulder, tgt, turretWorldYaw, L1, L2);
      } else if (r.role === 'DEX_MEP') {
        rh.boomPivot.getWorldPosition(worldShoulder);
        const rightTarget = { x: tgt.x + 0.12, y: tgt.y, z: tgt.z };
        const leftTarget = { x: tgt.x - 0.12, y: tgt.y + 0.04, z: tgt.z };
        solveTwoLinkArmIK(rh.boomPivot, rh.stickPivot, worldShoulder, rightTarget, r.yaw, 0.62, 0.64);
        if (rh.arm2Boom) {
          rh.arm2Boom.getWorldPosition(worldShoulder);
          solveTwoLinkArmIK(rh.arm2Boom, rh.arm2Stick, worldShoulder, leftTarget, r.yaw, 0.62, 0.64);
        }
      }

      // Laser metrology beam
      if (this.showOverlays && r.laserBeamTarget) {
        const posAttr = rh.laserLine.geometry.getAttribute('position') as THREE.BufferAttribute;
        posAttr.setXYZ(0, r.pos.x, r.pos.y + 1.28, r.pos.z);
        posAttr.setXYZ(1, r.laserBeamTarget.x, r.laserBeamTarget.y, r.laserBeamTarget.z);
        posAttr.needsUpdate = true;
        rh.laserLine.visible = true;
      } else {
        rh.laserLine.visible = false;
      }
    }

    // 3. Update Messy Concrete Pour & Screeding (Build 2)
    if (bp.concreteBay && this.concreteMesh && this.concreteMat && this.concreteTopGeo) {
      const c = snap.concrete;
      const bay = bp.concreteBay;
      if (c.pourProgress > 0.01) {
        this.concreteMesh.visible = true;
        const currentY = Math.max(0.018, c.pourProgress * bay.thickness);
        this.concreteMesh.position.y = currentY;

        // Rippling wet slump topography flattened behind the moving screed rail!
        const posAttr = this.concreteTopGeo.attributes.position as THREE.BufferAttribute;
        const rippleAmp = (1 - c.screedProgress) * 0.026;
        for (let i = 0; i < posAttr.count; i++) {
          const lx = posAttr.getX(i);
          const lz = posAttr.getZ(i);
          const worldX = bay.center.x + lx;
          const behindScreed = c.screedProgress > 0 && worldX <= c.screedX;
          const amp = behindScreed ? 0.001 : rippleAmp;
          const h = Math.sin(lx * 5.2 + lz * 4.1 + c.pourProgress * 6) * amp;
          posAttr.setY(i, h);
        }
        posAttr.needsUpdate = true;
        this.concreteTopGeo.computeVertexNormals();

        // Transition wet glossy dark cement -> cured matte light Portland concrete!
        const wetCol = new THREE.Color('#4a535c');
        const dryCol = new THREE.Color('#b0b6bc');
        this.concreteMat.color.copy(wetCol).lerp(dryCol, c.cureProgress);
        this.concreteMat.roughness = 0.16 + c.cureProgress * 0.74;
      } else {
        this.concreteMesh.visible = false;
      }

      if (this.concreteScreedMesh) {
        this.concreteScreedMesh.visible = c.screedingNow;
        if (c.screedingNow) {
          this.concreteScreedMesh.position.set(
            c.screedX,
            bay.thickness + 0.05 + Math.sin(this.animTime * 48) * 0.004,
            bay.center.z,
          );
        }
      }
      if (this.bimFloorDecal) {
        this.bimFloorDecal.visible = c.bimFloorPrinted;
      }
      if (this.pourDroplets) {
        if (c.pouringNow) {
          const terra = snap.robots.find((rb) => rb.role === 'TERRA_CIV');
          const spout = terra?.effectorTarget ?? { x: 0, y: 0.7, z: 0 };
          this.pourDroplets.count = 20;
          for (let i = 0; i < 20; i++) {
            const phase = (this.animTime * 2.8 + i * 0.05) % 1;
            const y = spout.y * (1 - phase) + Math.max(0.05, c.pourProgress * bay.thickness) * phase;
            const spread = phase * 0.16;
            this.dummyObj.position.set(
              spout.x + Math.cos(i * 2.3) * spread,
              y,
              spout.z + Math.sin(i * 2.3) * spread,
            );
            this.dummyObj.scale.setScalar(0.8 + phase * 0.5);
            this.dummyObj.updateMatrix();
            this.pourDroplets.setMatrixAt(i, this.dummyObj.matrix);
          }
          this.pourDroplets.instanceMatrix.needsUpdate = true;
        } else {
          this.pourDroplets.count = 0;
        }
      }
    }

    // 4. Update Open-Void Earthwork Excavation Pit, Sloped Trench & Spoil Pile (Build 5)
    if (bp.excavationSpec && this.spoilMesh) {
      const ex = bp.excavationSpec;
      const es = snap.excavation;

      if (this.excavTerrainMesh) {
        const remain = Math.max(0, 1 - es.digProgress);
        this.excavTerrainMesh.visible = remain > 0.02;
        this.excavTerrainMesh.position.y = -es.digProgress * ex.pitSize.y;
      }

      const spoilScale = Math.max(0.04, es.digProgress);
      this.spoilMesh.scale.set(spoilScale, spoilScale, spoilScale);
      this.spoilMesh.position.y = spoilScale * 0.52;

      if (this.gravelBedMesh) {
        this.gravelBedMesh.visible = es.beddingProgress > 0.05;
      }
      if (this.gradeLaserPlane) {
        this.gradeLaserPlane.visible = this.showOverlays && es.gradeLaserActive;
      }
      if (this.dirtClods) {
        if (es.diggingNow) {
          const terra = snap.robots.find((rb) => rb.role === 'TERRA_CIV');
          const bPt = terra?.effectorTarget ?? ex.spoilCenter;
          this.dirtClods.count = 16;
          for (let i = 0; i < 16; i++) {
            const ph = (this.animTime * 2.6 + i * 0.062) % 1;
            this.dummyObj.position.set(
              bPt.x + Math.cos(i * 1.9) * ph * 0.35,
              Math.max(-0.8, bPt.y - ph * ph * 1.4),
              bPt.z + Math.sin(i * 1.9) * ph * 0.35,
            );
            this.dummyObj.rotation.set(ph * 4, i, ph * 2);
            this.dummyObj.scale.setScalar(0.75 + (i % 3) * 0.25);
            this.dummyObj.updateMatrix();
            this.dirtClods.setMatrixAt(i, this.dummyObj.matrix);
          }
          this.dirtClods.instanceMatrix.needsUpdate = true;
        } else {
          this.dirtClods.count = 0;
        }
      }
    }

    // 5. Hydraulic Fluid Tracer Droplets (Blue Flowing vs Amber/Red Pooled Clog!)
    const fCount = Math.min(64, snap.fluidParticles.length);
    this.fluidInstanced.count = fCount;
    for (let i = 0; i < fCount; i++) {
      const fp = snap.fluidParticles[i];
      this.dummyObj.position.set(fp.x, fp.y, fp.z);
      this.dummyObj.scale.setScalar(fp.pooled ? 1.45 : 1.0);
      this.dummyObj.updateMatrix();
      this.fluidInstanced.setMatrixAt(i, this.dummyObj.matrix);
      this.tmpColor.set(fp.pooled ? '#f97316' : '#38bdf8');
      this.fluidInstanced.setColorAt(i, this.tmpColor);
    }
    this.fluidInstanced.instanceMatrix.needsUpdate = true;
    if (this.fluidInstanced.instanceColor) this.fluidInstanced.instanceColor.needsUpdate = true;

    // 6. Energized Electrical Current Pulses along live circuits
    if (snap.powerEnergized && bp.electricalPaths && bp.electricalPaths.length > 0 && this.showOverlays) {
      let idx = 0;
      for (const ep of bp.electricalPaths) {
        for (let k = 0; k < 14 && idx < 36; k++) {
          const u = (this.animTime * 0.45 + k / 14) % 1;
          const pt = this.samplePoints(ep.points, u);
          this.dummyObj.position.set(pt.x, pt.y + 0.02, pt.z);
          this.dummyObj.scale.setScalar(1);
          this.dummyObj.updateMatrix();
          this.powerPulseInstanced.setMatrixAt(idx++, this.dummyObj.matrix);
        }
      }
      this.powerPulseInstanced.count = idx;
      this.powerPulseInstanced.instanceMatrix.needsUpdate = true;
    } else {
      this.powerPulseInstanced.count = 0;
    }

    // 7. LiDAR Scan Point Cloud Reveal
    if (this.scanPointsMesh) {
      const showScan = this.showOverlays && snap.scanProgress > 0.02;
      this.scanPointsMesh.visible = showScan;
      if (showScan) {
        const total = this.scanPointsMesh.geometry.attributes.position.count;
        this.scanPointsMesh.geometry.setDrawRange(0, Math.floor(snap.scanProgress * total));
      }
    }

    // 8. Selection Ring & Follow Camera
    let ringTarget: Vec3 | null = null;
    if (selectedRobotId) {
      const r = snap.robots.find((x) => x.id === selectedRobotId);
      if (r) {
        ringTarget = { x: r.pos.x, y: 0.04, z: r.pos.z };
        if (this.followRobotId === r.id) {
          void this.controls.moveTo(r.pos.x, r.pos.y + 0.85, r.pos.z, true);
        }
      }
    } else if (selectedPartId) {
      const p = snap.parts.find((x) => x.id === selectedPartId);
      if (p) ringTarget = { x: p.pos.x, y: Math.max(0.04, p.pos.y - p.size.y / 2 + 0.03), z: p.pos.z };
    }
    this.selectedRing.visible = ringTarget !== null;
    if (ringTarget) {
      this.selectedRing.position.set(ringTarget.x, ringTarget.y, ringTarget.z);
    }

    this.controls.update(frameDt);

    if (this.usePostFx && this.composer) {
      this.composer.render(frameDt);
    } else {
      this.renderer.render(this.scene, this.camera);
    }
  }

  private samplePoints(points: Vec3[], t: number): Vec3 {
    if (points.length < 2) return points[0] ?? { x: 0, y: 0, z: 0 };
    const seg = t * (points.length - 1);
    const i = Math.min(points.length - 2, Math.floor(seg));
    const f = seg - i;
    return {
      x: points[i].x + (points[i + 1].x - points[i].x) * f,
      y: points[i].y + (points[i + 1].y - points[i].y) * f,
      z: points[i].z + (points[i + 1].z - points[i].z) * f,
    };
  }

  public pickAtClientPoint(clientX: number, clientY: number): PickResult | null {
    const rect = this.renderer.domElement.getBoundingClientRect();
    const ndc = new THREE.Vector2(
      ((clientX - rect.left) / rect.width) * 2 - 1,
      -((clientY - rect.top) / rect.height) * 2 + 1,
    );
    this.raycaster.setFromCamera(ndc, this.camera);
    const hits = this.raycaster.intersectObjects([this.robotsGroup, this.partsGroup], true);
    for (const h of hits) {
      const kind = h.object.userData.pickKind as 'ROBOT' | 'PART' | undefined;
      const id = h.object.userData.pickId as string | undefined;
      if (kind && id) return { pickKind: kind, pickId: id };
    }
    return null;
  }

  public dispose(): void {
    this.resizeObs.disconnect();
    this.controls.dispose();
    this.composer?.dispose();
    this.renderer.dispose();
  }
}
