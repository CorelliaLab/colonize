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
import {
  APRON_BOTTOM_Z,
  APRON_CX,
  BUNK_CENTER,
  BUNK_SIZE,
  FRAMING_CAMERA_PRESETS,
  FRAMING_FASTENERS,
  memberPoseForWall,
  SLAB_ANCHORS,
  SLAB_THICKNESS,
  SLAB_Y,
  TIMBER_MEMBERS,
  WALL_H,
  WALL_MAP,
  WORKPAD_CENTER,
  WORKPAD_D,
  WORKPAD_W,
} from '../roomSpec.ts';
import type { FramingSnapshot, Vec3, WallId } from '../types.ts';
import { buildCoarseRobotVisual, syncCoarseRobotVisual, type CoarseVisualHandle } from './coarseVisuals.ts';
import { buildFineRobotVisual, syncFineRobotVisual, type FineVisualHandle } from './fineVisuals.ts';
import { createAprilTagTexture, FramingMaterials } from './materials.ts';

CameraControls.install({ THREE });

interface MemberVisual {
  root: THREE.Group;
  bodyMesh: THREE.Mesh;
  baseMat: THREE.Material;
  wallId: WallId;
}

export class FramingSceneManager {
  private container: HTMLElement;
  private renderer: THREE.WebGLRenderer;
  private composer: EffectComposer | null = null;
  private usePostFx = true;

  private scene: THREE.Scene;
  private camera: THREE.PerspectiveCamera;
  private controls: CameraControls;
  private mats: FramingMaterials;

  private coarseVis!: CoarseVisualHandle;
  private fineVis!: FineVisualHandle;

  private memberVisuals = new Map<string, MemberVisual>();
  private ghostGroup = new THREE.Group();
  private fastenerMeshes = new Map<string, THREE.Mesh>();
  private droppedMeshes = new Map<string, THREE.Group>();
  private droppedGroup = new THREE.Group();

  private apronPinGroup = new THREE.Group();
  private fallZoneRing!: THREE.Mesh;
  private fallZoneMat!: THREE.MeshBasicMaterial;

  private violationMarker!: THREE.Mesh;
  private disturbanceGroup!: THREE.Group;
  private disturbanceArrow!: THREE.Group;
  private disturbanceRingA!: THREE.Mesh;
  private disturbanceRingB!: THREE.Mesh;
  private disturbanceArrowMat!: THREE.MeshStandardMaterial;

  private shoveMode = false;
  private shoveHandler: ((dirWorld: Vec3, hitPoint: Vec3) => void) | null = null;
  private raycaster = new THREE.Raycaster();
  private pointerDownPos: { x: number; y: number } | null = null;
  private onPointerDownBound: (ev: PointerEvent) => void;
  private onPointerUpBound: (ev: PointerEvent) => void;

  private showGhosts = true;
  private showVisionCones = true;
  private showCapsules = false;
  private followAction = false;

  private resizeObs: ResizeObserver;
  private animTime = 0;

  constructor(container: HTMLElement) {
    this.container = container;
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color('#c8d9e9');
    // Linear distance fog starts beyond the entire active workpad (0-26 m = 0% haze!)
    // and smoothly blends only the far gravel horizon into the sky dome.
    this.scene.fog = new THREE.Fog('#d3e0ec', 26, 76);

    const w = Math.max(320, container.clientWidth);
    const h = Math.max(240, container.clientHeight);

    this.camera = new THREE.PerspectiveCamera(42, w / h, 0.08, 140);
    const hero = FRAMING_CAMERA_PRESETS[0];
    this.camera.position.set(hero.pos.x, hero.pos.y, hero.pos.z);

    const recordFast =
      typeof window !== 'undefined' && new URLSearchParams(window.location.search).get('record') === '1';

    this.renderer = new THREE.WebGLRenderer({
      antialias: !recordFast,
      powerPreference: 'high-performance',
      stencil: false,
    });
    this.renderer.setSize(w, h);
    this.renderer.setPixelRatio(recordFast ? 0.85 : Math.min(window.devicePixelRatio || 1, 2));
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = recordFast ? THREE.PCFShadowMap : THREE.PCFSoftShadowMap;
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
    this.renderer.toneMappingExposure = 0.96;
    container.appendChild(this.renderer.domElement);

    this.mats = new FramingMaterials();
    this.buildSkyAndLighting();
    this.buildSiteAndSlab();
    this.buildRobots();
    this.buildTimberAndGhosts();
    this.buildFasteners();
    this.buildDisturbanceOverlays();
    this.scene.add(this.droppedGroup);

    this.controls = new CameraControls(this.camera, this.renderer.domElement);
    this.controls.dampingFactor = 0.08;
    this.controls.minDistance = 1.1;
    this.controls.maxDistance = 26;
    this.controls.maxPolarAngle = Math.PI * 0.485;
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

  private buildSkyAndLighting(): void {
    const sunDir = new THREE.Vector3();
    const phi = THREE.MathUtils.degToRad(90 - 38); // crisp 38° mid-morning architectural sun
    const theta = THREE.MathUtils.degToRad(142);
    sunDir.setFromSphericalCoords(1, phi, theta).normalize();

    // Calibrated LDR Architectural Daylight Sky Dome:
    // Keeps sky radiance strictly < 0.95 linear so mipmap BloomEffect never bleeds white haze!
    const skyGeo = new THREE.SphereGeometry(105, 32, 20);
    const skyMat = new THREE.ShaderMaterial({
      side: THREE.BackSide,
      depthWrite: false,
      fog: false,
      uniforms: {
        uTopColor: { value: new THREE.Color('#5a98d4') },
        uMidColor: { value: new THREE.Color('#97c1e6') },
        uHorizonColor: { value: new THREE.Color('#d3e0ec') },
        uGroundColor: { value: new THREE.Color('#959088') },
        uSunDir: { value: sunDir.clone() },
      },
      vertexShader: `
        varying vec3 vWorldDir;
        void main() {
          vec4 wp = modelMatrix * vec4(position, 1.0);
          vWorldDir = normalize(position);
          gl_Position = projectionMatrix * viewMatrix * wp;
        }
      `,
      fragmentShader: `
        uniform vec3 uTopColor;
        uniform vec3 uMidColor;
        uniform vec3 uHorizonColor;
        uniform vec3 uGroundColor;
        uniform vec3 uSunDir;
        varying vec3 vWorldDir;
        void main() {
          vec3 d = normalize(vWorldDir);
          float h = d.y;
          vec3 col;
          if (h >= 0.0) {
            float t1 = smoothstep(0.0, 0.24, h);
            float t2 = smoothstep(0.18, 0.85, h);
            col = mix(uHorizonColor, uMidColor, t1);
            col = mix(col, uTopColor, t2);
            float sunAmt = max(dot(d, normalize(uSunDir)), 0.0);
            col += vec3(0.12, 0.10, 0.06) * pow(sunAmt, 24.0);
            col = min(col, vec3(0.92));
          } else {
            col = mix(uHorizonColor, uGroundColor, smoothstep(0.0, -0.15, h));
          }
          gl_FragColor = vec4(col, 1.0);
          #include <tonemapping_fragment>
          #include <colorspace_fragment>
        }
      `,
    });
    const skyDome = new THREE.Mesh(skyGeo, skyMat);
    this.scene.add(skyDome);

    // Calibrated studio/daylight PMREM reflections (avoids HDR Sky IBL blow-out)
    const pmrem = new THREE.PMREMGenerator(this.renderer);
    this.scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
    this.scene.environmentIntensity = 0.56;
    pmrem.dispose();

    const hemi = new THREE.HemisphereLight('#dbeafe', '#78716c', 0.54);
    this.scene.add(hemi);

    const recordFast =
      typeof window !== 'undefined' && new URLSearchParams(window.location.search).get('record') === '1';
    const sunLight = new THREE.DirectionalLight('#fff5e4', 2.15);
    sunLight.position.copy(sunDir).multiplyScalar(18);
    sunLight.castShadow = true;
    sunLight.shadow.mapSize.set(recordFast ? 1024 : 2048, recordFast ? 1024 : 2048);
    sunLight.shadow.camera.near = 2;
    sunLight.shadow.camera.far = 42;
    sunLight.shadow.camera.left = -9.5;
    sunLight.shadow.camera.right = 9.5;
    sunLight.shadow.camera.top = 8.5;
    sunLight.shadow.camera.bottom = -8.5;
    sunLight.shadow.bias = -0.0004;
    sunLight.shadow.normalBias = 0.02;
    this.scene.add(sunLight);

    const skyFill = new THREE.DirectionalLight('#93c5fd', 0.42);
    skyFill.position.set(-10, 7, -8);
    this.scene.add(skyFill);
  }

  private buildSiteAndSlab(): void {
    // Surrounding compacted gravel construction site grade
    const ground = new THREE.Mesh(new THREE.PlaneGeometry(84, 84), this.mats.gravelGround);
    ground.rotation.x = -Math.PI / 2;
    ground.position.y = 0;
    ground.receiveShadow = true;
    this.scene.add(ground);

    // Monolithic cured concrete workpad with 1:1 BIM floor layout texture on top face!
    const slabMats = [
      this.mats.concreteSide,
      this.mats.concreteSide,
      this.mats.concreteWorkpad,
      this.mats.concreteSide,
      this.mats.concreteSide,
      this.mats.concreteSide,
    ];
    const workpad = new THREE.Mesh(
      new THREE.BoxGeometry(WORKPAD_W, SLAB_THICKNESS, WORKPAD_D),
      slabMats,
    );
    workpad.position.set(WORKPAD_CENTER.x, WORKPAD_CENTER.y, WORKPAD_CENTER.z);
    workpad.receiveShadow = true;
    workpad.castShadow = true;
    this.scene.add(workpad);

    // Subtle brushed steel slab formwork edge curb
    const curb = new THREE.Mesh(
      new THREE.BoxGeometry(WORKPAD_W + 0.06, 0.035, WORKPAD_D + 0.06),
      this.mats.bunkFrame,
    );
    curb.position.set(WORKPAD_CENTER.x, 0.018, WORKPAD_CENTER.z);
    this.scene.add(curb);

    // 13 Physical Flush Galvanized 3"×3" Steel Sill-Plate Anchor Washers sitting on room chalk line!
    const washerGeo = new THREE.BoxGeometry(0.076, 0.006, 0.076);
    for (const anc of SLAB_ANCHORS) {
      const wMesh = new THREE.Mesh(washerGeo, this.mats.galvSteel);
      wMesh.position.set(anc.worldPos.x, SLAB_Y + 0.044, anc.worldPos.z);
      wMesh.receiveShadow = true;
      this.scene.add(wMesh);
    }

    // Retractable Steel Apron Datum Stop Pins along Flat Assembly Apron edges
    const pinGeo = new THREE.CylinderGeometry(0.022, 0.022, 0.12, 12);
    for (const [px, pz] of [
      [APRON_CX - 1.88, APRON_BOTTOM_Z + 0.04],
      [APRON_CX, APRON_BOTTOM_Z + 0.04],
      [APRON_CX + 1.88, APRON_BOTTOM_Z + 0.04],
      [APRON_CX - 1.88, APRON_BOTTOM_Z - WALL_H - 0.04],
      [APRON_CX + 1.88, APRON_BOTTOM_Z - WALL_H - 0.04],
    ]) {
      const pin = new THREE.Mesh(pinGeo, this.mats.atlasAmber);
      pin.position.set(px, SLAB_Y + 0.05, pz);
      pin.castShadow = true;
      this.apronPinGroup.add(pin);
    }
    this.scene.add(this.apronPinGroup);

    // JIS Timber Kitting Bunk steel frame along North-East edge
    const bunkGroup = new THREE.Group();
    const bunkBase = new THREE.Mesh(
      new THREE.BoxGeometry(BUNK_SIZE.x, BUNK_SIZE.y, BUNK_SIZE.z),
      this.mats.bunkFrame,
    );
    bunkBase.position.set(BUNK_CENTER.x, BUNK_CENTER.y, BUNK_CENTER.z);
    bunkBase.castShadow = true;
    bunkBase.receiveShadow = true;
    bunkGroup.add(bunkBase);
    // Steel stanchion posts along bunk sides
    const postGeo = new THREE.BoxGeometry(0.05, 0.42, 0.05);
    for (const dx of [-1.75, 0, 1.75]) {
      for (const dz of [-0.31, 0.31]) {
        const post = new THREE.Mesh(postGeo, this.mats.atlasAmber);
        post.position.set(BUNK_CENTER.x + dx, SLAB_Y + 0.21, BUNK_CENTER.z + dz);
        post.castShadow = true;
        bunkGroup.add(post);
      }
    }
    this.scene.add(bunkGroup);

    // Fall-Zone Exclusion Halo Ring during heavy Tilt-Up Lifts!
    this.fallZoneMat = new THREE.MeshBasicMaterial({
      color: '#f59e0b',
      transparent: true,
      opacity: 0.35,
      side: THREE.DoubleSide,
      depthWrite: false,
    });
    this.fallZoneRing = new THREE.Mesh(new THREE.RingGeometry(1.92, 2.18, 48), this.fallZoneMat);
    this.fallZoneRing.rotation.x = -Math.PI / 2;
    this.fallZoneRing.position.y = SLAB_Y + 0.012;
    this.fallZoneRing.visible = false;
    this.scene.add(this.fallZoneRing);
  }

  private buildRobots(): void {
    this.coarseVis = buildCoarseRobotVisual(this.mats);
    this.fineVis = buildFineRobotVisual(this.mats);
    this.scene.add(this.coarseVis.root, this.fineVis.root);
  }

  private buildTimberAndGhosts(): void {
    for (const m of TIMBER_MEMBERS) {
      const baseMat = m.role === 'LIB_STRAP'
        ? this.mats.libStrapSteel
        : m.role === 'KICKER_BRACE'
          ? this.mats.kickerAmberSteel
          : m.role === 'THRESHOLD_BAR'
            ? this.mats.thresholdBarSteel
            : m.pressureTreated
              ? this.mats.pressureTreated
              : this.mats.douglasFir;

      const root = new THREE.Group();
      const geo = new THREE.BoxGeometry(m.size.x, m.size.y, m.size.z);
      const bodyMesh = new THREE.Mesh(geo, baseMat);
      bodyMesh.castShadow = true;
      bodyMesh.receiveShadow = true;
      bodyMesh.userData = { wallId: m.wallId, memberId: m.id };
      root.add(bodyMesh);

      // Subtle architectural crisp edges on lumber & headers for razor-sharp readability
      const edgeGeo = new THREE.EdgesGeometry(geo);
      const edges = new THREE.LineSegments(
        edgeGeo,
        new THREE.LineBasicMaterial({
          color: m.isSteel ? '#334155' : '#6c4928',
          transparent: true,
          opacity: m.isSteel ? 0.38 : 0.22,
        }),
      );
      root.add(edges);

      // AprilTag 36h11 sticker on heavy plates, headers & king studs!
      if (m.role === 'BOTTOM_PLATE' || m.role === 'HEADER' || m.role === 'TOP_PLATE_LOWER') {
        const tagTex = createAprilTagTexture(m.aprilTagId);
        const tagMesh = new THREE.Mesh(
          new THREE.PlaneGeometry(0.068, 0.068),
          new THREE.MeshBasicMaterial({ map: tagTex }),
        );
        tagMesh.position.set(0, 0, m.size.z * 0.5 + 0.0015);
        root.add(tagMesh);
      }

      root.position.set(m.bunkPose.pos.x, m.bunkPose.pos.y, m.bunkPose.pos.z);
      root.quaternion.set(m.bunkPose.quat.x, m.bunkPose.quat.y, m.bunkPose.quat.z, m.bunkPose.quat.w);
      this.scene.add(root);
      this.memberVisuals.set(m.id, { root, bodyMesh, baseMat, wallId: m.wallId });

      // Ghost standing architectural wireframe (skip temporary kickers & threshold bar)
      if (m.role !== 'KICKER_BRACE' && m.role !== 'THRESHOLD_BAR' && m.role !== 'LIB_STRAP') {
        const wall = WALL_MAP[m.wallId];
        const standing = memberPoseForWall(wall, m, 'STANDING');
        const gMesh = new THREE.Mesh(geo, this.mats.ghostWire);
        gMesh.position.set(standing.pos.x, standing.pos.y, standing.pos.z);
        gMesh.quaternion.set(standing.quat.x, standing.quat.y, standing.quat.z, standing.quat.w);
        this.ghostGroup.add(gMesh);
      }
    }
    this.scene.add(this.ghostGroup);
  }

  private buildFasteners(): void {
    const sdwsGeo = new THREE.CylinderGeometry(0.009, 0.005, 0.048, 8);
    const anchorGeo = new THREE.CylinderGeometry(0.015, 0.015, 0.026, 6); // 1/2" Hex Washer Head Titen HD!
    for (const f of FRAMING_FASTENERS) {
      const isAnchor = f.kind === 'SLAB_ANCHOR';
      const mesh = new THREE.Mesh(
        isAnchor ? anchorGeo : sdwsGeo,
        isAnchor ? this.mats.anchorHexSteel : this.mats.sdwsScrewGold,
      );
      mesh.visible = false;
      mesh.castShadow = true;
      this.scene.add(mesh);
      this.fastenerMeshes.set(f.id, mesh);
    }
  }

  private buildDisturbanceOverlays(): void {
    this.violationMarker = new THREE.Mesh(
      new THREE.SphereGeometry(0.075, 16, 14),
      new THREE.MeshBasicMaterial({ color: '#ef4444', transparent: true, opacity: 0.78 }),
    );
    this.violationMarker.visible = false;
    this.scene.add(this.violationMarker);

    this.disturbanceGroup = new THREE.Group();
    this.disturbanceGroup.visible = false;
    this.disturbanceArrowMat = new THREE.MeshStandardMaterial({
      color: '#f59e0b',
      emissive: '#f59e0b',
      emissiveIntensity: 2.0,
      roughness: 0.25,
      transparent: true,
      opacity: 0.94,
      depthWrite: false,
    });
    this.disturbanceArrow = new THREE.Group();
    const shaft = new THREE.Mesh(new THREE.CylinderGeometry(0.026, 0.026, 0.56, 14), this.disturbanceArrowMat);
    shaft.position.y = -0.36;
    const head = new THREE.Mesh(new THREE.ConeGeometry(0.075, 0.17, 16), this.disturbanceArrowMat);
    head.position.y = -0.085;
    this.disturbanceArrow.add(shaft, head);

    this.disturbanceRingA = new THREE.Mesh(
      new THREE.TorusGeometry(0.16, 0.012, 10, 32),
      new THREE.MeshBasicMaterial({ color: '#fbbf24', transparent: true, opacity: 0.85, depthWrite: false }),
    );
    this.disturbanceRingA.rotation.x = Math.PI / 2;
    this.disturbanceRingB = new THREE.Mesh(
      new THREE.TorusGeometry(0.26, 0.008, 10, 32),
      new THREE.MeshBasicMaterial({ color: '#f97316', transparent: true, opacity: 0.58, depthWrite: false }),
    );
    this.disturbanceRingB.rotation.x = Math.PI / 2;
    this.disturbanceGroup.add(this.disturbanceArrow, this.disturbanceRingA, this.disturbanceRingB);
    this.scene.add(this.disturbanceGroup);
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
      n8ao.configuration.aoRadius = 0.52;
      n8ao.configuration.distanceFalloff = 1.25;
      n8ao.configuration.intensity = 1.55;
      n8ao.configuration.halfRes = true;
      n8ao.configuration.gammaCorrection = false;
      n8ao.setQualityMode('Performance');
      composer.addPass(n8ao);

      const bloom = new BloomEffect({
        mipmapBlur: true,
        luminanceThreshold: 1.25,
        luminanceSmoothing: 0.25,
        intensity: 0.2,
      });
      const smaa = new SMAAEffect({ preset: SMAAPreset.MEDIUM });
      const tone = new ToneMappingEffect({ mode: ToneMappingMode.ACES_FILMIC });
      composer.addPass(new EffectPass(this.camera, bloom, smaa, tone));

      this.composer = composer;
      this.usePostFx = !isSoftware;
    } catch {
      this.composer = null;
      this.usePostFx = false;
    }
  }

  public isPostFxEnabled(): boolean {
    return this.usePostFx && this.composer !== null;
  }

  public setOption(
    opt: 'showGhosts' | 'showVisionCones' | 'showCapsules' | 'followAction' | 'postFx',
    val: boolean,
  ): void {
    if (opt === 'showGhosts') {
      this.showGhosts = val;
      this.ghostGroup.visible = val;
    } else if (opt === 'showVisionCones') {
      this.showVisionCones = val;
    } else if (opt === 'showCapsules') {
      this.showCapsules = val;
    } else if (opt === 'followAction') {
      this.followAction = val;
    } else if (opt === 'postFx') {
      this.usePostFx = val && this.composer !== null;
    }
  }

  public setShoveMode(enabled: boolean): void {
    this.shoveMode = enabled;
    this.renderer.domElement.style.cursor = enabled ? 'crosshair' : 'grab';
  }

  public setShoveClickHandler(fn: (dirWorld: Vec3, hitPoint: Vec3) => void): void {
    this.shoveHandler = fn;
  }

  public flyTo(pos: Vec3, target: Vec3, smooth = true): void {
    void this.controls.setLookAt(pos.x, pos.y, pos.z, target.x, target.y, target.z, smooth);
  }

  private handlePointerDown(ev: PointerEvent): void {
    if (ev.button !== 0) return;
    this.pointerDownPos = { x: ev.clientX, y: ev.clientY };
  }

  private handlePointerUp(ev: PointerEvent): void {
    if (!this.pointerDownPos || ev.button !== 0) return;
    const dist = Math.hypot(ev.clientX - this.pointerDownPos.x, ev.clientY - this.pointerDownPos.y);
    this.pointerDownPos = null;
    if (dist > 6 || !this.shoveHandler) return;
    if (!this.shoveMode && !ev.shiftKey) return;

    const rect = this.renderer.domElement.getBoundingClientRect();
    const ndc = new THREE.Vector2(
      ((ev.clientX - rect.left) / rect.width) * 2 - 1,
      -((ev.clientY - rect.top) / rect.height) * 2 + 1,
    );
    this.raycaster.setFromCamera(ndc, this.camera);
    const meshes = Array.from(this.memberVisuals.values())
      .filter((v) => v.root.visible)
      .map((v) => v.bodyMesh);
    const hits = this.raycaster.intersectObjects(meshes, false);
    if (hits.length === 0) return;

    const hit = hits[0];
    const dir = this.raycaster.ray.direction.clone();
    dir.y = 0;
    if (dir.lengthSq() < 1e-4) dir.set(-1, 0, 0);
    dir.normalize();
    this.shoveHandler(
      { x: dir.x, y: 0, z: dir.z },
      { x: hit.point.x, y: hit.point.y, z: hit.point.z },
    );
  }

  public sync(snap: FramingSnapshot, dtSec: number): void {
    this.animTime += dtSec;

    // 1. Sync ATLAS-FRAME (Coarse) & DEX-FRAME (Fine)
    syncCoarseRobotVisual(this.coarseVis, snap.coarse, this.mats, this.showCapsules, this.animTime);
    syncFineRobotVisual(
      this.fineVis,
      snap.fine,
      this.mats,
      this.showVisionCones,
      this.showCapsules,
      this.animTime,
    );

    // 2. Sync Apron Datum Pins & Fall-Zone Ring
    this.apronPinGroup.position.y = snap.apronPinsRaised ? 0 : -0.11;
    this.fallZoneRing.visible = snap.fallZoneActive;
    if (snap.fallZoneActive) {
      this.fallZoneRing.position.set(snap.fallZoneCenter.x, SLAB_Y + 0.012, snap.fallZoneCenter.z);
      const pulse = 1 + 0.04 * Math.sin(this.animTime * 6.5);
      this.fallZoneRing.scale.set(pulse, pulse, 1);
      this.fallZoneMat.opacity = 0.25 + 0.16 * (0.5 + 0.5 * Math.sin(this.animTime * 6.5));
    }

    // 3. Sync Timber & Steel Framing Members
    const activeIds = new Set<string>();
    for (const ms of snap.members) {
      activeIds.add(ms.id);
      const vis = this.memberVisuals.get(ms.id);
      if (!vis) continue;
      if (ms.status === 'REMOVED' || (ms.role === 'KICKER_BRACE' && ms.status === 'STAGED')) {
        vis.root.visible = false;
        continue;
      }
      vis.root.visible = true;
      vis.root.position.set(ms.pos.x, ms.pos.y, ms.pos.z);
      vis.root.quaternion.set(ms.quat.x, ms.quat.y, ms.quat.z, ms.quat.w);
      vis.bodyMesh.material = ms.faultHighlighted ? this.mats.faultTimberHighlight : vis.baseMat;
    }
    // Hide excluded members (e.g. LIB_STRAP in UNBRACED_RACKING ablation!)
    for (const [id, vis] of this.memberVisuals.entries()) {
      if (!activeIds.has(id)) {
        vis.root.visible = false;
      }
    }

    // Hide architectural ghost wireframe once room is complete for clean beauty shot
    this.ghostGroup.visible = this.showGhosts && !snap.metrics.missionComplete;

    // 4. Sync Fasteners
    for (const fs of snap.fasteners) {
      const m = this.fastenerMeshes.get(fs.id);
      if (!m) continue;
      if (fs.state === 'PENDING' || fs.state === 'REMOVED' || fs.state === 'POPPED_OUT') {
        m.visible = false;
        continue;
      }
      m.visible = true;
      m.position.set(fs.pos.x, fs.pos.y, fs.pos.z);
      m.quaternion.set(fs.quat.x, fs.quat.y, fs.quat.z, fs.quat.w);
    }

    // 5. Sync Real Dynamic Dropped Steel Screws on the Concrete Workpad!
    const liveDropIds = new Set<string>();
    for (const df of snap.droppedFasteners) {
      liveDropIds.add(df.id);
      let g = this.droppedMeshes.get(df.id);
      if (!g) {
        g = new THREE.Group();
        const shaft = new THREE.Mesh(
          new THREE.CylinderGeometry(df.radiusM * 1.4, df.radiusM, df.lengthM * 1.4, 8),
          this.mats.screwDroppedGlow,
        );
        const halo = new THREE.Mesh(
          new THREE.TorusGeometry(0.055, 0.008, 8, 20),
          new THREE.MeshBasicMaterial({ color: '#ef4444', transparent: true, opacity: 0.72 }),
        );
        halo.rotation.x = Math.PI / 2;
        g.add(shaft, halo);
        this.droppedGroup.add(g);
        this.droppedMeshes.set(df.id, g);
      }
      g.position.set(df.pos.x, df.pos.y, df.pos.z);
      g.quaternion.set(df.quat.x, df.quat.y, df.quat.z, df.quat.w);
    }
    for (const [id, g] of this.droppedMeshes.entries()) {
      if (!liveDropIds.has(id)) {
        this.droppedGroup.remove(g);
        this.droppedMeshes.delete(id);
      }
    }

    // 6. Violation Marker & Active 3D Force-Vector Disturbance Overlay
    if (snap.collision.violations.length > 0) {
      const p = snap.collision.violations[0].point;
      this.violationMarker.visible = true;
      this.violationMarker.position.set(p.x, p.y, p.z);
    } else {
      this.violationMarker.visible = false;
    }

    if (snap.activeDisturbance) {
      const d = snap.activeDisturbance;
      this.disturbanceGroup.visible = true;
      this.disturbanceGroup.position.set(d.point.x, d.point.y, d.point.z);
      const dir = new THREE.Vector3(d.dir.x, d.dir.y, d.dir.z).normalize();
      this.disturbanceArrow.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir);
      const scaleForce = Math.max(0.45, Math.min(1.4, d.magnitudeN / 500));
      this.disturbanceArrow.scale.setScalar(scaleForce);

      const pulse = (this.animTime * 3.0) % 1;
      this.disturbanceRingA.scale.setScalar(0.75 + pulse * 0.9);
      this.disturbanceRingB.scale.setScalar(0.85 + ((pulse + 0.5) % 1) * 1.1);
      const col = d.kind === 'ANCHOR_SLIP' || d.kind === 'SCREW_POP' ? '#ef4444' : '#f59e0b';
      this.disturbanceArrowMat.color.set(col);
      this.disturbanceArrowMat.emissive.set(col);
    } else {
      this.disturbanceGroup.visible = false;
    }

    // Optional Follow-Action camera target tracking
    if (this.followAction) {
      const focus = snap.coarse.holdingWallId || snap.coarse.chain.appliedForceN > 10
        ? snap.coarse.chain.tcpPose.pos
        : snap.fine.basePos;
      void this.controls.setTarget(focus.x, Math.max(0.7, focus.y * 0.6 + 0.55), focus.z, true);
    }

    this.controls.update(dtSec);
  }

  public render(): void {
    if (this.usePostFx && this.composer) {
      this.composer.render();
    } else {
      this.renderer.render(this.scene, this.camera);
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

  public dispose(): void {
    this.resizeObs.disconnect();
    this.renderer.domElement.removeEventListener('pointerdown', this.onPointerDownBound);
    this.renderer.domElement.removeEventListener('pointerup', this.onPointerUpBound);
    this.controls.dispose();
    this.composer?.dispose();
    this.renderer.dispose();
  }
}
