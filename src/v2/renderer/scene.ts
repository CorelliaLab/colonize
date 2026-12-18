import CameraControls from 'camera-controls';
import { createNoise2D } from 'simplex-noise';
import * as THREE from 'three';
import { RoomEnvironment } from 'three/examples/jsm/environments/RoomEnvironment.js';
import type { EnvironmentTheme, SimSnapshot } from '../types.ts';
import {
  BrickMaterialLibrary,
  type CdprRig,
  createCdprRig,
  createLsmsCraneRig,
  createShuttleRoverRig,
  createSiteInfrastructure,
  type LsmsCraneRig,
  type ShuttleRoverRig,
  type SiteInfrastructureRig,
} from './meshes.ts';
import { createLunarGroundTexture, createTabletopGridTexture } from './textures.ts';
import { XSwarmOverlay } from './xswarmOverlay.ts';

CameraControls.install({ THREE });

export type CameraPresetId = 'OVERVIEW' | 'VAULT_TUNNEL' | 'TRANSFER_PAD' | 'LIFTER' | 'TOP_DOWN';

export interface PickResult {
  pickKind: 'ROVER' | 'LIFTER' | 'BRICK';
  agentId?: string;
  slotId?: string;
}

/**
 * Dual-Environment Three.js PBR Renderer (Monograph 06):
 *   - LUNAR_SOUTH_POLE: grazing polar sunlight, crisp lunar shadows, simplex-noise crater rim, starfield & Earthrise
 *   - TABLETOP_LAB: bright robotics studio with RoomEnvironment PMREM and optical cutting-mat floor
 *   - camera-controls damped orbit + smooth Follow Selected chase cam + raycast object picking
 */
export class ColonizeSceneManager {
  public readonly renderer: THREE.WebGLRenderer;
  public readonly scene: THREE.Scene;
  public readonly camera: THREE.PerspectiveCamera;
  public readonly controls: CameraControls;

  private brickMats = new BrickMaterialLibrary();
  private brickMeshes = new Map<number, THREE.Group>();
  private roverRigs = new Map<string, ShuttleRoverRig>();
  private craneRig: LsmsCraneRig;
  private cdprRig: CdprRig;
  private siteRig: SiteInfrastructureRig;
  private overlay = new XSwarmOverlay();

  // Environment theme assets
  private lunarTerrain: THREE.Mesh;
  private tabletopFloor: THREE.Mesh;
  private starField: THREE.Points;
  private earthDisc: THREE.Mesh;
  private keyLight: THREE.DirectionalLight;
  private fillLight: THREE.DirectionalLight;
  private hemiLight: THREE.HemisphereLight;
  private pmremEnvTex: THREE.Texture;

  private raycaster = new THREE.Raycaster();
  private pointer = new THREE.Vector2();
  private followTargetId: string | null = null;
  private showGhosts = true;
  private showOverlays = true;
  private showLabels = true;
  private envTheme: EnvironmentTheme = 'LUNAR_SOUTH_POLE';

  constructor(private container: HTMLElement) {
    this.scene = new THREE.Scene();

    this.camera = new THREE.PerspectiveCamera(
      44,
      Math.max(1, container.clientWidth) / Math.max(1, container.clientHeight),
      0.08,
      220,
    );

    this.renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: 'high-performance' });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.setSize(container.clientWidth, container.clientHeight);
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
    this.renderer.toneMappingExposure = 1.08;
    container.appendChild(this.renderer.domElement);

    // Subtle studio PMREM reflections
    const pmrem = new THREE.PMREMGenerator(this.renderer);
    this.pmremEnvTex = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
    pmrem.dispose();

    // Smooth camera-controls (Monograph 07 primary camera pick)
    this.controls = new CameraControls(this.camera, this.renderer.domElement);
    this.controls.dampingFactor = 0.08;
    this.controls.maxPolarAngle = Math.PI * 0.485;
    this.controls.minDistance = 1.6;
    this.controls.maxDistance = 24.0;

    // Lighting rig
    this.hemiLight = new THREE.HemisphereLight(0x94a3b8, 0x1e293b, 0.35);
    this.scene.add(this.hemiLight);

    this.keyLight = new THREE.DirectionalLight(0xfff7ed, 2.8);
    this.keyLight.position.set(11.5, 9.5, 7.0);
    this.keyLight.castShadow = true;
    this.keyLight.shadow.mapSize.set(2048, 2048);
    this.keyLight.shadow.camera.near = 2;
    this.keyLight.shadow.camera.far = 36;
    const d = 7.5;
    this.keyLight.shadow.camera.left = -d;
    this.keyLight.shadow.camera.right = d;
    this.keyLight.shadow.camera.top = d;
    this.keyLight.shadow.camera.bottom = -d;
    this.keyLight.shadow.bias = -0.0004;
    this.scene.add(this.keyLight);

    this.fillLight = new THREE.DirectionalLight(0x7dd3fc, 0.45);
    this.fillLight.position.set(-9, 6, -7);
    this.scene.add(this.fillLight);

    // 1. Lunar South Pole simplex-noise crater terrain (flat graded construction pad within r < 5.0 m)
    const terrainGeo = new THREE.PlaneGeometry(54, 54, 96, 96);
    terrainGeo.rotateX(-Math.PI / 2);
    const noise2d = createNoise2D(() => 0.42);
    const posAttr = terrainGeo.attributes.position as THREE.BufferAttribute;
    for (let i = 0; i < posAttr.count; i++) {
      const x = posAttr.getX(i);
      const z = posAttr.getZ(i);
      const r = Math.hypot(x, z);
      let y = 0;
      if (r > 5.2) {
        const blend = Math.min(1, (r - 5.2) / 5.0);
        const rim = Math.max(0, Math.sin(Math.min(Math.PI, (r - 5.2) * 0.24))) * 1.45;
        const undulation = (noise2d(x * 0.14, z * 0.14) * 0.65 + noise2d(x * 0.42, z * 0.42) * 0.18);
        y = (rim + undulation) * blend;
      }
      posAttr.setY(i, y);
    }
    terrainGeo.computeVertexNormals();
    this.lunarTerrain = new THREE.Mesh(
      terrainGeo,
      new THREE.MeshStandardMaterial({
        map: createLunarGroundTexture(),
        roughness: 0.94,
        metalness: 0.04,
      }),
    );
    this.lunarTerrain.receiveShadow = true;
    this.scene.add(this.lunarTerrain);

    // 2. Tabletop Robotics Lab cutting-mat bench
    const tableGeo = new THREE.PlaneGeometry(24, 24);
    tableGeo.rotateX(-Math.PI / 2);
    this.tabletopFloor = new THREE.Mesh(
      tableGeo,
      new THREE.MeshStandardMaterial({
        map: createTabletopGridTexture(),
        roughness: 0.62,
        metalness: 0.12,
      }),
    );
    this.tabletopFloor.position.y = -0.002;
    this.tabletopFloor.receiveShadow = true;
    this.scene.add(this.tabletopFloor);

    // 3. Crisp starfield + distant Earthrise disc for Lunar South Pole
    const starVerts: number[] = [];
    let s = 9001;
    const rand = () => {
      s = (s * 1664525 + 1013904223) >>> 0;
      return s / 4294967296;
    };
    for (let i = 0; i < 1200; i++) {
      const theta = rand() * Math.PI * 2;
      const phi = rand() * Math.PI * 0.44 + 0.08;
      const rad = 82;
      starVerts.push(rad * Math.cos(phi) * Math.cos(theta), rad * Math.sin(phi), rad * Math.cos(phi) * Math.sin(theta));
    }
    const starGeo = new THREE.BufferGeometry();
    starGeo.setAttribute('position', new THREE.Float32BufferAttribute(starVerts, 3));
    this.starField = new THREE.Points(
      starGeo,
      new THREE.PointsMaterial({ color: 0xe2e8f0, size: 0.42, sizeAttenuation: true }),
    );
    this.scene.add(this.starField);

    this.earthDisc = new THREE.Mesh(
      new THREE.SphereGeometry(3.4, 24, 24),
      new THREE.MeshStandardMaterial({
        color: 0x38bdf8,
        emissive: 0x0c4a6e,
        emissiveIntensity: 0.9,
        roughness: 0.65,
      }),
    );
    this.earthDisc.position.set(-28, 22, -52);
    this.scene.add(this.earthDisc);

    // 4. Site infrastructure, LSMS Crane, Hanging 8-Cable CDPR, and xSwarm Overlays
    this.siteRig = createSiteInfrastructure(this.brickMats);
    this.scene.add(this.siteRig.group);

    this.craneRig = createLsmsCraneRig(this.brickMats);
    this.scene.add(this.craneRig.group);

    this.cdprRig = createCdprRig(this.brickMats);
    this.scene.add(this.cdprRig.group);

    this.scene.add(this.overlay.group);

    this.setEnvironmentTheme('LUNAR_SOUTH_POLE');
    this.setCameraPreset('OVERVIEW', false);

    window.addEventListener('resize', this.handleResize);
  }

  public setEnvironmentTheme(theme: EnvironmentTheme): void {
    this.envTheme = theme;
    const isLunar = theme === 'LUNAR_SOUTH_POLE';

    this.lunarTerrain.visible = isLunar;
    this.tabletopFloor.visible = !isLunar;
    this.starField.visible = isLunar;
    this.earthDisc.visible = isLunar;

    if (isLunar) {
      this.scene.background = new THREE.Color(0x050811);
      this.scene.fog = new THREE.FogExp2(0x070b14, 0.015);
      this.scene.environment = null;
      this.keyLight.intensity = 3.1;
      this.keyLight.position.set(12.5, 7.2, 8.5); // Grazing lunar south pole sun!
      this.fillLight.intensity = 0.55;
      this.hemiLight.intensity = 0.32;
      this.renderer.toneMappingExposure = 1.08;
    } else {
      this.scene.background = new THREE.Color(0xdce5f0);
      this.scene.fog = new THREE.Fog(0xdce5f0, 16, 44);
      this.scene.environment = this.pmremEnvTex;
      this.keyLight.intensity = 2.0;
      this.keyLight.position.set(7.5, 13.0, 9.5);
      this.fillLight.intensity = 0.85;
      this.hemiLight.intensity = 0.72;
      this.renderer.toneMappingExposure = 1.02;
    }
  }

  public getEnvironmentTheme(): EnvironmentTheme {
    return this.envTheme;
  }

  public setOverlayFlags(opts: { showGhosts?: boolean; showOverlays?: boolean; showLabels?: boolean }): void {
    if (opts.showGhosts !== undefined) this.showGhosts = opts.showGhosts;
    if (opts.showOverlays !== undefined) this.showOverlays = opts.showOverlays;
    if (opts.showLabels !== undefined) this.showLabels = opts.showLabels;
  }

  public setFollowTarget(agentId: string | null): void {
    this.followTargetId = agentId;
  }

  public setCameraPreset(preset: CameraPresetId, animate = true): void {
    this.followTargetId = null;
    switch (preset) {
      case 'OVERVIEW':
        void this.controls.setLookAt(6.9, 5.2, 8.2, -0.25, 1.15, 0.70, animate);
        break;
      case 'VAULT_TUNNEL':
        void this.controls.setLookAt(0.25, 1.35, 3.85, 0, 0.55, -0.35, animate);
        break;
      case 'TRANSFER_PAD':
        void this.controls.setLookAt(2.85, 2.35, 5.25, 0.45, 0.25, 2.35, animate);
        break;
      case 'LIFTER':
        void this.controls.setLookAt(-5.4, 4.2, 4.6, -0.6, 1.45, 0.4, animate);
        break;
      case 'TOP_DOWN':
        void this.controls.setLookAt(0.0, 10.5, 1.85, 0.0, 0.2, 0.85, animate);
        break;
    }
  }

  public initForSnapshot(snap: SimSnapshot): void {
    // Clear existing brick meshes & rovers cleanly
    for (const m of this.brickMeshes.values()) {
      this.scene.remove(m);
    }
    this.brickMeshes.clear();

    for (const rig of this.roverRigs.values()) {
      this.scene.remove(rig.group);
    }
    this.roverRigs.clear();

    for (const r of snap.rovers) {
      const rig = createShuttleRoverRig(r.id, this.brickMats);
      this.scene.add(rig.group);
      this.roverRigs.set(r.id, rig);
    }

    this.overlay.initBlueprintGhosts(snap.slots);
  }

  public sync(snap: SimSnapshot, selectedAgentId: string | null, dt: number): void {
    // 1. Sync dynamic Rapier3D bricks
    const activeIds = new Set<number>();
    for (const b of snap.bricks) {
      activeIds.add(b.instanceId);
      let mesh = this.brickMeshes.get(b.instanceId);
      if (!mesh) {
        mesh = this.brickMats.createBrickMesh(b.size, b.role, b.slotId);
        this.scene.add(mesh);
        this.brickMeshes.set(b.instanceId, mesh);
      }
      mesh.position.set(b.pos.x, b.pos.y, b.pos.z);
      mesh.quaternion.set(b.quat.x, b.quat.y, b.quat.z, b.quat.w);
    }
    for (const [id, mesh] of this.brickMeshes.entries()) {
      if (!activeIds.has(id)) {
        this.scene.remove(mesh);
        this.brickMeshes.delete(id);
      }
    }

    // 2. Sync flat-rolling Colonize-S1 shuttle rovers
    if (this.roverRigs.size !== snap.rovers.length) {
      this.initForSnapshot(snap);
    }
    for (const r of snap.rovers) {
      const rig = this.roverRigs.get(r.id);
      if (rig) {
        rig.update(r, this.showLabels);
      }
    }

    // 3. Sync Stigmergic Transfer Pad
    this.siteRig.updatePad(snap.padSlots);

    // 4. Sync Overhead Lifter (LSMS Crane OR Hanging 8-Cable CDPR)
    const L = snap.lifter;
    this.craneRig.update(
      L.crane,
      L.carryingBrick,
      L.carriedRole,
      L.carriedSize,
      L.ledColorHex,
      L.mode === 'LSMS_CRANE',
      this.showLabels,
    );
    this.cdprRig.update(
      L.cdpr,
      L.carryingBrick,
      L.carriedRole,
      L.carriedSize,
      L.ledColorHex,
      L.mode === 'HANGING_CDPR',
      this.showLabels,
    );

    // 5. Sync xSwarm 3D overlays
    const selectedRover = snap.rovers.find((r) => r.id === selectedAgentId) ?? null;
    this.overlay.update(snap.slots, snap.slotStates, selectedRover, L, this.showGhosts, this.showOverlays);

    // 6. Optional smooth Follow Selected chase cam
    if (this.followTargetId) {
      const fr = snap.rovers.find((r) => r.id === this.followTargetId);
      if (fr) {
        void this.controls.setTarget(fr.pos.x, 0.25, fr.pos.z, true);
      } else if (this.followTargetId === L.id) {
        const p = L.mode === 'LSMS_CRANE' ? L.crane.payloadPos : L.cdpr.carriagePos;
        void this.controls.setTarget(p.x, Math.max(0.4, p.y), p.z, true);
      }
    }

    this.controls.update(Math.min(0.05, dt));
    this.renderer.render(this.scene, this.camera);
  }

  /** Raycasts canvas click coordinates against rovers, overhead lifter, and dynamic vault bricks. */
  public pickAtClientPoint(clientX: number, clientY: number): PickResult | null {
    const rect = this.renderer.domElement.getBoundingClientRect();
    this.pointer.x = ((clientX - rect.left) / rect.width) * 2 - 1;
    this.pointer.y = -((clientY - rect.top) / rect.height) * 2 + 1;
    this.raycaster.setFromCamera(this.pointer, this.camera);

    const targets: THREE.Object3D[] = [
      ...Array.from(this.roverRigs.values()).map((r) => r.group),
      ...Array.from(this.brickMeshes.values()),
      this.craneRig.group,
      this.cdprRig.group,
    ];

    const hits = this.raycaster.intersectObjects(targets, true);
    for (const h of hits) {
      let obj: THREE.Object3D | null = h.object;
      while (obj) {
        if (obj.userData && obj.userData.pickKind) {
          return {
            pickKind: obj.userData.pickKind,
            agentId: obj.userData.agentId,
            slotId: obj.userData.slotId,
          };
        }
        obj = obj.parent;
      }
    }
    return null;
  }

  private handleResize = (): void => {
    const w = Math.max(1, this.container.clientWidth);
    const h = Math.max(1, this.container.clientHeight);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(w, h);
  };

  public dispose(): void {
    window.removeEventListener('resize', this.handleResize);
    this.controls.dispose();
    this.renderer.dispose();
    this.pmremEnvTex.dispose();
  }
}
