import CameraControls from 'camera-controls';
import { BloomEffect, EffectComposer, EffectPass, RenderPass, ToneMappingEffect, ToneMappingMode } from 'postprocessing';
import * as THREE from 'three';
import { RoomEnvironment } from 'three/examples/jsm/environments/RoomEnvironment.js';
import { CAMERA_PRESET_MAP, SUBSTATION_CAMERA_PRESETS } from '../substationSpec.ts';
import type { CameraFocusId, SubstationSnapshot } from '../types.ts';
import { SubstationMaterials } from './materials.ts';
import { SubstationRobotsVisual } from './robotVisuals.ts';
import { SubstationWorldVisual } from './substationVisuals.ts';

CameraControls.install({ THREE });

/**
 * Calibrated LDR Architectural Daylight Renderer + Dynamic Station Focus Director.
 * Inherits the exact hardware-GPU lighting baseline proven in Series III Vol. 05 (commit 04b5b72):
 * - Radiance-capped LDR sky dome (< 0.92 linear) so mipmap Bloom never bleeds white haze.
 * - RoomEnvironment IBL (0.56) + crisp 38° architectural daylight sun shadow map.
 * - Linear far-horizon fog starting beyond the entire 28 m yard (36..108 m -> 0% haze across equipment!).
 * - Automatic Station Focus Director smoothly gliding West Gen <-> Center Pad <-> East Facility,
 *   yielding immediately whenever the user orbits manually!
 */
export class SubstationSceneRenderer {
  private container: HTMLElement;
  private scene: THREE.Scene;
  private camera: THREE.PerspectiveCamera;
  private renderer: THREE.WebGLRenderer;
  private composer!: EffectComposer;
  private controls: CameraControls;
  private mats: SubstationMaterials;
  private worldVisual: SubstationWorldVisual;
  private robotsVisual: SubstationRobotsVisual;
  private resizeObs: ResizeObserver;

  private autoFollow = true;
  private currentFocusId: CameraFocusId | null = null;
  private flirEnabled = false;
  private animTime = 0;

  constructor(container: HTMLElement) {
    this.container = container;
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color('#c8d9e9');
    this.scene.fog = new THREE.Fog('#d3e0ec', 36, 108);

    const w = Math.max(320, container.clientWidth);
    const h = Math.max(240, container.clientHeight);
    this.camera = new THREE.PerspectiveCamera(42, w / h, 0.1, 180);

    const hero = SUBSTATION_CAMERA_PRESETS[0];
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
    this.renderer.toneMappingExposure = 0.96;
    container.appendChild(this.renderer.domElement);

    this.mats = new SubstationMaterials();
    this.buildSkyAndLighting();

    this.worldVisual = new SubstationWorldVisual(this.mats);
    this.robotsVisual = new SubstationRobotsVisual(this.mats);
    this.scene.add(this.worldVisual.root, this.robotsVisual.root);

    this.controls = new CameraControls(this.camera, this.renderer.domElement);
    this.controls.dampingFactor = 0.07;
    this.controls.smoothTime = 0.55;
    this.controls.minDistance = 2.2;
    this.controls.maxDistance = 42;
    this.controls.maxPolarAngle = Math.PI * 0.482;
    void this.controls.setLookAt(hero.pos.x, hero.pos.y, hero.pos.z, hero.target.x, hero.target.y, hero.target.z, false);

    // Yield auto-follow cleanly whenever the user manually drags or scrolls!
    this.controls.addEventListener('controlstart', () => {
      this.autoFollow = false;
    });

    this.initPostFx(w, h);
    this.resizeObs = new ResizeObserver(() => this.handleResize());
    this.resizeObs.observe(container);
  }

  private buildSkyAndLighting(): void {
    const sunDir = new THREE.Vector3();
    sunDir.setFromSphericalCoords(1, THREE.MathUtils.degToRad(90 - 38), THREE.MathUtils.degToRad(144)).normalize();

    const skyGeo = new THREE.SphereGeometry(145, 32, 20);
    const skyMat = new THREE.ShaderMaterial({
      side: THREE.BackSide,
      depthWrite: false,
      fog: false,
      uniforms: {
        uTopColor: { value: new THREE.Color('#5492cf') },
        uMidColor: { value: new THREE.Color('#95bfe4') },
        uHorizonColor: { value: new THREE.Color('#d3e0ec') },
        uGroundColor: { value: new THREE.Color('#8e8b84') },
        uSunDir: { value: sunDir.clone() },
      },
      vertexShader: `
        varying vec3 vWorldDir;
        void main() {
          vWorldDir = normalize(position);
          gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.0);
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
            col = mix(uHorizonColor, uMidColor, smoothstep(0.0, 0.24, h));
            col = mix(col, uTopColor, smoothstep(0.18, 0.85, h));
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
    this.scene.add(new THREE.Mesh(skyGeo, skyMat));

    const pmrem = new THREE.PMREMGenerator(this.renderer);
    this.scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
    this.scene.environmentIntensity = 0.56;
    pmrem.dispose();

    const hemi = new THREE.HemisphereLight('#dbeafe', '#78716c', 0.56);
    this.scene.add(hemi);

    const sun = new THREE.DirectionalLight('#fff5e4', 2.15);
    sun.position.copy(sunDir).multiplyScalar(28);
    sun.castShadow = true;
    sun.shadow.mapSize.set(2048, 2048);
    sun.shadow.camera.left = -18;
    sun.shadow.camera.right = 18;
    sun.shadow.camera.top = 14;
    sun.shadow.camera.bottom = -14;
    sun.shadow.camera.near = 4;
    sun.shadow.camera.far = 65;
    sun.shadow.bias = -0.0005;
    this.scene.add(sun);
  }

  private initPostFx(w: number, h: number): void {
    this.composer = new EffectComposer(this.renderer, { frameBufferType: THREE.HalfFloatType });
    this.composer.setSize(w, h);
    this.composer.addPass(new RenderPass(this.scene, this.camera));
    const bloom = new BloomEffect({
      intensity: 0.42,
      luminanceThreshold: 1.25,
      luminanceSmoothing: 0.18,
      mipmapBlur: true,
    });
    const tonemap = new ToneMappingEffect({ mode: ToneMappingMode.ACES_FILMIC });
    this.composer.addPass(new EffectPass(this.camera, bloom, tonemap));
  }

  public setAutoFollow(enabled: boolean): void {
    this.autoFollow = enabled;
    if (enabled) this.currentFocusId = null; // triggers immediate glide to current recommended station
  }

  public isAutoFollow(): boolean {
    return this.autoFollow;
  }

  public setFlirMode(enabled: boolean): void {
    this.flirEnabled = enabled;
    this.worldVisual.setFlirOverlay(enabled);
  }

  public isFlirMode(): boolean {
    return this.flirEnabled;
  }

  public applyCameraPreset(id: CameraFocusId, disableAutoFollow = false): void {
    const p = CAMERA_PRESET_MAP[id];
    if (!p) return;
    if (disableAutoFollow) this.autoFollow = false;
    this.currentFocusId = id;
    void this.controls.setLookAt(p.pos.x, p.pos.y, p.pos.z, p.target.x, p.target.y, p.target.z, true);
  }

  public render(snap: SubstationSnapshot, frameDtSec: number): void {
    const dt = Math.min(0.05, Math.max(0.001, frameDtSec));
    this.animTime += dt;

    // Station Focus Director: glide smoothly whenever the active phase transitions stations!
    if (this.autoFollow && snap.recommendedFocus !== this.currentFocusId) {
      this.applyCameraPreset(snap.recommendedFocus, false);
    }

    this.worldVisual.update(snap, dt, this.animTime);
    this.robotsVisual.update(snap.atlas, snap.dex, snap.volt, this.animTime);

    this.controls.update(dt);
    this.composer.render(dt);
  }

  private handleResize(): void {
    const w = Math.max(320, this.container.clientWidth);
    const h = Math.max(240, this.container.clientHeight);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.renderer.setSize(w, h);
    this.composer.setSize(w, h);
  }

  public dispose(): void {
    this.resizeObs.disconnect();
    this.controls.dispose();
    this.composer.dispose();
    this.renderer.dispose();
  }
}
