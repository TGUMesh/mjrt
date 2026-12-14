// The 3D view: the robot built from mjrt's model.json and posed from each streamed state.
// Drag a body to push it (the force goes to /dev/mujoco/<scene>/push/<body>).
// Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/examples/jsm/environments/RoomEnvironment.js';
import type { Geom, Model, State } from './api';
import { TERRAIN, type SceneMeta } from './scenes';

export type PushHandler = (body: number, force: [number, number, number]) => void;

const FOG = 0x0e1117;
const ACCENT = 0xff6b1f;
const SUN_OFFSET = new THREE.Vector3(2.2, -2.8, 5.0);
const DRAG_FULL_M = 0.5;

export function makeGeom(g: Pick<Geom, 'type' | 'size' | 'pos' | 'quat' | 'rgba'>): THREE.Mesh | null {
  const [a, b, c] = g.size;
  let geo: THREE.BufferGeometry;
  switch (g.type) {
    case 'box':
      geo = new THREE.BoxGeometry(2 * a, 2 * b, 2 * c);
      break;
    case 'sphere':
      geo = new THREE.SphereGeometry(a, 32, 20);
      break;
    case 'capsule':                       // MuJoCo: along local z; three.js: along y
      geo = new THREE.CapsuleGeometry(a, 2 * b, 10, 24);
      geo.rotateX(Math.PI / 2);
      break;
    case 'cylinder':
      geo = new THREE.CylinderGeometry(a, a, 2 * b, 36);
      geo.rotateX(Math.PI / 2);
      break;
    case 'ellipsoid':
      geo = new THREE.SphereGeometry(1, 32, 20);
      geo.scale(a, b, c);
      break;
    default:
      return null;                        // planes become the floor; meshes are not exported
  }
  const [r, gr, bl, al] = g.rgba;
  const mat = new THREE.MeshStandardMaterial({ roughness: 0.5, metalness: 0.08, transparent: al < 0.999, opacity: al });
  mat.color.setRGB(r, gr, bl, THREE.SRGBColorSpace);
  const mesh = new THREE.Mesh(geo, mat);
  mesh.position.set(g.pos[0], g.pos[1], g.pos[2]);
  mesh.quaternion.set(g.quat[1], g.quat[2], g.quat[3], g.quat[0]);
  mesh.castShadow = al > 0.5;
  mesh.receiveShadow = true;
  return mesh;
}

/** Lines across the top of a ramp, so that its slope shows. */
export function rungs([a, b, c]: number[]): THREE.LineSegments {
  const p: number[] = [];
  for (let x = -a + 0.15; x < a - 0.05; x += 0.15) p.push(x, -b, c + 0.001, x, b, c + 0.001);
  return new THREE.LineSegments(
    new THREE.BufferGeometry().setAttribute('position', new THREE.Float32BufferAttribute(p, 3)),
    new THREE.LineBasicMaterial({ color: 0x55617a }));
}

/** An invisible, slightly fatter copy of a geom for picking, so thin parts (a pole, a calf)
 *  are easy to grab. Raycasting ignores visibility, rendering does not. */
function makeHitProxy(g: Geom): THREE.Mesh | null {
  const MIN = 0.05;
  const s = [...g.size];
  if (g.type === 'box') s.forEach((v, i) => (s[i] = Math.max(v, MIN * 0.7)));
  else if (g.type === 'capsule' || g.type === 'cylinder' || g.type === 'sphere') s[0] = Math.max(s[0], MIN);
  else if (g.type === 'ellipsoid') s.forEach((v, i) => (s[i] = Math.max(v, MIN)));
  const proxy = makeGeom({ ...g, size: s, rgba: [0, 0, 0, 1] });
  if (proxy) proxy.visible = false;
  return proxy;
}

// The stress test's load: steel plates of 5 kg, the size mjrt gives them (mjrt/env.c).
const PLATE_KG = 5;
const PLATE = { hx: 0.15, hy: 0.09, mPerKg: 1 / (7850 * 0.5 * 4 * 0.15 * 0.09) };
const STREAKS = 140;
const FLOOR_LOOK = {
  dry: { color: 0x11141a, roughness: 0.92 },
  wet: { color: 0x0a1524, roughness: 0.46 },
  ice: { color: 0x2c4352, roughness: 0.55 },
};
const HOT = new THREE.Color(0xff2a12);

export function disposeTree(o: THREE.Object3D) {
  o.traverse((x) => {
    const m = x as THREE.Mesh;
    m.geometry?.dispose();
    const mat = m.material as THREE.Material | THREE.Material[] | undefined;
    if (Array.isArray(mat)) mat.forEach((q) => q.dispose());
    else mat?.dispose();
  });
}

export class View3D {
  covered = false;                         // Blocks is open in front of it: nothing to draw
  private renderer: THREE.WebGLRenderer;
  private scene = new THREE.Scene();
  private camera = new THREE.PerspectiveCamera(36, 1, 0.02, 80);
  private controls: OrbitControls;
  private sun = new THREE.DirectionalLight(0xffffff, 2.3);
  private sunTarget = new THREE.Object3D();
  private root = new THREE.Group();
  private floor = new THREE.Group();
  private bodies: THREE.Group[] = [];
  private bodyMeshes: THREE.Mesh[][] = [];
  private pickables: THREE.Mesh[] = [];
  private subtreeMass: number[] = [];
  private meta?: SceneMeta;
  private followBody = -1;
  private hovered = -1;
  private raycaster = new THREE.Raycaster();
  private ndc = new THREE.Vector2();
  private drag?: {
    body: number; local: THREE.Vector3; plane: THREE.Plane; current: THREE.Vector3;
    x0: number; y0: number; moved: boolean;
  };
  private dragArrow = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), 0.1, ACCENT);
  private flashes: { arrow: THREE.ArrowHelper; t0: number }[] = [];
  private floorMat?: THREE.MeshStandardMaterial;
  private floorLook = '';
  private plates = new THREE.Group();
  private platesKg = 0;
  private seat = 0;
  private wind = new THREE.LineSegments(
    new THREE.BufferGeometry().setAttribute('position', new THREE.BufferAttribute(new Float32Array(STREAKS * 6), 3)),
    new THREE.LineBasicMaterial({ color: 0xcfe2f6, transparent: true, opacity: 0, depthWrite: false }),
  );
  private streaks = Array.from({ length: STREAKS }, () => new THREE.Vector3(
    Math.random() * 4 - 2, Math.random() * 4 - 2, 0.03 + Math.random() * 0.9));
  private rough = false;
  private stepBack = 0;
  private lifted = false;                    // the view is above its usual height
  private lastFrame = 0;
  private latest?: State;
  private appliedTick = -1;
  private tmp = new THREE.Vector3();
  private tmp2 = new THREE.Vector3();

  constructor(
    private canvas: HTMLCanvasElement,
    private stage: HTMLElement,
    private dragLabel: HTMLElement,
    private onPush: PushHandler,
  ) {
    this.renderer = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: true, powerPreference: 'high-performance' });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.outputColorSpace = THREE.SRGBColorSpace;
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
    this.renderer.toneMappingExposure = 1.05;
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;

    const pmrem = new THREE.PMREMGenerator(this.renderer);
    this.scene.environment = pmrem.fromScene(new RoomEnvironment(), 0.04).texture;
    this.scene.environmentIntensity = 0.42;
    this.scene.fog = new THREE.Fog(FOG, 7, 24);

    this.camera.up.set(0, 0, 1);              // MuJoCo is z-up; set before the controls read it
    this.controls = new OrbitControls(this.camera, canvas);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.08;
    this.controls.minDistance = 0.35;
    this.controls.maxDistance = 14;
    this.controls.maxPolarAngle = Math.PI * 0.495;

    const hemi = new THREE.HemisphereLight(0xcfdcff, 0x16191f, 0.6);
    hemi.position.set(0, 0, 1);
    const rim = new THREE.DirectionalLight(0x8fb0ff, 0.8);
    rim.position.set(-3, 4, 2.5);
    this.sun.castShadow = true;
    this.sun.shadow.mapSize.set(2048, 2048);
    const sc = this.sun.shadow.camera;
    sc.left = -2.6; sc.right = 2.6; sc.top = 2.6; sc.bottom = -2.6; sc.near = 0.5; sc.far = 16;
    this.sun.shadow.bias = -0.0004;
    this.sun.shadow.normalBias = 0.02;
    this.sun.target = this.sunTarget;
    this.scene.add(hemi, rim, this.sun, this.sunTarget, this.root, this.floor);

    this.dragArrow.visible = false;
    this.wind.frustumCulled = false;
    this.wind.visible = false;
    this.scene.add(this.dragArrow, this.wind);

    stage.addEventListener('pointerdown', this.onDown, { capture: true });
    window.addEventListener('pointermove', this.onMove);
    window.addEventListener('pointerup', this.onUp);
    window.addEventListener('pointercancel', this.onUp);
    new ResizeObserver(() => this.resize()).observe(stage);
    this.resize();
    requestAnimationFrame(this.frame);
  }

  load(model: Model, meta: SceneMeta) {
    disposeTree(this.root);
    this.root.clear();
    this.meta = meta;
    this.hovered = -1;
    this.drag = undefined;
    this.latest = undefined;
    this.appliedTick = -1;
    this.pickables = [];
    this.bodies = model.bodies.map((b) => {
      const g = new THREE.Group();
      g.name = b.name;
      this.root.add(g);
      return g;
    });
    this.bodyMeshes = model.bodies.map(() => []);

    // mass of each body plus everything attached below it: sets how hard a push is
    this.subtreeMass = model.bodies.map((b) => b.mass);
    for (let i = model.bodies.length - 1; i > 0; i--) {
      this.subtreeMass[model.bodies[i].parent] += this.subtreeMass[i];
    }

    this.plates = new THREE.Group();
    this.platesKg = 0;
    let floorZ = 0;
    for (const g of model.geoms) {
      if (g.group > 2) continue;              // MuJoCo shows groups 0-2 by default
      if (g.type === 'plane') {
        floorZ = g.pos[2];
        continue;
      }
      const mesh = makeGeom(g);
      if (!mesh) continue;
      this.bodies[g.body].add(mesh);
      this.bodyMeshes[g.body].push(mesh);
      const ground = model.bodies[g.body].name.startsWith(TERRAIN);
      if (ground) {                           // edges make steps and slopes easier to see
        mesh.castShadow = false;
        (mesh.material as THREE.MeshStandardMaterial).roughness = 0.95;
        mesh.add(new THREE.LineSegments(
          new THREE.EdgesGeometry(mesh.geometry, 30), new THREE.LineBasicMaterial({ color: 0x8c9bb5 })));
        const slope = Math.abs(g.quat[1]) + Math.abs(g.quat[2]) > 0.01 || model.bodies[g.body].name === `${TERRAIN}ramp`;
        if (g.type === 'box' && g.size[0] > 0.19 && slope) mesh.add(rungs(g.size));
      }
      const proxy = g.body > 0 && !ground ? makeHitProxy(g) : null;
      if (proxy) {
        proxy.userData.body = g.body;
        this.bodies[g.body].add(proxy);
        this.pickables.push(proxy);
      }
    }
    this.buildFloor(floorZ);
    this.followBody = meta.camera.follow ? model.bodies.findIndex((b) => b.name === meta.camera.follow) : -1;
    this.resetCamera();
  }

  update(s: State) {
    this.latest = s;
  }

  resetCamera() {
    if (!this.meta) return;
    const c = this.meta.camera;
    let dx = 0;
    let dy = 0;
    if (this.followBody > 0 && this.latest) {
      dx = this.latest.xpos[3 * this.followBody];
      dy = this.latest.xpos[3 * this.followBody + 1];
    }
    this.controls.target.set(c.target[0] + dx, c.target[1] + dy, c.target[2]);
    this.camera.position.set(c.position[0] + dx, c.position[1] + dy, c.position[2]);
    this.controls.update();
  }

  // ------------------------------------------------------------------ internals
  private buildFloor(z: number) {
    disposeTree(this.floor);
    this.floor.clear();
    const plane = new THREE.Mesh(
      new THREE.PlaneGeometry(80, 80),
      new THREE.MeshStandardMaterial({ color: 0x11141a, roughness: 0.92, metalness: 0 }),
    );
    plane.receiveShadow = true;
    this.floorMat = plane.material;
    this.floorLook = '';
    const grid = new THREE.GridHelper(40, 80, 0x2c3340, 0x1d222b);
    grid.rotation.x = Math.PI / 2;            // GridHelper lies in xz; MuJoCo's floor is xy
    grid.position.z = 0.0008;
    const gm = grid.material as THREE.Material;
    gm.transparent = true;
    gm.opacity = 0.9;
    gm.depthWrite = false;
    this.floor.position.z = z;
    this.floor.add(plane, grid);
  }

  /** The stress test: plates on the robot's back, the floor's look, hot motors. */
  private applyEnv(s: State) {
    const e = s.env;
    if (!e) return;
    if (e.floor !== this.floorLook && this.floorMat) {
      this.floorLook = e.floor;
      this.floorMat.color.setHex(FLOOR_LOOK[e.floor].color);
      this.floorMat.roughness = FLOOR_LOOK[e.floor].roughness;
    }
    if (e.payload > 0 && e.load !== this.platesKg) this.buildPlates(e.payload, e.load);
    const bodyOf = this.meta?.motorBody;
    if (!bodyOf) return;
    e.motor_c.forEach((t, i) => {
      const k = Math.min(1, Math.max(0, (t - 50) / 60));     // from 50 C, fully red at 110 C
      for (const m of this.bodyMeshes[bodyOf(i)] ?? []) {
        const base = (m.userData.base ??= (m.material as THREE.MeshStandardMaterial).color.clone()) as THREE.Color;
        (m.material as THREE.MeshStandardMaterial).color.lerpColors(base, HOT, k);
      }
    });
  }

  private buildPlates(body: number, kg: number) {
    if (this.plates.parent !== this.bodies[body]) {
      this.bodies[body].add(this.plates);
      const g = this.bodyMeshes[body][0];                    // mjrt stacks on the body's first geom
      g.geometry.computeBoundingBox();
      this.seat = g.position.z + g.geometry.boundingBox!.max.z;
    }
    disposeTree(this.plates);
    this.plates.clear();
    this.platesKg = kg;
    for (let i = 0; i * PLATE_KG < kg; i++) {
      const h = Math.min(PLATE_KG, kg - i * PLATE_KG) * PLATE.mPerKg;
      const gap = Math.min(0.0025, h / 4);
      const plate = new THREE.Mesh(
        new THREE.BoxGeometry(2 * PLATE.hx, 2 * PLATE.hy, h - gap),
        new THREE.MeshStandardMaterial({ color: i % 2 ? 0xd9a21b : 0xf0b92c, roughness: 0.42, metalness: 0.35 }),
      );
      plate.position.z = this.seat + i * PLATE_KG * PLATE.mPerKg + h / 2;
      plate.castShadow = plate.receiveShadow = true;
      this.plates.add(plate);
    }
  }

  /** Streaks that drift with the wind around the robot. Drawn, not simulated. */
  private updateWind(now: number) {
    const dt = Math.min(0.1, (now - this.lastFrame) / 1000);
    this.lastFrame = now;
    const e = this.latest?.env;
    const v = e && !this.latest?.paused ? e.wind_now : 0;
    this.wind.visible = !!e && e.wind > 0;
    if (!this.wind.visible || !e) return;
    const a = (e.wind_deg * Math.PI) / 180;
    const c = Math.cos(a);
    const s = Math.sin(a);
    const len = 0.02 + v * 0.016;
    const o = this.controls.target;
    const p = this.wind.geometry.getAttribute('position') as THREE.BufferAttribute;
    this.streaks.forEach((q, i) => {
      q.x += c * v * dt * 0.5;                               // half speed: full speed is a blur
      q.y += s * v * dt * 0.5;
      q.x = ((((q.x + 2) % 4) + 4) % 4) - 2;
      q.y = ((((q.y + 2) % 4) + 4) % 4) - 2;
      p.setXYZ(2 * i, o.x + q.x, o.y + q.y, q.z);
      p.setXYZ(2 * i + 1, o.x + q.x - c * len, o.y + q.y - s * len, q.z);
    });
    p.needsUpdate = true;
    (this.wind.material as THREE.LineBasicMaterial).opacity = Math.min(0.75, 0.12 + v * 0.022);
  }

  private resize() {
    const w = Math.max(1, this.stage.clientWidth);
    const h = Math.max(1, this.stage.clientHeight);
    this.renderer.setSize(w, h, false);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
  }

  private frame = (now: number) => {
    requestAnimationFrame(this.frame);
    const s = this.latest;
    if (s && s.tick !== this.appliedTick) {
      for (let b = 1; b < this.bodies.length; b++) {
        const g = this.bodies[b];
        g.position.set(s.xpos[3 * b], s.xpos[3 * b + 1], s.xpos[3 * b + 2]);
        g.quaternion.set(s.xquat[4 * b + 1], s.xquat[4 * b + 2], s.xquat[4 * b + 3], s.xquat[4 * b]);
        g.visible = g.position.z > -5;        // terrain that is not in use is parked far below
      }
      this.appliedTick = s.tick;
      this.applyEnv(s);
    }
    this.updateWind(now);
    // the robot can slide away on ice: the floor comes along, in whole grid squares
    this.floor.position.x = Math.round(this.controls.target.x);
    this.floor.position.y = Math.round(this.controls.target.y);
    if (this.followBody > 0 && !this.drag) {
      const p = this.bodies[this.followBody].position;
      const t = this.controls.target;
      // ease after the robot, but never let it get more than 0.3 m ahead (it can skate on ice)
      const gap = Math.hypot(p.x - t.x, p.y - t.y);
      const k = Math.max(0.05, 1 - 0.3 / Math.max(gap, 1e-6));
      // up the ramp too, but slowly, so the view does not bob with every jump
      const rough = !!s?.env && s.env.terrain !== 'flat';
      const z = (this.meta?.camera.target[2] ?? 0) + (rough ? Math.min(0.3, Math.max(0, p.z - 0.33)) : 0);
      const dz = rough || this.lifted ? (z - t.z) * 0.03 : 0;
      this.lifted = rough || Math.abs(z - t.z) > 0.002;
      if (rough !== this.rough) {
        this.rough = rough;
        this.stepBack = rough ? 45 : 0;       // frames: step back once, to see what is ahead
      }
      if (this.stepBack > 0) {
        this.stepBack--;
        this.tmp2.subVectors(this.camera.position, t);
        if (this.tmp2.length() < 2.3) this.camera.position.addScaledVector(this.tmp2, 0.011);
      }
      this.tmp.set((p.x - t.x) * k, (p.y - t.y) * k, dz);
      t.add(this.tmp);
      this.camera.position.add(this.tmp);
    }
    this.sunTarget.position.copy(this.controls.target);
    this.sun.position.copy(this.controls.target).add(SUN_OFFSET);
    this.updateDragArrow();
    this.updateFlashes(now);
    this.controls.update();
    if (!this.covered) this.renderer.render(this.scene, this.camera);
  };

  private setNdc(ev: PointerEvent) {
    const r = this.canvas.getBoundingClientRect();
    this.ndc.set(((ev.clientX - r.left) / r.width) * 2 - 1, -((ev.clientY - r.top) / r.height) * 2 + 1);
    this.raycaster.setFromCamera(this.ndc, this.camera);
  }

  private pick(ev: PointerEvent): THREE.Intersection | undefined {
    this.setNdc(ev);
    return this.raycaster.intersectObjects(this.pickables, false)[0];
  }

  // N per kg of the pushed subtree, per scene: a click, and a full drag of DRAG_FULL_M
  private nudgeForce(b: number) { return (this.meta?.push.nudge ?? 7) * this.subtreeMass[b]; }
  private maxForce(b: number) { return (this.meta?.push.max ?? 16) * this.subtreeMass[b]; }

  private onDown = (ev: PointerEvent) => {
    if (ev.button !== 0 || ev.target !== this.canvas) return;
    const hit = this.pick(ev);
    if (!hit) return;
    const body = hit.object.userData.body as number;
    this.controls.enabled = false;           // this drag is a push, not an orbit
    this.drag = {
      body,
      local: this.bodies[body].worldToLocal(hit.point.clone()),
      plane: new THREE.Plane(new THREE.Vector3(0, 0, 1), -hit.point.z),
      current: hit.point.clone(),
      x0: ev.clientX,
      y0: ev.clientY,
      moved: false,
    };
    this.canvas.style.cursor = 'grabbing';
    ev.preventDefault();
  };

  private onMove = (ev: PointerEvent) => {
    if (this.drag) {
      this.setNdc(ev);
      this.raycaster.ray.intersectPlane(this.drag.plane, this.drag.current);
      if (Math.hypot(ev.clientX - this.drag.x0, ev.clientY - this.drag.y0) > 5) this.drag.moved = true;
      const f = this.dragForce(this.drag);
      const r = this.stage.getBoundingClientRect();
      this.dragLabel.style.left = `${ev.clientX - r.left}px`;
      this.dragLabel.style.top = `${ev.clientY - r.top}px`;
      this.dragLabel.textContent = `${f.length().toFixed(f.length() < 10 ? 1 : 0)} N`;
      this.dragLabel.hidden = !this.drag.moved;
      return;
    }
    if (ev.target !== this.canvas || ev.buttons) {
      if (this.hovered !== -1 && ev.target !== this.canvas) this.setHover(-1);
      return;
    }
    const hit = this.pick(ev);
    this.setHover(hit ? (hit.object.userData.body as number) : -1);
  };

  private onUp = (ev: PointerEvent) => {
    const d = this.drag;
    if (!d) return;
    this.drag = undefined;
    this.controls.enabled = true;
    this.dragArrow.visible = false;
    this.dragLabel.hidden = true;
    this.canvas.style.cursor = this.hovered > 0 ? 'grab' : '';
    let f: THREE.Vector3;
    if (!d.moved) {
      // A click is a poke: push away from the side that was clicked, along the screen's horizontal.
      const right = new THREE.Vector3().setFromMatrixColumn(this.camera.matrixWorld, 0);
      right.z = 0;
      right.normalize();
      const com = this.bodies[d.body].position.clone().project(this.camera);
      const r = this.canvas.getBoundingClientRect();
      const comX = ((com.x + 1) / 2) * r.width + r.left;
      f = right.multiplyScalar((ev.clientX <= comX ? 1 : -1) * this.nudgeForce(d.body));
    } else {
      f = this.dragForce(d);
    }
    if (f.lengthSq() < 1e-8) return;
    this.flash(d.body, f);
    this.onPush(d.body, [f.x, f.y, f.z]);
  };

  private grabPoint(d: NonNullable<View3D['drag']>, out: THREE.Vector3): THREE.Vector3 {
    return this.bodies[d.body].localToWorld(out.copy(d.local));
  }

  private dragForce(d: NonNullable<View3D['drag']>): THREE.Vector3 {
    const v = new THREE.Vector3().subVectors(d.current, this.grabPoint(d, this.tmp2));
    v.z = 0;
    const len = v.length();
    if (len < 1e-6) return v.set(0, 0, 0);
    return v.multiplyScalar((Math.min(1, len / DRAG_FULL_M) * this.maxForce(d.body)) / len);
  }

  private updateDragArrow() {
    const d = this.drag;
    if (!d || !d.moved) {
      this.dragArrow.visible = false;
      return;
    }
    const start = this.grabPoint(d, this.tmp2);
    const v = this.tmp.subVectors(d.current, start);
    v.z = 0;
    const len = v.length();
    if (len < 0.01) {
      this.dragArrow.visible = false;
      return;
    }
    this.dragArrow.position.copy(start);
    this.dragArrow.setDirection(v.divideScalar(len));
    const head = Math.min(0.08, len * 0.35);
    this.dragArrow.setLength(len, head, head * 0.6);
    this.dragArrow.visible = true;
  }

  private flash(body: number, f: THREE.Vector3) {
    const dir = f.clone().normalize();
    const len = 0.12 + 0.3 * Math.min(1, f.length() / this.maxForce(body));
    const origin = this.bodies[body].position.clone().addScaledVector(dir, -len - 0.06);
    const arrow = new THREE.ArrowHelper(dir, origin, len, ACCENT, len * 0.32, len * 0.2);
    arrow.traverse((o) => {
      const m = (o as THREE.Mesh).material as THREE.Material | undefined;
      if (m) m.transparent = true;
    });
    this.scene.add(arrow);
    this.flashes.push({ arrow, t0: performance.now() });
  }

  private updateFlashes(now: number) {
    this.flashes = this.flashes.filter(({ arrow, t0 }) => {
      const k = (now - t0) / 800;
      if (k >= 1) {
        this.scene.remove(arrow);
        arrow.dispose();
        return false;
      }
      arrow.traverse((o) => {
        const m = (o as THREE.Mesh).material as THREE.Material | undefined;
        if (m) m.opacity = 1 - k * k;
      });
      return true;
    });
  }

  private setHover(b: number) {
    if (b === this.hovered) return;
    for (const m of this.bodyMeshes[this.hovered] ?? []) (m.material as THREE.MeshStandardMaterial).emissive.setHex(0);
    this.hovered = b;
    for (const m of this.bodyMeshes[b] ?? []) (m.material as THREE.MeshStandardMaterial).emissive.setHex(0x3d1c08);
    this.canvas.style.cursor = b > 0 ? 'grab' : '';
  }
}
