// Blocks: the 3D canvas. It draws a design, says what the pointer is on, and shows a ghost of
// the block that is about to be placed. What a click or a drag does to the design is panel.ts.
// Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
import * as THREE from 'three';
import { OrbitControls } from 'three/examples/jsm/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/examples/jsm/environments/RoomEnvironment.js';
import { disposeTree, makeGeom, rungs } from '../view3d.ts';
import {
  LEG, bodyHalf, bodyTrim, count, footprint, halfOf, itemShapes, legLinks, legs, paint, partShapes, sides, startHeight, withChildren,
  wheelFloor, type Design, type Item, type Part, type PartKind, type Shape, type V3,
} from './design.ts';

/** What the pointer is on. In a robot's frame for parts (id 0: the body), on the floor for items. */
export type Hit =
  | { on: 'part'; id: number; side: 1 | -1; face: V3; point: V3 }
  | { on: 'item'; id: number; x: number; y: number };

export interface Ghost { parts: { design: Design; part: Part } | null; item: Item | null; ok: boolean }

const CLICK_PX = 5;
const ACCENT = 0xff6b1f;
const BAD = 0xe0433f;

/** The joint angles of a standing leg: the same inverse kinematics as the Lua code. */
function standing(): [number, number] {
  const [r, z] = [LEG.reach - LEG.hip, -LEG.height];
  const c = (r * r + z * z - LEG.thigh ** 2 - LEG.shin ** 2) / (2 * LEG.thigh * LEG.shin);
  const knee = -Math.acos(c);
  return [Math.atan2(z, r) - Math.atan2(LEG.shin * Math.sin(knee), LEG.thigh + LEG.shin * Math.cos(knee)), knee];
}
const [LIFT, KNEE] = standing();

function mesh(g: Shape): THREE.Mesh {
  const m = makeGeom({ ...g, rgba: [...paint(g.color), 1] })!;
  (m.material as THREE.MeshStandardMaterial).roughness = g.color === 'ground' ? 0.95 : 0.5;
  return m;
}

function partGroup(d: Design, p: Part): THREE.Group {
  const out = new THREE.Group();
  for (const s of sides(p)) {
    const g = partShapes(p, s);
    for (const q of [...g.fixed, ...g.moving]) out.add(mesh(q));
    if (p.kind !== 'leg') continue;
    const angle = legs(d).find((l) => l.part.id === p.id)?.angle ?? 90;
    let at: THREE.Object3D = out;
    const turn = [new THREE.Euler(0, 0, (s * angle * Math.PI) / 180), new THREE.Euler(0, -LIFT, 0), new THREE.Euler(0, -KNEE, 0)];
    const pos: V3[] = [[p.at[0], s * p.at[1], p.at[2]], [LEG.hip, 0, 0], [LEG.thigh, 0, 0]];
    legLinks(p.color).forEach((link, i) => {
      const o = new THREE.Group();
      o.position.set(...pos[i]);
      o.rotation.copy(turn[i]);
      link.forEach((q) => o.add(mesh(q)));
      at.add(o);
      at = o;
    });
  }
  return out;
}

function itemGroup(it: Item): THREE.Group {
  const out = new THREE.Group();
  itemShapes(it).forEach((g, i) => {
    const m = mesh(g);
    if (g.color === 'ground') {
      m.castShadow = false;
      m.add(new THREE.LineSegments(new THREE.EdgesGeometry(m.geometry, 30), new THREE.LineBasicMaterial({ color: 0x8c9bb5 })));
      if (it.kind === 'ramp' && i === 0) m.add(rungs(g.size));
    }
    out.add(m);
  });
  return out;
}

const tint = (o: THREE.Object3D, color: number, opacity: number) => o.traverse((x) => {
  const m = (x as THREE.Mesh).material as THREE.MeshStandardMaterial | undefined;
  if (!m) return;
  m.color.setHex(color);
  m.transparent = true;
  m.opacity = opacity;
  m.depthWrite = false;
});

const glow = (o: THREE.Object3D, color: number) => o.traverse((x) => {
  const m = (x as THREE.Mesh).material as THREE.MeshStandardMaterial | undefined;
  m?.emissive?.setHex(color);
});

export class BlocksCanvas {
  private renderer: THREE.WebGLRenderer;
  private scene = new THREE.Scene();
  private camera = new THREE.PerspectiveCamera(38, 1, 0.02, 80);
  private controls: OrbitControls;
  private sun = new THREE.DirectionalLight(0xffffff, 2.3);
  private robot = new THREE.Group();
  private course = new THREE.Group();
  private ghost = new THREE.Group();
  private frame = new THREE.Group();                 // around what is selected
  private picks: THREE.Mesh[] = [];
  private ray = new THREE.Raycaster();
  private down?: { x: number; y: number; hit: Hit | null; moved: boolean };
  private last?: PointerEvent;
  private open = false;
  private dirty = true;

  constructor(
    private canvas: HTMLCanvasElement,
    private hooks: {
      hover: (hit: Hit | null, floor: [number, number] | null) => void;
      click: (hit: Hit | null, floor: [number, number] | null, e: PointerEvent) => void;
      /** A drag starts on something: true if it should move with the pointer (the view stays still). */
      grab: (hit: Hit, floor: [number, number] | null) => boolean;
      drag: (hit: Hit | null, floor: [number, number] | null) => void;
      drop: (cancelled: boolean) => void;
    },
  ) {
    this.renderer = new THREE.WebGLRenderer({ canvas, antialias: true, alpha: true });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    this.renderer.toneMapping = THREE.ACESFilmicToneMapping;
    this.renderer.toneMappingExposure = 1.05;
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    this.scene.environment = new THREE.PMREMGenerator(this.renderer).fromScene(new RoomEnvironment(), 0.04).texture;
    this.scene.environmentIntensity = 0.5;
    this.scene.fog = new THREE.Fog(0x0e1117, 10, 34);

    this.camera.up.set(0, 0, 1);
    this.controls = new OrbitControls(this.camera, canvas);
    this.controls.enableDamping = false;
    this.controls.minDistance = 0.3;
    this.controls.maxDistance = 18;
    this.controls.maxPolarAngle = Math.PI * 0.62;       // a bit from below, to see under the body
    this.controls.zoomToCursor = true;
    this.controls.addEventListener('change', () => (this.dirty = true));

    const hemi = new THREE.HemisphereLight(0xcfdcff, 0x16191f, 0.9);
    hemi.position.set(0, 0, 1);
    this.sun.castShadow = true;
    this.sun.shadow.mapSize.set(2048, 2048);
    Object.assign(this.sun.shadow.camera, { left: -5, right: 5, top: 5, bottom: -5, near: 0.5, far: 24 });
    this.sun.shadow.normalBias = 0.02;
    const floor = new THREE.Mesh(new THREE.PlaneGeometry(80, 80), new THREE.MeshStandardMaterial({ color: 0x11141a, roughness: 0.92 }));
    floor.receiveShadow = true;
    const grid = new THREE.GridHelper(40, 80, 0x2c3340, 0x1d222b);
    grid.rotation.x = Math.PI / 2;
    grid.position.z = 0.0008;
    this.scene.add(hemi, this.sun, this.sun.target, floor, grid, this.robot, this.course, this.ghost, this.frame, frontMark());

    canvas.addEventListener('pointerdown', this.onDown, { capture: true });
    canvas.addEventListener('pointermove', this.onMove);
    canvas.addEventListener('pointerup', this.onUp);
    canvas.addEventListener('pointercancel', () => this.stop(true));
    canvas.addEventListener('pointerleave', () => {
      this.last = undefined;
      if (!this.down) this.hooks.hover(null, null);
    });
    canvas.addEventListener('contextmenu', (e) => e.preventDefault());
    new ResizeObserver(() => this.resize()).observe(canvas.parentElement!);
  }

  show(open: boolean) {
    if (open === this.open) return;
    this.open = open;
    if (open) {
      this.resize();
      requestAnimationFrame(this.tick);
    }
  }

  /** Look at the robot, or at the whole course. */
  look(at: 'robot' | 'course', d: Design) {
    const [x, y] = bodyHalf(d);
    const points: V3[] = [];
    const around = (cx: number, cy: number, w: number, l: number, z: number) => {
      for (const i of [-1, 1]) for (const j of [-1, 1]) for (const k of [0, z]) points.push([cx + i * w, cy + j * l, k]);
    };
    if (at === 'robot') around(0, 0, 1.6 * x, 2.2 * y, 0.5);
    else {
      around(0, 0, 0.35, 0.3, 0.4);
      around(1.6, 0, 1.2, 0.8, 0.1);                     // room for the first blocks
      for (const i of d.course) around(i.x, i.y, ...square(i), i.kind === 'finish' ? 0.65 : 0.3);
    }
    const dir = new THREE.Vector3(...(at === 'robot' ? [2.4, -2.9, 1.9] : [-0.22, -1, 0.95])).normalize();
    const [lo, hi] = [0, 1].map((k) => [0, 1, 2].map((i) => Math[k ? 'max' : 'min'](...points.map((p) => p[i]))));
    this.controls.target.set((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2, at === 'robot' ? 0.16 : 0);
    // step back until everything is in view
    for (let far = 0.6; far < this.controls.maxDistance; far *= 1.05) {
      this.camera.position.copy(this.controls.target).addScaledVector(dir, far);
      this.camera.lookAt(this.controls.target);
      this.camera.updateMatrixWorld();
      const out = points.some((p) => {
        const v = new THREE.Vector3(...p).project(this.camera);
        return Math.abs(v.x) > 0.92 || Math.abs(v.y) > 0.84 || v.z > 1;
      });
      if (!out) break;
    }
    this.controls.update();
    this.dirty = true;
  }

  /**
   * Draw a design. `hide` (and what sits on it) is left out: it is being moved. `next` is the part
   * about to be put on: a body without wheels or legs is lifted to where that part would carry it.
   */
  draw(d: Design, selected: number | null, bad: Set<number>, hide: number | null, next: PartKind | null) {
    for (const g of [this.robot, this.course, this.frame]) {
      disposeTree(g);
      g.clear();
    }
    this.picks = [];
    const gone = new Set(hide === null ? [] : [hide, ...withChildren(d, hide).map((p) => p.id)]);
    const z = this.height(d, next);
    this.robot.position.z = z;

    const body = new THREE.Group();
    body.add(mesh({ type: 'box', size: bodyHalf(d), pos: [0, 0, 0], quat: [1, 0, 0, 0], color: d.body.color, mass: 0 }));
    for (const g of bodyTrim(d)) body.add(mesh(g));
    this.robot.add(body);
    this.pickBox([0, 0, 0], bodyHalf(d), { id: 0, side: 1 }, this.robot);
    if (selected === 0) this.outline([0, 0, z], bodyHalf(d));
    for (const p of d.parts) {
      if (gone.has(p.id)) continue;
      const g = partGroup(d, p);
      if (bad.has(p.id)) glow(g, 0x7a1512);
      this.robot.add(g);
      for (const s of sides(p)) {
        const at: V3 = [p.at[0], s * p.at[1], p.at[2]];
        let half = halfOf(p);
        if (p.kind === 'leg') {                        // the whole leg can be picked
          half = [0.07, 0.07, 0.07];
          at[1] += s * 0.06;
        }
        this.pickBox(at, half, { id: p.id, side: s }, this.robot);
        if (p.id === selected) this.outline([at[0], at[1], at[2] + z], half);
      }
    }
    for (const it of d.course) {
      if (gone.has(it.id)) continue;
      const g = itemGroup(it);
      if (bad.has(it.id)) glow(g, 0x7a1512);
      if (it.kind === 'ramp') g.add(arrow(it));
      for (const m of g.children) {
        if (!(m instanceof THREE.Mesh)) continue;
        m.userData = { item: it.id };
        this.picks.push(m);
      }
      this.course.add(g);
      if (it.id === selected) {
        const [a, b] = footprint(it);
        const top = Math.max(...itemShapes(it).map((q) => q.pos[2] + (q.type === 'box' && it.kind !== 'ramp' ? q.size[2] : 0)), 0.02);
        const h = it.kind === 'ramp' ? it.size[2] / 2 : it.kind === 'pole' ? it.size[0] / 2 : it.kind === 'football' ? it.size[0] / 2 : top / 2;
        const o = this.outline([it.x, it.y, h], [a, b, h]);
        o.rotation.z = (it.yaw * Math.PI) / 180;
      }
    }
    this.dirty = true;
  }

  /** The block that is about to be placed: orange where it fits, red where it doesn't. */
  preview(g: Ghost | null) {
    disposeTree(this.ghost);
    this.ghost.clear();
    this.dirty = true;
    if (!g) return;
    if (g.parts) {
      const { design, part } = g.parts;
      // the part itself is not in the design yet: legs need it there to know which way they point
      const d = design.parts.some((p) => p.id === part.id) ? design : { ...design, parts: [...design.parts, part] };
      for (const p of withChildren(d, part.id)) this.ghost.add(partGroup(d, p));
      this.ghost.position.z = this.robot.position.z;
    } else if (g.item) {
      this.ghost.position.z = 0;
      this.ghost.add(itemGroup(g.item));
      if (g.item.kind === 'ramp') this.ghost.add(arrow(g.item));
    }
    tint(this.ghost, g.ok ? ACCENT : BAD, 0.62);
  }

  cursor(kind: 'grab' | 'grabbing' | 'copy' | 'not-allowed' | '') {
    this.canvas.style.cursor = kind;
  }

  // ------------------------------------------------------------------ internals
  /** Legs are shown standing, as they are once the robot runs. */
  private height(d: Design, next: PartKind | null): number {
    const rolls = count(d, 'wheel') + count(d, 'caster') > 0;
    if (count(d, 'leg') || (next === 'leg' && !rolls)) return LEG.height + LEG.foot;
    return rolls || next === 'wheel' || next === 'caster' ? -wheelFloor(d) : startHeight(d);
  }

  private pickBox(at: V3, half: V3, data: { id: number; side: 1 | -1 }, parent: THREE.Object3D) {
    const m = new THREE.Mesh(new THREE.BoxGeometry(2 * half[0], 2 * half[1], 2 * half[2]), new THREE.MeshBasicMaterial());
    m.position.set(...at);
    m.visible = false;                                 // raycasting sees it all the same
    m.userData = data;
    parent.add(m);
    this.picks.push(m);
  }

  private outline(at: V3, half: V3): THREE.Object3D {
    const geo = new THREE.BoxGeometry(2 * half[0] + 0.012, 2 * half[1] + 0.012, 2 * half[2] + 0.012);
    const line = new THREE.LineSegments(new THREE.EdgesGeometry(geo), new THREE.LineBasicMaterial({ color: ACCENT, depthTest: false }));
    geo.dispose();
    line.renderOrder = 5;
    line.position.set(...at);
    this.frame.add(line);
    return line;
  }

  private at(e: PointerEvent): { hit: Hit | null; floor: [number, number] | null } {
    const r = this.canvas.getBoundingClientRect();
    this.ray.setFromCamera(new THREE.Vector2(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1), this.camera);
    const p = this.ray.ray.intersectPlane(new THREE.Plane(new THREE.Vector3(0, 0, 1), 0), new THREE.Vector3());
    const floor: [number, number] | null = p && p.length() < 30 ? [p.x, p.y] : null;
    this.scene.updateMatrixWorld();
    const first = this.ray.intersectObjects(this.picks, false)[0];
    if (!first) return { hit: null, floor };
    const data = first.object.userData;
    if (data.item) return { hit: { on: 'item', id: data.item, x: first.point.x, y: first.point.y }, floor };
    const n = first.face!.normal;                      // the boxes are not turned: this is the robot's frame
    const face: V3 = [Math.round(n.x) + 0, Math.round(n.y) + 0, Math.round(n.z) + 0];
    return {
      hit: { on: 'part', id: data.id, side: data.side, face, point: [first.point.x, first.point.y, first.point.z - this.robot.position.z] },
      floor,
    };
  }

  private onDown = (e: PointerEvent) => {
    if (e.button !== 0) return;
    const { hit, floor } = this.at(e);
    this.down = { x: e.clientX, y: e.clientY, hit, moved: false };
    this.canvas.setPointerCapture(e.pointerId);
    this.controls.enabled = !(hit && this.hooks.grab(hit, floor));
  };

  /** Report the pointer once more, where it was last: what it carries has changed. */
  again() {
    if (this.last) this.onMove(this.last);
  }

  private onMove = (e: PointerEvent) => {
    this.last = e;
    const { hit, floor } = this.at(e);
    if (!this.down) {
      if (!e.buttons) this.hooks.hover(hit, floor);
      return;
    }
    if (Math.hypot(e.clientX - this.down.x, e.clientY - this.down.y) > CLICK_PX) this.down.moved = true;
    if (this.down.moved && !this.controls.enabled) this.hooks.drag(hit, floor);
  };

  private onUp = (e: PointerEvent) => {
    const d = this.down;
    if (!d || e.button !== 0) return;
    const { hit, floor } = this.at(e);
    const moving = !this.controls.enabled;
    this.stop(!moving || !d.moved);
    if (!d.moved) this.hooks.click(hit, floor, e);
  };

  /** Ends a drag; also called when Escape gives it up. */
  stop(cancelled: boolean) {
    if (!this.down) return;
    this.down = undefined;
    this.controls.enabled = true;
    this.hooks.drop(cancelled);
  }

  private resize() {
    const box = this.canvas.parentElement!;
    const [w, h] = [Math.max(1, box.clientWidth), Math.max(1, box.clientHeight)];
    this.renderer.setSize(w, h, false);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.dirty = true;
  }

  private tick = () => {
    if (!this.open) return;
    requestAnimationFrame(this.tick);
    this.controls.update();
    if (!this.dirty) return;
    this.dirty = false;
    this.sun.target.position.copy(this.controls.target).setZ(0);
    this.sun.position.copy(this.sun.target.position).add(new THREE.Vector3(3, -3.6, 7));
    this.renderer.render(this.scene, this.camera);
  };
}

/** Half the width and length of the square around an item, however it is turned. */
function square(i: Item): [number, number] {
  const [a, b] = footprint(i);
  const r = Math.hypot(a, b);
  return [r, r];
}

/** An arrow on the floor: this way is forward. */
function frontMark(): THREE.Object3D {
  const shape = new THREE.Shape([[0, 0.05], [0.12, 0], [0, -0.05], [0.03, 0]].map(([x, y]) => new THREE.Vector2(x, y)));
  const m = new THREE.Mesh(new THREE.ShapeGeometry(shape), new THREE.MeshBasicMaterial({ color: ACCENT, transparent: true, opacity: 0.75 }));
  m.position.set(0.36, 0, 0.002);
  return m;
}

/** On a ramp: the way up. */
function arrow(it: Item): THREE.Object3D {
  const [l, , h] = it.size;
  const a = (it.yaw * Math.PI) / 180;
  const dir = new THREE.Vector3(Math.cos(a) * l, Math.sin(a) * l, h).normalize();
  const len = 0.3 * l;
  const o = new THREE.ArrowHelper(dir, new THREE.Vector3(it.x, it.y, h / 2 + 0.02).addScaledVector(dir, -len / 2), len, ACCENT, 0.4 * len, 0.28 * len);
  return o;
}
