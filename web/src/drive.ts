// The drive pad: walk, turn, jump and pose the robot dog. Everything here is a line written to
// /dev/mujoco/<scene>/cmd (mjrt/drive.c); how to walk is the controller's business.
// Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
import { PLAY_SCENE, type Model, type State } from './api';

// A held key asks for one second of walking and renews it, so the robot stops by itself if this
// page goes away in the middle of a walk.
const RENEW_MS = 300;
const HOLD_S = 1;
const TAP_MS = 600;         // a short press still makes a few steps

type Way = 'forward' | 'back' | 'left' | 'right' | 'turn-left' | 'turn-right';
// the way, its sign, its key, its name, and forward, left, turn as shares of the speed
const WAYS: [Way, string, string, string, [number, number, number]][] = [
  ['turn-left', '↺', 'A', 'Turn left (A or ←)', [0, 0, 1]],
  ['forward', '↑', 'W', 'Walk forward (W or ↑)', [1, 0, 0]],
  ['turn-right', '↻', 'D', 'Turn right (D or →)', [0, 0, -1]],
  ['left', '⇤', '⇧A', 'Step left (Shift with A or ←)', [0, 1, 0]],
  ['back', '↓', 'S', 'Walk backwards (S or ↓)', [-0.7, 0, 0]],
  ['right', '⇥', '⇧D', 'Step right (Shift with D or →)', [0, -1, 0]],
];
const KEYS: Record<string, 'up' | 'down' | 'left' | 'right'> = {
  w: 'up', arrowup: 'up', s: 'down', arrowdown: 'down', a: 'left', arrowleft: 'left', d: 'right', arrowright: 'right',
};
const SPEEDS = [['Walk', [0.6, 0.25, 0.9]], ['Fast', [1.2, 0.4, 1.5]]] as const;
const ACTIONS = [
  ['jump', 'Jump', 'jump (J): crouch, push off, land. While it walks, it leaps'],
  ['sit', 'Sit', 'sit'],
  ['wave', 'Wave', 'wave: sit and wave a front paw'],
  ['lie', 'Lie down', 'lie'],
  ['stand', 'Stand', 'stand: get up, or stop walking'],
] as const;

export class DrivePad {
  private held = new Map<Way, number>();       // since when (performance.now())
  private buttons = new Map<Way, HTMLButtonElement>();
  private speeds: HTMLButtonElement[] = [];
  private speed = 0;
  private movesOnly = false;                   // a robot from the Playground: no jump, no poses
  private rolls = false;                       // on wheels: it can't step sideways
  private hint = document.createElement('div');
  private timer = 0;
  private stopping = 0;
  private queue: Promise<unknown> = Promise.resolve();

  constructor(private root: HTMLElement, private send: (line: string) => Promise<void> | void) {
    const button = (text: string, title: string, cls = '') => {
      const b = document.createElement('button');
      b.textContent = text;
      b.title = title;
      b.className = cls;
      return b;
    };
    const head = document.createElement('div');
    head.className = 'drive-head';
    const h = document.createElement('h2');
    h.textContent = 'Drive';
    const seg = document.createElement('div');
    seg.className = 'seg';
    SPEEDS.forEach(([name, v], i) => {
      const b = button(name, `${v[0]} m/s forward (F switches)`);
      b.addEventListener('click', () => this.setSpeed(i));
      this.speeds.push(b);
      seg.append(b);
    });
    head.append(h, seg);

    const pad = document.createElement('div');
    pad.className = 'drive-pad';
    for (const [way, text, key, title] of WAYS) {
      const b = button(text, title);
      b.dataset.way = way;
      const k = document.createElement('kbd');
      k.textContent = key;
      b.append(k);
      b.setAttribute('aria-label', title);
      b.addEventListener('pointerdown', (e) => {
        if (e.button !== 0) return;
        b.setPointerCapture(e.pointerId);
        this.press(way);
      });
      for (const end of ['pointerup', 'pointercancel', 'lostpointercapture'] as const) b.addEventListener(end, () => this.release(way));
      b.addEventListener('contextmenu', (e) => e.preventDefault());
      // Enter or Space on the focused button: a few steps
      b.addEventListener('click', (e) => {
        if (e.detail === 0) {
          this.press(way);
          this.release(way);
        }
      });
      this.buttons.set(way, b);
      pad.append(b);
    }
    const acts = document.createElement('div');
    acts.className = 'drive-acts';
    for (const [verb, text, title] of ACTIONS) {
      const b = button(text, title, verb === 'jump' ? 'run-btn' : 'ghost-btn');
      if (verb === 'jump') {
        const k = document.createElement('kbd');
        k.textContent = 'J';
        b.append(k);
      }
      b.addEventListener('click', () => this.act(verb));
      acts.append(b);
    }
    this.hint.className = 'drive-hint';
    root.append(head, pad, acts, this.hint);
    this.showSpeed();

    window.addEventListener('blur', () => this.releaseAll());
    document.addEventListener('visibilitychange', () => document.hidden && this.releaseAll());
    window.addEventListener('keyup', (e) => {
      const k = KEYS[e.key.toLowerCase()];
      if (k === 'up') this.release('forward');
      else if (k === 'down') this.release('back');
      else if (k === 'left') this.release('left', 'turn-left');
      else if (k === 'right') this.release('right', 'turn-right');
    });
  }

  /** True if the key was one of the pad's. */
  onKey(e: KeyboardEvent): boolean {
    if (this.root.hidden) return false;
    const key = e.key.toLowerCase();
    const k = KEYS[key];
    if (k) {
      if (!e.repeat) this.press(k === 'up' ? 'forward' : k === 'down' ? 'back' : e.shiftKey && !this.rolls ? k : `turn-${k}`);
    } else if (key === 'j' && !this.movesOnly) {
      if (!e.repeat) this.act('jump');
    } else if (key === 'f') {
      if (!e.repeat) this.setSpeed(1 - this.speed);
    } else {
      return false;
    }
    return true;
  }

  /** Shown for a scene whose controller has said that it can be driven. */
  update(s: State, model: Model) {
    if (!s.ctl.drives || !this.root.hidden) return;
    this.movesOnly = s.scene === PLAY_SCENE;
    this.rolls = this.movesOnly && model.bodies.some((b) => b.name.startsWith('wheel_'));   // made with Blocks
    this.root.classList.toggle('moves-only', this.movesOnly);
    this.root.classList.toggle('rolls', this.rolls);
    this.speeds[0].textContent = this.rolls ? 'Slow' : SPEEDS[0][0];
    this.hint.textContent = `Hold W A S D or the arrow keys.${this.rolls ? '' : ' Shift: sideways.'} F: faster.`;
    this.root.hidden = false;
  }

  close() {
    this.held.clear();
    this.showHeld();
    clearInterval(this.timer);
    clearTimeout(this.stopping);
    this.timer = this.stopping = 0;
    this.root.hidden = true;
  }

  /** In order, one at a time: a "stop" must not overtake the "walk" before it. */
  private post(line: string) {
    this.queue = this.queue.then(() => this.send(line));
  }

  private act(verb: string) {
    if (verb !== 'jump') this.held.clear();
    this.showHeld();
    clearTimeout(this.stopping);
    if (!this.held.size) {
      clearInterval(this.timer);
      this.timer = 0;
    }
    this.post(verb);
  }

  private press(way: Way) {
    clearTimeout(this.stopping);
    this.held.set(way, performance.now());
    this.showHeld();
    this.walk();
    this.timer ||= window.setInterval(() => this.walk(), RENEW_MS);
  }

  private release(...ways: Way[]) {
    let since = 0;
    for (const w of ways) {
      since = this.held.get(w) ?? since;
      this.held.delete(w);
    }
    if (!since) return;
    this.showHeld();
    if (this.held.size) {
      this.walk();
      return;
    }
    clearInterval(this.timer);
    this.timer = 0;
    clearTimeout(this.stopping);
    this.stopping = window.setTimeout(() => this.post('stop'), Math.max(0, TAP_MS - (performance.now() - since)));
  }

  private releaseAll() {
    this.release(...this.held.keys());
  }

  private walk() {
    const v = [0, 0, 0];
    const max = SPEEDS[this.speed][1];
    for (const [way, , , , share] of WAYS) if (this.held.has(way)) share.forEach((x, k) => { v[k] += x * max[k]; });
    this.post(`walk ${v.map((x) => Number(x.toFixed(2))).join(' ')} ${HOLD_S}`);
  }

  private showHeld() {
    for (const [way, b] of this.buttons) b.dataset.held = String(this.held.has(way));
  }

  private setSpeed(i: number) {
    this.speed = i;
    this.showSpeed();
    if (this.held.size) this.walk();
  }

  private showSpeed() {
    this.speeds.forEach((b, i) => b.setAttribute('aria-selected', String(i === this.speed)));
  }
}
