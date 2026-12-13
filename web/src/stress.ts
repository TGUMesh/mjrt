// The stress test panel: weight on the robot, wind, floor, rough ground and motor heat. Everything here is a
// line written to /dev/mujoco/<scene>/cmd; the physics is mjrt's (mjrt/env.c).
// Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
import type { Env, Model, State } from './api';
import { TERRAIN } from './scenes';

const T_WARN = 90;          // mjrt limits the torque of a motor hotter than this (C)
const T_CUT = 130;          // and gives it none here
const T_FROM = 25;          // the bars start at room temperature

const FLOORS = [['dry', 'Dry'], ['wet', 'Wet'], ['ice', 'Ice']] as const;
const DIRECTIONS = [[90, 'From the side'], [0, 'From behind']] as const;

/** A slider that writes while it is dragged (at most four times a second) and otherwise follows
 *  what QNX reports, so two viewers, or the shell, can drive the same scene. */
class Slider {
  private input = document.createElement('input');
  private out = document.createElement('output');
  private hold = 0;          // performance.now() until which the user's value wins
  private timer = 0;

  constructor(
    parent: HTMLElement, label: string, max: number, private format: (v: number) => string,
    private write: (v: number) => void,
  ) {
    const row = document.createElement('label');
    row.className = 'row';
    const name = document.createElement('span');
    name.textContent = label;
    Object.assign(this.input, { type: 'range', min: '0', max: String(max), step: '1', value: '0' });
    row.append(name, this.out, this.input);
    parent.append(row);
    this.input.addEventListener('input', () => {
      this.show(this.value);
      this.hold = performance.now() + 900;
      this.timer ||= window.setTimeout(() => this.send(), 250);
    });
    this.input.addEventListener('change', () => this.send());
    // after a drag, the arrow keys drive the robot again instead of moving the slider
    this.input.addEventListener('pointerup', () => this.input.blur());
    this.show(0);
  }

  private get value() { return Number(this.input.value); }

  private send() {
    if (!this.timer) return;                 // 'change' after the last timed write
    clearTimeout(this.timer);
    this.timer = 0;
    this.hold = performance.now() + 900;
    this.write(this.value);
  }

  private show(v: number) { this.out.textContent = this.format(v); }

  sync(v: number) {
    if (performance.now() < this.hold) return;
    if (Math.abs(this.value - v) >= 0.5) this.input.value = String(Math.round(v));
    this.show(v);
  }
}

export class StressPanel {
  private load: Slider;
  private wind: Slider;
  private heat: Slider;
  private ramp: HTMLButtonElement;
  private knee: HTMLButtonElement;
  private clear: HTMLButtonElement;
  private floors = new Map<string, HTMLButtonElement>();
  private groundRow: HTMLElement;
  private grounds = new Map<string, HTMLButtonElement>();
  private directions = new Map<number, HTMLButtonElement>();
  private deg = 90;
  private motors: HTMLElement;
  private bars: { fill: HTMLElement; text: HTMLElement; cell: HTMLElement }[] = [];
  private env?: Env;

  constructor(private root: HTMLElement, private send: (line: string) => Promise<void> | void) {
    const el = <K extends keyof HTMLElementTagNameMap>(tag: K, cls: string, text = '') => {
      const e = document.createElement(tag);
      e.className = cls;
      e.textContent = text;
      return e;
    };
    const button = (cls: string, text: string, title: string, run: () => void) => {
      const b = el('button', cls, text);
      b.title = title;
      b.addEventListener('click', run);
      return b;
    };
    const head = el('div', 'stress-head');
    this.clear = button('ghost-btn', 'Clear', 'env clear, reset: no load, no wind, a dry and flat floor, cool motors, and the robot stands up', () => this.clearAll());
    head.append(el('h2', '', 'Stress test'), this.clear);

    const body = el('div', 'stress-body');
    this.load = new Slider(body, 'Weight on its back', 30, (v) => `${v.toFixed(1)} kg`, (v) => this.send(`load ${v}`));
    this.ramp = button('run-btn', 'Add weight until it breaks', 'load ramp 1: one more kilogram every second',
      () => this.send(this.env?.ramp ? 'load ramp 0' : 'load ramp 1'));
    body.append(this.ramp);
    this.wind = new Slider(body, 'Wind', 30, (v) => `${v.toFixed(0)} m/s`, (v) => this.send(`wind ${v} ${this.deg} 0.5`));
    const dir = el('div', 'seg');
    for (const [deg, text] of DIRECTIONS) {
      const b = button('', text, `Wind towards ${deg}° in the world frame`, () => {
        this.deg = deg;
        this.send(`wind ${(this.env?.wind ?? 0).toFixed(0)} ${deg} 0.5`);
      });
      this.directions.set(deg, b);
      dir.append(b);
    }
    body.append(dir);
    const floorRow = el('div', 'row');
    const seg = el('div', 'seg');
    for (const [id, text] of FLOORS) {
      const b = button('', text, `floor ${id}: friction coefficient ${id === 'dry' ? 'from the model' : id === 'wet' ? '0.5' : '0.1'}`,
        () => this.send(`floor ${id}`));
      this.floors.set(id, b);
      seg.append(b);
    }
    floorRow.append(el('span', '', 'Floor'), seg);
    body.append(floorRow);
    this.groundRow = el('div', 'row');
    body.append(this.groundRow);
    this.heat = new Slider(body, 'Air temperature', 60, (v) => `${v.toFixed(0)} °C`, (v) => this.send(`heat ${v}`));

    this.motors = el('div', 'motors');
    body.append(this.motors);
    const foot = el('div', 'stress-foot');
    this.knee = button('ghost-btn', 'Break a knee', '', () => this.toggleKnee());
    foot.append(button('ghost-btn', 'Storm', 'storm: gusts around 15 m/s from the side and a wet floor', () => this.send('storm')), this.knee);
    body.append(foot);
    root.append(head, body);
  }

  /** Shows the panel if this scene's mjrt has a body that can carry weight (-B). */
  open(model: Model, s: State) {
    this.root.hidden = !(s.env && s.env.payload > 0);
    this.bars = [];
    this.motors.replaceChildren();
    if (this.root.hidden) return;
    this.openGrounds(model.bodies.filter((b) => b.name.startsWith(TERRAIN)).map((b) => b.name.slice(TERRAIN.length)));
    const label = document.createElement('div');
    label.className = 'motors-label';
    label.textContent = 'Motor temperature, °C';
    this.motors.append(label);
    for (const a of model.actuators) {
      const cell = document.createElement('div');
      cell.className = 'motor';
      cell.title = a.name;
      cell.innerHTML = '<span class="name"></span><b></b><i><u></u></i>';
      cell.querySelector('.name')!.textContent = a.name.replace(/_/g, ' ').replace('abduction', 'side').replace('hip pitch', 'hip');
      this.motors.append(cell);
      this.bars.push({ fill: cell.querySelector('u')!, text: cell.querySelector('b')!, cell });
    }
  }

  private openGrounds(names: string[]) {
    this.grounds.clear();
    this.groundRow.hidden = !names.length;
    const label = document.createElement('span');
    label.textContent = 'Ground';
    const seg = document.createElement('div');
    seg.className = 'seg';
    for (const id of ['flat', ...names]) {
      const b = document.createElement('button');
      b.textContent = id[0].toUpperCase() + id.slice(1);
      b.title = id === 'flat' ? 'terrain flat: only the floor' : `terrain ${id}: in front of the robot, whichever way it faces`;
      b.addEventListener('click', () => this.send(`terrain ${id}`));
      this.grounds.set(id, b);
      seg.append(b);
    }
    this.groundRow.replaceChildren(label, seg);
  }

  close() {
    this.root.hidden = true;
    this.env = undefined;
  }

  update(s: State) {
    const e = s.env;
    if (!e || this.root.hidden) return;
    this.env = e;
    this.load.sync(e.load);
    this.wind.sync(e.wind);
    this.heat.sync(e.ambient);
    if (e.wind > 0) this.deg = e.wind_deg;
    for (const [id, b] of this.floors) b.setAttribute('aria-selected', String(id === e.floor));
    for (const [id, b] of this.grounds) b.setAttribute('aria-selected', String(id === e.terrain));
    for (const [deg, b] of this.directions) b.setAttribute('aria-selected', String(deg === this.deg));
    this.ramp.textContent = e.ramp ? 'Stop adding weight' : 'Add weight until it breaks';
    this.ramp.disabled = !e.ramp && !e.up;
    this.knee.textContent = e.motor_scale.some((x) => x < 1) ? 'Repair the knee' : 'Break a knee';
    this.knee.title = `motor ${this.kneeName}: that motor gives no torque`;
    this.clear.textContent = e.down ? 'Clear and stand up' : 'Clear';
    this.bars.forEach(({ fill, text, cell }, i) => {
      const t = e.motor_c[i];
      const dead = e.motor_scale[i] === 0;
      text.textContent = dead ? 'off' : t.toFixed(0);
      fill.style.width = `${Math.min(100, Math.max(0, ((t - T_FROM) / (T_CUT - T_FROM)) * 100))}%`;
      cell.dataset.level = dead ? 'dead' : t >= T_CUT - 15 ? 'cut' : t >= T_WARN ? 'hot' : 'ok';
    });
  }

  private kneeName = 'FL_knee';

  private toggleKnee() {
    const broken = this.env?.motor_scale.some((x) => x < 1);
    this.send(`motor ${this.kneeName} ${broken ? 1 : 0}`);
  }

  private async clearAll() {
    await this.send('env clear');
    await this.send('reset');
  }
}

/** Banner text for a robot that is down because of the stress test. */
export function downBanner(e: Env, broke: { held: number; at: number } | null): { title: string; detail: string } {
  const clear = 'Clear and stand up starts over.';
  if (broke) {
    return {
      title: `Broke at ${broke.at.toFixed(1)} kg`,
      detail: `It held ${broke.held.toFixed(1)} kg. The controller is never told about the weight, and the hind legs gave way. ${clear}`,
    };
  }
  if (e.motor_scale.some((x) => x < 1)) return { title: 'Down with a dead motor', detail: `The controller has no plan for a missing knee. ${clear}` };
  if (e.load > 0) return { title: `Down under ${e.load.toFixed(1)} kg`, detail: `The hind legs gave way. ${clear}` };
  if (e.wind > 0) return { title: 'Blown over', detail: `Gusts around ${e.wind.toFixed(0)} m/s. Standing still, it does not step to catch itself. ${clear}` };
  if (e.terrain !== 'flat') return { title: 'It lost its footing', detail: `It has no map and no camera: it feels the ground only with its feet. ${clear}` };
  return { title: 'The robot is down', detail: 'Reset starts over.' };
}
