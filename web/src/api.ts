// The HTTP API served by mjweb (mjweb/mjweb.c) on QNX, and by host/mock_mjrt.py for development.
// Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.

export interface Body { id: number; name: string; parent: number; mass: number }
export interface Geom {
  id: number; name: string; body: number; type: string; group: number;
  size: number[]; pos: number[]; quat: number[]; rgba: number[];
}
export interface Model {
  name: string; mujoco: string; timestep: number;
  nq: number; nv: number; nu: number; nbody: number;
  bodies: Body[]; geoms: Geom[];
  actuators: { name: string; ctrlrange: number[] }[];
  keyframes: string[];
}
export interface MjEvent { seq: number; t: number; msg: string }
export interface Stats {
  rate_hz: number; ticks: number; overruns: number; missed: number; rejected: number;
  safe_engaged: number; watchdog_kills: number;
  step_us: [number, number, number]; jitter_us_max: number; hist: number[];
}
/** The stress test (mjrt/env.c). payload: the body that carries the load, -1 if the scene has none. */
export interface Env {
  payload: number; load: number; ramp: number;
  wind: number; wind_deg: number; gust: number; wind_now: number;
  floor: 'dry' | 'wet' | 'ice'; terrain: string; ambient: number; up: number; down: number;
  motor_c: number[]; motor_scale: number[];
}
export interface State {
  scene: string; tick: number; t: number; epoch: number; safe: number; forced: number; paused: number;
  ctl: { connected: number; pid: number; restarts: number; missed: number; drives: number };
  stats: Stats;
  env?: Env;
  xpos: number[]; xquat: number[]; qpos: number[]; ctrl: number[]; sensor: number[];
  events: MjEvent[];
}
export interface SystemInfo {
  sysname: string; release: string; version: string; machine: string; nodename: string; mock: boolean;
}

async function getJSON<T>(url: string): Promise<T> {
  const r = await fetch(url, { cache: 'no-store' });
  if (!r.ok) throw new Error(`${url}: HTTP ${r.status}`);
  return (await r.json()) as T;
}

async function getText(url: string): Promise<string> {
  const r = await fetch(url, { cache: 'no-store' });
  const body = await r.text();
  if (!r.ok) throw new Error(body.trim() || `HTTP ${r.status}`);
  return body;
}

async function send(method: 'POST' | 'PUT', url: string, body: string): Promise<void> {
  const r = await fetch(url, { method, body, headers: { 'Content-Type': 'text/plain' } });
  if (!r.ok) throw new Error((await r.text()).trim() || `HTTP ${r.status}`);
}
const post = (url: string, body: string) => send('POST', url, body);

export const PLAY_SCENE = 'playground';

/** The Playground's two files (mjweb -P): what mjrt and ctl_lua run. */
export type PlayFile = 'model.xml' | 'controller.lua';

const enc = encodeURIComponent;

export const api = {
  system: () => getJSON<SystemInfo>('/api/system'),
  scenes: () => getJSON<string[]>('/api/scenes'),
  model: (scene: string) => getJSON<Model>(`/api/s/${enc(scene)}/model.json`),
  file: (scene: string, file: string) => getText(`/api/s/${enc(scene)}/${enc(file)}`),
  /** One line written to /dev/mujoco/<scene>/cmd, e.g. "fault kill", "reset", "pause". */
  cmd: (scene: string, line: string) => post(`/api/s/${enc(scene)}/cmd`, line + '\n'),
  /** Force (N, world frame) on a body for `ms` milliseconds: /dev/mujoco/<scene>/push/<body>. */
  push: (scene: string, body: string, f: [number, number, number], ms: number) =>
    post(`/api/s/${enc(scene)}/push/${enc(body)}`, `${f.map((v) => v.toFixed(2)).join(' ')} ${ms}\n`),
  stream: (scene: string, hz: number) => new EventSource(`/api/s/${enc(scene)}/stream?hz=${hz}`),
  state: (scene: string) => getJSON<State>(`/api/s/${enc(scene)}/state`),
  playGet: (file: PlayFile) => getText(`/api/play/${file}`),
  /** model.xml is stored as the next model: "reload" on the playground's cmd file switches to it. */
  playPut: (file: PlayFile, text: string) => send('PUT', `/api/play/${file}`, text),
};

/** Parse the text of /dev/mujoco/<scene>/events ("#12    sim   14.886 s  wall   14.911 s  text"). */
export function parseEventsText(text: string): MjEvent[] {
  const out: MjEvent[] = [];
  for (const line of text.split('\n')) {
    const m = /^#(\d+)\s+sim\s+(-?[\d.]+) s\s+wall\s+[\d.]+ s\s+(.*)$/.exec(line);
    if (m) out.push({ seq: Number(m[1]), t: Number(m[2]), msg: m[3] });
  }
  return out;
}
