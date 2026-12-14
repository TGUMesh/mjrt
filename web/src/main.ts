// mjrt viewer: everything here talks to mjweb, which reads and writes /dev/mujoco on QNX.
// Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
import './style.css';
import { api, PLAY_SCENE, parseEventsText, type Env, type MjEvent, type Model, type State, type SystemInfo } from './api';
import { Histogram, Timeline, type Phase } from './charts';
import { icon, type IconName } from './icons';
import { Playground } from './playground';
import { Builder } from './builder';
import { Blocks } from './blocks/panel';
import { metaFor, playMeta, type SceneMeta } from './scenes';
import { StressPanel, downBanner } from './stress';
import { DrivePad } from './drive';
import { View3D } from './view3d';

const $ = <T extends HTMLElement = HTMLElement>(id: string) => document.getElementById(id) as T;
const nowS = () => performance.now() / 1000;
const fmtInt = (n: number) => n.toLocaleString('en-US');
const fmtUs = (us: number) =>
  us >= 1000 ? `${(us / 1000).toFixed(us >= 100000 ? 0 : 1)}<small>ms</small>` : `${us.toFixed(0)}<small>µs</small>`;

// ---------------------------------------------------------------------- state
let sys: SystemInfo | undefined;
let sceneNames: string[] = [];
let scene = '';
let model: Model | undefined;
let meta: SceneMeta = metaFor('');
let sse: EventSource | undefined;
let last: State | undefined;
let lastSeq = 0;
let lastSafeReason = '';
let prevPhase: Phase | null = null;
let prevRestarts = 0;
let recovered: { until: number; title: string; detail: string } | null = null;
let termFile = 'bodies';
let connection: 'connecting' | 'live' | 'lost' = 'connecting';

// ---------------------------------------------------------------------- widgets
const view = new View3D($<HTMLCanvasElement>('view'), $('stage'), $('drag-label'), (body, f) => {
  if (!model) return;
  const name = model.bodies[body]?.name;
  if (name) api.push(scene, name, f, 100).catch((e) => localEvent(`push failed: ${e.message}`));
});
const timeline = new Timeline($<HTMLCanvasElement>('timeline'), $('timeline-tip'));
const play = new Playground($('play-card'), {
  lastTick: () => (scene === PLAY_SCENE && last ? last.tick : 0),
  reselect: async () => {
    if (scene === PLAY_SCENE) await select(PLAY_SCENE, true);    // not if the user has left meanwhile
  },
});
new Builder($('builder'), play, () => void select('quadruped'));
const blocks = new Blocks($('blocks'), {
  files: () => play.files(),
  run: (xml, lua) => {
    const again = play.isRunning(xml, lua);
    void play.load(xml, lua).then((ok) => {
      if (ok && again) void send('reset');      // nothing to load: start it over
      $('view').focus();
    });
  },
  toggled: (open) => {
    document.body.classList.toggle('building', open);
    view.covered = open;
    for (const el of $('stage').children) if (el.id !== 'blocks') (el as HTMLElement).inert = open;
  },
});
$('btn-blocks').addEventListener('click', () => blocks.open());
const stress = new StressPanel($('stress'), (line) => send(line));
const drive = new DrivePad($('drive'), (line) => send(line));
let stressOpen = false;                    // the panel is built for the open scene
let fell: Env | null = null;               // the conditions at the moment the robot went down
let broke: { held: number; at: number } | null = null;    // from mjrt's "breaking point" event
const hist = new Histogram($<HTMLCanvasElement>('hist'), $('hist-tip'));
$('btn-camera').innerHTML = icon('camera');
$('btn-camera').addEventListener('click', () => view.resetCamera());

// ---------------------------------------------------------------------- header
function renderSystem() {
  const el = $('system');
  el.dataset.state = connection;
  el.replaceChildren();
  const dot = document.createElement('span');
  dot.className = 'dot';
  el.append(dot);
  if (!sys) {
    el.append('connecting…');
    return;
  }
  if (sys.mock) {
    const b = document.createElement('span');
    b.className = 'mock';
    b.textContent = 'MOCK';
    el.append(b, ` host stand-in (${sys.sysname} ${sys.release}), not QNX`);
  } else {
    const s = document.createElement('strong');
    s.textContent = `${sys.sysname} ${sys.release}`;
    el.append(s, ` ${sys.machine}`);
  }
  if (model) el.append(` · MuJoCo ${model.mujoco}`);
  if (connection === 'lost') el.append(' · connection lost, retrying');
}

function renderTabs() {
  const tabs = $('tabs');
  tabs.replaceChildren();
  sceneNames.forEach((name, i) => {
    const b = document.createElement('button');
    b.className = 'tab';
    b.setAttribute('role', 'tab');
    b.setAttribute('aria-selected', String(name === scene));
    b.textContent = metaFor(name).title;
    if (i < 9) {
      const k = document.createElement('kbd');
      k.textContent = String(i + 1);
      b.append(k);
    }
    b.addEventListener('click', () => select(name));
    tabs.append(b);
  });
}

// ---------------------------------------------------------------------- dock: faults and controls
interface DockItem { id: string; icon: IconName; label: string; key: string; tip: string; fault?: boolean; run: () => void }
const send = (line: string) => api.cmd(scene, line).catch((e) => localEvent(`"${line}" failed: ${e.message}`));
const DOCK: (DockItem | 'sep')[] = [
  { id: 'kill', icon: 'kill', label: 'Kill', key: 'K', fault: true, run: () => send('fault kill'),
    tip: 'SIGKILL the controller process. mjrt applies the safe action on the next tick; SLM restarts the controller.' },
  { id: 'hang', icon: 'hang', label: 'Hang', key: 'H', fault: true, run: () => send('fault hang'),
    tip: 'The controller stops answering. Missed deadlines trigger the safe action; the watchdog kills it after 250 ms.' },
  { id: 'nan', icon: 'nan', label: 'NaN', key: 'N', fault: true, run: () => send('fault nan'),
    tip: 'The controller sends NaN for 0.5 s. mjrt rejects every invalid command and holds the safe action.' },
  { id: 'crash', icon: 'crash', label: 'Crash', key: 'X', fault: true, run: () => send('fault crash'),
    tip: 'The controller segfaults (SIGSEGV). Same recovery as a kill.' },
  { id: 'escape', icon: 'escape', label: 'Escape', key: 'E', fault: true, run: () => send('fault escape'),
    tip: 'The controller tries to read files and open a network connection outside its security policy.' },
  'sep',
  { id: 'reset', icon: 'reset', label: 'Reset', key: 'R', run: () => send('reset'),
    tip: 'Reset the simulation to its start keyframe.' },
  { id: 'pause', icon: 'pause', label: 'Pause', key: 'Space', run: () => send(last?.paused ? 'resume' : 'pause'),
    tip: 'Pause or resume physics. Ticks keep running, so the controller stays in step.' },
  { id: 'safe', icon: 'safe', label: 'Safe mode', key: 'M', run: () => send(last?.forced ? 'safe off' : 'safe on'),
    tip: 'Force mjrt’s safe action on, as an operator would before approaching the robot.' },
];
const dockButtons = new Map<string, HTMLButtonElement>();

function buildDock() {
  const dock = $('dock');
  const tip = $('dock-tip');
  const label = document.createElement('span');
  label.className = 'group-label';
  label.textContent = 'Inject';
  dock.append(label);
  for (const item of DOCK) {
    if (item === 'sep') {
      const s = document.createElement('span');
      s.className = 'sep';
      dock.append(s);
      continue;
    }
    const b = document.createElement('button');
    if (item.fault) b.className = 'fault';
    b.innerHTML = `${icon(item.icon)}<span class="label-text"></span>`;
    b.querySelector('.label-text')!.textContent = item.label;
    b.setAttribute('aria-label', `${item.label} (${item.key})`);
    b.addEventListener('click', () => item.run());
    b.addEventListener('pointerenter', () => {
      tip.replaceChildren();
      const t = document.createElement('div');
      t.className = 'title';
      t.textContent = `${item.label}  `;
      const k = document.createElement('kbd');
      k.textContent = item.key;
      t.append(k);
      tip.append(t, document.createTextNode(item.tip));
      tip.hidden = false;
    });
    b.addEventListener('pointerleave', () => (tip.hidden = true));
    dockButtons.set(item.id, b);
    dock.append(b);
  }
}

function renderDock(s: State) {
  const connected = !!s.ctl.connected;
  for (const id of ['kill', 'hang', 'nan', 'crash', 'escape']) dockButtons.get(id)!.disabled = !connected;
  const pause = dockButtons.get('pause')!;
  pause.setAttribute('aria-pressed', String(!!s.paused));
  pause.querySelector('svg')!.outerHTML = icon(s.paused ? 'play' : 'pause');
  pause.querySelector('.label-text')!.textContent = s.paused ? 'Resume' : 'Pause';
  dockButtons.get('safe')!.setAttribute('aria-pressed', String(!!s.forced));
}

// ---------------------------------------------------------------------- events
type Kind = 'safe' | 'ok' | 'down' | 'fault' | 'push' | 'note' | 'info';
const KIND_ICON: Record<Kind, IconName> = {
  safe: 'warn', ok: 'ok', down: 'down', fault: 'crash', push: 'push', note: 'note', info: 'info',
};

function classify(msg: string): { kind: Kind; mark?: string } {
  if (msg.startsWith('SAFE ACTION ENGAGED')) return { kind: 'safe' };
  if (msg.startsWith('rejected')) return { kind: 'safe' };
  if (msg.startsWith('safe action released')) return { kind: 'ok' };
  if (msg.startsWith('controller connected')) return { kind: 'ok', mark: msg.includes('restarted') ? 'restart' : undefined };
  if (msg.startsWith('controller disconnected')) return { kind: 'down' };
  if (msg.startsWith('watchdog')) return { kind: 'down', mark: 'watchdog' };
  if (msg.startsWith('fault injection: SIGKILL')) return { kind: 'fault', mark: 'kill' };
  const f = /^command: fault (\w+)/.exec(msg);
  if (f) return { kind: 'fault', mark: f[1] === 'nan' ? 'NaN' : f[1] };
  if (msg.startsWith('push ')) return { kind: 'push', mark: 'push' };
  if (msg.startsWith('breaking point')) return { kind: 'down' };
  const down = /^DOWN: \D*([\d.]+ kg)?/.exec(msg);
  if (down) return { kind: 'down', mark: down[1] ? `down at ${down[1]}` : 'down' };
  if (msg.startsWith('UP:')) return { kind: 'ok', mark: 'up' };
  if (/^motor \S+ (hot|nearly)/.test(msg)) return { kind: 'safe' };
  if (msg.startsWith('reset')) return { kind: 'info', mark: 'reset' };
  if (msg.startsWith('controller says')) return { kind: 'note' };
  return { kind: 'info' };
}

function appendEvent(e: MjEvent, live: boolean, kindOverride?: Kind) {
  const list = $('events');
  const dragged = /^command: (load|wind|heat) [\d.]/.exec(e.msg)?.[0].slice(0, -1);
  const newest = list.lastElementChild as HTMLElement | null;
  if (live && dragged && newest?.dataset.dragged === dragged) newest.remove();   // one line per slider drag
  const atBottom = list.scrollHeight - list.scrollTop - list.clientHeight < 24;
  const { kind, mark } = kindOverride ? { kind: kindOverride, mark: undefined } : classify(e.msg);
  const li = document.createElement('li');
  li.dataset.kind = kind;
  if (dragged) li.dataset.dragged = dragged;
  if (live) li.className = 'fresh';
  const time = document.createElement('time');
  time.textContent = Number.isFinite(e.t) ? e.t.toFixed(3) : '';
  const ico = document.createElement('span');
  ico.className = 'ico';
  ico.innerHTML = icon(KIND_ICON[kind]);
  const msg = document.createElement('span');
  msg.className = 'msg';
  msg.textContent = e.msg;
  li.append(time, ico, msg);
  list.append(li);
  while (list.children.length > 300) list.firstElementChild!.remove();
  if (atBottom || !live) list.scrollTop = list.scrollHeight;
  if (e.msg.startsWith('SAFE ACTION ENGAGED: ')) lastSafeReason = e.msg.slice('SAFE ACTION ENGAGED: '.length);
  if (live && mark) timeline.mark(nowS(), mark);
}

function localEvent(text: string) {
  appendEvent({ seq: 0, t: NaN, msg: `viewer: ${text}` }, true, 'fault');
}

// ---------------------------------------------------------------------- per-state rendering
function phaseOf(s: State): Phase {
  if (!s.ctl.connected) return 'down';
  if (s.safe) return 'safe';
  if (s.paused) return 'paused';
  return 'ok';
}

let bannerKey = '';
function renderBanner(s: State, phase: Phase) {
  const t = nowS();
  if (prevPhase && prevPhase !== 'ok' && prevPhase !== 'paused' && phase === 'ok') {
    const restarted = s.ctl.restarts > prevRestarts;
    recovered = {
      until: t + 2.5,
      title: restarted ? 'Controller restarted' : 'Back in control',
      detail: restarted
        ? `${meta.controller} is back as pid ${s.ctl.pid} (restart ${s.ctl.restarts}) and has taken over again.`
        : `${meta.controller} is sending valid commands again.`,
    };
  }
  if (phase !== 'ok') recovered = null;
  prevPhase = phase;
  prevRestarts = s.ctl.restarts;

  let kind = '', ic: IconName = 'info', title = '', detail = '';
  if (phase === 'down') {
    kind = 'down'; ic = 'down'; title = 'Controller down';
    detail = `On the next tick mjrt ${meta.safeVerb}. Waiting for the controller to restart.`;
  } else if (phase === 'safe') {
    kind = 'safe'; ic = 'warn'; title = 'Safe action';
    const why = s.forced ? 'forced by the operator' : lastSafeReason || 'the controller is not in control';
    detail = `${why.charAt(0).toUpperCase()}${why.slice(1)}. mjrt ${meta.safeVerb}.`;
  } else if (phase === 'paused') {
    kind = 'paused'; ic = 'pause'; title = 'Paused';
    detail = 'Physics is frozen. The tick keeps running, so the controller stays in step.';
  } else if (s.env?.down) {
    kind = 'down'; ic = 'down';
    ({ title, detail } = downBanner(fell ?? s.env, broke));
  } else if (recovered && t < recovered.until) {
    kind = 'ok'; ic = 'ok'; title = recovered.title; detail = recovered.detail;
  }
  const key = `${kind}|${title}|${detail}`;
  if (key === bannerKey) return;
  bannerKey = key;
  const b = $('banner');
  if (!kind) {
    b.hidden = true;
    return;
  }
  b.dataset.kind = kind;
  b.innerHTML = `<span class="badge">${icon(ic)}</span><div><div class="title"></div><div class="detail"></div></div>`;
  b.querySelector('.title')!.textContent = title;
  b.querySelector('.detail')!.textContent = detail;
  b.hidden = false;
  b.style.animation = 'none';
  void b.offsetWidth;                      // restart the entrance animation
  b.style.animation = '';
}

function renderController(s: State, phase: Phase) {
  const st = $('ctl-status');
  st.dataset.state = phase === 'paused' ? 'ok' : phase;
  const ic: IconName = phase === 'down' ? 'down' : phase === 'safe' ? 'warn' : 'ok';
  const text = phase === 'down' ? 'Not running' : phase === 'safe' ? 'Overridden' : 'In control';
  st.innerHTML = icon(ic);
  st.append(text);
  $('ctl-pid').textContent = s.ctl.connected ? `pid ${s.ctl.pid}` : 'no process';
  $('ctl-restarts').textContent = fmtInt(s.ctl.restarts);
  $('ctl-missed').textContent = fmtInt(s.ctl.missed);
}

function renderLoop(s: State) {
  const st = s.stats;
  $('t-rate').innerHTML = `${Math.round(st.rate_hz)}<small>Hz</small>`;
  const [avg, max] = [st.step_us[1], st.step_us[2]];
  $('t-step').innerHTML = max < 1000
    ? `${avg.toFixed(0)} / ${max.toFixed(0)}<small>µs</small>`
    : `${fmtUs(avg)} / ${fmtUs(max)}`;
  $('loop-sub').textContent = `${fmtInt(st.ticks)} ticks`;
  $('c-overruns').textContent = fmtInt(st.overruns);
  $('c-missed').textContent = fmtInt(st.missed);
  $('c-rejected').textContent = fmtInt(st.rejected);
  $('c-safe').textContent = fmtInt(st.safe_engaged);
  $('c-watchdog').textContent = fmtInt(st.watchdog_kills);
  $('c-jitter').innerHTML = fmtUs(st.jitter_us_max);
  hist.set(st.hist);
}

function onState(s: State) {
  last = s;
  view.update(s);
  if (model && !stressOpen) {
    stressOpen = true;
    stress.open(model, s);
  }
  stress.update(s);
  if (model) drive.update(s, model);
  if (!s.env?.down) broke = fell = null;
  else fell ??= s.env;
  if (model) timeline.push(nowS(), meta.signal.value(s, model), phaseOf(s));
  for (const e of s.events) {
    if (e.seq > lastSeq) {
      appendEvent(e, true);
      lastSeq = e.seq;
      const b = /^breaking point: held ([\d.]+) kg, down at ([\d.]+) kg/.exec(e.msg);
      if (b && s.env?.down) broke = { held: Number(b[1]), at: Number(b[2]) };
      if (scene === PLAY_SCENE) play.onEvent(e.msg);
      const goal = /^controller says: lua: (Finished in [\d.]+ s)/.exec(e.msg);       // the finish gate of Blocks
      if (goal) recovered = { until: nowS() + 6, title: goal[1], detail: 'Press R to go back to the start and try again.' };
    }
  }
}

// ---------------------------------------------------------------------- /dev/mujoco terminal
const FILES = ['bodies', 'env', 'qpos', 'qvel', 'ctrl', 'sensordata', 'stats', 'events', 'info'];
function buildTerm() {
  const seg = $('term-files');
  for (const f of FILES) {
    const b = document.createElement('button');
    b.textContent = f;
    b.setAttribute('role', 'tab');
    b.addEventListener('click', () => {
      termFile = f;
      seg.querySelectorAll('button').forEach((x) => x.setAttribute('aria-selected', String(x === b)));
      pollTerm();
    });
    b.setAttribute('aria-selected', String(f === termFile));
    seg.append(b);
  }
}

let termBusy = false;
async function pollTerm() {
  // not while the card is hidden (the Playground and narrow screens hide it)
  if (!scene || termBusy || document.hidden || $('term').offsetParent === null) return;
  termBusy = true;
  const pre = $('term');
  const prompt = document.createElement('span');
  prompt.className = 'prompt';
  prompt.textContent = sys?.mock ? 'mock$ ' : '# ';
  const cmd = document.createElement('span');
  cmd.className = 'cmd';
  cmd.textContent = `cat /dev/mujoco/${scene}/${termFile}\n`;
  try {
    let text = await api.file(scene, termFile);
    if (termFile === 'events') text = text.split('\n').slice(-40).join('\n');
    pre.replaceChildren(prompt, cmd, document.createTextNode(text));
    if (termFile === 'events') pre.scrollTop = pre.scrollHeight;
  } catch (e) {
    const err = document.createElement('span');
    err.className = 'err';
    err.textContent = `cat: ${(e as Error).message}\n`;
    pre.replaceChildren(prompt, cmd, err);
  } finally {
    termBusy = false;
  }
}

// ---------------------------------------------------------------------- scenes
async function select(name: string, force = false) {
  if (name === scene && !force) return;
  scene = name;
  location.hash = name;
  meta = metaFor(name);
  sse?.close();
  last = undefined;
  lastSeq = 0;
  lastSafeReason = '';
  prevPhase = null;
  recovered = null;
  bannerKey = '';
  $('banner').hidden = true;
  stress.close();
  drive.close();
  stressOpen = false;
  broke = fell = null;
  $('events').replaceChildren();
  renderTabs();
  const isPlay = name === PLAY_SCENE;
  document.body.classList.toggle('play', isPlay);
  $('play-card').hidden = !isPlay;
  $('btn-blocks').hidden = !isPlay;
  if (!isPlay) blocks.close();
  if (isPlay) void play.open();

  model = await api.model(name);
  if (name !== scene) return;               // the user switched again meanwhile
  if (isPlay) meta = playMeta(model);
  view.load(model, meta);
  timeline.configure(meta.signal);
  $('scene-title').textContent = meta.title;
  const mass = model.bodies.reduce((a, b) => a + b.mass, 0);
  $('scene-sub').textContent =
    `${model.name} · ${mass.toFixed(mass < 10 ? 2 : 1)} kg · ${model.nu} motor${model.nu === 1 ? '' : 's'} · ` +
    `dt ${model.timestep * 1000} ms`;
  $('chart-title').textContent = `${meta.signal.title}, last 20 s`;
  $('ctl-exe').textContent = meta.controller;
  $('ctl-desc').textContent = meta.description;
  $('ctl-safe').textContent = meta.safeShort;
  $('ctl-safe').title = `If the controller fails, mjrt applies: ${meta.safeAction}`;
  $('loop-note').textContent = sys?.mock
    ? 'MOCK: a Python thread on the host. These numbers say nothing about QNX.'
    : 'mjrt’s own loop, timed with ClockCycles() in this VM. Not a benchmark of QNX. Exact counts: the stats file.';
  renderSystem();

  try {
    for (const e of parseEventsText(await api.file(name, 'events'))) {
      appendEvent(e, false);
      lastSeq = Math.max(lastSeq, e.seq);
    }
  } catch {
    /* history is optional */
  }

  sse = api.stream(name, 60);
  sse.onopen = () => {
    connection = 'live';
    renderSystem();
  };
  sse.onerror = () => {
    connection = 'lost';
    renderSystem();
  };
  sse.onmessage = (ev) => {
    if (connection !== 'live') {
      connection = 'live';
      renderSystem();
    }
    try {
      onState(JSON.parse(ev.data) as State);
    } catch {
      /* a torn frame: skip it */
    }
  };
  pollTerm();
}

// ---------------------------------------------------------------------- loops
let frame = 0;
function animate() {
  requestAnimationFrame(animate);
  if (last) {
    $('sim-time').textContent = `${last.t.toFixed(3)} s`;
    $('sim-tick').textContent = fmtInt(last.tick);
  }
  if (frame++ % 2 === 0) timeline.draw(nowS());
}

setInterval(() => {
  if (!last) return;
  const phase = phaseOf(last);
  renderBanner(last, phase);
  renderController(last, phase);
  renderDock(last);
}, 100);
setInterval(() => last && renderLoop(last), 250);
setInterval(pollTerm, 300);

window.addEventListener('keydown', (e) => {
  if (blocks.isOpen) return;                // it has its own keys (blocks/panel.ts)
  const at = e.target as HTMLElement;
  if (e.ctrlKey || e.metaKey || e.altKey || at.closest('input:not([type="range"]),textarea,select,.cm-editor')) return;
  if (at.matches('input') && !/^[a-z]$/i.test(e.key)) return;     // arrows and Space belong to a focused slider
  if (drive.onKey(e)) {
    e.preventDefault();
    return;
  }
  const k = e.key.toLowerCase();
  const byKey: Record<string, string> = { k: 'kill', h: 'hang', n: 'nan', x: 'crash', e: 'escape', r: 'reset', ' ': 'pause', m: 'safe' };
  const id = byKey[k];
  if (id) {
    const item = DOCK.find((d) => d !== 'sep' && d.id === id) as DockItem | undefined;
    const btn = dockButtons.get(id);
    if (item && btn && !btn.disabled) {
      item.run();
      e.preventDefault();
    }
  } else if (k === 'c') {
    view.resetCamera();
  } else if (/^[1-9]$/.test(k) && sceneNames[Number(k) - 1]) {
    select(sceneNames[Number(k) - 1]);
  }
});

// ---------------------------------------------------------------------- boot
async function boot() {
  buildDock();
  buildTerm();
  animate();
  try {
    sys = await api.system();
  } catch {
    sys = undefined;
  }
  renderSystem();
  sceneNames = orderScenes(await api.scenes());
  const want = decodeURIComponent(location.hash.slice(1));
  await select(sceneNames.includes(want) ? want : sceneNames[0]);
  // scenes come and go (scripts/run-own.sh starts one, the playground restarts): keep the tabs current
  setInterval(async () => {
    if (document.hidden) return;
    try {
      const found = await api.scenes();
      const names = orderScenes(found.includes(scene) || !scene ? found : [...found, scene]);   // the open one stays
      if (names.join() !== sceneNames.join()) {
        sceneNames = names;
        renderTabs();
      }
    } catch {
      /* mjweb unreachable: the stream shows that */
    }
  }, 3000);
}

function orderScenes(names: string[]): string[] {
  const preferred = ['quadruped', 'cartpole', PLAY_SCENE];
  return [...preferred.filter((n) => names.includes(n)), ...names.filter((n) => !preferred.includes(n)).sort()];
}

boot().catch((e) => {
  connection = 'lost';
  renderSystem();
  localEvent(`cannot reach mjweb: ${(e as Error).message}`);
});

