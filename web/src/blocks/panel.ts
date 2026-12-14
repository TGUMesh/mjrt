// Blocks: build a robot and an obstacle course out of ready-made blocks, then run them on QNX.
// Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
//
// This is the panel around the canvas: the list of blocks, the settings of the selected one, undo,
// and the checks. The design becomes the Playground's model.xml and controller.lua (design.ts,
// lua.ts), and from there it takes the same way to QNX as code that was typed in.
import { BlocksCanvas, type Hit } from './canvas.ts';
import {
  BODIES, COLORS, ITEMS, PARTS, SWING, changeBody, changePart, check, clean, count, fromXml, isLoose, itemProblem,
  movePart, newPart, partProblem, placeItem, placePart, reachHint, sides, sizes, slope, toXml, turnPart, weigh, withChildren,
  type Axis, type BodySize, type Design, type Item, type ItemKind, type Knob, type Part, type PartKind,
} from './design.ts';
import { toLua } from './lua.ts';
import { STARTERS } from './starters.ts';

const DRAFT = 'mjrt-blocks';
const PART_ORDER: PartKind[] = ['wheel', 'caster', 'leg', 'hinge', 'box', 'cylinder', 'ball'];
const ITEM_ORDER: ItemKind[] = ['ramp', 'platform', 'step', 'bump', 'tiles', 'wall', 'pole', 'crate', 'football', 'finish'];

// Simple pictures of the blocks (24x24, stroked).
const PICTURE: Record<PartKind | ItemKind, string> = {
  wheel: '<circle cx="12" cy="12" r="8"/><circle cx="12" cy="12" r="3"/>',
  caster: '<path d="M12 4v7"/><circle cx="12" cy="15.5" r="4.5"/>',
  leg: '<path d="M4 9h4l6-4 5 14"/><circle cx="19" cy="19.5" r="1.4"/>',
  hinge: '<rect x="4" y="13" width="9" height="7" rx="1.5"/><path d="M8.5 13L17 5"/><path d="M14 13.5a7 7 0 0 0 4.5-4"/>',
  box: '<path d="M4 8l8-4 8 4v8l-8 4-8-4z"/><path d="M4 8l8 4 8-4M12 12v8"/>',
  cylinder: '<ellipse cx="12" cy="6" rx="6" ry="2.5"/><path d="M6 6v12c0 1.4 2.7 2.5 6 2.5s6-1.1 6-2.5V6"/>',
  ball: '<circle cx="12" cy="12" r="8"/><path d="M4 12c2.5 2.6 13.5 2.6 16 0"/>',
  ramp: '<path d="M3 18L20 7v11z"/>',
  platform: '<path d="M3 10h18v8H3z"/>',
  step: '<path d="M3 18h18M7 18v-4h10v4"/>',
  bump: '<path d="M3 18h18M6 18c1.5-6 10.5-6 12 0"/>',
  tiles: '<path d="M3 18v-4h6v4zM9 18v-7h6v7zM15 18v-5h6v5z"/>',
  wall: '<path d="M4 6h16v12H4zM4 12h16M10 6v6M14 12v6"/>',
  pole: '<path d="M12 4v14M8 18.5h8"/>',
  crate: '<rect x="5" y="6" width="13" height="13" rx="1"/><path d="M5 6l13 13M18 6L5 19"/>',
  football: '<circle cx="12" cy="12" r="7.5"/><path d="M12 8l3.5 2.5-1.3 4H9.8l-1.3-4z"/>',
  finish: '<path d="M5 20V5h14v15M5 9h14M9.5 5v4M14.5 5v4"/>',
};

/** A block in hand. turned: the user has turned it (or it is a copy), so it keeps its direction. */
type Tool = { part: ReturnType<typeof newPart> } | { item: Pick<Item, 'kind' | 'yaw' | 'size'>; turned: boolean };

const cm = (v: number) => `${Math.round(v * 1000) / 10} cm`;
const clone = <T>(v: T): T => JSON.parse(JSON.stringify(v)) as T;

function h<K extends keyof HTMLElementTagNameMap>(tag: K, cls = '', text = ''): HTMLElementTagNameMap[K] {
  const e = document.createElement(tag);
  if (cls) e.className = cls;
  if (text) e.textContent = text;
  return e;
}

export class Blocks {
  private design: Design = STARTERS.rover.make();
  private past: string[] = [];
  private future: string[] = [];
  private lastEdit = { key: '', at: 0 };
  private selected: number | null = null;
  private tool: Tool | null = null;
  private inHand: Item | null = null;              // its ghost, as it is shown now
  private tab: 'robot' | 'course' = 'robot';
  private mirror = true;
  private moving: { id: number; dx: number; dy: number; started: boolean; to: Design | null } | null = null;
  private loaded = false;
  private canvas!: BlocksCanvas;                   // made when it is first opened: it has its own WebGL context
  private view = h('canvas');

  private list = h('div', 'bl-list');
  private hints: (() => void)[] = [];              // what the list says depends on the robot
  private tabs = new Map<'robot' | 'course', HTMLButtonElement>();
  private inspector = h('div', 'bl-inspector');
  private findings = h('div', 'bl-findings');
  private facts = h('div', 'bl-facts');
  private hint = h('div', 'bl-hint');
  private question = h('div', 'bl-question');
  private undoBtn = h('button', 'ghost-btn', 'Undo');
  private redoBtn = h('button', 'ghost-btn', 'Redo');
  private runBtn = h('button', 'run-btn', 'Run on QNX');
  private start = h('select');

  constructor(
    private root: HTMLElement,
    private hooks: {
      /** What is in the Playground's editor; example: nobody's own work. */
      files: () => { model: string; code: string; example: boolean; busy: boolean };
      run: (model: string, code: string) => void;
      toggled: (open: boolean) => void;
    },
  ) {
    const head = h('div', 'bl-head');
    this.start.setAttribute('aria-label', 'Start from a design');
    this.start.addEventListener('change', () => this.startFrom(this.start.value));
    this.undoBtn.title = 'Undo (Ctrl+Z)';
    this.redoBtn.title = 'Redo (Ctrl+Y)';
    this.undoBtn.addEventListener('click', () => this.undo());
    this.redoBtn.addEventListener('click', () => this.redo());
    const pair = h('label', 'bl-check');
    const box = h('input');
    box.type = 'checkbox';
    box.checked = this.mirror;
    box.setAttribute('aria-label', 'Both sides');
    box.addEventListener('change', () => (this.mirror = box.checked));
    pair.title = 'Put a second one on the other side of the robot. Wheels and legs always come in pairs.';
    pair.append(box, 'Both sides');
    const back = h('button', 'ghost-btn', 'Back to live view');
    back.addEventListener('click', () => this.close());
    this.runBtn.title = 'Make the model and its controller, and run them on QNX (Ctrl+Enter)';
    this.runBtn.addEventListener('click', () => this.run());
    head.append(h('h2', '', 'Build with blocks'), this.start, this.undoBtn, this.redoBtn, pair, h('span', 'bl-space'), back, this.runBtn);

    const left = h('div', 'bl-left');
    const seg = h('div', 'seg');
    seg.setAttribute('role', 'tablist');
    for (const [id, name] of [['robot', 'Robot'], ['course', 'Course']] as const) {
      const b = h('button', '', name);
      b.setAttribute('role', 'tab');
      b.addEventListener('click', () => this.showTab(id, true));
      this.tabs.set(id, b);
      seg.append(b);
    }
    left.append(seg, this.list);

    const middle = h('div', 'bl-view');
    this.view.setAttribute('aria-label', 'Block canvas');
    this.question.hidden = true;
    this.hint.setAttribute('role', 'status');
    middle.append(this.view, this.hint, this.question);

    const right = h('div', 'bl-right');
    this.findings.setAttribute('aria-live', 'polite');
    right.append(this.inspector, this.findings, this.facts);
    root.append(head, left, middle, right);

    window.addEventListener('keydown', (e) => this.onKey(e));
  }

  get isOpen(): boolean {
    return !this.root.hidden;
  }

  open() {
    if (this.isOpen) return;
    if (!this.loaded) {
      this.loaded = true;
      this.setupCanvas();
      this.design = this.draft() ?? fromXml(this.hooks.files().model) ?? STARTERS.rover.make();
    }
    this.listStarts();
    this.root.hidden = false;
    this.hooks.toggled(true);
    this.canvas.show(true);
    this.showTab(this.tab, true);
  }

  close() {
    if (!this.isOpen) return;
    this.canvas.stop(true);
    this.setTool(null);
    this.question.hidden = true;
    this.root.hidden = true;
    this.canvas.show(false);
    this.hooks.toggled(false);
  }

  // ------------------------------------------------------------------ the design and its history
  private draft(): Design | null {
    try {
      return clean(JSON.parse(localStorage.getItem(DRAFT) ?? 'null'));
    } catch {
      return null;
    }
  }

  /** Every change goes through here. Changes with the same key in quick succession are one undo step. */
  private edit(change: (d: Design) => void, key = '') {
    const before = JSON.stringify(this.design);
    change(this.design);
    if (JSON.stringify(this.design) === before) return;
    const now = performance.now();
    if (!key || key !== this.lastEdit.key || now - this.lastEdit.at > 1200) {
      this.past.push(before);
      if (this.past.length > 200) this.past.shift();
    }
    this.lastEdit = { key, at: now };
    this.future = [];
    this.refresh();
  }

  private undo() {
    this.travel(this.past, this.future);
  }

  private redo() {
    this.travel(this.future, this.past);
  }

  private travel(from: string[], to: string[]) {
    const s = from.pop();
    if (!s) return;
    to.push(JSON.stringify(this.design));
    this.design = JSON.parse(s) as Design;
    this.lastEdit.key = '';
    const id = this.selected;
    if (id && ![...this.design.parts, ...this.design.course].some((b) => b.id === id)) this.selected = null;
    this.refresh();
    this.inspect();
  }

  private listStarts() {
    this.start.replaceChildren(new Option('Start from…', ''));
    if (fromXml(this.hooks.files().model)) this.start.add(new Option('What is in the editor', 'editor'));
    for (const [id, s] of Object.entries(STARTERS)) this.start.add(new Option(s.title, id));
  }

  private startFrom(id: string) {
    this.start.value = '';
    this.start.blur();                                   // the keys belong to the canvas again
    const d = id === 'editor' ? fromXml(this.hooks.files().model) : STARTERS[id]?.make();
    if (!d) return;
    this.setTool(null);
    this.selected = null;
    this.edit((now) => Object.assign(now, d));          // Ctrl+Z brings the old one back
    this.inspect();
    this.canvas.look(this.tab, this.design);
  }

  private refresh() {
    this.question.hidden = true;                         // it was about the design as it was
    for (const f of this.hints) f();
    const found = check(this.design);
    const bad = new Set([
      ...this.design.parts.filter((p) => partProblem(this.design, p)).map((p) => p.id),
      ...this.design.course.filter((i) => itemProblem(this.design, i)).map((i) => i.id),
    ]);
    this.canvas.draw(this.design, this.selected, bad, this.moving?.started ? this.moving.id : null, this.tool && 'part' in this.tool ? this.tool.part.kind : null);
    const lines: { level: string; text: string }[] = found.length ? found : [{ level: 'ok', text: 'Ready to run.' }];
    this.findings.replaceChildren(...lines.map((f) => {
      const p = h('p', '', f.text);
      p.dataset.level = f.level;
      return p;
    }));
    const n = sizes(this.design);
    const wheels = this.design.parts.filter((p) => p.kind === 'wheel').reduce((a, p) => a + sides(p).length, 0);
    const legs = 2 * count(this.design, 'leg');
    const loose = this.design.course.filter(isLoose).length;
    this.facts.textContent = [
      `${weigh(this.design).mass.toFixed(1)} kg`, wheels ? `${wheels} wheels` : '', legs ? `${legs} legs` : '',
      `${n.u} motor${n.u === 1 ? '' : 's'}`, `${this.design.course.length} on the floor`, loose ? `${loose} loose` : '',
    ].filter(Boolean).join(' · ');
    this.runBtn.disabled = found.some((f) => f.level === 'stop');
    this.undoBtn.disabled = !this.past.length;
    this.redoBtn.disabled = !this.future.length;
    try {
      localStorage.setItem(DRAFT, JSON.stringify(this.design));
    } catch {
      /* a private window: the design lives until the page is closed */
    }
  }

  // ------------------------------------------------------------------ run
  private run() {
    if (this.runBtn.disabled) return;
    const { model, code, example, busy } = this.hooks.files();
    if (busy) return this.say('QNX is still starting the last run. Try again in a moment.', true);
    const made = fromXml(model);
    const own = !example && !(made && toXml(made) === model && toLua(made) === code);
    const go = () => {
      const [xml, lua] = [toXml(this.design), toLua(this.design)];
      this.close();
      this.hooks.run(xml, lua);
    };
    if (!own) return go();
    const yes = h('button', 'run-btn', 'Replace it');
    const no = h('button', 'ghost-btn', 'Keep my code');
    yes.addEventListener('click', () => {
      this.question.hidden = true;
      go();
    });
    no.addEventListener('click', () => (this.question.hidden = true));
    this.question.replaceChildren(h('p', '', 'The editor has code that you wrote or changed. Running this design replaces it.'), no, yes);
    this.question.hidden = false;
    yes.focus();
  }

  // ------------------------------------------------------------------ the list of blocks
  private showTab(tab: 'robot' | 'course', look: boolean) {
    this.tab = tab;
    for (const [id, b] of this.tabs) b.setAttribute('aria-selected', String(id === tab));
    this.list.replaceChildren();
    this.hints = [];
    const add = (kind: PartKind | ItemKind, title: string, hint: () => string, tool: () => Tool) => {
      const b = h('button', 'bl-block');
      b.innerHTML = `<svg viewBox="0 0 24 24" aria-hidden="true">${PICTURE[kind]}</svg><span><b></b><i></i></span>`;
      b.querySelector('b')!.textContent = title;
      const line = b.querySelector('i')!;
      this.hints.push(() => (line.textContent = hint()));
      b.dataset.kind = kind;
      b.setAttribute('aria-label', title);
      b.addEventListener('click', () => {
        this.setTool(this.toolKind() === kind ? null : tool());
        b.blur();                                        // so that the keys go to the canvas
      });
      this.list.append(b);
    };
    if (tab === 'robot') {
      for (const k of PART_ORDER) add(k, PARTS[k].title, () => PARTS[k].hint, () => ({ part: newPart(k) }));
    } else {
      for (const k of ITEM_ORDER) {
        add(k, ITEMS[k].title, () => `${ITEMS[k].hint} ${reachHint(this.design, k)}`, () => ({ item: { kind: k, yaw: 0, size: [...ITEMS[k].size] }, turned: false }));
      }
    }
    this.setTool(null);
    this.select(null);
    if (look) this.canvas.look(tab, this.design);
  }

  private toolKind(): PartKind | ItemKind | null {
    return !this.tool ? null : 'part' in this.tool ? this.tool.part.kind : this.tool.item.kind;
  }

  private setTool(t: Tool | null) {
    this.tool = t;
    this.inHand = null;
    const kind = this.toolKind();
    for (const b of this.list.querySelectorAll<HTMLElement>('.bl-block')) b.setAttribute('aria-pressed', String(b.dataset.kind === kind));
    this.select(t ? null : this.selected);
    this.canvas.preview(null);
    this.canvas.cursor('');
    this.say('');
  }

  private say(text: string, bad = false) {
    const t = this.tool;
    const turns = t && (!('part' in t) || ['box', 'cylinder', 'hinge'].includes(t.part.kind)) ? ' R turns it.' : '';
    this.hint.textContent = text || (t
      ? `Click on the ${'part' in t ? 'robot' : 'floor'} to put it there.${turns} Esc stops.`
      : 'Pick a block from the list, or click one here to change it. Drag a block to move it, drag the background to look around.');
    this.hint.dataset.level = bad ? 'bad' : '';
  }

  // ------------------------------------------------------------------ the canvas
  private setupCanvas() {
    this.canvas = new BlocksCanvas(this.view, {
      hover: (hit, floor) => {
        if (!this.tool) return this.canvas.cursor(hit ? 'grab' : '');
        const g = this.aim(hit, floor);
        this.canvas.cursor(!g ? '' : g.problem ? 'not-allowed' : 'copy');
      },
      click: (hit, floor, e) => {
        if (!this.tool) return this.select(hit ? hit.id : null);
        const g = this.aim(hit, floor);
        if (!g || g.problem) return;
        this.edit((d) => {
          if (g.part) d.parts.push(g.part);
          if (g.item) d.course.push(g.item);
        });
        if (g.item || e.shiftKey || g.part!.kind === 'wheel' || g.part!.kind === 'leg') {
          this.canvas.preview(null);                     // one rarely comes alone: keep it in hand
          return;
        }
        this.setTool(null);
        this.select(g.part!.id);
      },
      grab: (hit, floor) => {
        if (this.tool || hit.id === 0) return false;
        const it = this.design.course.find((i) => i.id === hit.id);
        this.moving = { id: hit.id, dx: it && floor ? it.x - floor[0] : 0, dy: it && floor ? it.y - floor[1] : 0, started: false, to: null };
        return true;
      },
      drag: (hit, floor) => this.dragTo(hit, floor),
      drop: (cancelled) => {
        const m = this.moving;
        this.moving = null;
        if (!m?.started) return;
        this.canvas.preview(null);
        this.canvas.cursor('');
        this.say('');
        if (!cancelled && m.to) this.edit((d) => Object.assign(d, m.to));
        this.refresh();
        this.inspect();
      },
    });
  }

  /** Where the tool's block would go: shows the ghost, and returns it with what speaks against it. */
  private aim(hit: Hit | null, floor: [number, number] | null): { part?: Part; item?: Item; problem: string } | null {
    const t = this.tool;
    let out: { part?: Part; item?: Item; problem: string } | null = null;
    if (t && 'part' in t) {
      if (hit?.on === 'part') {
        const { part, problem } = placePart(this.design, t.part, hit.id, hit.side, hit.face, hit.point, this.mirror);
        out = { part, problem };
        this.canvas.preview({ parts: { design: this.design, part }, item: null, ok: !problem });
      }
    } else if (t && floor) {
      out = placeItem(this.design, t.item, floor[0], floor[1], t.turned);
      this.canvas.preview({ parts: null, item: out.item!, ok: !out.problem });
    }
    if (!out) this.canvas.preview(null);
    this.inHand = out?.item ?? null;
    this.say(out?.problem ?? '', !!out?.problem);
    return out;
  }

  private dragTo(hit: Hit | null, floor: [number, number] | null) {
    const m = this.moving;
    if (!m) return;
    if (!m.started) {
      m.started = true;
      this.selected = m.id;
      this.canvas.cursor('grabbing');
      this.refresh();
      return;                                            // from now on the pointer sees what is behind it
    }
    m.to = null;
    const d = clone(this.design);
    const part = d.parts.find((p) => p.id === m.id);
    let problem = '';
    if (part) {
      if (hit?.on !== 'part') {
        this.canvas.preview(null);
        this.say('Drop it on the robot.', true);
        return;
      }
      const moved = withChildren(d, m.id);
      const rest = { ...d, parts: d.parts.filter((p) => !moved.includes(p)) };
      const pair = part.mirror || (part.at[1] === 0 && this.mirror);     // one at the side was meant to be one
      const to = placePart(rest, part, hit.id, hit.side, hit.face, hit.point, pair);
      movePart(d, m.id, to.part);
      problem = to.problem || moved.map((p) => partProblem(d, p)).find(Boolean) || '';
      this.canvas.preview({ parts: { design: d, part }, item: null, ok: !problem });
    } else {
      const it = d.course.find((i) => i.id === m.id);
      if (!it || !floor) return;
      const rest = { ...d, course: d.course.filter((i) => i !== it) };
      const to = placeItem(rest, it, floor[0] + m.dx, floor[1] + m.dy, true);
      Object.assign(it, { x: to.item.x, y: to.item.y });
      problem = to.problem;
      this.canvas.preview({ parts: null, item: it, ok: !problem });
    }
    this.say(problem, !!problem);
    if (!problem) m.to = d;
  }

  // ------------------------------------------------------------------ keys
  private onKey(e: KeyboardEvent) {
    if (!this.isOpen || (e.target instanceof Element && e.target.closest('select'))) return;
    const key = e.key.toLowerCase();
    if (e.ctrlKey || e.metaKey) {
      if (key === 'z' && !e.shiftKey) this.undo();
      else if (key === 'y' || key === 'z') this.redo();
      else if (key === 'enter') this.run();
      else if (key === 'd') this.copy();
      else return;
    } else if (key === 'escape') {
      if (!this.question.hidden) this.question.hidden = true;
      else if (this.moving) this.canvas.stop(true);
      else if (this.tool) this.setTool(null);
      else this.select(null);
    } else if (key === 'r') this.turn(e.shiftKey ? -1 : 1);
    else if (key === 'delete' || key === 'backspace') this.remove();
    else return;
    e.preventDefault();
  }

  private turn(way: 1 | -1) {
    const spin = (yaw: number) => (((yaw + 45 * way) % 360) + 360) % 360;       // the slider does finer steps
    if (this.tool) {
      if ('part' in this.tool) Object.assign(this.tool.part, turnPart(this.tool.part, way));
      else Object.assign(this.tool, { turned: true }).item.yaw = spin(this.inHand?.yaw ?? this.tool.item.yaw);
      this.canvas.again();                               // the pointer has not moved: aim once more
      return;
    }
    const p = this.design.parts.find((q) => q.id === this.selected);
    const it = this.design.course.find((q) => q.id === this.selected);
    if (p) this.edit((d) => changePart(d, p.id, turnPart(p, way)));
    if (it) this.edit(() => (it.yaw = spin(it.yaw)));
    this.inspect();
  }

  private remove() {
    const id = this.selected;
    if (!id) return;
    const gone = new Set([id, ...withChildren(this.design, id).map((p) => p.id)]);
    this.selected = null;
    this.edit((d) => {
      d.parts = d.parts.filter((p) => !gone.has(p.id));
      d.course = d.course.filter((i) => !gone.has(i.id));
    });
    this.inspect();
  }

  /** One more like the selected one, ready to be placed. */
  private copy() {
    const p = this.design.parts.find((q) => q.id === this.selected);
    const it = this.design.course.find((q) => q.id === this.selected);
    if (p) {
      if (this.tab !== 'robot') this.showTab('robot', false);
      this.setTool({ part: clone({ ...newPart(p.kind), size: p.size, color: p.color, axis: p.axis, motion: p.motion, angle: p.angle, period: p.period }) });
    } else if (it) {
      if (this.tab !== 'course') this.showTab('course', false);
      this.setTool({ item: clone({ kind: it.kind, yaw: it.yaw, size: it.size }), turned: true });
    }
  }

  // ------------------------------------------------------------------ the selected block
  private select(id: number | null) {
    this.selected = id;
    this.refresh();
    this.inspect();
  }

  private inspect() {
    const box = this.inspector;
    box.replaceChildren();
    const id = this.selected;
    const part = this.design.parts.find((p) => p.id === id);
    const item = this.design.course.find((i) => i.id === id);
    if (id === 0) {
      box.append(h('h3', '', 'Body'));
      this.choice(box, 'Size', Object.entries(BODIES).map(([k, b]) => [k, b.title] as const), this.design.body.size,
        (k) => this.edit((d) => changeBody(d, k as BodySize)));
      this.swatches(box, this.design.body.color, (c) => this.edit((d) => (d.body.color = c)));
      return;
    }
    if (part) {
      const info = PARTS[part.kind];
      box.append(h('h3', '', `${info.title}${part.mirror ? ' (both sides)' : ''}`));
      this.knobs(box, info.knobs, part.size, (size, i) => this.edit((d) => changePart(d, part.id, { size }), `size${part.id}.${i}`));
      if (part.kind === 'hinge') this.hinge(box, part);
      if (part.kind === 'cylinder') this.axis(box, 'Points', part);
      if (part.kind !== 'caster') this.swatches(box, part.color, (color) => this.edit((d) => changePart(d, part.id, { color })));
    } else if (item) {
      const info = ITEMS[item.kind];
      const now = (d: Design) => d.course.find((q) => q.id === id)!;
      const about = h('p', 'bl-note');
      const tell = () => {
        const steep = item.kind === 'ramp' ? `${Math.round(slope(now(this.design)))}° steep. ` : '';
        about.textContent = steep + (reachHint(this.design, item.kind) || info.hint);
      };
      box.append(h('h3', '', info.title));
      this.knobs(box, info.knobs, item.size, (size, i) => {
        this.edit((d) => (now(d).size = size), `size${id}.${i}`);
        tell();
      });
      if (item.kind !== 'football' && item.kind !== 'pole') {
        this.slider(box, 'Turned', 0, 345, 15, item.yaw, (v) => `${v}°`, (v) => this.edit((d) => (now(d).yaw = v), `yaw${id}`));
      }
      tell();
      box.append(about);
    } else {
      box.append(h('h3', '', 'Nothing selected'), h('p', 'bl-note', 'Click a block to change its size, color or motion.'));
      return;
    }
    const foot = h('div', 'bl-foot');
    const button = (text: string, title: string, run: () => void) => {
      const b = h('button', 'ghost-btn', text);
      b.title = title;
      b.addEventListener('click', run);
      foot.append(b);
    };
    if (part ? ['box', 'cylinder', 'hinge'].includes(part.kind) : !['football', 'pole'].includes(item!.kind)) button('Turn', 'Turn it (R)', () => this.turn(1));
    button('Copy', 'One more like this (Ctrl+D)', () => this.copy());
    button('Delete', 'Delete it (Del)', () => this.remove());
    box.append(foot);
  }

  private hinge(box: HTMLElement, p: Part) {
    const set = (change: Partial<Part>, key = '') => this.edit((d) => changePart(d, p.id, change), key);
    this.choice(box, 'Motion', [['swing', 'Swings'], ['hold', 'Holds still']], p.motion, (m) => {
      const motion = m as Part['motion'];
      set({ motion, angle: motion === 'swing' ? Math.min(90, Math.max(5, Math.abs(p.angle) || 40)) : p.angle });
      this.inspect();
    });
    const [lo, hi] = SWING[p.motion];
    this.slider(box, p.motion === 'swing' ? 'How far, each way' : 'Angle', lo, hi, 5, p.angle, (v) => `${v}°`, (angle) => set({ angle }, `angle${p.id}`));
    if (p.motion === 'swing') {
      this.slider(box, 'There and back in', SWING.period[0], SWING.period[1], 0.5, p.period, (v) => `${v} s`, (period) => set({ period }, `period${p.id}`));
    }
    this.axis(box, 'Turns about', p);
  }

  private axis(box: HTMLElement, label: string, p: Part) {
    this.choice(box, label, [['x', 'Forward'], ['y', 'Sideways'], ['z', 'Up']], p.axis, (a) => this.edit((d) => changePart(d, p.id, { axis: a as Axis })));
  }

  private knobs(box: HTMLElement, knobs: Knob[], size: number[], set: (size: number[], i: number) => void) {
    const now = [...size];
    knobs.forEach((k, i) => this.slider(box, k.name, k.min, k.max, k.step, size[i], cm, (v) => {
      now[i] = v;
      set([...now], i);
    }));
  }

  private slider(box: HTMLElement, label: string, min: number, max: number, step: number, value: number, text: (v: number) => string, set: (v: number) => void) {
    const row = h('label', 'bl-row');
    const out = h('output', '', text(value));
    const input = h('input');
    Object.assign(input, { type: 'range', min: String(min), max: String(max), step: String(step), value: String(value) });
    input.addEventListener('input', () => {
      const v = Math.round(Number(input.value) * 1e5) / 1e5;
      out.textContent = text(v);
      set(v);
    });
    row.append(h('span', '', label), out, input);
    box.append(row);
  }

  private choice(box: HTMLElement, label: string, options: (readonly [string, string])[], value: string, set: (v: string) => void) {
    const row = h('div', 'bl-row');
    const seg = h('div', 'seg');
    for (const [id, name] of options) {
      const b = h('button', '', name);
      b.setAttribute('aria-selected', String(id === value));
      b.addEventListener('click', () => {
        for (const x of seg.children) x.setAttribute('aria-selected', String(x === b));
        set(id);
      });
      seg.append(b);
    }
    row.append(h('span', '', label), seg);
    box.append(row);
  }

  private swatches(box: HTMLElement, value: string, set: (c: string) => void) {
    const row = h('div', 'bl-row');
    const list = h('div', 'bl-colors');
    for (const [name, rgb] of Object.entries(COLORS)) {
      const s = h('button');
      s.title = name;
      s.setAttribute('aria-label', `Color: ${name}`);
      s.setAttribute('aria-pressed', String(name === value));
      s.style.background = `rgb(${rgb.map((v) => Math.round(255 * v)).join(' ')})`;
      s.addEventListener('click', () => {
        for (const x of list.children) x.setAttribute('aria-pressed', String(x === s));
        set(name);
      });
      list.append(s);
    }
    row.append(h('span', '', 'Color'), list);
    box.append(row);
  }
}
