// The Playground: edit a MuJoCo model and a Lua controller, press Run, and both run on QNX.
// Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
//
// Run saves the files through mjweb (PUT /api/play/...). A changed controller.lua is
// picked up by ctl_lua within half a second. A changed model.xml goes through mjrt:
// "reload" on the playground's cmd file makes mjrt compile it with MuJoCo and, if it
// is valid, restart with it (SLM starts it again). Errors from either come back as
// events in mjrt's log, which this panel shows next to the code.
import { EditorState, StateEffect, StateField, type Extension } from '@codemirror/state';
import {
  Decoration, type DecorationSet, EditorView, keymap, lineNumbers, highlightActiveLine,
  highlightActiveLineGutter, drawSelection,
} from '@codemirror/view';
import { defaultKeymap, history, historyKeymap, indentWithTab } from '@codemirror/commands';
import { StreamLanguage, HighlightStyle, syntaxHighlighting, bracketMatching, indentOnInput } from '@codemirror/language';
import { lua } from '@codemirror/legacy-modes/mode/lua';
import { xml } from '@codemirror/lang-xml';
import { tags } from '@lezer/highlight';
import { api, PLAY_SCENE, type PlayFile } from './api';

import pendulumXml from '../../models/play/pendulum.xml?raw';
import pendulumLua from '../../models/play/pendulum.lua?raw';
import armXml from '../../models/play/arm.xml?raw';
import armLua from '../../models/play/arm.lua?raw';
import cartpoleXml from '../../models/play/cartpole.xml?raw';
import cartpoleLua from '../../models/play/cartpole.lua?raw';
import hexapodXml from '../../models/play/hexapod.xml?raw';
import hexapodLua from '../../models/play/hexapod.lua?raw';
import balancerXml from '../../models/play/balancer.xml?raw';
import balancerLua from '../../models/play/balancer.lua?raw';

export const EXAMPLES = {
  pendulum: { title: 'Pendulum swing-up', xml: pendulumXml, lua: pendulumLua },
  arm: { title: 'Two-link arm drawing a circle', xml: armXml, lua: armLua },
  cartpole: { title: 'Cart-pole balance (LQR)', xml: cartpoleXml, lua: cartpoleLua },
  hexapod: { title: 'Six-legged walker', xml: hexapodXml, lua: hexapodLua },
  balancer: { title: 'Two-wheeled balancer', xml: balancerXml, lua: balancerLua },
};

/** The line an error message points at, highlighted until the next message. */
const setErrorLine = StateEffect.define<number>();
const errorLine = StateField.define<DecorationSet>({
  create: () => Decoration.none,
  update(deco, tr) {
    deco = deco.map(tr.changes);
    for (const e of tr.effects) {
      if (!e.is(setErrorLine)) continue;
      deco = e.value > 0 && e.value <= tr.state.doc.lines
        ? Decoration.set([Decoration.line({ class: 'cm-err-line' }).range(tr.state.doc.line(e.value).from)])
        : Decoration.none;
    }
    return deco;
  },
  provide: (f) => EditorView.decorations.from(f),
});

const style = HighlightStyle.define([
  { tag: tags.keyword, color: '#ff8a4c' },
  { tag: [tags.string, tags.special(tags.string)], color: '#9fd08a' },
  { tag: [tags.number, tags.bool, tags.null], color: '#e6c07b' },
  { tag: tags.comment, color: '#6b7380', fontStyle: 'italic' },
  { tag: [tags.function(tags.variableName), tags.definition(tags.variableName)], color: '#8ab4f8' },
  { tag: [tags.tagName, tags.angleBracket], color: '#ff8a4c' },
  { tag: tags.attributeName, color: '#8ab4f8' },
  { tag: tags.attributeValue, color: '#9fd08a' },
  { tag: tags.operator, color: '#c7ccd6' },
]);

const theme = EditorView.theme(
  {
    '&': { height: '100%', fontSize: '12.5px', backgroundColor: 'transparent', color: 'var(--text-primary)' },
    '.cm-scroller': { fontFamily: 'var(--mono)', lineHeight: '1.55' },
    '.cm-content': { caretColor: 'var(--accent)' },
    '.cm-gutters': { backgroundColor: '#0c0e12', color: 'var(--text-faint)', border: 'none' },
    '.cm-activeLine': { backgroundColor: 'rgba(255,255,255,0.035)' },
    '.cm-activeLineGutter': { backgroundColor: 'transparent', color: 'var(--text-secondary)' },
    '.cm-cursor': { borderLeftColor: 'var(--accent)' },
    '&.cm-focused .cm-selectionBackground, .cm-selectionBackground': { backgroundColor: 'rgba(255,107,31,0.22) !important' },
    '.cm-matchingBracket': { backgroundColor: 'rgba(255,255,255,0.08)', outline: 'none' },
    '.cm-err-line': { backgroundColor: 'rgba(220,60,61,0.18)' },
  },
  { dark: true },
);

type Status = { kind: 'idle' | 'busy' | 'ok' | 'error'; text: string };

export class Playground {
  private view: EditorView;
  private states = new Map<PlayFile, EditorState>();
  private file: PlayFile = 'controller.lua';
  private shown = false;              // the view holds this.file's state
  private running: Record<PlayFile, string> = { 'model.xml': '', 'controller.lua': '' };
  private loaded = false;
  private busy = false;
  private building = false;           // build() is typing: the editor is read-only
  private watchFrom = 0;              // ms timestamp: show code/model messages that arrive after a Run

  constructor(
    private root: HTMLElement,
    private hooks: {
      /** The playground's newest physics tick (to tell when mjrt has restarted). */
      lastTick: () => number;
      /** Load the scene again after mjrt restarted with a new model. */
      reselect: () => Promise<void>;
    },
  ) {
    this.view = new EditorView({ parent: root.querySelector<HTMLElement>('.play-editor')! });
    for (const b of root.querySelectorAll<HTMLButtonElement>('[data-file]')) {
      b.addEventListener('click', () => this.show(b.dataset.file as PlayFile));
    }
    const pick = root.querySelector<HTMLSelectElement>('#play-example')!;
    for (const [id, ex] of Object.entries(EXAMPLES)) pick.add(new Option(ex.title, id));
    pick.addEventListener('change', () => {
      const ex = EXAMPLES[pick.value as keyof typeof EXAMPLES] as { xml: string; lua: string } | undefined;
      pick.value = '';
      if (ex) void this.load(ex.xml, ex.lua);
    });
    root.querySelector('#play-run')!.addEventListener('click', () => void this.run());
    root.querySelector('#play-revert')!.addEventListener('click', () => {
      this.setDoc(this.file, this.running[this.file]);
      this.show(this.file);
    });
  }

  /** Load what QNX is running (first time the scene is shown). */
  async open() {
    if (this.loaded) return;
    try {
      const [model, code] = await Promise.all([api.playGet('model.xml'), api.playGet('controller.lua')]);
      this.running = { 'model.xml': model, 'controller.lua': code };
      this.setDoc('model.xml', model);
      this.setDoc('controller.lua', code);
      this.show('controller.lua');
      this.loaded = true;
      this.status({ kind: 'idle', text: 'On QNX now · Ctrl+Enter to run' });
    } catch (e) {
      this.status({ kind: 'error', text: `Cannot load the Playground's files: ${(e as Error).message}` });
    }
  }

  focus() {
    this.view.focus();
  }

  /** Put both files in the editor and run them on QNX. True when QNX took them. */
  async load(model: string, code: string): Promise<boolean> {
    if (this.isBusy()) return false;
    this.setDoc('model.xml', model);
    this.setDoc('controller.lua', code);
    this.show('controller.lua');
    this.view.scrollDOM.scrollTo(0, 0);
    return this.run();
  }

  /** What is in the editor, whether that is an example as it came (or nothing yet), and whether QNX is still at work on it. */
  files(): { model: string; code: string; example: boolean; busy: boolean } {
    const [model, code] = [this.text('model.xml'), this.text('controller.lua')];
    const example = !this.loaded || Object.values(EXAMPLES).some((e) => e.xml === model && e.lua === code);
    return { model, code, example, busy: this.isBusy() };
  }

  isRunning(model: string, code: string): boolean {
    return this.loaded && model === this.running['model.xml'] && code === this.running['controller.lua'];
  }

  /** Every mjrt event of the playground scene: code and model messages go next to the code. */
  onEvent(msg: string) {
    if (Date.now() < this.watchFrom) return;
    // ctl_lua joins the notes of one tick with " | ": handle them in order, the last one wins
    for (const part of msg.replace(/^controller says: /, '').split(' | ')) this.onNote(part);
  }

  private onNote(text: string) {
    const lua = /^lua error: (.*)$/.exec(text);
    if (lua) {
      this.status({ kind: 'error', text: `Lua: ${lua[1]}` });
      this.markLine('controller.lua', lua[1]);
    } else if (text.startsWith('lua: new code loaded')) {
      this.status({ kind: 'ok', text: 'New code loaded: it runs on QNX now, 500 times a second.' });
      this.markLine('controller.lua', '');
    } else if (text.startsWith('model error: ')) {
      this.status({ kind: 'error', text: `Model not loaded (the old one keeps running): ${text.slice(13)}` });
      this.markLine('model.xml', text);
    } else if (text.startsWith('ctl_lua up')) {
      this.status({ kind: 'ok', text: 'Controller started with your code.' });
      this.markLine('controller.lua', '');
    }
  }

  private setDoc(file: PlayFile, text: string) {
    const lang: Extension = file === 'model.xml' ? xml() : StreamLanguage.define(lua);
    const runKeys = keymap.of([
      { key: 'Mod-Enter', run: () => (void this.run(), true) },
      { key: 'Mod-s', run: () => (void this.run(), true), preventDefault: true },
    ]);
    this.states.set(
      file,
      EditorState.create({
        doc: text,
        extensions: [
          lineNumbers(), highlightActiveLineGutter(), highlightActiveLine(), drawSelection(), history(),
          indentOnInput(), bracketMatching(), lang, syntaxHighlighting(style), theme, errorLine,
          EditorState.tabSize.of(2), EditorView.editable.of(!this.building),
          runKeys, keymap.of([indentWithTab, ...defaultKeymap, ...historyKeymap]),
          EditorView.updateListener.of((u) => u.docChanged && this.renderTabs()),
        ],
      }),
    );
    if (this.shown && file === this.file) this.view.setState(this.states.get(file)!);
    this.renderTabs();
  }

  private show(file: PlayFile) {
    if (this.shown) this.states.set(this.file, this.view.state);
    const st = this.states.get(file);
    if (!st) return;
    this.file = file;
    this.view.setState(st);
    this.shown = true;
    this.renderTabs();
  }

  private text(file: PlayFile): string {
    return (this.shown && file === this.file ? this.view.state : this.states.get(file))?.doc.toString() ?? '';
  }

  private renderTabs() {
    for (const b of this.root.querySelectorAll<HTMLButtonElement>('[data-file]')) {
      const f = b.dataset.file as PlayFile;
      b.setAttribute('aria-selected', String(f === this.file));
      b.classList.toggle('dirty', this.loaded && this.text(f) !== this.running[f]);
    }
  }

  /** Highlight the line an error message points at ("controller.lua:12: ..."), or clear it. */
  private markLine(file: PlayFile, message: string) {
    // Lua: "controller.lua:12: ..."; MuJoCo: "... line 12" or "Line number=12"
    const m = file === 'controller.lua' ? /controller\.lua:(\d+):/.exec(message) : /line(?: number)?\s*=?\s*(\d+)/i.exec(message);
    const line = m ? Number(m[1]) : 0;
    if (!this.shown || file !== this.file) return;
    const effects: StateEffect<unknown>[] = [setErrorLine.of(line)];
    if (line > 0 && line <= this.view.state.doc.lines) {
      effects.push(EditorView.scrollIntoView(this.view.state.doc.line(line).from, { y: 'center' }));
    }
    this.view.dispatch({ effects });
  }

  private status(s: Status) {
    const el = this.root.querySelector<HTMLElement>('#play-status')!;
    el.dataset.kind = s.kind;
    el.textContent = s.text;
    el.title = s.text;
  }

  isBusy(): boolean {
    return this.busy || this.building;
  }

  /** Save what changed and make QNX run it. True when QNX took all of it. */
  async run(compiled?: () => void): Promise<boolean> {
    if (this.isBusy()) return false;
    this.busy = true;
    const runBtn = this.root.querySelector<HTMLButtonElement>('#play-run')!;
    runBtn.disabled = true;
    const model = this.text('model.xml');
    const code = this.text('controller.lua');
    const modelChanged = model !== this.running['model.xml'];
    const codeChanged = code !== this.running['controller.lua'];
    // a new model's code meets the old model for a moment: what it says then means nothing
    this.watchFrom = modelChanged ? Infinity : Date.now();
    try {
      if (!modelChanged && !codeChanged) {
        this.status({ kind: 'idle', text: 'Nothing changed: QNX is already running this.' });
        return true;
      }
      this.status({ kind: 'busy', text: 'Saving on QNX…' });
      if (codeChanged) {
        await api.playPut('controller.lua', code);
        this.running['controller.lua'] = code;
      }
      if (modelChanged) {
        await api.playPut('model.xml', model);
        this.status({ kind: 'busy', text: 'MuJoCo is compiling the model on QNX…' });
        const before = this.hooks.lastTick();
        try {
          await api.cmd(PLAY_SCENE, 'reload');
        } catch {
          await this.showModelError();
          return false;
        }
        this.running['model.xml'] = model;
        this.status({ kind: 'busy', text: 'Model OK. mjrt restarts with it (SLM brings it back)…' });
        await this.waitForRestart(before);
        this.watchFrom = Date.now();
        await this.hooks.reselect();
        compiled?.();
        // the model ran without its controller for the first half second (a pole has fallen
        // by then): once the controller is there, start again from the model's start pose
        if (await this.inControl(3000)) {
          await api.cmd(PLAY_SCENE, 'reset');
          this.status({ kind: 'ok', text: 'Running your model on QNX.' });
        }
      } else {
        this.status({ kind: 'busy', text: 'Saved. ctl_lua loads it within half a second…' });
      }
      return true;
    } catch (e) {
      this.status({ kind: 'error', text: (e as Error).message });
      return false;
    } finally {
      this.watchFrom = Math.min(this.watchFrom, Date.now());
      this.busy = false;
      runBtn.disabled = false;
      this.renderTabs();
    }
  }

  /** Type an example's files into the editor, then run them on QNX (builder.ts). */
  async build(id: keyof typeof EXAMPLES, next: (step: 'code' | 'compile' | 'control') => void): Promise<boolean> {
    if (this.isBusy()) return false;
    const ex = EXAMPLES[id];
    const controls = this.root.querySelectorAll<HTMLButtonElement | HTMLSelectElement>('.card-head button[data-file], #play-run, #play-revert, #play-example');
    this.building = true;
    for (const c of controls) c.disabled = true;
    try {
      this.status({ kind: 'busy', text: 'Writing the robot’s files…' });
      await this.type('model.xml', ex.xml);
      next('code');
      await this.type('controller.lua', ex.lua);
    } finally {
      this.building = false;
      for (const c of controls) c.disabled = false;
      this.setDoc('model.xml', ex.xml);            // editable again
      this.setDoc('controller.lua', ex.lua);
      this.show('controller.lua');
      setTimeout(() => this.view.scrollDOM.scrollTo(0, 0), 50);
    }
    next('compile');
    let told = false;
    const taking = () => {
      if (!told) next('control');
      told = true;
    };
    if (!(await this.run(taking))) return false;
    taking();                                      // same model as before: nothing to compile
    if (await this.inControl(8000)) return true;
    this.status({ kind: 'error', text: 'The controller did not take over within 8 s: see Events.' });
    return false;
  }

  private async type(file: PlayFile, text: string) {
    const seconds = matchMedia('(prefers-reduced-motion: reduce)').matches || document.hidden ? 0 : 1.8;
    this.setDoc(file, seconds ? '' : text);
    this.show(file);
    const t0 = performance.now();
    for (let at = 0; seconds && at < text.length;) {
      await new Promise((r) => setTimeout(r, 30));
      const to = Math.min(text.length, Math.ceil((text.length * (performance.now() - t0)) / (1000 * seconds)));
      const end = this.view.state.doc.length;
      this.view.dispatch({ changes: { from: end, insert: text.slice(at, to) } });
      this.view.scrollDOM.scrollTop = this.view.scrollDOM.scrollHeight;
      at = to;
    }
  }

  /** Until the controller has been in control for a moment. */
  private async inControl(timeout: number): Promise<boolean> {
    const t0 = Date.now();
    let since = 0;
    while (Date.now() - t0 < timeout) {
      await new Promise((r) => setTimeout(r, 200));
      const s = await api.state(PLAY_SCENE).catch(() => null);
      if (!s || !s.ctl.connected || s.safe) since = 0;
      else if (!since) since = Date.now();
      else if (Date.now() - since >= 600) return true;
    }
    return false;
  }

  private async showModelError() {
    try {
      const lines = (await api.file(PLAY_SCENE, 'events')).trim().split('\n').reverse();
      const hit = lines.find((l) => l.includes('model error: '));
      const msg = hit ? hit.slice(hit.indexOf('model error: ') + 13) : 'MuJoCo did not accept it';
      this.status({ kind: 'error', text: `Model not loaded (the old one keeps running): ${msg}` });
      this.markLine('model.xml', msg);
    } catch {
      this.status({ kind: 'error', text: 'Model not loaded (the old one keeps running).' });
    }
  }

  /** Until the playground answers again from a new mjrt process: its tick count starts over. */
  private async waitForRestart(before: number) {
    const t0 = Date.now();
    let gone = false;
    while (Date.now() - t0 < 10000) {
      await new Promise((r) => setTimeout(r, 150));
      try {
        const s = await api.state(PLAY_SCENE);
        if (gone || s.tick < before) return;
      } catch {
        gone = true;
      }
    }
    throw new Error('mjrt did not come back within 10 s: see /data/mjrt/log/mjrt-playground.log');
  }
}
