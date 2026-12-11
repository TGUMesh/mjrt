// Canvas charts: the live timeline under the 3D view and the tick-jitter histogram.
// Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
import type { Signal } from './scenes';

export type Phase = 'ok' | 'safe' | 'down' | 'paused';
export const PHASE_LABEL: Record<Phase, string> = {
  ok: 'controller in control',
  safe: 'safe action',
  down: 'no controller',
  paused: 'paused',
};

const css = getComputedStyle(document.documentElement);
const tok = (name: string) => css.getPropertyValue(name).trim();
const C = {
  surface: tok('--surface-1'),
  grid: tok('--grid'),
  axis: tok('--axis'),
  ink: tok('--text-primary'),
  ink2: tok('--text-secondary'),
  faint: tok('--text-faint'),
  series: tok('--series-1'),
  phase: { ok: tok('--good'), safe: tok('--warning'), down: tok('--critical'), paused: tok('--text-faint') } as Record<Phase, string>,
};
const MONO = '11px ui-monospace, "Cascadia Mono", Consolas, monospace';
const VALUE_FONT = '600 12px ui-monospace, "Cascadia Mono", Consolas, monospace';
const SANS = '11px system-ui, -apple-system, "Segoe UI", sans-serif';

/** Size the backing store to the element and return a context in CSS pixels. */
function fit(canvas: HTMLCanvasElement): { ctx: CanvasRenderingContext2D; w: number; h: number } {
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const w = canvas.clientWidth;
  const h = canvas.clientHeight;
  if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) {
    canvas.width = Math.round(w * dpr);
    canvas.height = Math.round(h * dpr);
  }
  const ctx = canvas.getContext('2d')!;
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, w, h);
  return { ctx, w, h };
}

function placeTip(tip: HTMLElement, host: HTMLElement, x: number, y: number) {
  tip.hidden = false;
  const hw = host.clientWidth;
  const tw = tip.offsetWidth;
  const left = x + 14 + tw > hw ? x - 14 - tw : x + 14;
  tip.style.left = `${Math.max(0, left)}px`;
  tip.style.top = `${Math.max(0, y - tip.offsetHeight - 10)}px`;
}

function setTip(tip: HTMLElement, rows: [string, string, string?][]) {
  // rows: [strong value, secondary label, optional key colour]; text only, no HTML from data
  tip.replaceChildren();
  rows.forEach(([value, label, key], i) => {
    const line = document.createElement('div');
    if (key) {
      const k = document.createElement('span');
      k.className = 'key';
      k.style.background = key;
      line.append(k);
    }
    const strong = document.createElement('strong');
    strong.textContent = value;
    line.append(strong, document.createTextNode(label ? `  ${label}` : ''));
    if (i) line.style.marginTop = '3px';
    tip.append(line);
  });
}

// ---------------------------------------------------------------------- timeline
interface Sample { t: number; v: number; phase: Phase }

export class Timeline {
  private samples: Sample[] = [];
  private marks: { t: number; label: string }[] = [];
  private signal?: Signal;
  private hoverX: number | null = null;
  private readonly span = 20;              // seconds shown

  constructor(private canvas: HTMLCanvasElement, private tip: HTMLElement) {
    canvas.addEventListener('pointermove', (e) => {
      this.hoverX = e.offsetX;
    });
    canvas.addEventListener('pointerleave', () => {
      this.hoverX = null;
      this.tip.hidden = true;
    });
  }

  configure(signal: Signal) {
    this.signal = signal;
    this.samples = [];
    this.marks = [];
  }

  push(t: number, v: number, phase: Phase) {
    this.samples.push({ t, v, phase });
    while (this.samples.length && this.samples[0].t < t - this.span - 1) this.samples.shift();
  }

  mark(t: number, label: string) {
    this.marks.push({ t, label });
    while (this.marks.length && this.marks[0].t < t - this.span - 1) this.marks.shift();
  }

  draw(now: number) {
    const sig = this.signal;
    const { ctx, w, h } = fit(this.canvas);
    if (!sig || w < 80 || h < 60) return;
    // room on the right for the latest value's label, at its widest
    ctx.font = VALUE_FONT;
    const R = Math.max(56, Math.ceil(ctx.measureText(sig.format(sig.min)).width) + 20);
    const L = 44, T = 18, B = 36;
    const x0 = L, x1 = w - R, y0 = T, y1 = h - B;
    const X = (t: number) => x1 - ((now - t) / this.span) * (x1 - x0);
    const Y = (v: number) => y1 - ((Math.min(sig.max, Math.max(sig.min, v)) - sig.min) / (sig.max - sig.min)) * (y1 - y0);

    // grid and y ticks (solid hairlines)
    ctx.font = MONO;
    ctx.textBaseline = 'middle';
    ctx.textAlign = 'right';
    for (const v of sig.ticks) {
      const y = Math.round(Y(v)) + 0.5;
      ctx.strokeStyle = v === sig.min ? C.axis : C.grid;
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(x0, y);
      ctx.lineTo(x1, y);
      ctx.stroke();
      ctx.fillStyle = C.ink2;
      ctx.fillText(`${v}${sig.unit === '°' ? '°' : ''}`, x0 - 8, y);
    }

    // event markers: hairline + small label along the top
    ctx.textAlign = 'center';
    ctx.textBaseline = 'alphabetic';
    ctx.font = SANS;
    let lastLabelX = -Infinity;
    for (const m of this.marks) {
      const x = Math.round(X(m.t)) + 0.5;
      if (x < x0 || x > x1) continue;
      ctx.strokeStyle = C.axis;
      ctx.beginPath();
      ctx.moveTo(x, y0);
      ctx.lineTo(x, y1);
      ctx.stroke();
      if (x - lastLabelX > 46) {
        ctx.fillStyle = C.ink2;
        ctx.fillText(m.label, Math.min(Math.max(x, x0 + 20), x1 - 20), y0 - 6);
        lastLabelX = x;
      }
    }

    // the series: 2px line, broken across gaps and across the +-180 seam of an angle
    const pts = this.samples.filter((s) => X(s.t) >= x0 - 2);
    ctx.strokeStyle = C.series;
    ctx.lineWidth = 2;
    ctx.lineJoin = 'round';
    ctx.lineCap = 'round';
    ctx.beginPath();
    let prev: Sample | undefined;
    for (const s of pts) {
      const jump = !prev || s.t - prev.t > 1.0 || (sig.wraps && Math.abs(s.v - prev.v) > 90);
      if (jump) ctx.moveTo(X(s.t), Y(s.v));
      else ctx.lineTo(X(s.t), Y(s.v));
      prev = s;
    }
    ctx.stroke();

    // status band under the plot: runs of the same phase, 2px surface gap between runs
    const bandY = y1 + 7;
    let runStart = 0;
    for (let i = 1; i <= pts.length; i++) {
      if (i < pts.length && pts[i].phase === pts[runStart].phase) continue;
      const a = Math.max(x0, X(pts[runStart].t));
      const b = i < pts.length ? X(pts[i].t) - 2 : Math.min(x1, X(pts[i - 1].t));
      if (b > a) {
        ctx.fillStyle = C.phase[pts[runStart].phase];
        ctx.fillRect(a, bandY, b - a, 5);
      }
      runStart = i;
    }

    // x labels
    ctx.fillStyle = C.ink2;
    ctx.font = MONO;
    ctx.textBaseline = 'alphabetic';
    const every = (x1 - x0) / this.span * 5 < 56 ? 10 : 5;    // seconds between labels: 10 when narrow
    for (let k = 0; k <= this.span; k += every) {
      const x = x1 - (k / this.span) * (x1 - x0);
      ctx.textAlign = k === 0 ? 'right' : k === this.span ? 'left' : 'center';
      ctx.fillText(k === 0 ? 'now' : `−${k} s`, x, h - 6);
    }

    // end dot (2px surface ring) and end label in text ink
    const last = pts[pts.length - 1];
    if (last) {
      const ex = X(last.t), ey = Y(last.v);
      ctx.beginPath();
      ctx.arc(ex, ey, 6, 0, Math.PI * 2);
      ctx.fillStyle = C.surface;
      ctx.fill();
      ctx.beginPath();
      ctx.arc(ex, ey, 4, 0, Math.PI * 2);
      ctx.fillStyle = C.series;
      ctx.fill();
      ctx.font = VALUE_FONT;
      ctx.fillStyle = C.ink;
      ctx.textAlign = 'left';
      ctx.textBaseline = 'middle';
      ctx.fillText(sig.format(last.v), ex + 10, Math.min(Math.max(ey, y0 + 6), y1 - 6));
    }

    // crosshair + tooltip
    if (this.hoverX !== null && pts.length && this.hoverX >= x0 && this.hoverX <= x1) {
      const tAt = now - ((x1 - this.hoverX) / (x1 - x0)) * this.span;
      let best = pts[0];
      for (const s of pts) if (Math.abs(s.t - tAt) < Math.abs(best.t - tAt)) best = s;
      const cx = Math.round(X(best.t)) + 0.5;
      ctx.strokeStyle = C.ink2;
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(cx, y0);
      ctx.lineTo(cx, y1);
      ctx.stroke();
      ctx.beginPath();
      ctx.arc(cx, Y(best.v), 6, 0, Math.PI * 2);
      ctx.fillStyle = C.surface;
      ctx.fill();
      ctx.beginPath();
      ctx.arc(cx, Y(best.v), 4, 0, Math.PI * 2);
      ctx.fillStyle = C.series;
      ctx.fill();
      setTip(this.tip, [
        [sig.format(best.v), sig.title.toLowerCase(), C.series],
        [`${(now - best.t).toFixed(1)} s ago`, PHASE_LABEL[best.phase], C.phase[best.phase]],
      ]);
      placeTip(this.tip, this.canvas.parentElement!, cx, Y(best.v));
    } else if (this.hoverX === null) {
      this.tip.hidden = true;
    }
  }
}

// ---------------------------------------------------------------------- histogram
const BIN_EDGES = [5, 10, 20, 50, 100, 200, 500, 1000];
const binName = (i: number) =>
  i === 0 ? '< 5 µs' : i === BIN_EDGES.length ? '> 1 ms' : `${BIN_EDGES[i - 1]}–${BIN_EDGES[i]} µs`;
const compact = (n: number) => (n >= 1e6 ? `${n / 1e6}M` : n >= 1e3 ? `${n / 1e3}K` : `${n}`);

export class Histogram {
  private hist: number[] = [];
  private hover = -1;

  constructor(private canvas: HTMLCanvasElement, private tip: HTMLElement) {
    canvas.addEventListener('pointermove', (e) => {
      this.hover = this.slotAt(e.offsetX);
      this.draw();
      this.showTip();
    });
    canvas.addEventListener('pointerleave', () => {
      this.hover = -1;
      this.tip.hidden = true;
      this.draw();
    });
  }

  set(hist: number[]) {
    this.hist = hist;
    this.draw();
    if (this.hover >= 0) this.showTip();
  }

  private geom() {
    const w = this.canvas.clientWidth, h = this.canvas.clientHeight;
    const L = 40, R = 8, T = 8, B = 30;
    return { w, h, x0: L, x1: w - R, y0: T, y1: h - B, slot: (w - R - L) / 9 };
  }

  private slotAt(x: number): number {
    const g = this.geom();
    const i = Math.floor((x - g.x0) / g.slot);
    return i >= 0 && i < 9 ? i : -1;
  }

  private showTip() {
    if (this.hover < 0 || !this.hist.length) return;
    const total = this.hist.reduce((a, b) => a + b, 0) || 1;
    const n = this.hist[this.hover] ?? 0;
    setTip(this.tip, [
      [`${n.toLocaleString()} ticks`, `(${((100 * n) / total).toFixed(n && n / total < 0.001 ? 3 : 1)}%)`],
      [binName(this.hover), 'from the nominal period', ''],
    ]);
    const g = this.geom();
    placeTip(this.tip, this.canvas.parentElement!, g.x0 + (this.hover + 0.5) * g.slot, g.y0 + 30);
  }

  draw() {
    const { ctx } = fit(this.canvas);
    const g = this.geom();
    if (g.w < 60) return;
    const max = Math.max(1, ...this.hist);
    const top = Math.max(2, Math.ceil(Math.log10(max)));     // decades on the log axis
    const Y = (n: number) => g.y1 - (Math.log10(n) / top) * (g.y1 - g.y0);

    ctx.font = MONO;
    ctx.textAlign = 'right';
    ctx.textBaseline = 'middle';
    const step = top > 4 ? 2 : 1;
    for (let d = 0; d <= top; d += step) {
      const y = Math.round(Y(10 ** d)) + 0.5;
      ctx.strokeStyle = d === 0 ? C.axis : C.grid;
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(g.x0, y);
      ctx.lineTo(g.x1, y);
      ctx.stroke();
      ctx.fillStyle = C.ink2;
      ctx.fillText(compact(10 ** d), g.x0 - 6, y);
    }

    const bw = Math.min(24, g.slot * 0.62);
    for (let i = 0; i < 9; i++) {
      const n = this.hist[i] ?? 0;
      if (n <= 0) continue;
      const cx = g.x0 + (i + 0.5) * g.slot;
      const yTop = Math.min(Y(n), g.y1 - 2);
      const x = cx - bw / 2, r = Math.min(4, bw / 2, g.y1 - yTop);
      ctx.beginPath();                           // rounded data end, square at the baseline
      ctx.moveTo(x, g.y1);
      ctx.lineTo(x, yTop + r);
      ctx.arcTo(x, yTop, x + r, yTop, r);
      ctx.lineTo(x + bw - r, yTop);
      ctx.arcTo(x + bw, yTop, x + bw, yTop + r, r);
      ctx.lineTo(x + bw, g.y1);
      ctx.closePath();
      ctx.fillStyle = C.series;
      ctx.globalAlpha = this.hover === -1 || this.hover === i ? 1 : 0.55;
      ctx.fill();
      ctx.globalAlpha = 1;
    }

    // bin boundaries on the x axis, and the axis title
    ctx.fillStyle = C.ink2;
    ctx.textAlign = 'center';
    ctx.textBaseline = 'alphabetic';
    BIN_EDGES.forEach((e, k) => {
      ctx.fillText(e >= 1000 ? '1k' : `${e}`, g.x0 + (k + 1) * g.slot, g.y1 + 14);
    });
    ctx.font = SANS;
    ctx.fillStyle = C.faint;
    ctx.textAlign = 'right';
    ctx.fillText('period jitter, µs · ticks on a log scale', g.x1, g.y1 + 28);
  }
}
