// Small stroke icons (24x24 grid, drawn with currentColor).
// Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.

const paths = {
  kill: '<circle cx="12" cy="12" r="9"/><path d="M9 9l6 6M15 9l-6 6"/>',
  hang: '<circle cx="12" cy="12" r="9"/><path d="M12 7v5l3 2"/>',
  nan: '<path d="M12 3.5l9.5 16.5h-19z"/><path d="M12 10v4.5M12 17.4v.1"/>',
  crash: '<path d="M13 2.5L4.5 13.5H11l-1 8 8.5-11H12z"/>',
  escape: '<path d="M12 3l7.5 3v5.5c0 4.6-3.2 8-7.5 9.5-4.3-1.5-7.5-4.9-7.5-9.5V6z"/><path d="M9.5 12.5l2 2 3.5-4"/>',
  reset: '<path d="M4.5 12a7.5 7.5 0 1 0 2.4-5.5"/><path d="M4.5 4v4h4"/>',
  pause: '<path d="M9 6v12M15 6v12"/>',
  play: '<path d="M8 5.5l10.5 6.5L8 18.5z"/>',
  safe: '<circle cx="12" cy="12" r="9"/><circle cx="12" cy="12" r="3.8"/><path d="M5.6 5.6l3.7 3.7M14.7 14.7l3.7 3.7M18.4 5.6l-3.7 3.7M9.3 14.7l-3.7 3.7"/>',
  camera: '<circle cx="12" cy="12" r="6.5"/><path d="M12 2.5v4M12 17.5v4M2.5 12h4M17.5 12h4"/>',
  ok: '<circle cx="12" cy="12" r="9"/><path d="M8 12.3l2.8 2.8L16.2 9.5"/>',
  warn: '<path d="M12 3.5l9.5 16.5h-19z"/><path d="M12 10v4.5M12 17.4v.1"/>',
  down: '<circle cx="12" cy="12" r="9"/><path d="M9 9l6 6M15 9l-6 6"/>',
  push: '<path d="M4 12h14M13 7l5 5-5 5"/>',
  note: '<path d="M4.5 5h15v10.5H10l-5.5 4z"/>',
  info: '<circle cx="12" cy="12" r="2.6"/>',
  power: '<path d="M12 3v8"/><path d="M6.6 6.8a7.5 7.5 0 1 0 10.8 0"/>',
} as const;

export type IconName = keyof typeof paths;

export function icon(name: IconName): string {
  return `<svg class="i" viewBox="0 0 24 24" aria-hidden="true">${paths[name]}</svg>`;
}
