// "Describe a robot": a scripted preview of an AI robot builder, in the Playground.
// Copyright 2026 The mjrt authors. Licensed under the Apache License, Version 2.0.
//
// There is no AI model here. The description is matched by keywords to one of the robots
// prepared in models/play/, and the panel says so. What follows is real: the robot's files
// go into the editor, MuJoCo compiles the model on QNX, and ctl_lua runs the code there.
import { EXAMPLES, type Playground } from './playground';

interface Robot {
  id: keyof typeof EXAMPLES;
  strong: RegExp[];            // enough to pick this robot
  weak: RegExp[];              // decide between robots, or pick one when nothing else matches
  about: string;
}

const ROBOTS: Robot[] = [
  {
    id: 'hexapod',
    strong: [/\b(six|6)[- ]?leg/, /\bhexapod/, /\b(insect|ant|beetle|bug|cockroach)\b/],
    weak: [/\b(walk|crawl)(s|ing|er)?\b/, /\blegs?\b/, /\blegged\b/],
    about: '18 motors, three per leg. The legs step in two groups of three, with inverse kinematics for every foot.',
  },
  {
    id: 'balancer',
    strong: [/\b(two|2)[- ]?wheel/, /\bsegway/, /\bself[- ]?balanc/, /\bbalances? itself\b/],
    weak: [/\bbalanc/, /\bupright\b/],
    about: 'Two motors, one per wheel. It gets up off its bumper, then leans to roll back and forth.',
  },
  {
    id: 'arm',
    strong: [/\b(robot(ic)?|two[- ]?link|2[- ]?link)[- ]arm\b/, /\barm\b/, /\bmanipulator/],
    weak: [/\b(draw|reach|trace)(s|ing)?\b/, /\bcircles?\b/],
    about: 'Two motors. Inverse kinematics follows the circle, and the code carries the arm’s weight.',
  },
  {
    id: 'cartpole',
    strong: [/\bcart[- ]?pole/, /\binverted pendulum/, /\b(pole|stick|broom(stick)?)\b.*\b(cart|trolley)\b/, /\b(cart|trolley)\b.*\b(pole|stick|broom(stick)?)\b/],
    weak: [/\bcart\b/, /\bpole\b/],
    about: 'One motor pushes the cart. Four LQR gains keep the pole up.',
  },
  {
    id: 'pendulum',
    strong: [/\bpendulum/, /\bswing[- ]?up\b/],
    weak: [/\bswing(s|ing)?\b/],
    about: 'One motor, too weak to lift the arm, so the code pumps energy in by swinging.',
  },
];

const SUGGESTIONS = [
  'A six-legged robot that walks',
  'A two-wheeled robot that balances itself',
  'A robot arm that draws a circle',
];

const DOG = /\b(dogs?|puppy|quadruped|(four|4)[- ]?leg(s|ged)?)\b/;
// things none of the robots is: without a strong match, a weak one would be misleading
const OTHER = /\b(biped|humanoid|human|drone|quadcopter|fly(ing)?|swim(ming)?|fish|snake|car|truck|spider|(one|two|three|five|eight|1|2|3|5|8)[- ]?leg(s|ged)?|(one|three|four|six|1|3|4|6)[- ]?wheel(s|ed)?)\b/;

/** The prepared robot that fits a description, 'dog' for the quadruped, or null. */
export function matchRobot(description: string): Robot | 'dog' | null {
  const text = description.toLowerCase();
  const hits = (list: RegExp[]) => list.filter((r) => r.test(text)).length;
  let best: Robot | null = null;
  let score = 0;
  for (const r of ROBOTS) {
    const strong = hits(r.strong);
    const s = strong ? 10 * strong + hits(r.weak) : OTHER.test(text) ? 0 : hits(r.weak);
    if (s > score) [best, score] = [r, s];
  }
  if (score < 10 && DOG.test(text)) return 'dog';
  return best;
}

type StepState = 'busy' | 'done' | 'failed';

export class Builder {
  private input: HTMLTextAreaElement;
  private go: HTMLButtonElement;
  private log: HTMLElement;
  private toggle: HTMLButtonElement;

  constructor(
    private root: HTMLElement,
    private play: Playground,
    private openQuadruped: () => void,
  ) {
    this.input = root.querySelector('#build-text')!;
    this.go = root.querySelector('#build-go')!;
    this.log = root.querySelector('#build-log')!;
    this.toggle = document.querySelector('#build-toggle')!;
    this.toggle.addEventListener('click', () => this.setOpen(!!this.root.hidden));
    this.setOpen(!matchMedia('(max-width: 1100px)').matches);   // no room for both by default there
    this.go.addEventListener('click', () => void this.build());
    this.input.addEventListener('keydown', (e) => {
      if (e.key !== 'Enter' || e.shiftKey || e.isComposing) return;
      e.preventDefault();
      void this.build();
    });
    this.suggest('Try one of these:');
  }

  private setOpen(open: boolean) {
    this.root.hidden = !open;
    this.toggle.setAttribute('aria-expanded', String(open));
  }

  private say(text: string): HTMLElement {
    const p = document.createElement('p');
    p.textContent = text;
    this.log.append(p);
    this.log.scrollTop = this.log.scrollHeight;
    return p;
  }

  private suggest(text: string) {
    this.say(text);
    for (const s of SUGGESTIONS) {
      const b = document.createElement('button');
      b.className = 'build-chip';
      b.textContent = s;
      b.addEventListener('click', () => {
        this.input.value = s;
        void this.build();
      });
      this.log.append(b);
    }
  }

  private step(text: string) {
    const li = document.createElement('div');
    li.className = 'build-step';
    li.textContent = text;
    const set = (state: StepState, newText?: string) => {
      li.dataset.state = state;
      if (newText) li.textContent = newText;
      this.log.scrollTop = this.log.scrollHeight;
    };
    this.log.append(li);
    set('busy');
    return set;
  }

  private async build() {
    const text = this.input.value.trim();
    if (!text) return this.input.focus();
    if (this.play.isBusy()) return;
    this.log.replaceChildren();

    const robot = matchRobot(text);
    if (robot === 'dog') {
      this.say('The robot dog already has its own tab: drive it, make it jump, or stress-test it.');
      const b = document.createElement('button');
      b.className = 'build-chip';
      b.textContent = 'Open the Quadruped tab';
      b.addEventListener('click', this.openQuadruped);
      this.log.append(b);
      return;
    }
    if (!robot) {
      this.suggest('None of the prepared robots fits that description. This preview can build:');
      return;
    }

    this.go.disabled = true;
    try {
      this.step('')('done', `Closest prepared robot: ${EXAMPLES[robot.id].title}`);
      let set = this.step('Writing model.xml');
      const ok = await this.play.build(robot.id, (next) => {
        set('done');
        set = this.step({
          code: 'Writing controller.lua',
          compile: 'MuJoCo compiles the model on QNX, and mjrt restarts with it',
          control: 'The controller takes over on QNX',
        }[next]);
      });
      if (ok) {
        set('done', 'Running on QNX, 500 times a second');
        this.say(robot.about);
        this.say('Now it’s yours: edit the code and press Run on QNX.');
      } else {
        set('failed');
        this.say('That didn’t work. The message above the editor and the Events list say why.');
      }
    } finally {
      this.go.disabled = false;
    }
  }
}
