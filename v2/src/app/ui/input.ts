// Keyboard and gamepad. Drive commands stream at 10 Hz while a key or stick is held (the rover drops manual drive
// after manualTimeout without one), and one stop is sent on release. Shortcuts: Space stop, Esc E-stop, R reset,
// H hold, P pause, J judge, O overlays, C camera, L link source, U cycle HUD layer, K save a 2x still.
import { D } from '../../params/vehicle.ts';
import type { AppCtx, Hud } from './hud.ts';

const W_MAX = 0.35; // rad/s at full stick [operator feel, not a vehicle limit]

export class Input {
  private readonly keys = new Set<string>();
  private readonly ctx: AppCtx; private readonly hud: Hud;
  private driving = false; private lastSend = 0;
  private padIndex = -1;

  constructor(ctx: AppCtx, hud: Hud) {
    this.ctx = ctx; this.hud = hud;
    window.addEventListener('keydown', (e) => this.down(e));
    window.addEventListener('keyup', (e) => this.keys.delete(e.code));
    window.addEventListener('blur', () => this.keys.clear());
    window.addEventListener('gamepadconnected', (e) => { this.padIndex = (e as GamepadEvent).gamepad.index; ctx.toast('Gamepad connected: left stick drives, A stop, B E-stop'); });
    window.addEventListener('gamepaddisconnected', () => { this.padIndex = -1; });
  }

  private down(e: KeyboardEvent): void {
    const t = e.target as HTMLElement | null;
    if (e.metaKey || e.ctrlKey || e.altKey) return;
    const c = this.ctx;
    // The operator must be able to stop even when a form control has focus.
    if (e.code === 'Escape') { void c.send({ kind: 'estop' }, 'local'); return; }
    const choice = t instanceof HTMLSelectElement || (t instanceof HTMLInputElement && t.type === 'checkbox');
    if (choice) {
      // Keep arrows and space native. Camera and display shortcuts remain available.
      if (!['KeyO', 'KeyC', 'KeyU', 'KeyJ'].includes(e.code)) return;
      e.preventDefault();
    } else if (t instanceof HTMLInputElement || t instanceof HTMLTextAreaElement || t?.isContentEditable) return;
    switch (e.code) {
      case 'Space': e.preventDefault(); void c.send({ kind: 'stop' }); return;
      case 'KeyR': void c.send({ kind: 'reset' }); return;
      case 'KeyH': void c.send({ kind: 'hold' }); return;
      case 'KeyP': c.bridge.pause(!(c.ui?.paused ?? false)); return;
      case 'KeyF': void c.send({ kind: 'mission', id: 'CY' }); return;
      case 'KeyJ': c.toggleJudge(); return;
      case 'KeyO': this.hud.toggleOverlays(); return;
      case 'KeyC': this.hud.cycleCam(); return;
      case 'KeyL': this.hud.toggleLink(); return;
      case 'KeyU': this.hud.cycleLayer(); return;
      case 'KeyK': void c.scene?.capture(2); return;
    }
    if (['KeyW', 'KeyA', 'KeyS', 'KeyD', 'ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight'].includes(e.code)) { e.preventDefault(); this.keys.add(e.code); }
  }

  /** Called every animation frame; sends at most 10 commands a second. */
  tick(now: number): void {
    let v = 0, w = 0;
    const k = this.keys;
    if (k.has('KeyW') || k.has('ArrowUp')) v += 1;
    if (k.has('KeyS') || k.has('ArrowDown')) v -= 1;
    if (k.has('KeyA') || k.has('ArrowLeft')) w += 1;
    if (k.has('KeyD') || k.has('ArrowRight')) w -= 1;
    const pad = this.padIndex >= 0 && navigator.getGamepads ? navigator.getGamepads()[this.padIndex] : null;
    if (pad) {
      const dz = (x: number): number => (Math.abs(x) < 0.12 ? 0 : x);
      const sv = -dz(pad.axes[1] ?? 0), sw = -dz(pad.axes[0] ?? 0);
      if (sv || sw) { v = sv; w = sw; }
      if (pad.buttons[0]?.pressed && now - this.lastSend > 300) { this.lastSend = now; void this.ctx.send({ kind: 'stop' }); }
      if (pad.buttons[1]?.pressed && now - this.lastSend > 300) { this.lastSend = now; void this.ctx.send({ kind: 'estop' }, 'local'); }
    }
    const active = v !== 0 || w !== 0;
    if (active && now - this.lastSend >= 100) {
      this.lastSend = now; this.driving = true;
      void this.ctx.send({ kind: 'drive', v: v * D.speedEmpty, w: w * W_MAX });
    } else if (!active && this.driving) {
      this.driving = false;
      void this.ctx.send({ kind: 'stop' });
    }
  }
}
