/**
 * Unified input controller:
 *   - Keyboard: WASD walk, Q/E yaw turn, R/F height, 1/2/3 gaits, Space stop
 *   - Collapsible on-screen virtual dual joystick (pointer/touch)
 *   - Web Gamepad API polling
 */

import type { GaitType } from '../kinematics/constants';

export interface InputSample {
  vxNorm: number; // -1..1 (forward +)
  vyNorm: number; // -1..1 (left +)
  wzNorm: number; // -1..1 (CCW left turn +)
  source: 'idle' | 'keyboard' | 'joystick' | 'gamepad';
}

export interface InputCallbacks {
  onGaitShortcut?: (gait: GaitType) => void;
  onHeightDelta?: (deltaMm: number) => void;
  onStop?: () => void;
}

export class InputController {
  private keys = new Set<string>();
  private joyLeft = { x: 0, y: 0 };   // x=strafe right(+), y=forward(+)
  private joyRight = { x: 0, y: 0 };  // x=turn right(+)
  private joystickContainer: HTMLElement | null = null;
  private callbacks: InputCallbacks;
  private destroyed = false;

  private readonly onKeyDown = (e: KeyboardEvent) => {
    // Ignore shortcuts while typing in inputs
    const tag = (e.target as HTMLElement | null)?.tagName;
    if (tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT') return;

    const code = e.code;
    if (
      code === 'Space' ||
      code === 'ArrowUp' ||
      code === 'ArrowDown' ||
      code === 'ArrowLeft' ||
      code === 'ArrowRight'
    ) {
      e.preventDefault();
    }

    this.keys.add(code);

    if (code === 'Digit1') this.callbacks.onGaitShortcut?.('tripod');
    if (code === 'Digit2') this.callbacks.onGaitShortcut?.('ripple');
    if (code === 'Digit3') this.callbacks.onGaitShortcut?.('wave');
    if (code === 'KeyR') this.callbacks.onHeightDelta?.(-10); // taller (more negative footHeight)
    if (code === 'KeyF') this.callbacks.onHeightDelta?.(10);  // lower
    if (code === 'Space') {
      this.joyLeft = { x: 0, y: 0 };
      this.joyRight = { x: 0, y: 0 };
      this.callbacks.onStop?.();
    }
  };

  private readonly onKeyUp = (e: KeyboardEvent) => {
    this.keys.delete(e.code);
  };

  private readonly onBlur = () => {
    this.keys.clear();
  };

  constructor(callbacks: InputCallbacks = {}) {
    this.callbacks = callbacks;
    window.addEventListener('keydown', this.onKeyDown);
    window.addEventListener('keyup', this.onKeyUp);
    window.addEventListener('blur', this.onBlur);
  }

  public sample(): InputSample {
    // 1. Check virtual joystick first
    if (
      Math.abs(this.joyLeft.x) > 0.04 ||
      Math.abs(this.joyLeft.y) > 0.04 ||
      Math.abs(this.joyRight.x) > 0.04
    ) {
      return {
        vxNorm: this.joyLeft.y,
        vyNorm: -this.joyLeft.x,
        wzNorm: -this.joyRight.x,
        source: 'joystick',
      };
    }

    // 2. Check keyboard
    let vx = 0;
    let vy = 0;
    let wz = 0;
    if (this.keys.has('KeyW') || this.keys.has('ArrowUp')) vx += 1;
    if (this.keys.has('KeyS') || this.keys.has('ArrowDown')) vx -= 1;
    if (this.keys.has('KeyA') || this.keys.has('ArrowLeft')) vy += 1;
    if (this.keys.has('KeyD') || this.keys.has('ArrowRight')) vy -= 1;
    if (this.keys.has('KeyQ')) wz += 1;
    if (this.keys.has('KeyE')) wz -= 1;

    if (vx !== 0 || vy !== 0 || wz !== 0) {
      const mag = Math.hypot(vx, vy);
      if (mag > 1) {
        vx /= mag;
        vy /= mag;
      }
      return { vxNorm: vx, vyNorm: vy, wzNorm: wz, source: 'keyboard' };
    }

    // 3. Check Web Gamepad API
    if (typeof navigator !== 'undefined' && navigator.getGamepads) {
      const pads = navigator.getGamepads();
      for (const pad of pads) {
        if (!pad) continue;
        const dz = (v: number) => (Math.abs(v) < 0.14 ? 0 : v);
        const ly = -dz(pad.axes[1] ?? 0);
        const lx = dz(pad.axes[0] ?? 0);
        const rx = dz(pad.axes[2] ?? 0);
        if (ly !== 0 || lx !== 0 || rx !== 0) {
          return {
            vxNorm: ly,
            vyNorm: -lx,
            wzNorm: -rx,
            source: 'gamepad',
          };
        }
      }
    }

    return { vxNorm: 0, vyNorm: 0, wzNorm: 0, source: 'idle' };
  }

  /** Build and mount a collapsible virtual dual-joystick overlay. */
  public mountVirtualJoysticks(parent: HTMLElement): HTMLElement {
    const wrap = document.createElement('div');
    wrap.className = 'virtual-joysticks hidden';

    const leftPad = this.createJoystickPad('Traslación', (nx, ny) => {
      this.joyLeft = { x: nx, y: ny };
    });
    const rightPad = this.createJoystickPad('Giro Yaw', (nx) => {
      this.joyRight = { x: nx, y: 0 };
    }, true);

    wrap.appendChild(leftPad);
    wrap.appendChild(rightPad);
    parent.appendChild(wrap);
    this.joystickContainer = wrap;
    return wrap;
  }

  public setVirtualJoysticksVisible(visible: boolean): void {
    this.joystickContainer?.classList.toggle('hidden', !visible);
    if (!visible) {
      this.joyLeft = { x: 0, y: 0 };
      this.joyRight = { x: 0, y: 0 };
    }
  }

  private createJoystickPad(
    label: string,
    onChange: (nx: number, ny: number) => void,
    horizontalOnly = false,
  ): HTMLElement {
    const pad = document.createElement('div');
    pad.className = 'joy-pad';

    const ring = document.createElement('div');
    ring.className = 'joy-ring';
    const knob = document.createElement('div');
    knob.className = 'joy-knob';
    ring.appendChild(knob);

    const caption = document.createElement('span');
    caption.className = 'joy-label';
    caption.textContent = label;

    pad.appendChild(ring);
    pad.appendChild(caption);

    let activePointerId: number | null = null;
    const maxRadius = 38;

    const updateKnob = (clientX: number, clientY: number) => {
      const rect = ring.getBoundingClientRect();
      const cx = rect.left + rect.width / 2;
      const cy = rect.top + rect.height / 2;
      let dx = clientX - cx;
      let dy = horizontalOnly ? 0 : clientY - cy;
      const dist = Math.hypot(dx, dy);
      if (dist > maxRadius) {
        dx = (dx / dist) * maxRadius;
        dy = (dy / dist) * maxRadius;
      }
      knob.style.transform = `translate(${dx}px, ${dy}px)`;
      onChange(dx / maxRadius, -dy / maxRadius);
    };

    const reset = () => {
      activePointerId = null;
      knob.style.transform = 'translate(0px, 0px)';
      onChange(0, 0);
    };

    ring.addEventListener('pointerdown', (e) => {
      activePointerId = e.pointerId;
      ring.setPointerCapture(e.pointerId);
      updateKnob(e.clientX, e.clientY);
    });

    ring.addEventListener('pointermove', (e) => {
      if (activePointerId !== e.pointerId) return;
      updateKnob(e.clientX, e.clientY);
    });

    ring.addEventListener('pointerup', reset);
    ring.addEventListener('pointercancel', reset);

    return pad;
  }

  public dispose(): void {
    if (this.destroyed) return;
    this.destroyed = true;
    window.removeEventListener('keydown', this.onKeyDown);
    window.removeEventListener('keyup', this.onKeyUp);
    window.removeEventListener('blur', this.onBlur);
    this.joystickContainer?.remove();
  }
}
