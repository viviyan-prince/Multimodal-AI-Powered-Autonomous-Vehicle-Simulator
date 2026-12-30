// Pure automatic turn-indicator controller (left / right / off).
// Autopilot prioritizes active navigation maneuvers & backend turn requests with route-change debounce
// and post-turn heading-stabilization cancellation. Manual mode detects intentional turns using filtered
// steering angle with activation/release hysteresis. Never activates left and right simultaneously.

export type IndicatorSide = "left" | "right" | null;

export interface IndicatorManeuver {
  kind: string;
  at: number;
  exitNo?: number;
  side?: "left" | "right";
}

export interface TurnIndicatorInput {
  dt: number;
  simT: number;
  mode: "MANUAL" | "AUTOPILOT";
  ignition: boolean;
  gear: string;
  speed: number;
  steer: number;
  heading: number;
  /** Explicit Q/E driver turn or manual stalk override. */
  driverOverride: IndicatorSide;
  /** Active backend junction turn execution (if any). */
  backendTurn: { direction: string | null; state: string } | null;
  /** Active navigation state from useNav. */
  nav: {
    phase: string;
    routeId: string | null;
    at: number;
    maneuvers: IndicatorManeuver[];
  } | null;
}

export interface TurnIndicatorOutput {
  state: IndicatorSide;
  blinkOn: boolean;
  leftOn: boolean;
  rightOn: boolean;
}

const BLINK_PERIOD_S = 1.0; // ~1 Hz flash (0.5 s ON / 0.5 s OFF)
const BLINK_DUTY = 0.5;

// Manual steering thresholds & hysteresis
const MANUAL_FILT_HZ = 8.0;
const MANUAL_ON_STEER = 0.16; // ~9.2 deg wheel angle -> rejects minor lane corrections
const MANUAL_ON_HOLD_S = 0.25;
const MANUAL_OFF_STEER = 0.06; // ~3.4 deg -> stabilized straight on new road
const MANUAL_OFF_HOLD_S = 0.65;
const MANUAL_FLIP_STEER = 0.18;
const MANUAL_FLIP_HOLD_S = 0.30;
const MANUAL_MIN_SPEED = 0.5;

// Autopilot navigation latch & completion rules
const NAV_MIN_ACTIVATE_M = 25;
const NAV_MAX_ACTIVATE_M = 75;
const NAV_TURN_DONE_HEADING_RAD = 0.42; // ~24 deg cumulative heading change
const NAV_STABLE_STEER_RAD = 0.08;
const NAV_STABLE_HOLD_S = 0.55;
const NAV_PASS_MARGIN_M = 45;
const ROUTE_DEBOUNCE_S = 0.45;
const MANUAL_OVERRIDE_TIMEOUT_S = 20.0;

function wrapAngle(a: number): number {
  let r = a;
  while (r > Math.PI) r -= Math.PI * 2;
  while (r < -Math.PI) r += Math.PI * 2;
  return r;
}

export function maneuverIndicatorSide(m: IndicatorManeuver): IndicatorSide {
  if (m.side === "left" || m.side === "right") return m.side;
  if (m.kind === "left") return "left";
  if (m.kind === "right") return "right";
  if (m.kind === "uturn" || m.kind === "u-turn") return "right"; // keep-left traffic U-turn crosses oncoming right
  if (m.kind === "roundabout") {
    if (m.exitNo === 1) return "left";
    if (m.exitNo === 3) return "right";
    return null;
  }
  return null;
}

interface LatchedTurn {
  routeId: string | null;
  manAt: number;
  side: "left" | "right";
  startHeading: number;
  enteredTurn: boolean;
  stableT: number;
}

export class TurnIndicatorController {
  private state: IndicatorSide = null;
  private blinkStartT = 0;

  // Manual steering detection state
  private filtSteer = 0;
  private onCandSide: IndicatorSide = null;
  private onCandT = 0;
  private offT = 0;
  private flipCandT = 0;
  private overrideStartT = 0;
  private lastOverride: IndicatorSide = null;

  // Autopilot navigation maneuver latch & route-change debounce
  private latched: LatchedTurn | null = null;
  private lastRouteId: string | null = null;
  private pendingCancelT = 0;
  private pendingFlipSide: IndicatorSide = null;
  private pendingFlipT = 0;

  reset(): void {
    this.state = null;
    this.blinkStartT = 0;
    this.filtSteer = 0;
    this.onCandSide = null;
    this.onCandT = 0;
    this.offT = 0;
    this.flipCandT = 0;
    this.overrideStartT = 0;
    this.lastOverride = null;
    this.latched = null;
    this.lastRouteId = null;
    this.pendingCancelT = 0;
    this.pendingFlipSide = null;
    this.pendingFlipT = 0;
  }

  private setState(next: IndicatorSide, simT: number): void {
    if (next === this.state) return;
    this.state = next;
    if (next !== null) this.blinkStartT = simT; // light turns ON immediately on activation
    this.onCandT = 0;
    this.onCandSide = null;
    this.offT = 0;
    this.flipCandT = 0;
    this.pendingCancelT = 0;
    this.pendingFlipSide = null;
    this.pendingFlipT = 0;
  }

  private output(simT: number): TurnIndicatorOutput {
    if (this.state === null) {
      return { state: null, blinkOn: false, leftOn: false, rightOn: false };
    }
    const phase = ((simT - this.blinkStartT) % BLINK_PERIOD_S + BLINK_PERIOD_S) % BLINK_PERIOD_S;
    const blinkOn = phase < BLINK_PERIOD_S * BLINK_DUTY;
    return {
      state: this.state,
      blinkOn,
      leftOn: this.state === "left" && blinkOn,
      rightOn: this.state === "right" && blinkOn,
    };
  }

  step(inp: TurnIndicatorInput): TurnIndicatorOutput {
    const dt = Math.max(0, Math.min(0.2, inp.dt));
    // Smooth steering filter used for manual detection & completion stabilization
    const kF = 1 - Math.exp(-MANUAL_FILT_HZ * dt);
    this.filtSteer += (inp.steer - this.filtSteer) * kF;

    if (!inp.ignition || inp.gear === "P") {
      this.latched = null;
      this.setState(null, inp.simT);
      return this.output(inp.simT);
    }

    // Track explicit manual Q/E driver override edge
    if (inp.driverOverride !== this.lastOverride) {
      this.lastOverride = inp.driverOverride;
      this.overrideStartT = inp.simT;
    }

    // Explicit driver override (Q / E command) takes immediate priority until cancelled / finished
    if (inp.driverOverride !== null) {
      if (inp.mode === "MANUAL" && inp.simT - this.overrideStartT > MANUAL_OVERRIDE_TIMEOUT_S) {
        this.setState(null, inp.simT);
      } else {
        this.setState(inp.driverOverride, inp.simT);
      }
      return this.output(inp.simT);
    }

    if (inp.mode === "AUTOPILOT") {
      return this.stepAutopilot(inp, dt);
    }
    return this.stepManual(inp, dt);
  }

  private stepAutopilot(inp: TurnIndicatorInput, dt: number): TurnIndicatorOutput {
    // 1. Active backend junction turn execution (if any)
    const bt = inp.backendTurn;
    if (bt && (bt.direction === "left" || bt.direction === "right") &&
        ["gap", "approach", "turning", "yield"].includes(bt.state)) {
      this.setState(bt.direction, inp.simT);
      return this.output(inp.simT);
    }

    const nav = inp.nav;
    const activeRoute = nav && nav.phase === "active" && nav.routeId ? nav : null;
    const routeChanged = (activeRoute?.routeId ?? null) !== this.lastRouteId;
    if (routeChanged) {
      this.lastRouteId = activeRoute?.routeId ?? null;
    }

    // 2. If already latched onto a turn maneuver, hold through the turn until complete & stabilized
    if (this.latched) {
      const l = this.latched;
      const dh = Math.abs(wrapAngle(inp.heading - l.startHeading));
      if (dh >= NAV_TURN_DONE_HEADING_RAD) l.enteredTurn = true;

      if (l.enteredTurn) {
        // Auto-cancel once steered straight & settled after turning onto the new road
        if (Math.abs(this.filtSteer) < NAV_STABLE_STEER_RAD && (!activeRoute || activeRoute.routeId !== l.routeId || activeRoute.at >= l.manAt + 4)) {
          l.stableT += dt;
        } else {
          l.stableT = 0;
        }
        if (l.stableT >= NAV_STABLE_HOLD_S) {
          this.latched = null;
          this.setState(null, inp.simT);
          return this.output(inp.simT);
        }
      } else if (!activeRoute) {
        // Route cancelled or arrived before turning: debounce before switching off
        this.pendingCancelT += dt;
        if (this.pendingCancelT >= ROUTE_DEBOUNCE_S) {
          this.latched = null;
          this.setState(null, inp.simT);
        }
        return this.output(inp.simT);
      } else if (activeRoute.routeId !== l.routeId) {
        // Route changed before turning: check if new route agrees or requires a debounced change
        const nextSide = this.findUpcomingManeuver(activeRoute, inp.speed);
        if (nextSide && nextSide.side === l.side) {
          // Seamless re-latch onto matching direction without blinking off
          this.latched = {
            routeId: activeRoute.routeId, manAt: nextSide.man.at, side: nextSide.side,
            startHeading: l.startHeading, enteredTurn: l.enteredTurn, stableT: 0,
          };
          this.pendingCancelT = 0;
          this.pendingFlipT = 0;
          this.pendingFlipSide = null;
        } else if (nextSide && nextSide.side !== l.side) {
          if (this.pendingFlipSide !== nextSide.side) {
            this.pendingFlipSide = nextSide.side;
            this.pendingFlipT = dt;
          } else {
            this.pendingFlipT += dt;
          }
          if (this.pendingFlipT >= ROUTE_DEBOUNCE_S) {
            this.latched = {
              routeId: activeRoute.routeId, manAt: nextSide.man.at, side: nextSide.side,
              startHeading: inp.heading, enteredTurn: false, stableT: 0,
            };
            this.setState(nextSide.side, inp.simT);
          }
        } else {
          this.pendingCancelT += dt;
          if (this.pendingCancelT >= ROUTE_DEBOUNCE_S) {
            this.latched = null;
            this.setState(null, inp.simT);
          }
        }
        return this.output(inp.simT);
      } else if (activeRoute.at > l.manAt + NAV_PASS_MARGIN_M) {
        // Passed the planned maneuver without turning (interrupted / skipped turn)
        this.latched = null;
        this.setState(null, inp.simT);
        return this.output(inp.simT);
      }

      this.pendingCancelT = 0;
      this.setState(l.side, inp.simT);
      return this.output(inp.simT);
    }

    // 3. Not latched: check upcoming navigation maneuver within speed-scaled activation distance
    if (activeRoute) {
      const upcoming = this.findUpcomingManeuver(activeRoute, inp.speed);
      if (upcoming) {
        this.latched = {
          routeId: activeRoute.routeId,
          manAt: upcoming.man.at,
          side: upcoming.side,
          startHeading: inp.heading,
          enteredTurn: false,
          stableT: 0,
        };
        this.setState(upcoming.side, inp.simT);
        return this.output(inp.simT);
      }
      this.setState(null, inp.simT);
      return this.output(inp.simT);
    }

    // 4. Autopilot without an active route: fall back to filtered steering threshold
    return this.stepManual(inp, dt);
  }

  private findUpcomingManeuver(
    nav: { at: number; maneuvers: IndicatorManeuver[] },
    speed: number,
  ): { man: IndicatorManeuver; side: "left" | "right" } | null {
    const activateDist = Math.max(NAV_MIN_ACTIVATE_M, Math.min(NAV_MAX_ACTIVATE_M, Math.abs(speed) * 4.5 + 15));
    for (const m of nav.maneuvers) {
      const dist = m.at - nav.at;
      if (dist < -10) continue;
      if (dist > activateDist) break;
      const side = maneuverIndicatorSide(m);
      if (side !== null) return { man: m, side };
    }
    return null;
  }

  private stepManual(inp: TurnIndicatorInput, dt: number): TurnIndicatorOutput {
    const movingFwd = inp.gear === "D" && Math.abs(inp.speed) >= MANUAL_MIN_SPEED;
    const s = this.filtSteer;
    const absS = Math.abs(s);

    if (this.state === null) {
      if (movingFwd && absS >= MANUAL_ON_STEER) {
        const cand: "left" | "right" = s > 0 ? "left" : "right";
        if (this.onCandSide !== cand) {
          this.onCandSide = cand;
          this.onCandT = dt;
        } else {
          this.onCandT += dt;
        }
        if (this.onCandT >= MANUAL_ON_HOLD_S) {
          this.setState(cand, inp.simT);
        }
      } else {
        this.onCandSide = null;
        this.onCandT = 0;
      }
      return this.output(inp.simT);
    }

    // Active manual indicator: release hysteresis or opposite-direction switch hysteresis
    const wantFlip: "left" | "right" | null =
      this.state === "left" && s <= -MANUAL_FLIP_STEER ? "right"
        : this.state === "right" && s >= MANUAL_FLIP_STEER ? "left"
          : null;

    if (wantFlip && movingFwd) {
      this.flipCandT += dt;
      this.offT = 0;
      if (this.flipCandT >= MANUAL_FLIP_HOLD_S) {
        this.setState(wantFlip, inp.simT);
      }
      return this.output(inp.simT);
    }
    this.flipCandT = 0;

    if (absS <= MANUAL_OFF_STEER || inp.gear === "N" || inp.gear === "R") {
      this.offT += dt;
      if (this.offT >= MANUAL_OFF_HOLD_S) {
        this.setState(null, inp.simT);
      }
    } else {
      this.offT = 0;
    }
    return this.output(inp.simT);
  }
}
