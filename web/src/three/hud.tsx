// Live AI HUD (React): vehicle state + command buttons + event log (left), AI / planner panel (right).
// The simulator pushes a snapshot ~5 times a second; buttons call the same command() as the keyboard and the
// HTTP command API, so every control path follows one set of rules.
import { createPortal } from "react-dom";
import { createRoot } from "react-dom/client";
import { create } from "zustand";

export interface HudEvent { t: number; level: "info" | "warning" | "critical"; code: string; text: string }
export interface HudSnapshot {
  mode: "MANUAL" | "AUTOPILOT"; ignition: boolean; speedKmh: number; setKmh: number; gear: string;
  autopilotPending: boolean;
  recovery: { active: boolean; state: string; reason: string; target_lane?: string | null } | null;
  headlights: boolean; indicator: null | "left" | "right"; horn: boolean; camera: string; doorOpen: boolean;
  recording: { active: boolean; id?: string; elapsed_s?: number }; controlledStop: boolean;
  turn: { state: string; direction: string | null; reason: string; yielding: boolean } | null; turnReq: string | null;
  ai: { link: string; detail: string; fps: number; inferMs: number | null; ageMs: number | null; rttMs: number;
    camera: number; lidarOnly: number; persons: number; vehicles: number };
  planner: { state: string; reason: string; targetKmh: number } | null; lead: string | null;
  signal: { state: string; distance: number; decision: string; reason: string } | null; lane: string | null;
  alerts: { code: string; level: "info" | "warning" | "critical"; text: string }[]; events: HudEvent[]; simT: number;
}
type Cmd = (name: string, args?: Record<string, unknown>, source?: string) => { ok: boolean; message: string };

const useHud = create<{ s: HudSnapshot | null }>(() => ({ s: null }));
let cmd: Cmd = () => ({ ok: false, message: "not ready" });

const C = { bg: "rgba(10,12,15,.74)", k: "#8fa1b3", cyan: "#3dd6f5", text: "#e8ecf1", red: "#ff3b30", amber: "#f5a623", green: "#30d158" };
const LVL: Record<string, string> = { critical: "rgba(255,59,48,.88)", warning: "rgba(245,166,35,.85)", info: "rgba(61,214,245,.2)" };
const SIG: Record<string, string> = { red: "#ff3b30", yellow: "#ffc400", green: "#30d158", unknown: "#9aa4ae" };
const card: React.CSSProperties = { background: C.bg, borderRadius: 8, padding: "8px 8px", pointerEvents: "auto", color: C.text,
  font: "12px/1.45 Inter, system-ui, sans-serif" };
const k: React.CSSProperties = { color: C.k };

function Btn({ label, name, args, active, title, style }: {
  label: string; name: string; args?: Record<string, unknown>; active?: boolean; title: string; style?: React.CSSProperties;
}) {
  return (
    <button type="button" title={title} aria-pressed={active}
      onClick={(e) => { (e.currentTarget as HTMLButtonElement).blur(); cmd(name, args ?? {}, "hud"); }}
      style={{ background: active ? "rgba(61,214,245,.28)" : "rgba(255,255,255,.07)", color: active ? C.cyan : C.text,
        border: `1px solid ${active ? "rgba(61,214,245,.7)" : "rgba(255,255,255,.14)"}`, borderRadius: 6, height: 28,
        padding: "0 5px", font: "600 10.5px/1 Inter, system-ui, sans-serif", cursor: "pointer", whiteSpace: "nowrap",
        display: "inline-flex", alignItems: "center", justifyContent: "center", boxSizing: "border-box", ...style }}>{label}</button>
  );
}

function ModeToggle({ mode }: { mode: HudSnapshot["mode"] }) {
  const segBtn = (active: boolean): React.CSSProperties => ({
    flex: "1 1 auto", minWidth: 0, height: "100%", padding: "0 4px", border: "none", cursor: "pointer", whiteSpace: "nowrap",
    font: "600 10px/1 Inter, system-ui, sans-serif",
    background: active ? "rgba(61,214,245,.28)" : "transparent",
    color: active ? C.cyan : C.text,
    boxShadow: active ? "inset 0 0 0 1px rgba(61,214,245,.7)" : "none",
    borderRadius: 5,
    boxSizing: "border-box",
  });
  return (
    <div role="group" aria-label="Operating mode"
      style={{ display: "flex", flex: "1 1 auto", minWidth: 0, height: 28, padding: 1, boxSizing: "border-box",
        background: "rgba(255,255,255,.05)", border: "1px solid rgba(255,255,255,.14)", borderRadius: 6, gap: 1, overflow: "hidden" }}>
      <button type="button" title="Tab: switch to manual mode" aria-pressed={mode === "MANUAL"}
        onClick={(e) => { (e.currentTarget as HTMLButtonElement).blur(); cmd("manual", {}, "hud"); }}
        style={segBtn(mode === "MANUAL")}>Manual</button>
      <button type="button" title="Tab: engage autopilot" aria-pressed={mode === "AUTOPILOT"}
        onClick={(e) => { (e.currentTarget as HTMLButtonElement).blur(); cmd("autopilot", {}, "hud"); }}
        style={segBtn(mode === "AUTOPILOT")}>Autopilot</button>
    </div>
  );
}

function Vehicle({ s }: { s: HudSnapshot }) {
  const blink = Math.floor(s.simT * 2.5) % 2 === 0;
  const arrow = (side: "left" | "right") => (
    <span style={{ color: s.indicator === side && blink ? C.green : "#3a434c", fontSize: 18, fontWeight: 800 }}>{side === "left" ? "◀" : "▶"}</span>);
  const ts = s.turn && s.turn.state !== "idle" && s.turn.state !== "done" ? s.turn : null;
  return (
    <div style={card}>
      <div style={{ display: "flex", alignItems: "center", justifyContent: "space-between" }}>
        {arrow("left")}
        <div style={{ textAlign: "center" }}>
          <div style={{ font: "800 15px Inter, sans-serif", letterSpacing: ".08em", color: s.mode === "AUTOPILOT" ? C.cyan : C.text }}>{s.mode}</div>
          <div style={{ font: "700 22px Inter, sans-serif" }}>{s.speedKmh.toFixed(0)} <span style={{ ...k, fontSize: 11 }}>km/h</span>
            {" "}<b style={{ font: "800 16px Inter, sans-serif", color: s.gear === "R" ? C.amber : C.green }}>{s.gear}</b></div>
        </div>
        {arrow("right")}
      </div>
      <div><span style={k}>Ignition</span> <b style={{ color: s.ignition ? C.green : C.red }}>{s.ignition ? "ON" : "OFF"}</b>
        {"  "}<span style={k}>Set</span> {s.setKmh} km/h {"  "}<span style={k}>Cam</span> {s.camera}</div>
      <div><span style={k}>Lights</span> {s.headlights ? "ON" : "off"}{"  "}<span style={k}>Horn</span> {s.horn ? <b style={{ color: C.amber }}>♪</b> : "-"}
        {"  "}{s.recording.active ? <b style={{ color: C.red }}>● REC {s.recording.elapsed_s?.toFixed(0) ?? 0}s</b> : <span style={k}>not recording</span>}</div>
      {s.controlledStop && <div style={{ color: C.amber, fontWeight: 700 }}>CONTROLLED STOP</div>}
      {s.autopilotPending && <div role="status" style={{ color: C.cyan }}>Autopilot waiting for a fresh plan</div>}
      {s.recovery?.active && <div style={{ color: s.recovery.state === "failed" ? C.red : C.amber, fontWeight: 700 }}>
        LANE RECOVERY · {s.recovery.state}{s.recovery.reason ? ` · ${s.recovery.reason}` : ""}</div>}
      {ts && <div><span style={k}>Turn</span> <b>{ts.direction}</b> · {ts.state}{ts.yielding ? " · yielding" : ""}{ts.reason ? ` · ${ts.reason}` : ""}</div>}
      {!ts && s.turnReq && <div><span style={k}>Turn</span> {s.turnReq} requested</div>}
    </div>
  );
}

function Controls({ s }: { s: HudSnapshot }) {
  return (
    <div style={{ ...card, display: "flex", flexDirection: "column", gap: 6, flex: "0 0 auto" }}>
      <div style={{ display: "flex", alignItems: "center", gap: 4 }}>
        <Btn label="Ignition" name="ignition" active={s.ignition} title="I: ignition on/off" style={{ flex: "0 0 auto", minWidth: 48 }} />
        <ModeToggle mode={s.mode} />
        <Btn label={s.controlledStop ? "Resume" : "Stop"} name={s.controlledStop ? "resume" : "stop"} active={s.controlledStop}
          title="X: controlled stop / resume" style={{ flex: "0 0 auto", minWidth: 38 }} />
      </div>
      <div style={{ display: "grid", gridTemplateColumns: "1fr 1fr 1fr", gap: 4 }}>
        <Btn label="-5" name="set_speed" args={{ kmh: s.setKmh - 5 }} title="-: decrease set speed by 5 km/h" />
        <Btn label="Lights" name="headlights" active={s.headlights} title="L: headlights" />
        <Btn label="+5" name="set_speed" args={{ kmh: s.setKmh + 5 }} title="+: increase set speed by 5 km/h" />
      </div>
      <div style={{ display: "grid", gridTemplateColumns: "repeat(4, 1fr)", gap: 4 }}>
        {(["P", "R", "N", "D"] as const).map((g) => (
          <Btn key={g} label={g} name="gear" args={{ position: g }} active={s.gear === g}
            title={`${{ P: "B", R: "V", N: "N", D: "F" }[g]}: gear ${g}`} />
        ))}
      </div>
    </div>
  );
}

function EventLog({ s }: { s: HudSnapshot }) {
  return (
    <div style={{ ...card, maxHeight: 210, minHeight: 44, flex: "0 1 auto", overflow: "hidden" }}>
      <div style={{ ...k, fontWeight: 700, letterSpacing: ".08em", fontSize: 10 }}>EVENT LOG</div>
      {s.events.slice(0, 10).map((e, i) => (
        <div key={i} style={{ fontSize: 11, whiteSpace: "nowrap", overflow: "hidden", textOverflow: "ellipsis",
          color: e.level === "critical" ? "#ff8a80" : e.level === "warning" ? "#ffc46b" : C.text }}>
          <span style={k}>{e.t.toFixed(1).padStart(6)}s</span> {e.text}
        </div>))}
    </div>
  );
}

function AiPanel({ s }: { s: HudSnapshot }) {
  const a = s.ai;
  return (
    <div style={{ ...card, pointerEvents: "none" }}>
      <div style={{ font: "800 15px Inter, sans-serif", letterSpacing: ".08em", color: s.mode === "AUTOPILOT" ? C.cyan : C.text }}>{s.mode}</div>
      <div><span style={k}>AI link</span> {a.link}{a.detail ? ` · ${a.detail}` : ""}</div>
      <div><span style={k}>Perception</span> {a.fps} FPS · infer {a.inferMs ?? "-"} ms · capture age {a.ageMs ?? "-"} ms · RTT {a.rttMs.toFixed(0)} ms</div>
      <div><span style={k}>Objects</span> {a.camera} camera/fused ({a.vehicles} veh · {a.persons} ped) · {a.lidarOnly} LiDAR-only</div>
      {s.planner ? <div><span style={k}>Planner</span> {s.planner.state} · {s.planner.reason} · target {s.planner.targetKmh.toFixed(0)} km/h</div>
        : <div><span style={k}>Set speed</span> {s.setKmh} km/h (Tab to engage)</div>}
      {s.lead && <div><span style={k}>Lead</span> {s.lead}</div>}
      {s.signal && <div><span style={k}>Signal</span> <b style={{ color: SIG[s.signal.state] ?? SIG.unknown }}>{s.signal.state.toUpperCase()}</b> (camera) · {s.signal.distance.toFixed(0)} m · {s.signal.decision}{s.signal.reason ? ` · ${s.signal.reason}` : ""}</div>}
      {s.lane && <div><span style={k}>Lane</span> {s.lane}</div>}
      {s.alerts.slice(0, 4).map((al, i) => <div key={i} style={{ marginTop: 2, padding: "2px 6px", borderRadius: 4, fontWeight: 600, background: LVL[al.level] }}>{al.text}</div>)}
    </div>
  );
}

function CameraToggle({ mode }: { mode: string }) {
  const isExterior = mode === "exterior";
  const label = isExterior ? "EXTERIOR 360°" : "INTERIOR 360°";
  return (
    <button type="button" title="C: switch between INTERIOR 360° and EXTERIOR 360°"
      aria-label={`Camera mode: ${label}. Click to toggle.`} aria-pressed={isExterior}
      onClick={(e) => { (e.currentTarget as HTMLButtonElement).blur(); cmd("camera", {}, "hud"); }}
      style={{ position: "fixed", left: "50%", bottom: 14, transform: "translateX(-50%)", zIndex: 12,
        display: "inline-flex", alignItems: "center", gap: 8, padding: "7px 16px", borderRadius: 999,
        background: isExterior ? "rgba(10,24,30,.84)" : C.bg,
        border: `1px solid ${isExterior ? "rgba(61,214,245,.82)" : "rgba(61,214,245,.38)"}`,
        color: isExterior ? C.cyan : C.text,
        boxShadow: isExterior ? "0 0 14px rgba(61,214,245,.22)" : "0 2px 10px rgba(0,0,0,.35)",
        font: "700 11px/1 Inter, system-ui, sans-serif", letterSpacing: ".08em",
        cursor: "pointer", pointerEvents: "auto", whiteSpace: "nowrap", backdropFilter: "blur(6px)" }}>
      <span style={{ width: 7, height: 7, borderRadius: "50%", background: isExterior ? C.cyan : "#30d158",
        boxShadow: isExterior ? "0 0 8px #3dd6f5" : "0 0 6px #30d158" }} />
      {label}
    </button>
  );
}

function Hud() {
  const s = useHud((q) => q.s);
  if (!s) return null;
  return (
    <>
      {createPortal(<><Vehicle s={s} /><Controls s={s} /><EventLog s={s} /></>, document.getElementById("hudleft")!)}
      {createPortal(<AiPanel s={s} />, document.getElementById("hudright")!)}
      {createPortal(<CameraToggle mode={s.camera} />, document.body)}
    </>
  );
}

export function mountHud(el: HTMLElement, command: Cmd): (s: HudSnapshot) => void {
  cmd = command;
  createRoot(el).render(<Hud />);
  return (s) => useHud.setState({ s });
}
