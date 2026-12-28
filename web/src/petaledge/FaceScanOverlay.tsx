import "./face_scan.css";

export type ScanTone = "idle" | "good" | "warn" | "bad";

export interface FaceScanOverlayProps {
  /** Show the scanning animation while face authentication is active. */
  active: boolean;
  /** True once at least one face bounding box is detected in the frame. */
  hasFace?: boolean;
  /** Color tone matching your authentication state. */
  tone?: ScanTone;
  /** Short badge text shown at the bottom of the camera preview. */
  label?: string;
}

/** Drop-in face-scanning HUD overlay. Place inside a `position: relative` camera container. */
export function FaceScanOverlay({
  active,
  hasFace = false,
  tone = "idle",
  label,
}: FaceScanOverlayProps) {
  if (!active) return null;
  const text = label ?? (tone === "good" ? "Verifying" : hasFace ? "Analyzing" : "Scanning");
  return (
    <div className={`face-scan ${tone}${hasFace ? " locked" : ""}`} aria-hidden="true">
      <div className="face-scan-grid" />
      <div className="face-scan-beam" />
      <div className="face-scan-guide" />
      <span className="face-scan-corners"><i /><i /><i /><i /></span>
      <div className="face-scan-badge"><i />{text}</div>
    </div>
  );
}

/** Optional inner scan sweep for a tracked face bounding box (0..1 normalized coords). */
export function FaceBoxScan({
  box,
  tone = "idle",
}: {
  box: [number, number, number, number];
  tone?: ScanTone;
}) {
  const [x1, y1, x2, y2] = box;
  return (
    <i
      className={`face-box-scan-wrap ${tone}`}
      style={{
        left: `${x1 * 100}%`,
        top: `${y1 * 100}%`,
        width: `${(x2 - x1) * 100}%`,
        height: `${(y2 - y1) * 100}%`,
      }}
    >
      <span className="face-box-scan-bar" />
    </i>
  );
}
