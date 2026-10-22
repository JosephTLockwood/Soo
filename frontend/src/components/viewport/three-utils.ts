import * as THREE from "three";

/** Read a theme token ("--weld" → THREE.Color). Tokens are "r g b" channel triples. */
export function tokenColor(name: string): THREE.Color {
  const raw = getComputedStyle(document.documentElement).getPropertyValue(`--${name}`).trim();
  const [r, g, b] = raw.split(/\s+/).map(Number);
  if ([r, g, b].some((v) => !Number.isFinite(v))) return new THREE.Color("#888");
  return new THREE.Color(`rgb(${r},${g},${b})`);
}

export function tokenNumber(name: string, fallback: number): number {
  const v = Number(getComputedStyle(document.documentElement).getPropertyValue(`--${name}`).trim());
  return Number.isFinite(v) ? v : fallback;
}

let ring: THREE.Texture | null = null;
/**
 * Hollow ring sprite for deposit-on markers. Drawn larger than the off dot, so a bead
 * that starts and ends at the same point (closed loop) shows a red dot inside a green ring.
 */
export function ringTexture(): THREE.Texture {
  if (ring) return ring;
  const c = document.createElement("canvas");
  c.width = c.height = 64;
  const g = c.getContext("2d")!;
  g.beginPath();
  g.arc(32, 32, 24, 0, Math.PI * 2);
  g.lineWidth = 14;
  g.strokeStyle = "rgba(10,12,14,0.85)";
  g.stroke();
  g.lineWidth = 8;
  g.strokeStyle = "#ffffff";
  g.stroke();
  ring = new THREE.CanvasTexture(c);
  ring.colorSpace = THREE.SRGBColorSpace;
  return ring;
}

let dot: THREE.Texture | null = null;
/** Soft round sprite for event markers, drawn on a canvas (no assets, works offline). */
export function dotTexture(): THREE.Texture {
  if (dot) return dot;
  const c = document.createElement("canvas");
  c.width = c.height = 64;
  const g = c.getContext("2d")!;
  g.beginPath();
  g.arc(32, 32, 26, 0, Math.PI * 2);
  g.fillStyle = "#ffffff";
  g.fill();
  g.lineWidth = 7;
  g.strokeStyle = "rgba(10,12,14,0.85)";
  g.stroke();
  dot = new THREE.CanvasTexture(c);
  dot.colorSpace = THREE.SRGBColorSpace;
  return dot;
}
