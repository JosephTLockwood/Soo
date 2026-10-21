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
