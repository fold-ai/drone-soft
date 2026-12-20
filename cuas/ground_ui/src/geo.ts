import type { Site } from "./types.js";
import { DEFAULT_SITE } from "./types.js";

const M_PER_DEG = 111_320;

export function nedToLla(n: number, e: number, site: Site = DEFAULT_SITE): { lat: number; lon: number } {
  const lat = site.lat + n / M_PER_DEG;
  const lon = site.lon + e / (M_PER_DEG * Math.cos((site.lat * Math.PI) / 180));
  return { lat, lon };
}

export function llaToNed(lat: number, lon: number, site: Site = DEFAULT_SITE): { n: number; e: number } {
  const n = (lat - site.lat) * M_PER_DEG;
  const e = (lon - site.lon) * M_PER_DEG * Math.cos((site.lat * Math.PI) / 180);
  return { n, e };
}

export function formatLatLng(lat: number, lon: number): string {
  const ns = lat >= 0 ? "N" : "S";
  const ew = lon >= 0 ? "E" : "W";
  return `${Math.abs(lat).toFixed(5)}° ${ns}  ${Math.abs(lon).toFixed(5)}° ${ew}`;
}

/** Compact MGRS-like grid for the footer (not a certified conversion). */
export function formatMgrsApprox(lat: number, lon: number): string {
  const zone = Math.floor((lon + 180) / 6) + 1;
  const letters = "CDEFGHJKLMNPQRSTUVWX";
  const band = letters[Math.max(0, Math.min(letters.length - 1, Math.floor((lat + 80) / 8)))];
  const e100k = Math.floor(((lon + 180) % 6) / 6 * 24);
  const n100k = Math.floor(((lat + 80) % 8) / 8 * 20);
  const e = String(Math.floor((((lon + 180) % 6) / 6) * 100000) % 100000).padStart(5, "0");
  const n = String(Math.floor((((lat + 80) % 8) / 8) * 100000) % 100000).padStart(5, "0");
  const eLetter = "ABCDEFGHJKLMNPQRSTUVWXYZ"[e100k] ?? "A";
  const nLetter = "ABCDEFGHJKLMNPQRSTUV"[n100k] ?? "A";
  return `${zone}${band} ${eLetter}${nLetter} ${e} ${n}`;
}

export function headingDeg(vn: number, ve: number, fallback = 0): number {
  if (vn === 0 && ve === 0) {
    return fallback;
  }
  return ((Math.atan2(ve, vn) * 180) / Math.PI + 360) % 360;
}

export function speedKmh(vn: number, ve: number, vd = 0): number {
  return Math.hypot(vn, ve, vd) * 3.6;
}

export function altMsl(d: number): number {
  return Math.max(0, -d);
}
