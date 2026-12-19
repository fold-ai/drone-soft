export type ClassName = "unknown" | "drone" | "bird" | "friendly" | "person";

export interface Track {
  track_id: number;
  class: ClassName;
  radar_class: ClassName;
  snr_db: number;
  designated: boolean;
  n: number;
  e: number;
  d: number;
}

export interface StationStatus {
  designated: boolean;
  track_id: number;
  designation_seq: number;
  engage_authorized: boolean;
  abort_latched: boolean;
  inhibit_people: boolean;
  inhibit_ground: boolean;
  inhibit_latched: boolean;
  site_clear: boolean;
  deadman_ok: boolean;
  arm_requested: boolean;
  classification: ClassName;
  radar_source: string;
  air_mode: string;
  air_mode_id: number;
  lock_quality: number;
  seeker_locked: boolean;
  seeker_track_id: number;
  seeker_az_rad: number;
  seeker_el_rad: number;
  abort_note: string;
  legal_banner: string;
  tracks: Track[];
}

export function mockStatus(t: number): StationStatus {
  const phase = t % 40;
  return {
    designated: phase > 4,
    track_id: 42,
    designation_seq: phase > 4 ? 1 : 0,
    engage_authorized: phase > 4 && phase < 36,
    abort_latched: phase >= 36,
    inhibit_people: false,
    inhibit_ground: false,
    inhibit_latched: false,
    site_clear: true,
    deadman_ok: phase > 4 && phase < 36,
    arm_requested: phase > 8,
    classification: "drone",
    radar_source: "synthetic",
    air_mode: phase < 4 ? "IDLE" : phase < 8 ? "DESIGNATED" : phase < 22 ? "MIDCOURSE" : phase < 30 ? "TERMINAL" : phase < 36 ? "ENGAGE_WINDOW" : "ABORT",
    air_mode_id: 0,
    lock_quality: phase > 22 && phase < 36 ? 0.82 : 0.12,
    seeker_locked: phase > 22 && phase < 36,
    seeker_track_id: 42,
    seeker_az_rad: 0.02 * Math.sin(t),
    seeker_el_rad: 0.01 * Math.cos(t * 0.7),
    abort_note: phase >= 36 ? "operator abort" : "",
    legal_banner: "NET/INERT — no EMP/HPM",
    tracks: [
      { track_id: 42, class: "drone", radar_class: "drone", snr_db: 18, designated: phase > 4, n: 80 - t, e: 2, d: -20 },
      { track_id: 7, class: "bird", radar_class: "bird", snr_db: 11, designated: false, n: 60, e: 40 + t * 0.2, d: -15 },
      { track_id: 99, class: "person", radar_class: "person", snr_db: 6, designated: false, n: 30, e: -10, d: -1 },
    ],
  };
}

export function classTone(c: ClassName): string {
  switch (c) {
    case "drone":
      return "#5eead4";
    case "bird":
      return "#fbbf24";
    case "person":
      return "#f87171";
    case "friendly":
      return "#60a5fa";
    default:
      return "#94a3b8";
  }
}

const api = (window as unknown as { CUAS_API?: string }).CUAS_API ?? "http://127.0.0.1:8090";

async function fetchStatus(): Promise<StationStatus | null> {
  try {
    const r = await fetch(`${api}/api/status`, { cache: "no-store" });
    if (!r.ok) {
      return null;
    }
    return (await r.json()) as StationStatus;
  } catch {
    return null;
  }
}

async function post(path: string, body: Record<string, unknown>): Promise<void> {
  await fetch(`${api}${path}`, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(body),
  });
}

function $(id: string): HTMLElement {
  const el = document.getElementById(id);
  if (!el) {
    throw new Error(id);
  }
  return el;
}

function drawPip(st: StationStatus, mock: boolean): void {
  const canvas = $("pip") as HTMLCanvasElement;
  const ctx = canvas.getContext("2d");
  if (!ctx) {
    return;
  }
  const w = canvas.width;
  const h = canvas.height;
  ctx.fillStyle = "#061018";
  ctx.fillRect(0, 0, w, h);
  const grd = ctx.createRadialGradient(w * 0.5, h * 0.45, 10, w * 0.5, h * 0.5, w * 0.7);
  grd.addColorStop(0, "#0b3a4a");
  grd.addColorStop(1, "#03080c");
  ctx.fillStyle = grd;
  ctx.fillRect(0, 0, w, h);
  ctx.strokeStyle = "rgba(94,234,212,0.25)";
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.moveTo(w / 2, 12);
  ctx.lineTo(w / 2, h - 12);
  ctx.moveTo(12, h / 2);
  ctx.lineTo(w - 12, h / 2);
  ctx.stroke();
  const cx = w / 2 + st.seeker_az_rad * 420;
  const cy = h / 2 - st.seeker_el_rad * 420;
  const box = 18 + st.lock_quality * 28;
  ctx.strokeStyle = st.seeker_locked ? "#5eead4" : "#64748b";
  ctx.lineWidth = st.seeker_locked ? 2 : 1;
  ctx.strokeRect(cx - box / 2, cy - box / 2, box, box);
  ctx.fillStyle = st.seeker_locked ? "#5eead4" : "#94a3b8";
  ctx.font = "12px ui-monospace, monospace";
  ctx.fillText(st.seeker_locked ? "LOCK" : "SEARCH", 12, 20);
  ctx.fillText(`id ${st.seeker_track_id || "—"}`, 12, 36);
  ctx.fillText(st.air_mode, 12, h - 16);
  ctx.fillText(mock ? "MOCK PIP" : "SEEKER PIP", w - 100, 20);
}

function lamp(on: boolean, goodWhenOn: boolean): string {
  if (on) {
    return goodWhenOn ? "lamp on good" : "lamp on bad";
  }
  return goodWhenOn ? "lamp off" : "lamp off good";
}

function render(st: StationStatus, live: boolean, filter: string): void {
  $("mode").textContent = st.air_mode;
  $("mode").className = "mode " + st.air_mode.toLowerCase();
  $("lockbar").style.width = `${Math.max(0, Math.min(1, st.lock_quality)) * 100}%`;
  $("locktxt").textContent = st.lock_quality.toFixed(2);
  $("lockstate").textContent = st.seeker_locked ? "LOCKED" : "NO LOCK";
  $("banner").textContent = st.legal_banner || "NET/INERT — no EMP/HPM";
  $("source").textContent = `${live ? "LIVE" : "MOCK"} · ${st.radar_source}`;
  $("desig").textContent = st.designated ? `T${st.track_id} seq ${st.designation_seq}` : "none";
  $("abortnote").textContent = st.abort_note || "—";
  $("people").className = lamp(st.inhibit_people, false);
  $("groundi").className = lamp(st.inhibit_ground, false);
  $("site").className = lamp(st.site_clear, true);
  $("deadman").className = lamp(st.deadman_ok, true);
  $("abortlamp").className = lamp(st.abort_latched, false);

  const list = $("tracks");
  list.innerHTML = "";
  for (const tr of st.tracks) {
    if (filter !== "all" && tr.class !== filter) {
      continue;
    }
    const row = document.createElement("button");
    row.type = "button";
    row.className = "track" + (tr.designated ? " hooked" : "");
    row.dataset.id = String(tr.track_id);
    row.innerHTML = `<span class="cls" style="color:${classTone(tr.class)}">${tr.class}</span>
      <span>T${tr.track_id}</span>
      <span>${tr.snr_db.toFixed(0)} dB</span>
      <span>N ${tr.n.toFixed(0)} E ${tr.e.toFixed(0)}</span>`;
    row.addEventListener("click", () => {
      selected = tr.track_id;
      selectedClass = tr.class;
      $("selected").textContent = `T${tr.track_id} (${tr.class})`;
    });
    list.appendChild(row);
  }
  drawPip(st, !live);
}

let selected = 42;
let selectedClass: ClassName = "drone";
let useMock = false;
let t0 = performance.now();

async function tick(): Promise<void> {
  const t = (performance.now() - t0) / 1000;
  let st: StationStatus | null = null;
  if (!useMock) {
    st = await fetchStatus();
  }
  const live = st !== null;
  if (!st) {
    st = mockStatus(t);
  }
  const filter = ($("filter") as HTMLSelectElement).value;
  render(st, live, filter);
}

function bind(): void {
  $("btn-designate").addEventListener("click", () => {
    void post("/api/designate", {
      track_id: selected,
      classification: selectedClass,
      engage_authorized: selectedClass === "drone",
    });
  });
  $("btn-arm").addEventListener("click", () => {
    void post("/api/arm", { track_id: selected });
  });
  $("btn-abort").addEventListener("click", () => {
    void post("/api/abort", { note: "operator abort" });
  });
  $("btn-inhibit").addEventListener("click", () => {
    void post("/api/inhibit", { latch: true, people: false });
  });
  $("btn-clear").addEventListener("click", () => {
    void post("/api/inhibit", { latch: false, people: false, ground: false });
  });
  $("deadman-hold").addEventListener("mousedown", () => {
    void post("/api/deadman", { held: true });
  });
  $("deadman-hold").addEventListener("mouseup", () => {
    void post("/api/deadman", { held: false });
  });
  $("deadman-hold").addEventListener("mouseleave", () => {
    void post("/api/deadman", { held: false });
  });
  $("mock").addEventListener("change", () => {
    useMock = ($("mock") as HTMLInputElement).checked;
  });
  $("filter").addEventListener("change", () => {
    /* next tick */
  });
}

bind();
void tick();
window.setInterval(() => {
  void tick();
}, 200);
