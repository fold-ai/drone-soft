export type ClassName = "unknown" | "drone" | "bird" | "friendly" | "person";
export type AssetKind = "striker" | "scout";

export interface Track {
  track_id: number;
  class: ClassName;
  radar_class: ClassName;
  snr_db: number;
  designated: boolean;
  n: number;
  e: number;
  d: number;
  vn?: number;
  ve?: number;
  vd?: number;
  quality?: string;
  age_s?: number;
}

export interface Asset {
  id: string;
  callsign: string;
  kind: AssetKind;
  status: string;
  n: number;
  e: number;
  d: number;
  heading: number;
  speed_kmh: number;
  alt_m: number;
  link_pct?: number;
  assigned_track_id?: number;
}

export interface Ownship {
  valid: boolean;
  n: number;
  e: number;
  d: number;
  vn: number;
  ve: number;
  vd: number;
  yaw: number;
}

export interface Site {
  lat: number;
  lon: number;
  name: string;
  ring_m: number;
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
  fire_ok?: boolean;
  fire_blocked?: boolean;
  fire_reason?: string;
  effector_arm?: boolean;
  tracks: Track[];
  assets?: Asset[];
  ownship?: Ownship;
  site?: Site;
  canister?: {
    phase: string;
    phase_id?: number;
    gps_ok?: boolean;
    att_ok?: boolean;
    hatch_open?: boolean;
    airborne?: boolean;
    reason?: string;
  };
  intercept?: {
    phase: "idle" | "midcourse" | "handover" | "closing" | "kill";
    track_id: number;
    sil?: boolean;
    guidance?: "none" | "radar-pn" | "seeker-los";
    reason?: string;
  };
  intercept_point?: {
    feasible: boolean;
    n: number;
    e: number;
    d: number;
    t_go_s: number;
    interceptor_mps: number;
    target_mps: number;
    track_id: number;
    reason?: string;
  };
}

export const TAC = {
  red: "#FF0000",
  green: "#00AA00",
  blue: "#0066FF",
  yellow: "#FFD000",
  eagle: "#00AA00",
  scout: "#0066FF",
  fire: "#FF0000",
  fob: "#FFD000",
} as const;

export const DEFAULT_SITE: Site = {
  lat: 41.3915,
  lon: -74.6872,
  name: "SITE-1",
  ring_m: 2000,
};

export const CLASS_TONE: Record<ClassName, string> = {
  drone: TAC.red,
  bird: TAC.yellow,
  person: "#c89898",
  friendly: TAC.scout,
  unknown: "#8c8c8c",
};
