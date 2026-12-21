import { CLASS_TONE, DEFAULT_SITE, TAC } from "./types.js";
import { altMsl, formatLatLng, formatMgrsApprox, headingDeg, nedToLla, speedKmh } from "./geo.js";
const apiCandidates = () => {
    const forced = window.CUAS_API;
    if (forced !== undefined) {
        return [forced];
    }
    return ["", "http://127.0.0.1:8090", "http://127.0.0.1:8088"];
};
function $(id) {
    const el = document.getElementById(id);
    if (!el) {
        throw new Error(id);
    }
    return el;
}
function mockStatus(t) {
    const phase = t % 40;
    const designated = phase > 4;
    const armed = phase > 8;
    const locked = phase > 22 && phase < 36;
    const aborted = phase >= 36;
    const n = 80 - t * 1.4;
    const ownN = armed ? Math.min(40, (phase - 8) * 4) : 2;
    const ownE = armed ? 1.2 : -8;
    const ownD = armed ? -120 - phase * 2 : -2;
    const vn = armed ? 28 : 0;
    return {
        designated,
        track_id: 42,
        designation_seq: designated ? 1 : 0,
        engage_authorized: designated && !aborted,
        abort_latched: aborted,
        inhibit_people: false,
        inhibit_ground: false,
        inhibit_latched: false,
        site_clear: true,
        deadman_ok: designated && !aborted,
        arm_requested: armed && !aborted,
        classification: "drone",
        radar_source: "synthetic",
        air_mode: aborted
            ? "ABORT"
            : phase < 4
                ? "IDLE"
                : phase < 8
                    ? "DESIGNATED"
                    : phase < 22
                        ? "MIDCOURSE"
                        : phase < 30
                            ? "TERMINAL"
                            : "ENGAGE_WINDOW",
        air_mode_id: 0,
        lock_quality: locked ? 0.82 : 0.12,
        seeker_locked: locked,
        seeker_track_id: 42,
        seeker_az_rad: 0.02 * Math.sin(t),
        seeker_el_rad: 0.01 * Math.cos(t * 0.7),
        abort_note: aborted ? "operator abort" : "",
        legal_banner: "NET/INERT — no EMP/HPM",
        fire_ok: locked && !aborted,
        fire_blocked: aborted || !locked,
        effector_arm: armed && !aborted,
        site: DEFAULT_SITE,
        ownship: {
            valid: true,
            n: ownN,
            e: ownE,
            d: ownD,
            vn,
            ve: 0.4,
            vd: armed ? -1.2 : 0,
            yaw: headingDeg(vn, 0.4) * (Math.PI / 180),
        },
        assets: [
            {
                id: "eagle-1",
                callsign: "EAGLE-1",
                kind: "striker",
                status: aborted ? "abort" : armed ? "enroute" : "standby",
                n: ownN,
                e: ownE,
                d: ownD,
                heading: headingDeg(vn, 0.4),
                speed_kmh: speedKmh(vn, 0.4),
                alt_m: altMsl(ownD),
                link_pct: 94,
                assigned_track_id: designated ? 42 : undefined,
            },
            {
                id: "eagle-2",
                callsign: "EAGLE-2",
                kind: "striker",
                status: "standby",
                n: -18,
                e: 12,
                d: -2,
                heading: 40,
                speed_kmh: 0,
                alt_m: 2,
                link_pct: 91,
            },
            {
                id: "scout-1",
                callsign: "SCOUT-1",
                kind: "scout",
                status: "overwatch",
                n: 35,
                e: -22,
                d: -180,
                heading: 210,
                speed_kmh: 62,
                alt_m: 180,
                link_pct: 88,
            },
        ],
        intercept: {
            phase: aborted
                ? "idle"
                : locked && phase >= 30
                    ? "kill"
                    : locked
                        ? "handover"
                        : armed
                            ? "midcourse"
                            : "idle",
            track_id: designated ? 42 : 0,
            guidance: locked ? "seeker-los" : armed ? "radar-pn" : "none",
        },
        intercept_point: {
            feasible: designated && !aborted,
            n: n - 18,
            e: 2.4,
            d: -20,
            t_go_s: designated ? Math.max(0.5, 5.2 - phase * 0.08) : 0,
            interceptor_mps: 138.9,
            target_mps: 12,
            track_id: designated ? 42 : 0,
            reason: aborted ? "abort" : designated ? "lead intercept" : "no track",
        },
        tracks: [
            {
                track_id: 42,
                class: "drone",
                radar_class: "drone",
                snr_db: 18,
                designated,
                n,
                e: 2,
                d: -20,
                vn: -12,
                ve: 0.2,
                vd: 0,
            },
            {
                track_id: 7,
                class: "bird",
                radar_class: "bird",
                snr_db: 11,
                designated: false,
                n: 60,
                e: 40 + t * 0.2,
                d: -15,
                vn: 2,
                ve: 8,
                vd: 0,
            },
            {
                track_id: 99,
                class: "person",
                radar_class: "person",
                snr_db: 6,
                designated: false,
                n: 30,
                e: -10,
                d: -1,
                vn: 0,
                ve: 0,
                vd: 0,
            },
        ],
    };
}
function fleetFromStatus(st) {
    if (st.assets && st.assets.length) {
        const assets = st.assets.map((a) => ({ ...a }));
        if (st.ownship?.valid) {
            const e1 = assets.find((a) => a.id === "eagle-1" || a.callsign === "EAGLE-1");
            if (e1) {
                e1.n = st.ownship.n;
                e1.e = st.ownship.e;
                e1.d = st.ownship.d;
                e1.heading = headingDeg(st.ownship.vn, st.ownship.ve, e1.heading);
                e1.speed_kmh = speedKmh(st.ownship.vn, st.ownship.ve, st.ownship.vd);
                e1.alt_m = altMsl(st.ownship.d);
                if (st.designated) {
                    e1.assigned_track_id = st.track_id;
                }
            }
        }
        return assets;
    }
    const own = st.ownship;
    const e1 = {
        id: "eagle-1",
        callsign: "EAGLE-1",
        kind: "striker",
        status: st.abort_latched ? "abort" : st.arm_requested ? "enroute" : "standby",
        n: own?.n ?? 0,
        e: own?.e ?? 0,
        d: own?.d ?? -2,
        heading: own ? headingDeg(own.vn, own.ve) : 0,
        speed_kmh: own ? speedKmh(own.vn, own.ve, own.vd) : 0,
        alt_m: own ? altMsl(own.d) : 2,
        link_pct: 90,
        assigned_track_id: st.designated ? st.track_id : undefined,
    };
    return [
        e1,
        {
            id: "eagle-2",
            callsign: "EAGLE-2",
            kind: "striker",
            status: "standby",
            n: -18,
            e: 12,
            d: -2,
            heading: 40,
            speed_kmh: 0,
            alt_m: 2,
            link_pct: 88,
        },
        {
            id: "scout-1",
            callsign: "SCOUT-1",
            kind: "scout",
            status: "overwatch",
            n: 28,
            e: -24,
            d: -160,
            heading: 200,
            speed_kmh: 55,
            alt_m: 160,
            link_pct: 86,
        },
    ];
}
function classTone(c) {
    return CLASS_TONE[c] ?? "#8c8c8c";
}
function statusLabel(s) {
    return s.replace(/_/g, " ");
}
function fireEnabled(st) {
    const tgt = st.tracks.find((t) => t.track_id === st.track_id);
    const live = tgt?.class ?? st.classification;
    const radar = tgt?.radar_class ?? live;
    if (live === "bird" || live === "person" || radar === "bird" || radar === "person") {
        return false;
    }
    if (st.classification !== "drone" || selectedClass === "bird" || selectedClass === "person") {
        return false;
    }
    return (st.designated &&
        st.engage_authorized &&
        st.arm_requested &&
        !st.abort_latched &&
        !st.inhibit_people &&
        !st.inhibit_ground &&
        !st.inhibit_latched &&
        st.site_clear &&
        st.deadman_ok !== false &&
        st.fire_blocked !== true);
}
let selectedTrack = 42;
let selectedClass = "drone";
let selectedAsset = "eagle-1";
let useMock = false;
let liveApi = "";
let lastLive = null;
let cursorLat = DEFAULT_SITE.lat;
let cursorLon = DEFAULT_SITE.lon;
let cursorTouched = false;
const t0 = performance.now();
let localIntercept = { phase: "idle", track_id: 0, t0: 0, fromN: 0, fromE: 0, toN: 0, toE: 0, sil: false };
function activeIntercept(st) {
    const server = st.intercept?.phase ?? "idle";
    const liveStack = server === "midcourse" || server === "handover" || server === "kill";
    if (liveStack) {
        const tgt = st.tracks.find((t) => t.track_id === (st.intercept?.track_id || selectedTrack));
        const own = st.ownship;
        return {
            phase: server,
            track_id: st.intercept?.track_id ?? selectedTrack,
            t0: localIntercept.t0 || performance.now(),
            fromN: own?.n ?? 0,
            fromE: own?.e ?? 0,
            toN: tgt?.n ?? 40,
            toE: tgt?.e ?? 0,
            sil: !!st.intercept?.sil,
        };
    }
    if (localIntercept.phase !== "idle") {
        if (localIntercept.phase === "closing" && performance.now() - localIntercept.t0 > 2400) {
            localIntercept = { ...localIntercept, phase: "kill" };
        }
        return localIntercept;
    }
    if (server === "idle") {
        return localIntercept;
    }
    const tgt = st.tracks.find((t) => t.track_id === (st.intercept?.track_id || selectedTrack));
    const own = st.ownship;
    return {
        phase: server,
        track_id: st.intercept?.track_id ?? selectedTrack,
        t0: performance.now(),
        fromN: own?.n ?? 0,
        fromE: own?.e ?? 0,
        toN: tgt?.n ?? 40,
        toE: tgt?.e ?? 0,
        sil: !!st.intercept?.sil,
    };
}
function bootMap(el) {
    const dummy = {
        ready: false,
        setView() { },
        zoomIn() { },
        zoomOut() { },
        setBase() { },
        render() { },
    };
    if (typeof L === "undefined") {
        return dummy;
    }
    const map = L.map(el, {
        zoomControl: false,
        attributionControl: true,
        fadeAnimation: false,
        worldCopyJump: true,
        minZoom: 1,
        maxZoom: 19,
    }).setView([20, 0], 2);
    const satLayer = L.tileLayer("https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}", {
        maxZoom: 19,
        minZoom: 1,
        attribution: "Tiles © Esri — World Imagery",
    }).addTo(map);
    const labels = L.tileLayer("https://services.arcgisonline.com/ArcGIS/rest/services/Reference/World_Boundaries_and_Places_Alternate/MapServer/tile/{z}/{y}/{x}", { maxZoom: 19, minZoom: 1, opacity: 0.85, attribution: "Esri boundaries" }).addTo(map);
    const osmLayer = L.tileLayer("https://tile.openstreetmap.org/{z}/{x}/{y}.png", {
        maxZoom: 19,
        minZoom: 1,
        attribution: "© OpenStreetMap contributors",
    });
    let baseKind = "sat";
    let overlay = L.layerGroup().addTo(map);
    map.on("mousemove", (e) => {
        cursorLat = e.latlng.lat;
        cursorLon = e.latlng.lng;
        cursorTouched = true;
        $("cursor-lla").textContent = formatLatLng(cursorLat, cursorLon);
        $("cursor-mgrs").textContent = formatMgrsApprox(cursorLat, cursorLon);
    });
    const chevron = (color, heading, selected) => L.divIcon({
        className: "cop-marker",
        html: `<div style="width:28px;height:28px;display:flex;align-items:center;justify-content:center;${selected ? `box-shadow:0 0 0 1px ${color};border-radius:999px;` : ""}"><div style="width:0;height:0;border-left:5px solid transparent;border-right:5px solid transparent;border-bottom:12px solid ${color};transform:rotate(${heading}deg)"></div></div>`,
        iconSize: [28, 28],
        iconAnchor: [14, 14],
    });
    const fobHtml = () => L.divIcon({
        className: "cop-marker",
        html: `<div style="display:flex;flex-direction:column;align-items:center;gap:2px">
        <div style="width:14px;height:14px;background:${TAC.fob};border:1.5px solid #fff;transform:rotate(45deg)"></div>
        <div style="padding:0 4px;background:#1e1e1eee;border:1px solid #3d3d3d;color:${TAC.fob};font:600 10px Inter,sans-serif">2E · 1S</div>
      </div>`,
        iconSize: [48, 36],
        iconAnchor: [24, 18],
    });
    return {
        ready: true,
        setView(lat, lon, z = 14) {
            map.setView([lat, lon], z);
        },
        zoomIn() {
            map.zoomIn();
        },
        zoomOut() {
            map.zoomOut();
        },
        setBase(kind) {
            if (kind === baseKind) {
                return;
            }
            baseKind = kind;
            if (kind === "osm") {
                map.removeLayer(satLayer);
                map.removeLayer(labels);
                osmLayer.addTo(map);
            }
            else {
                map.removeLayer(osmLayer);
                satLayer.addTo(map);
                labels.addTo(map);
            }
        },
        render(st, assets, selectedId) {
            const site = st.site ?? DEFAULT_SITE;
            map.removeLayer(overlay);
            overlay = L.layerGroup().addTo(map);
            const next = overlay;
            const rings = [
                { m: 500, label: "0.5 km", op: 0.25 },
                { m: 1000, label: "1 km", op: 0.3 },
                { m: site.ring_m, label: `${(site.ring_m / 1000).toFixed(0)} km`, op: 0.9 },
            ];
            for (const ring of rings) {
                const yellow = ring.m >= site.ring_m;
                L.circle([site.lat, site.lon], {
                    radius: ring.m,
                    color: yellow ? TAC.yellow : "#8c8c8c",
                    weight: yellow ? 2 : 1,
                    opacity: ring.op,
                    fillColor: yellow ? TAC.yellow : "#000",
                    fillOpacity: yellow ? 0.07 : 0,
                    dashArray: yellow ? undefined : "6 8",
                    interactive: false,
                }).addTo(next);
                if (yellow) {
                    L.marker([site.lat + ring.m / 111320, site.lon], {
                        icon: L.divIcon({
                            className: "cop-marker",
                            html: `<span style="color:${TAC.yellow};font:500 10px Inter,sans-serif;text-shadow:0 0 4px #000">${ring.label}</span>`,
                            iconSize: [64, 14],
                            iconAnchor: [32, 7],
                        }),
                        interactive: false,
                    }).addTo(next);
                }
            }
            L.marker([site.lat, site.lon], { icon: fobHtml(), interactive: false }).addTo(next);
            const hooked = st.tracks.find((tr) => tr.designated) ?? st.tracks.find((tr) => tr.track_id === st.track_id);
            if (hooked && st.designated) {
                const ll = nedToLla(hooked.n, hooked.e, site);
                L.circle([ll.lat, ll.lon], {
                    radius: 420,
                    color: TAC.yellow,
                    weight: 2,
                    opacity: 0.95,
                    fillColor: TAC.yellow,
                    fillOpacity: 0.08,
                    interactive: false,
                }).addTo(next);
            }
            for (const tr of st.tracks) {
                const ll = nedToLla(tr.n, tr.e, site);
                const c = classTone(tr.class);
                L.circleMarker([ll.lat, ll.lon], {
                    radius: tr.designated ? 7 : 5,
                    color: "#fff",
                    weight: 1,
                    fillColor: c,
                    fillOpacity: 0.95,
                })
                    .on("click", () => {
                    selectedTrack = tr.track_id;
                    selectedClass = tr.class;
                })
                    .addTo(next);
                L.marker([ll.lat, ll.lon], {
                    icon: L.divIcon({
                        className: "cop-marker",
                        html: `<div style="margin-left:10px;padding:1px 4px;background:#1e1e1eee;border:1px solid #3d3d3d;color:${c};font:600 10px Inter,sans-serif;white-space:nowrap">T${tr.track_id} · ${tr.class}</div>`,
                        iconSize: [90, 16],
                        iconAnchor: [-4, 8],
                    }),
                    interactive: false,
                }).addTo(next);
            }
            for (const a of assets) {
                const ll = nedToLla(a.n, a.e, site);
                const color = a.kind === "scout" ? TAC.scout : TAC.eagle;
                L.marker([ll.lat, ll.lon], {
                    icon: chevron(color, a.heading, a.id === selectedId),
                    title: a.callsign,
                })
                    .on("click", () => {
                    selectedAsset = a.id;
                })
                    .addTo(next);
                L.marker([ll.lat, ll.lon], {
                    icon: L.divIcon({
                        className: "cop-marker",
                        html: `<div style="margin-top:16px;padding:0 4px;background:#1e1e1eee;border:1px solid #3d3d3d;color:${color};font:600 10px Inter,sans-serif;white-space:nowrap">${a.callsign}</div>`,
                        iconSize: [72, 16],
                        iconAnchor: [36, -10],
                    }),
                    interactive: false,
                }).addTo(next);
                if (a.assigned_track_id) {
                    const tgt = st.tracks.find((tr) => tr.track_id === a.assigned_track_id);
                    if (tgt) {
                        const tll = nedToLla(tgt.n, tgt.e, site);
                        L.polyline([
                            [ll.lat, ll.lon],
                            [tll.lat, tll.lon],
                        ], { color: TAC.yellow, weight: 1.5, opacity: 0.8, dashArray: "4 6" }).addTo(next);
                    }
                }
            }
            const pip = st.intercept_point;
            if (pip && (pip.feasible || (pip.n !== 0 && pip.e !== 0))) {
                const pll = nedToLla(pip.n, pip.e, site);
                const hooked = st.tracks.find((tr) => tr.track_id === (pip.track_id || selectedTrack));
                const own = st.ownship;
                if (own) {
                    const oll = nedToLla(own.n, own.e, site);
                    L.polyline([
                        [oll.lat, oll.lon],
                        [pll.lat, pll.lon],
                    ], {
                        color: pip.feasible ? "#00E5FF" : TAC.red,
                        weight: 2,
                        opacity: 0.9,
                        dashArray: "6 8",
                    }).addTo(next);
                }
                if (hooked) {
                    const tll = nedToLla(hooked.n, hooked.e, site);
                    L.polyline([
                        [tll.lat, tll.lon],
                        [pll.lat, pll.lon],
                    ], { color: TAC.yellow, weight: 1.5, opacity: 0.75, dashArray: "2 8" }).addTo(next);
                }
                L.circleMarker([pll.lat, pll.lon], {
                    radius: 7,
                    color: "#fff",
                    weight: 2,
                    fillColor: pip.feasible ? "#00E5FF" : TAC.red,
                    fillOpacity: 1,
                }).addTo(next);
                L.marker([pll.lat, pll.lon], {
                    icon: L.divIcon({
                        className: "cop-marker",
                        html: `<div style="color:${pip.feasible ? "#00E5FF" : TAC.red};font:800 12px Inter,sans-serif;text-shadow:0 0 6px #000;white-space:nowrap">PIP · T${pip.track_id || "—"} · ${pip.t_go_s.toFixed(1)}s</div>`,
                        iconSize: [160, 18],
                        iconAnchor: [80, 22],
                    }),
                    interactive: false,
                }).addTo(next);
            }
            const ix = activeIntercept(st);
            const tll = nedToLla(ix.toN, ix.toE, site);
            if (ix.phase === "handover" || ix.phase === "midcourse") {
                const oll = nedToLla(ix.fromN, ix.fromE, site);
                L.polyline([
                    [oll.lat, oll.lon],
                    [tll.lat, tll.lon],
                ], {
                    color: ix.phase === "handover" ? TAC.red : "#00E5FF",
                    weight: ix.phase === "handover" ? 3 : 2,
                    opacity: 0.9,
                    dashArray: ix.phase === "handover" ? undefined : "6 8",
                }).addTo(next);
            }
            if (ix.phase === "closing" || ix.phase === "kill") {
                const u = Math.min(1, (performance.now() - ix.t0) / 2400);
                const n = ix.fromN + (ix.toN - ix.fromN) * (ix.phase === "kill" ? 1 : u);
                const e = ix.fromE + (ix.toE - ix.fromE) * (ix.phase === "kill" ? 1 : u);
                const ill = nedToLla(n, e, site);
                L.polyline([
                    [nedToLla(ix.fromN, ix.fromE, site).lat, nedToLla(ix.fromN, ix.fromE, site).lon],
                    [ill.lat, ill.lon],
                ], { color: TAC.red, weight: 3, opacity: 0.95 }).addTo(next);
                L.circleMarker([ill.lat, ill.lon], {
                    radius: 8,
                    color: "#fff",
                    weight: 2,
                    fillColor: TAC.red,
                    fillOpacity: 1,
                }).addTo(next);
            }
            if (ix.phase === "kill") {
                L.circle([tll.lat, tll.lon], {
                    radius: 180,
                    color: TAC.red,
                    weight: 3,
                    fillColor: TAC.red,
                    fillOpacity: 0.25,
                }).addTo(next);
                L.marker([tll.lat, tll.lon], {
                    icon: L.divIcon({
                        className: "cop-marker",
                        html: `<div style="color:${TAC.red};font:800 13px Inter,sans-serif;text-shadow:0 0 6px #000;white-space:nowrap">✖ KILL · T${ix.track_id}</div>`,
                        iconSize: [140, 18],
                        iconAnchor: [70, 22],
                    }),
                    interactive: false,
                }).addTo(next);
            }
        },
    };
}
function drawPip(st, mock) {
    const canvas = $("pip");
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
    ctx.strokeStyle = "rgba(0,170,0,0.25)";
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(w / 2, 8);
    ctx.lineTo(w / 2, h - 8);
    ctx.moveTo(8, h / 2);
    ctx.lineTo(w - 8, h / 2);
    ctx.stroke();
    const cx = w / 2 + st.seeker_az_rad * 420;
    const cy = h / 2 - st.seeker_el_rad * 420;
    const box = 18 + st.lock_quality * 28;
    ctx.strokeStyle = st.seeker_locked ? TAC.eagle : "#64748b";
    ctx.lineWidth = st.seeker_locked ? 2 : 1;
    ctx.strokeRect(cx - box / 2, cy - box / 2, box, box);
    ctx.fillStyle = st.seeker_locked ? TAC.eagle : "#94a3b8";
    ctx.font = "11px ui-monospace, monospace";
    ctx.fillText(st.seeker_locked ? "LOCK" : "SEARCH", 8, 14);
    ctx.fillText(`id ${st.seeker_track_id || "—"}`, 8, 28);
    ctx.fillText(mock ? "MOCK ISR" : "SCOUT ISR", w - 78, 14);
}
function lamp(on, goodWhenOn) {
    if (on) {
        return goodWhenOn ? "lamp on good" : "lamp on bad";
    }
    return goodWhenOn ? "lamp off" : "lamp off good";
}
function renderTracks(st, assets, filter) {
    const eagleBox = $("eagle-rows");
    const scoutBox = $("scout-rows");
    const radarBox = $("radar-rows");
    eagleBox.innerHTML = "";
    scoutBox.innerHTML = "";
    radarBox.innerHTML = "";
    const eagles = assets.filter((a) => a.kind === "striker");
    const scouts = assets.filter((a) => a.kind === "scout");
    $("fleet-counts").textContent = `${eagles.length}E · ${scouts.length}S`;
    $("eagle-count").textContent = String(eagles.length);
    $("scout-count").textContent = String(scouts.length);
    $("radar-count").textContent = String(st.tracks.length);
    const q = filter.trim().toLowerCase();
    const match = (s) => !q || s.toLowerCase().includes(q);
    for (const a of assets) {
        if (!match(a.callsign) && !match(a.status)) {
            continue;
        }
        const row = document.createElement("button");
        row.type = "button";
        row.className = "unit-row" + (a.id === selectedAsset ? " selected" : "");
        row.innerHTML = `<span class="call">${a.callsign}</span>
      <span class="st ${a.kind === "scout" ? "scout" : a.status === "enroute" || a.status === "dropping" ? "hot" : ""}">${statusLabel(a.status)}</span>
      <span class="sub" style="color:${a.kind === "scout" ? TAC.scout : TAC.eagle}">${a.kind === "scout" ? "Scout · IR" : "Eagle · Strike"}${a.assigned_track_id ? ` · T${a.assigned_track_id}` : ""}</span>`;
        row.addEventListener("click", () => {
            selectedAsset = a.id;
        });
        (a.kind === "scout" ? scoutBox : eagleBox).appendChild(row);
    }
    for (const tr of st.tracks) {
        if (q && !match(`T${tr.track_id}`) && !match(tr.class)) {
            continue;
        }
        const row = document.createElement("button");
        row.type = "button";
        row.className = "unit-row" + (tr.track_id === selectedTrack ? " selected" : "") + (tr.designated ? " hooked" : "");
        row.innerHTML = `<span class="call">T${tr.track_id}</span>
      <span class="st" style="color:${classTone(tr.class)}">${tr.class}</span>
      <span class="sub">${tr.snr_db.toFixed(0)} dB · N ${tr.n.toFixed(0)} E ${tr.e.toFixed(0)}</span>`;
        row.addEventListener("click", () => {
            selectedTrack = tr.track_id;
            selectedClass = tr.class;
        });
        radarBox.appendChild(row);
    }
}
function renderSelected(st, assets) {
    const asset = assets.find((a) => a.id === selectedAsset) ?? assets[0];
    const site = st.site ?? DEFAULT_SITE;
    if (asset) {
        $("sel-call").textContent = asset.callsign;
        $("sel-online").textContent = "ONLINE";
        $("sel-online").style.color = asset.kind === "scout" ? TAC.scout : TAC.eagle;
        $("sel-status").textContent = statusLabel(asset.status);
        $("sel-alt").textContent = `${Math.round(asset.alt_m)} m MSL`;
        $("sel-hdg").textContent = `${Math.round(asset.heading)}°`;
        $("sel-spd").textContent = `${Math.round(asset.speed_kmh)} km/h`;
        $("sel-link").textContent = `${Math.round(asset.link_pct ?? 90)}%`;
        const ll = nedToLla(asset.n, asset.e, site);
        $("sel-lla").textContent = formatLatLng(ll.lat, ll.lon);
        $("sel-mgrs").textContent = formatMgrsApprox(ll.lat, ll.lon);
    }
    $("hud-spd").textContent = `${Math.round(asset?.speed_kmh ?? 0)} km/h`;
    $("hud-alt").textContent = `${Math.round(asset?.alt_m ?? 0)} m`;
    const hooked = st.tracks.find((tr) => tr.track_id === selectedTrack) ?? st.tracks[0];
    if (hooked) {
        const ll = nedToLla(hooked.n, hooked.e, site);
        $("hud-tgt").textContent = `T${hooked.track_id} · ${formatLatLng(ll.lat, ll.lon)}`;
    }
    $("cursor-lla").textContent = formatLatLng(cursorLat, cursorLon);
    $("cursor-mgrs").textContent = formatMgrsApprox(cursorLat, cursorLon);
}
function renderMission(st, live) {
    $("mode").textContent = st.air_mode;
    $("mode").className = "mode " + st.air_mode.toLowerCase();
    $("lockbar").style.width = `${Math.max(0, Math.min(1, st.lock_quality)) * 100}%`;
    $("locktxt").textContent = st.lock_quality.toFixed(2);
    $("lockstate").textContent = st.seeker_locked ? "LOCKED" : "NO LOCK";
    $("banner").textContent = st.legal_banner || "NET/INERT — no EMP/HPM";
    $("source").textContent = `${live ? "LIVE" : "MOCK"} · ${st.radar_source}`;
    $("desig").textContent = st.designated
        ? `T${st.track_id} seq ${st.designation_seq ?? "—"}`
        : "none";
    $("abortnote").textContent = st.abort_note || "—";
    $("people").className = lamp(st.inhibit_people, false);
    $("groundi").className = lamp(st.inhibit_ground, false);
    $("site").className = lamp(st.site_clear, true);
    $("deadman").className = lamp(st.deadman_ok, true);
    $("abortlamp").className = lamp(st.abort_latched, false);
    $("selected").textContent = `T${selectedTrack} (${selectedClass})`;
    $("phase").textContent = st.air_mode;
    const ix = activeIntercept(st);
    const can = st.canister?.phase;
    if (can) {
        const canEl = document.getElementById("canister-phase");
        if (canEl) {
            canEl.textContent = can;
        }
    }
    const gncEl = document.getElementById("gnc-source");
    if (gncEl) {
        gncEl.textContent = st.intercept?.guidance || (ix.phase === "handover" || ix.phase === "kill" ? "seeker-los" : ix.phase === "midcourse" ? "radar-pn" : "—");
    }
    const ixEl = document.getElementById("ix-phase");
    if (ixEl) {
        ixEl.textContent = ix.phase;
    }
    if (ix.phase === "kill") {
        $("mission-state").textContent = "Kill";
        $("mission-state").className = "hot";
        $("mission-title").textContent = "Intercept";
        $("mode").textContent = "KILL";
        $("mode").className = "mode engage_window";
    }
    else if (ix.phase === "handover") {
        $("mission-state").textContent = "Seeker LOS";
        $("mission-state").className = "hot";
        $("mission-title").textContent = "Handover";
        $("mode").textContent = st.air_mode || "TERMINAL";
        $("mode").className = "mode terminal";
    }
    else if (ix.phase === "midcourse") {
        $("mission-state").textContent = "Radar PN";
        $("mission-state").className = "hot";
        $("mission-title").textContent = "Midcourse";
    }
    else if (ix.phase === "closing") {
        $("mission-state").textContent = ix.sil ? "SIL intercept" : "Closing";
        $("mission-state").className = "hot";
        $("mission-title").textContent = "Intercept";
        $("mode").textContent = "INTERCEPT";
        $("mode").className = "mode terminal";
    }
    else if (st.abort_latched) {
        $("mission-state").textContent = "Abort";
        $("mission-state").className = "hot";
        $("mission-title").textContent = "Abort";
    }
    else {
        $("mission-state").textContent = st.designated ? (st.arm_requested ? "Executing" : "Idle") : "Idle";
        $("mission-state").className = st.designated ? "hot" : "mute";
        $("mission-title").textContent = st.designated ? "Engage" : "Standby";
    }
    const ib = document.getElementById("intercept-banner");
    if (ib) {
        ib.style.display = ix.phase === "idle" ? "none" : "block";
        ib.textContent =
            ix.phase === "kill"
                ? `KILL · T${ix.track_id} · NET/INERT`
                : ix.phase === "handover"
                    ? `HANDOVER · SEEKER LOS · T${ix.track_id}`
                    : ix.phase === "midcourse"
                        ? `MIDCOURSE · RADAR PN · T${ix.track_id}`
                        : `INTERCEPT · T${ix.track_id}`;
    }
    const pipEl = document.getElementById("pip-hud");
    const pip = st.intercept_point;
    if (pipEl) {
        if (!pip) {
            pipEl.textContent = "PIP —";
        }
        else if (pip.feasible) {
            const tgtKmh = pip.target_mps * 3.6;
            const intKmh = pip.interceptor_mps * 3.6;
            pipEl.textContent = `PIP T${pip.track_id} · ${pip.t_go_s.toFixed(1)}s · tgt ${tgtKmh.toFixed(0)} km/h · int ${intKmh.toFixed(0)} km/h`;
            pipEl.style.color = "#00E5FF";
        }
        else {
            pipEl.textContent = `NO INTERCEPT · ${pip.reason || "infeasible"}`;
            pipEl.style.color = TAC.red;
        }
    }
    const pipTgo = document.getElementById("pip-tgo");
    if (pipTgo) {
        pipTgo.textContent = pip
            ? pip.feasible
                ? `${pip.t_go_s.toFixed(1)} s`
                : pip.reason || "infeasible"
            : "—";
    }
    $("btnFire").disabled = !fireEnabled(st);
    $("btn-arm").disabled = !st.designated || st.abort_latched || selectedClass !== "drone";
    const clock = new Date().toISOString().replace("T", " ").slice(0, 19) + "Z";
    $("clock").textContent = clock;
    $("live-btn").classList.toggle("live-on", live);
}
const CLASS_FROM_ID = ["unknown", "drone", "bird", "friendly", "person"];
const MODE_FROM_ID = [
    "IDLE",
    "DESIGNATED",
    "MIDCOURSE",
    "COAST_UPLINK",
    "TERMINAL",
    "ENGAGE_WINDOW",
    "ABORT",
    "RTB",
    "COAST_SEEKER",
    "REACQUIRE",
];
function normalizeStatus(raw) {
    const st = { ...raw };
    if (typeof raw.classification === "number") {
        st.classification = CLASS_FROM_ID[raw.classification] ?? "unknown";
    }
    if (!st.air_mode) {
        const mid = typeof raw.mode === "number" ? raw.mode : st.air_mode_id;
        st.air_mode = MODE_FROM_ID[Number(mid)] ?? "IDLE";
    }
    st.lock_quality = Number(st.lock_quality ?? raw.quality ?? 0);
    st.seeker_locked = Boolean(st.seeker_locked ?? raw.locked);
    st.legal_banner = st.legal_banner || "NET/INERT — no EMP/HPM";
    st.tracks = Array.isArray(st.tracks) ? st.tracks : [];
    return st;
}
async function fetchStatus() {
    for (const base of apiCandidates()) {
        try {
            const r = await fetch(`${base}/api/status`, { cache: "no-store" });
            if (!r.ok) {
                continue;
            }
            liveApi = base;
            const raw = (await r.json());
            return normalizeStatus(raw);
        }
        catch {
            /* next */
        }
    }
    return null;
}
async function post(path, body) {
    const bases = liveApi ? [liveApi, ...apiCandidates().filter((b) => b !== liveApi)] : apiCandidates();
    for (const base of bases) {
        try {
            const r = await fetch(`${base}${path}`, {
                method: "POST",
                headers: { "Content-Type": "application/json" },
                body: JSON.stringify(body),
            });
            const j = (await r.json().catch(() => ({})));
            $("cmdlog").textContent = (j.ok || j.accepted ? "ok: " : "rejected: ") + (j.reason || r.statusText);
            return j;
        }
        catch {
            /* next */
        }
    }
    $("cmdlog").textContent = "rejected: no station";
    return { ok: false, reason: "no station" };
}
let map = {
    ready: false,
    setView() { },
    zoomIn() { },
    zoomOut() { },
    setBase() { },
    render() { },
};
function render(st, live) {
    if (st.site && !cursorTouched) {
        cursorLat = st.site.lat;
        cursorLon = st.site.lon;
    }
    const filter = $("filter").value;
    const assets = fleetFromStatus(st);
    renderTracks(st, assets, filter);
    renderSelected(st, assets);
    renderMission(st, live);
    drawPip(st, !live);
    map.render(st, assets, selectedAsset);
    const pipImg = document.getElementById("seeker-img");
    const pipCanvas = $("pip");
    if (pipImg && live && (liveApi === "" || liveApi.includes("8088"))) {
        pipImg.src = `${liveApi}/api/seeker.bmp?t=${Date.now()}`;
        pipImg.style.display = "block";
        pipCanvas.style.display = "none";
    }
    else if (pipImg) {
        pipImg.style.display = "none";
        pipCanvas.style.display = "block";
    }
}
async function tick() {
    const t = (performance.now() - t0) / 1000;
    let st = null;
    if (!useMock) {
        st = await fetchStatus();
    }
    const live = st !== null;
    if (st) {
        lastLive = st;
    }
    if (!st) {
        st = mockStatus(t);
    }
    render(st, live);
}
function bind() {
    $("btn-designate").addEventListener("click", () => {
        void post("/api/designate", {
            track_id: selectedTrack,
            classification: selectedClass,
            engage_authorized: selectedClass === "drone",
        });
    });
    $("btn-arm").addEventListener("click", () => {
        void post("/api/arm", { track_id: selectedTrack });
    });
    $("btnFire").addEventListener("click", () => {
        const st = lastLive ?? mockStatus(0);
        const tgt = st.tracks.find((t) => t.track_id === selectedTrack);
        const own = st.ownship;
        const livePhase = st.intercept?.phase;
        if (livePhase === "midcourse" || livePhase === "handover" || livePhase === "kill") {
            localIntercept = { phase: "idle", track_id: 0, t0: 0, fromN: 0, fromE: 0, toN: 0, toE: 0, sil: false };
        }
        else {
            localIntercept = {
                phase: "closing",
                track_id: selectedTrack,
                t0: performance.now(),
                fromN: own?.n ?? 2,
                fromE: own?.e ?? -8,
                toN: tgt?.n ?? 40,
                toE: tgt?.e ?? 0,
                sil: !st.seeker_locked,
            };
        }
        map.setView((st.site ?? DEFAULT_SITE).lat, (st.site ?? DEFAULT_SITE).lon, 13);
        void post("/api/fire", { track_id: selectedTrack, note: "HITL fire net/inert" });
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
    const hold = $("deadman-hold");
    const down = () => void post("/api/deadman", { held: true });
    const up = () => void post("/api/deadman", { held: false });
    hold.addEventListener("mousedown", down);
    hold.addEventListener("mouseup", up);
    hold.addEventListener("mouseleave", up);
    $("mock").addEventListener("change", () => {
        useMock = $("mock").checked;
    });
    $("zoom-in").addEventListener("click", () => map.zoomIn());
    $("zoom-out").addEventListener("click", () => map.zoomOut());
    $("btn-frame").addEventListener("click", () => {
        const st = lastLive ?? mockStatus(0);
        const site = st.site ?? DEFAULT_SITE;
        map.setView(site.lat, site.lon, 13);
    });
    const world = document.getElementById("btn-world");
    if (world) {
        world.addEventListener("click", () => map.setView(20, 0, 2));
    }
    const sat = document.getElementById("btn-sat");
    const osm = document.getElementById("btn-osm");
    if (sat) {
        sat.addEventListener("click", () => map.setBase("sat"));
    }
    if (osm) {
        osm.addEventListener("click", () => map.setBase("osm"));
    }
    const resetBtn = document.getElementById("btn-reset");
    if (resetBtn) {
        resetBtn.addEventListener("click", () => {
            localIntercept = { phase: "idle", track_id: 0, t0: 0, fromN: 0, fromE: 0, toN: 0, toE: 0, sil: false };
            void post("/api/reset", {});
            map.setView(20, 0, 2);
        });
    }
}
let ws = null;
function attachWs(base) {
    if (ws || !base) {
        return;
    }
    const u = base.replace(/^http/, "ws") + "/ws";
    try {
        const sock = new WebSocket(u);
        sock.onmessage = (ev) => {
            try {
                const raw = JSON.parse(String(ev.data));
                lastLive = normalizeStatus(raw);
                render(lastLive, true);
            }
            catch {
                /* ignore */
            }
        };
        sock.onopen = () => {
            ws = sock;
        };
        sock.onclose = () => {
            if (ws === sock) {
                ws = null;
            }
        };
    }
    catch {
        /* poll fallback */
    }
}
map = bootMap($("cop-map"));
bind();
void tick();
window.setInterval(() => {
    void tick();
    if (liveApi && !ws) {
        attachWs(liveApi);
    }
}, 200);
