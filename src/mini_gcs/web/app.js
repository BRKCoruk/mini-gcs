const DEFAULT_COORDS = [40.1281, 32.9951];

const backendSelect = document.getElementById("backend-select");
const endpointInput = document.getElementById("endpoint-input");
const btnConnect = document.getElementById("btn-connect");
const btnDisconnect = document.getElementById("btn-disconnect");
const btnCenter = document.getElementById("btn-center");
const btnClearTrack = document.getElementById("btn-clear-track");
const connBadge = document.getElementById("conn-badge");
const brandDot = document.getElementById("brand-dot");
const altitudeInput = document.getElementById("altitude-input");
const speedInput = document.getElementById("speed-input");
const eventLog = document.getElementById("event-log");
const commandButtons = document.querySelectorAll("[data-action]");

const btnMissionUpload = document.getElementById("btn-mission-upload");
const btnMissionStart = document.getElementById("btn-mission-start");
const btnMissionUndo = document.getElementById("btn-mission-undo");
const btnMissionClear = document.getElementById("btn-mission-clear");
const chkRtlComplete = document.getElementById("chk-rtl-complete");
const alertBanner = document.getElementById("alert-banner");
const elMissionStatus = document.getElementById("val-mission");

const elMode = document.getElementById("val-mode");
const elArmed = document.getElementById("val-armed");
const elAlt = document.getElementById("val-alt");
const elSpeed = document.getElementById("val-speed");
const elHeading = document.getElementById("val-heading");
const elBattery = document.getElementById("val-battery");
const elGps = document.getElementById("val-gps");
const elCoords = document.getElementById("val-coords");

const visionSourceInput = document.getElementById("vision-source");
const visionColorSelect = document.getElementById("vision-color");
const btnVisionStart = document.getElementById("btn-vision-start");
const btnVisionStop = document.getElementById("btn-vision-stop");
const visionBadge = document.getElementById("vision-badge");
const visionStreamImg = document.getElementById("vision-stream");
const visionPlaceholder = document.getElementById("vision-placeholder");
const elVisionOffset = document.getElementById("val-vision-offset");
const elVisionFps = document.getElementById("val-vision-fps");
const elVisionLatency = document.getElementById("val-vision-latency");

const guidanceMountSelect = document.getElementById("guidance-mount");
const btnGuidanceStart = document.getElementById("btn-guidance-start");
const btnGuidanceStop = document.getElementById("btn-guidance-stop");
const guidanceBadge = document.getElementById("guidance-badge");
const elGuidanceVel = document.getElementById("val-guidance-vel");
const elGuidanceReason = document.getElementById("val-guidance-reason");

let map = null;
let droneMarker = null;
let flightTrack = null;
let missionLine = null;
let missionMarkers = [];
let plannedWaypoints = [];
let trackPoints = [];
let hasCenteredOnDrone = false;
let lastDroneCoords = null;
let lastSeenStatusText = "";
let lastSeenVisionError = "";
let lastSeenGuidanceReason = "";
let hasGuidanceSnapshot = false;
let wasConnected = false;
let manualDisconnect = false;
let ws = null;

function appendLog(message, level = "info") {
  const item = document.createElement("li");
  if (level === "ok") item.classList.add("ok");
  if (level === "err") item.classList.add("err");

  const stamp = new Date().toLocaleTimeString("tr-TR", { hour12: false });
  item.textContent = `[${stamp}] ${message}`;
  eventLog.prepend(item);

  while (eventLog.children.length > 60) {
    eventLog.removeChild(eventLog.lastChild);
  }
}

function buildDroneIcon(headingDeg) {
  return L.divIcon({
    className: "drone-icon-wrapper",
    iconSize: [38, 38],
    iconAnchor: [19, 19],
    html: `<svg width="38" height="38" viewBox="0 0 38 38" style="transform: rotate(${headingDeg}deg); filter: drop-shadow(0 2px 4px rgba(0,0,0,0.6));">
      <line x1="8" y1="8" x2="30" y2="30" stroke="#94a3b8" stroke-width="2.6" stroke-linecap="round" />
      <line x1="30" y1="8" x2="8" y2="30" stroke="#94a3b8" stroke-width="2.6" stroke-linecap="round" />
      <circle cx="8" cy="8" r="5.5" fill="rgba(56,189,248,0.22)" stroke="#38bdf8" stroke-width="1.6" />
      <circle cx="30" cy="8" r="5.5" fill="rgba(56,189,248,0.22)" stroke="#38bdf8" stroke-width="1.6" />
      <circle cx="8" cy="30" r="5.5" fill="rgba(148,163,184,0.18)" stroke="#94a3b8" stroke-width="1.5" />
      <circle cx="30" cy="30" r="5.5" fill="rgba(148,163,184,0.18)" stroke="#94a3b8" stroke-width="1.5" />
      <rect x="15" y="13" width="8" height="12" rx="3" fill="#0f172a" stroke="#38bdf8" stroke-width="1.8" />
      <polygon points="19,5 23,13 15,13" fill="#fbbf24" stroke="#0f172a" stroke-width="1" />
    </svg>`,
  });
}

function buildWaypointIcon(index) {
  return L.divIcon({
    className: "wp-icon-wrapper",
    iconSize: [24, 24],
    iconAnchor: [12, 12],
    html: `<div class="wp-marker">${index}</div>`,
  });
}

function renderPlannedMission() {
  if (!map || !missionLine) return;

  missionMarkers.forEach((marker) => map.removeLayer(marker));
  missionMarkers = [];

  const latlngs = plannedWaypoints.map((wp, idx) => {
    const marker = L.marker([wp.lat, wp.lon], {
      icon: buildWaypointIcon(idx + 1),
    })
      .bindTooltip(`WP ${idx + 1} (${wp.alt_m} m)`)
      .addTo(map);
    missionMarkers.push(marker);
    return [wp.lat, wp.lon];
  });

  missionLine.setLatLngs(latlngs);
}

function initMap() {
  if (typeof window.L === "undefined") {
    appendLog("Leaflet harita kütüphanesi yüklenemedi (çevrimdışı).", "err");
    return;
  }

  map = L.map("map").setView(DEFAULT_COORDS, 16);
  L.tileLayer("/api/tiles/{z}/{x}/{y}.png", {
    maxZoom: 19,
    attribution: "&copy; OpenStreetMap (Yerel Önbellek)",
  }).addTo(map);

  droneMarker = L.marker(DEFAULT_COORDS, { icon: buildDroneIcon(0) }).addTo(map);
  flightTrack = L.polyline([], { color: "#38bdf8", weight: 3, opacity: 0.85 }).addTo(map);
  missionLine = L.polyline([], {
    color: "#f59e0b",
    weight: 2.5,
    dashArray: "6, 8",
    opacity: 0.9,
  }).addTo(map);

  map.on("click", (event) => {
    const alt = Number(altitudeInput.value) || 10;
    const wp = {
      lat: Number(event.latlng.lat.toFixed(6)),
      lon: Number(event.latlng.lng.toFixed(6)),
      alt_m: alt,
    };
    plannedWaypoints.push(wp);
    renderPlannedMission();
    btnMissionUndo.disabled = false;
    btnMissionClear.disabled = false;
    appendLog(`WP ${plannedWaypoints.length} eklendi (${wp.lat}, ${wp.lon}, ${wp.alt_m} m).`);
  });
}

function updateMap(telemetry) {
  if (!map || !droneMarker || !flightTrack) return;
  if (!telemetry.connected) return;
  if (telemetry.lat === 0 && telemetry.lon === 0) return;

  const coords = [telemetry.lat, telemetry.lon];
  lastDroneCoords = coords;
  droneMarker.setLatLng(coords);
  droneMarker.setIcon(buildDroneIcon(telemetry.heading_deg || 0));

  const lastPoint = trackPoints[trackPoints.length - 1];
  if (!lastPoint || lastPoint[0] !== coords[0] || lastPoint[1] !== coords[1]) {
    trackPoints.push(coords);
    if (trackPoints.length > 500) {
      trackPoints.shift();
    }
    flightTrack.setLatLngs(trackPoints);
  }

  if (!hasCenteredOnDrone) {
    map.setView(coords, 17);
    hasCenteredOnDrone = true;
  }
}

function updateUI(payload) {
  const t = payload.telemetry || {};
  const isConnected = Boolean(t.connected);

  connBadge.textContent = isConnected ? "BAĞLI" : "BAĞLI DEĞİL";
  connBadge.className = `badge ${isConnected ? "badge-online" : "badge-offline"}`;
  brandDot.className = `brand-dot ${isConnected ? "online" : ""}`;

  btnConnect.disabled = isConnected;
  btnDisconnect.disabled = !isConnected;
  commandButtons.forEach((btn) => {
    btn.disabled = !isConnected;
  });
  btnMissionUpload.disabled = !isConnected;
  btnMissionStart.disabled = !isConnected;
  btnMissionUndo.disabled = plannedWaypoints.length === 0;
  btnMissionClear.disabled = !isConnected && plannedWaypoints.length === 0;

  if (isConnected) {
    wasConnected = true;
    manualDisconnect = false;
  }

  if (
    Array.isArray(payload.mission) &&
    payload.mission.length > 0 &&
    plannedWaypoints.length === 0
  ) {
    plannedWaypoints = payload.mission.map((wp) => ({
      lat: wp.lat,
      lon: wp.lon,
      alt_m: wp.alt_m,
    }));
    chkRtlComplete.checked = Boolean(payload.rtl_on_complete);
    renderPlannedMission();
    btnMissionUndo.disabled = false;
    btnMissionClear.disabled = false;
  }

  elMode.textContent = t.mode || "DISCONNECTED";
  elArmed.textContent = t.armed ? "ARMED" : "DISARMED";
  elAlt.textContent = `${Number(t.alt_rel_m || 0).toFixed(1)} m`;
  elSpeed.textContent = `${Number(t.groundspeed_mps || 0).toFixed(1)} m/s`;
  elHeading.textContent = `${Number(t.heading_deg || 0).toFixed(0)}°`;
  const batteryPct = Number(t.battery_pct || 0);
  elBattery.textContent = `${batteryPct.toFixed(0)}% (${Number(t.voltage_v || 0).toFixed(1)}V)`;
  const isLowBattery = isConnected && batteryPct > 0 && batteryPct <= 20;
  elBattery.parentElement.classList.toggle("metric-danger", isLowBattery);

  elGps.textContent = String(t.gps_satellites ?? 0);
  elCoords.textContent = `${Number(t.lat || 0).toFixed(5)}, ${Number(t.lon || 0).toFixed(5)}`;
  elMissionStatus.textContent = `${t.mission_current ?? 0} / ${t.mission_total ?? 0}`;

  const alerts = [];
  if (wasConnected && !manualDisconnect && !isConnected) {
    alerts.push("UYARI: Drone bağlantısı koptu!");
  }
  if (isLowBattery) {
    alerts.push(`UYARI: Düşük pil (%${batteryPct.toFixed(0)}) — İniş veya RTL önerilir.`);
  }
  if (alerts.length > 0) {
    alertBanner.textContent = alerts.join(" | ");
    alertBanner.className = "alert-banner alert-danger";
  } else {
    alertBanner.textContent = "";
    alertBanner.className = "alert-banner hidden";
  }

  if (t.status_text && t.status_text !== lastSeenStatusText) {
    lastSeenStatusText = t.status_text;
    appendLog(`OTOPİLOT: ${t.status_text}`, "err");
  }

  updateVisionUI(payload.vision || {});
  updateGuidanceUI(payload.guidance || {});
  updateMap(t);
}

function updateGuidanceUI(g) {
  const isActive = Boolean(g.active);
  const status = g.status || "IDLE";
  btnGuidanceStart.disabled = isActive;
  btnGuidanceStop.disabled = !isActive;

  if (isActive && status === "TRACKING") {
    guidanceBadge.textContent = "TAKİPTE";
    guidanceBadge.className = "badge badge-online";
  } else if (isActive) {
    guidanceBadge.textContent = "BEKLEMEDE";
    guidanceBadge.className = "badge badge-warn";
  } else if (status === "STOPPED") {
    guidanceBadge.textContent = "DURDU";
    guidanceBadge.className = "badge badge-offline";
  } else {
    guidanceBadge.textContent = "KAPALI";
    guidanceBadge.className = "badge badge-offline";
  }

  const cmd = g.command || {};
  const vx = Number(cmd.vx_mps || 0).toFixed(2);
  const vy = Number(cmd.vy_mps || 0).toFixed(2);
  const vz = Number(cmd.vz_mps || 0).toFixed(2);
  const yaw = Number(cmd.yaw_rate_dps || 0).toFixed(1);
  elGuidanceVel.textContent = `${vx} / ${vy} / ${vz} | ${yaw}°/s`;

  if (isActive && status === "TRACKING") {
    elGuidanceReason.textContent = `Aktif (${g.commands_sent || 0} komut)`;
  } else if (isActive) {
    elGuidanceReason.textContent = "Hedef bekleniyor (Fren)";
  } else if (g.stop_reason) {
    elGuidanceReason.textContent = g.stop_reason;
  } else {
    elGuidanceReason.textContent = "Beklemede";
  }

  if (!hasGuidanceSnapshot) {
    hasGuidanceSnapshot = true;
    if (!isActive && g.stop_reason) {
      lastSeenGuidanceReason = g.stop_reason;
    }
  } else if (!isActive && g.stop_reason && g.stop_reason !== lastSeenGuidanceReason) {
    lastSeenGuidanceReason = g.stop_reason;
    if (g.stop_reason !== "Kullanıcı durdurdu") {
      appendLog(`GÜDÜM: ${g.stop_reason}`, "err");
    }
  } else if (isActive) {
    lastSeenGuidanceReason = "";
  }
}

function updateVisionUI(v) {
  const isActive = Boolean(v.active);
  btnVisionStart.disabled = isActive;
  btnVisionStop.disabled = !isActive;

  if (isActive) {
    visionPlaceholder.classList.add("hidden");
    visionStreamImg.classList.remove("hidden");
    if (!visionStreamImg.getAttribute("src")) {
      visionStreamImg.src = `/api/vision/stream?t=${Date.now()}`;
    }

    if (v.target_locked && v.primary_target) {
      visionBadge.textContent = "KİLİTLİ";
      visionBadge.className = "badge badge-online";
      const dx = Number(v.primary_target.offset_x || 0);
      const dy = Number(v.primary_target.offset_y || 0);
      elVisionOffset.textContent = `${dx >= 0 ? "+" : ""}${dx.toFixed(2)}, ${dy >= 0 ? "+" : ""}${dy.toFixed(2)}`;
    } else {
      visionBadge.textContent = "TARANIYOR";
      visionBadge.className = "badge badge-warn";
      elVisionOffset.textContent = "Hedef yok";
    }
    elVisionFps.textContent = `${Number(v.fps || 0).toFixed(1)} FPS`;
    elVisionLatency.textContent = `${Number(v.latency_ms || 0).toFixed(1)} ms`;
  } else {
    if (visionStreamImg.getAttribute("src")) {
      visionStreamImg.removeAttribute("src");
    }
    visionStreamImg.classList.add("hidden");
    visionPlaceholder.classList.remove("hidden");
    visionBadge.textContent = "KAPALI";
    visionBadge.className = "badge badge-offline";
    elVisionOffset.textContent = "—";
    elVisionFps.textContent = "0.0 FPS";
    elVisionLatency.textContent = "0.0 ms";
  }

  if (v.error && v.error !== lastSeenVisionError) {
    lastSeenVisionError = v.error;
    appendLog(`VİZYON: ${v.error}`, "err");
  } else if (!v.error) {
    lastSeenVisionError = "";
  }
}

function extractResponseMessage(data, status, fallback) {
  if (data && typeof data.message === "string" && data.message) {
    return data.message;
  }
  if (data && typeof data.detail === "string" && data.detail) {
    return data.detail;
  }
  if (data && Array.isArray(data.detail)) {
    const msgs = data.detail.map((item) => item.msg || JSON.stringify(item)).join("; ");
    if (msgs) return msgs;
  }
  return `${fallback} (HTTP ${status})`;
}

async function postJSON(url, body) {
  const response = await fetch(url, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: body ? JSON.stringify(body) : undefined,
  });
  let data = null;
  try {
    data = await response.json();
  } catch {
    data = null;
  }
  return { status: response.status, data };
}

async function refreshState() {
  try {
    const resp = await fetch("/api/state");
    if (resp.ok) {
      updateUI(await resp.json());
    }
  } catch (err) {
    appendLog(`Durum alınamadı: ${err}`, "err");
  }
}

function connectWebSocket() {
  const proto = location.protocol === "https:" ? "wss" : "ws";
  ws = new WebSocket(`${proto}://${location.host}/ws/telemetry`);

  ws.onopen = () => {
    appendLog("Canlı telemetri akışı açıldı.", "ok");
  };

  ws.onmessage = (event) => {
    try {
      const payload = JSON.parse(event.data);
      updateUI(payload);
    } catch (err) {
      appendLog(`Telemetri verisi okunamadı: ${err}`, "err");
    }
  };

  ws.onclose = () => {
    setTimeout(connectWebSocket, 2000);
  };
}

backendSelect.addEventListener("change", () => {
  endpointInput.value =
    backendSelect.value === "mavlink" ? "udp:127.0.0.1:14550" : "mock://local";
});

btnConnect.addEventListener("click", async () => {
  const backend = backendSelect.value;
  const endpoint = endpointInput.value.trim() || "mock://local";
  hasCenteredOnDrone = false;
  lastSeenStatusText = "";
  manualDisconnect = false;

  try {
    const { status, data } = await postJSON("/api/connect", { backend, endpoint });
    if (data && data.ok) {
      wasConnected = true;
      trackPoints = [];
      if (flightTrack) {
        flightTrack.setLatLngs([]);
      }
    }
    const msg = extractResponseMessage(data, status, "Bağlantı denendi.");
    appendLog(msg, data && data.ok ? "ok" : "err");
    await refreshState();
  } catch (err) {
    appendLog(`Bağlantı hatası: ${err}`, "err");
  }
});

btnDisconnect.addEventListener("click", async () => {
  manualDisconnect = true;
  wasConnected = false;
  try {
    const { status, data } = await postJSON("/api/disconnect");
    const msg = extractResponseMessage(data, status, "Bağlantı kesildi.");
    appendLog(msg, data && data.ok ? "ok" : "err");
    await refreshState();
  } catch (err) {
    appendLog(`Bağlantı kesme hatası: ${err}`, "err");
  }
});

commandButtons.forEach((btn) => {
  btn.addEventListener("click", async () => {
    const action = btn.dataset.action;
    const altitude = Number(altitudeInput.value) || 10;
    const speed = Number(speedInput.value) || 6;

    try {
      const { status, data } = await postJSON("/api/command", {
        action,
        altitude_m: altitude,
        speed_mps: speed,
      });
      const msg = extractResponseMessage(data, status, "Komut yanıtı alınamadı.");
      appendLog(`${action.toUpperCase()}: ${msg}`, data && data.ok ? "ok" : "err");
      await refreshState();
    } catch (err) {
      appendLog(`${action.toUpperCase()} hatası: ${err}`, "err");
    }
  });
});

btnMissionUpload.addEventListener("click", async () => {
  if (plannedWaypoints.length === 0) {
    appendLog("Önce haritaya tıklayarak en az 1 rota noktası ekleyin.", "err");
    return;
  }

  try {
    const { status, data } = await postJSON("/api/mission/upload", {
      waypoints: plannedWaypoints,
      rtl_on_complete: chkRtlComplete.checked,
    });
    const msg = extractResponseMessage(data, status, "Rota yüklenemedi.");
    appendLog(`ROTA YÜKLE: ${msg}`, data && data.ok ? "ok" : "err");
    await refreshState();
  } catch (err) {
    appendLog(`Rota yükleme hatası: ${err}`, "err");
  }
});

btnMissionStart.addEventListener("click", async () => {
  try {
    const { status, data } = await postJSON("/api/mission/start");
    const msg = extractResponseMessage(data, status, "Görev başlatılamadı.");
    appendLog(`GÖREV BAŞLAT: ${msg}`, data && data.ok ? "ok" : "err");
    await refreshState();
  } catch (err) {
    appendLog(`Görev başlatma hatası: ${err}`, "err");
  }
});

btnMissionUndo.addEventListener("click", () => {
  if (plannedWaypoints.length === 0) return;
  plannedWaypoints.pop();
  renderPlannedMission();
  btnMissionUndo.disabled = plannedWaypoints.length === 0;
  appendLog(`Son rota noktası geri alındı (kalan: ${plannedWaypoints.length}).`);
});

btnMissionClear.addEventListener("click", async () => {
  plannedWaypoints = [];
  chkRtlComplete.checked = false;
  renderPlannedMission();
  btnMissionUndo.disabled = true;

  try {
    const { status, data } = await postJSON("/api/mission/clear");
    const msg = extractResponseMessage(data, status, "Rota temizlendi.");
    appendLog(`ROTA TEMİZLE: ${msg}`, data && data.ok ? "ok" : "err");
    await refreshState();
  } catch (err) {
    appendLog("Haritadaki rota noktaları temizlendi.");
  }
});

btnCenter.addEventListener("click", () => {
  if (map && lastDroneCoords) {
    map.setView(lastDroneCoords, 17);
  }
});

btnClearTrack.addEventListener("click", () => {
  trackPoints = [];
  if (flightTrack) {
    flightTrack.setLatLngs([]);
  }
  appendLog("Harita uçuş izi temizlendi.");
});

btnVisionStart.addEventListener("click", async () => {
  const source = visionSourceInput.value.trim() || "samples/demo_targets.avi";
  const targetColor = visionColorSelect.value || "red";

  try {
    const { status, data } = await postJSON("/api/vision/start", {
      source,
      target_color: targetColor,
      loop_file: true,
      pace_file: true,
    });
    const msg = extractResponseMessage(data, status, "Kamera başlatılamadı.");
    appendLog(`VİZYON: ${msg}`, data && data.ok ? "ok" : "err");
    await refreshState();
  } catch (err) {
    appendLog(`Kamera başlatma hatası: ${err}`, "err");
  }
});

btnVisionStop.addEventListener("click", async () => {
  try {
    const { status, data } = await postJSON("/api/vision/stop");
    const msg = extractResponseMessage(data, status, "Kamera durduruldu.");
    appendLog(`VİZYON: ${msg}`, data && data.ok ? "ok" : "err");
    await refreshState();
  } catch (err) {
    appendLog(`Kamera durdurma hatası: ${err}`, "err");
  }
});

btnGuidanceStart.addEventListener("click", async () => {
  const cameraMount = guidanceMountSelect.value || "forward";
  btnGuidanceStart.disabled = true;
  try {
    const { status, data } = await postJSON("/api/guidance/start", {
      camera_mount: cameraMount,
    });
    const msg = extractResponseMessage(data, status, "Otonom takip başlatılamadı.");
    if (!data || !data.ok) {
      lastSeenGuidanceReason = msg;
    }
    appendLog(`GÜDÜM: ${msg}`, data && data.ok ? "ok" : "err");
    await refreshState();
  } catch (err) {
    appendLog(`Takip başlatma hatası: ${err}`, "err");
  } finally {
    await refreshState();
  }
});

btnGuidanceStop.addEventListener("click", async () => {
  btnGuidanceStop.disabled = true;
  lastSeenGuidanceReason = "Kullanıcı durdurdu";
  try {
    const { status, data } = await postJSON("/api/guidance/stop");
    const msg = extractResponseMessage(data, status, "Otonom takip kesildi.");
    appendLog(`GÜDÜM: ${msg}`, data && data.ok ? "ok" : "err");
    await refreshState();
  } catch (err) {
    appendLog(`Takip durdurma hatası: ${err}`, "err");
  } finally {
    await refreshState();
  }
});

initMap();
refreshState();
connectWebSocket();
