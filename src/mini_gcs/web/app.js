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
const eventLog = document.getElementById("event-log");
const commandButtons = document.querySelectorAll("[data-action]");

const elMode = document.getElementById("val-mode");
const elArmed = document.getElementById("val-armed");
const elAlt = document.getElementById("val-alt");
const elSpeed = document.getElementById("val-speed");
const elHeading = document.getElementById("val-heading");
const elBattery = document.getElementById("val-battery");
const elGps = document.getElementById("val-gps");
const elCoords = document.getElementById("val-coords");

let map = null;
let droneMarker = null;
let flightTrack = null;
let trackPoints = [];
let hasCenteredOnDrone = false;
let lastDroneCoords = null;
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
    iconSize: [30, 30],
    iconAnchor: [15, 15],
    html: `<svg width="30" height="30" viewBox="0 0 30 30" style="transform: rotate(${headingDeg}deg);">
      <polygon points="15,2 26,25 15,20 4,25" fill="#38bdf8" stroke="#0f172a" stroke-width="2" />
    </svg>`,
  });
}

function initMap() {
  if (typeof window.L === "undefined") {
    appendLog("Leaflet harita kütüphanesi yüklenemedi (çevrimdışı).", "err");
    return;
  }

  map = L.map("map").setView(DEFAULT_COORDS, 16);
  L.tileLayer("https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png", {
    maxZoom: 19,
    attribution: "&copy; OpenStreetMap",
  }).addTo(map);

  droneMarker = L.marker(DEFAULT_COORDS, { icon: buildDroneIcon(0) }).addTo(map);
  flightTrack = L.polyline([], { color: "#38bdf8", weight: 3, opacity: 0.85 }).addTo(map);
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

  elMode.textContent = t.mode || "DISCONNECTED";
  elArmed.textContent = t.armed ? "ARMED" : "DISARMED";
  elAlt.textContent = `${Number(t.alt_rel_m || 0).toFixed(1)} m`;
  elSpeed.textContent = `${Number(t.groundspeed_mps || 0).toFixed(1)} m/s`;
  elHeading.textContent = `${Number(t.heading_deg || 0).toFixed(0)}°`;
  elBattery.textContent = `${Number(t.battery_pct || 0).toFixed(0)}% (${Number(t.voltage_v || 0).toFixed(1)}V)`;
  elGps.textContent = String(t.gps_satellites ?? 0);
  elCoords.textContent = `${Number(t.lat || 0).toFixed(5)}, ${Number(t.lon || 0).toFixed(5)}`;

  updateMap(t);
}

async function postJSON(url, body) {
  const response = await fetch(url, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: body ? JSON.stringify(body) : undefined,
  });
  const data = await response.json();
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

  try {
    const { data } = await postJSON("/api/connect", { backend, endpoint });
    appendLog(data.message || "Bağlantı denendi.", data.ok ? "ok" : "err");
    await refreshState();
  } catch (err) {
    appendLog(`Bağlantı hatası: ${err}`, "err");
  }
});

btnDisconnect.addEventListener("click", async () => {
  try {
    const { data } = await postJSON("/api/disconnect");
    appendLog(data.message || "Bağlantı kesildi.", data.ok ? "ok" : "err");
    await refreshState();
  } catch (err) {
    appendLog(`Bağlantı kesme hatası: ${err}`, "err");
  }
});

commandButtons.forEach((btn) => {
  btn.addEventListener("click", async () => {
    const action = btn.dataset.action;
    const altitude = Number(altitudeInput.value) || 10;

    try {
      const { data } = await postJSON("/api/command", {
        action,
        altitude_m: altitude,
      });
      appendLog(`${action.toUpperCase()}: ${data.message}`, data.ok ? "ok" : "err");
      await refreshState();
    } catch (err) {
      appendLog(`${action.toUpperCase()} hatası: ${err}`, "err");
    }
  });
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

initMap();
refreshState();
connectWebSocket();
