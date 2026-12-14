'use strict';
/* JO operator UI: a thin client. All mission logic and safety checks run on the robot. */

const $ = (id) => document.getElementById(id);

function makeId() {
  return 'c' + Math.random().toString(36).slice(2) + Date.now().toString(36);
}
let clientId;
try {
  clientId = localStorage.getItem('jo_client_id');
  if (!clientId) { clientId = makeId(); localStorage.setItem('jo_client_id', clientId); }
} catch (e) { clientId = makeId(); }

let snap = null;
let ws = null;

// ------------------------------------------------------------------ error log
// Errors seen here go to the robot's log (POST /api/client_log -> jo_operator.log). While the robot can't be
// reached they wait in localStorage (max 50) and are sent at the next connection, with their original time.
const LOG_KEY = 'jo_pending_logs';
let logBusy = false;
function pendingLogs() {
  try { return JSON.parse(localStorage.getItem(LOG_KEY) || '[]'); } catch (e) { return []; }
}
function savePendingLogs(list) {
  try { localStorage.setItem(LOG_KEY, JSON.stringify(list.slice(-50))); } catch (e) { /* storage full or off */ }
}
function logError(kind, message, extra = {}, level = 'error') {
  const entry = {
    client_id: clientId, level, kind, message: String(message).slice(0, 2000),
    stack: String(extra.stack || '').slice(0, 4000), url: location.href,
    t: new Date().toISOString(), state: snap ? snap.state : '',
  };
  savePendingLogs(pendingLogs().concat([entry]));
  flushLogs();
}
async function flushLogs() {
  if (logBusy) return;
  logBusy = true;
  try {
    let list = pendingLogs();
    while (list.length) {
      const r = await fetch('/api/client_log', {
        method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(list[0]), keepalive: true,
      });
      if (!r.ok && r.status !== 429) break;
      list = pendingLogs().slice(1);   // re-read: logError may have added entries meanwhile
      savePendingLogs(list);
    }
  } catch (e) { /* offline: kept for the next connection */ }
  logBusy = false;
}
window.addEventListener('error', (ev) => {
  logError('js_error', `${ev.message} (${ev.filename}:${ev.lineno}:${ev.colno})`, { stack: ev.error && ev.error.stack });
});
window.addEventListener('unhandledrejection', (ev) => {
  const r = ev.reason || {};
  logError('promise', r.message || String(r), { stack: r.stack });
});
let panelKey = '';
let lostAt = 0;
let missions = [];

// ------------------------------------------------------------------ network
function connect() {
  const proto = location.protocol === 'https:' ? 'wss' : 'ws';
  ws = new WebSocket(`${proto}://${location.host}/ws?client_id=${encodeURIComponent(clientId)}`);
  const opened = Date.now();
  ws.onopen = () => {
    $('offline').classList.add('hidden'); setInd('ind-link', 'ok');
    if (lostAt) {
      logError('ws', `connection to the robot restored after ${((Date.now() - lostAt) / 1000).toFixed(1)} s`, {}, 'warning');
      lostAt = 0;
    }
    flushLogs();
  };
  ws.onmessage = (ev) => {
    try { snap = JSON.parse(ev.data); render(); } catch (e) { logError('render', e.message, { stack: e.stack }); }
  };
  ws.onclose = (ev) => {
    if (!lostAt && snap) {
      lostAt = Date.now();
      logError('ws', `connection to the robot lost (code ${ev.code}, after ${((lostAt - opened) / 1000).toFixed(0)} s)`,
        {}, 'warning');
    }
    setInd('ind-link', 'bad');
    if (snap) $('offline').classList.remove('hidden');
    setTimeout(connect, 1000);
  };
  ws.onerror = () => ws.close();
}
setInterval(() => { if (ws && ws.readyState === 1) ws.send('{"type":"hb"}'); }, 500);

async function send(cmd, args = {}, confirmText = null) {
  if (confirmText && !window.confirm(confirmText)) return false;
  try {
    const r = await fetch('/api/command', {
      method: 'POST', headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ client_id: clientId, cmd, args }),
    });
    if (r.status >= 500) logError('http', `/api/command ${cmd}: HTTP ${r.status}`);
    const j = await r.json();
    if (!j.ok) toast(j.message || 'Comando rifiutato', true);
    else if (j.message && cmd !== 'set_check') toast(j.message);
    return j.ok;
  } catch (e) {
    toast('Errore di comunicazione con il robot', true);
    logError('http', `/api/command ${cmd} failed: ${e.message}`, { stack: e.stack });
    return false;
  }
}

async function loadMissions() {
  try {
    const r = await fetch('/api/missions');
    missions = (await r.json()).missions || [];
  } catch (e) { missions = []; logError('http', `/api/missions failed: ${e.message}`, {}, 'warning'); }
  panelKey = '';
  render();
}

// ------------------------------------------------------------------ helpers
let toastTimer;
function toast(msg, err = false) {
  const t = $('toast');
  t.textContent = msg;
  t.className = 'toast' + (err ? ' err' : '');
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => t.classList.add('hidden'), err ? 5000 : 2500);
}
function setInd(id, cls, text) {
  const el = $(id);
  el.className = 'ind ' + (cls || '');
  if (text !== undefined) el.textContent = text;
}
function esc(s) {
  return String(s).replace(/[&<>"']/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;' }[c]));
}
function button(label, cls, onClick, disabled = false) {
  const b = document.createElement('button');
  b.className = 'btn ' + (cls || '');
  b.innerHTML = label;
  b.disabled = disabled;
  b.addEventListener('click', onClick);
  return b;
}
function div(cls, children = []) {
  const d = document.createElement('div');
  d.className = cls;
  children.forEach((c) => d.appendChild(c));
  return d;
}

const STATE_CLASS = {
  IDLE: '', PRECHECK: 'warn', READY: 'info', GOING_TO_START: 'info', HOLD: 'ok',
  ADVANCING: 'info', GOING_TO_EXIT: 'info', SAFE_STOP: 'bad', DONE: '',
};

// ------------------------------------------------------------------ render
function render() {
  if (!snap) return;
  const s = snap;
  const st = $('state');
  st.textContent = s.state_label;
  st.className = 'pill ' + (STATE_CLASS[s.state] || '');

  // Indicators
  const r = s.robot;
  if (r.gnss_age === null || r.gnss_age > 2) setInd('ind-gps', 'bad', 'GPS');
  else if (s.gps_profile && s.gps_profile.precise) setInd('ind-gps', 'ok', 'GPS RTK');
  else if (r.gnss_status >= 0) {
    // no RTK fixed: the robot uses the wider corridor and lower speeds (chosen automatically)
    const g = s.gps_profile;
    setInd('ind-gps', 'warn', g ? `GPS ${g.fix === 'RTK float' ? 'FLOAT' : g.fix === 'singolo' ? 'SINGOLO' : ''}`.trim() : 'GPS');
    $('ind-gps').title = g ? `GPS ${g.fix}: corridoio ±${g.max_cross_track.toFixed(1)} m, velocità ridotta` : 'GPS';
  }
  else setInd('ind-gps', 'bad', 'GPS');
  if (r.battery_v === null) setInd('ind-bat', '', 'BAT ?');
  else setInd('ind-bat', r.battery_v < r.battery_low_v ? 'bad' : r.battery_v < r.battery_low_v + 2 ? 'warn' : 'ok',
    `${r.battery_v.toFixed(1)} V`);

  // Who controls the robot
  const cb = $('control-bar');
  cb.classList.toggle('hidden', s.has_control);
  $('control-msg').textContent = s.controller_present
    ? 'Solo visualizzazione: un altro dispositivo controlla il robot'
    : 'Solo visualizzazione: nessuno controlla il robot';

  // Alarms
  const al = $('alarm');
  if (s.state === 'SAFE_STOP') {
    al.innerHTML = `FERMO DI SICUREZZA: ${esc(s.stop_reason)}` +
      (s.alarms.length ? '<ul>' + s.alarms.map((a) => `<li>${esc(a)}</li>`).join('') + '</ul>' : '');
    al.classList.remove('hidden');
  } else if (s.alarms.length && !['PRECHECK', 'IDLE', 'DONE'].includes(s.state)) {
    al.innerHTML = 'Attenzione:<ul>' + s.alarms.map((a) => `<li>${esc(a)}</li>`).join('') + '</ul>';
    al.classList.remove('hidden');
  } else al.classList.add('hidden');

  renderPanel(s);
  renderProgress(s);
  renderMap(s);

  $('events').innerHTML = s.events.map((e) => `<li>${esc(e.t)} - ${esc(e.msg)}</li>`).join('');
  $('camera-box').classList.toggle('hidden', !s.camera);
  $('sim-box').classList.toggle('hidden', !s.sim);
  $('ind-dry').classList.toggle('hidden', s.drive_enabled !== false);
}

function renderPanel(s) {
  const key = JSON.stringify([s.state, s.allowed, s.has_control, s.checks, s.mission && s.mission.name,
    s.progress && s.progress.remaining < 0.5, missions]);
  if (key === panelKey) { updateLive(s); return; }
  panelKey = key;
  const p = $('panel');
  p.innerHTML = '';
  const ctl = s.has_control;
  const h = (t, sub) => { p.insertAdjacentHTML('beforeend', `<h2>${t}</h2>` + (sub ? `<p>${sub}</p>` : '')); };

  switch (s.state) {
    case 'IDLE':
    case 'DONE': {
      h(s.state === 'DONE' ? 'Missione terminata' : 'Scegli la missione',
        'Seleziona il tratto di strada da lavorare.');
      const col = div('btn-col');
      if (!missions.length) p.insertAdjacentHTML('beforeend', '<p>Nessuna missione trovata.</p>');
      missions.forEach((m) => col.appendChild(button(esc(m), 'primary', () => send('load_mission', { name: m }), !ctl)));
      col.appendChild(button('Aggiorna elenco', 'small', loadMissions));
      p.appendChild(col);
      break;
    }
    case 'PRECHECK': {
      h(`Controlli pre-partenza`, `Missione <b>${esc(s.mission.name)}</b> - ${s.mission.length} m. ` +
        'Tocca ogni controllo manuale dopo averlo verificato sul robot.');
      p.appendChild(checklist(s.checks, ctl));
      const allOk = s.checks.every((c) => c.ok);
      p.appendChild(div('btn-col', [
        button('ARMA IL SISTEMA', 'go big', () => send('arm'), !ctl || !allOk),
        button('Cambia missione', '', () => send('unload'), !ctl),
      ]));
      break;
    }
    case 'READY':
      h('Pronto', 'Il robot raggiungerà l\'inizio del percorso a velocità ridotta.');
      p.appendChild(div('btn-col', [
        button('AUTORIZZA INGRESSO NEL CANTIERE', 'go big', () =>
          send('authorize', {}, 'Confermi che la strada è sicura e il robot può entrare nel cantiere?'), !ctl),
        button('Disarma', '', () => send('disarm'), !ctl),
      ]));
      break;
    case 'HOLD': {
      const atEnd = s.progress.remaining < 0.5;
      h('Robot in posizione', atEnd ? 'Fine del percorso raggiunta.'
        : 'Quando la squadra si è allontanata, fai avanzare il robot.');
      const row = div('btn-row', s.advance_steps.map((m) =>
        button(`AVANZA<br>${m} m`, 'go big', () => send('advance', { meters: m }), !ctl || atEnd)));
      p.appendChild(row);
      p.appendChild(document.createElement('br'));
      p.appendChild(button(s.mission.has_exit ? 'Termina missione ed esci' : 'Termina missione', 'warn', () =>
        send('end_mission', {}, s.mission.has_exit
          ? 'Terminare la missione? Il robot seguirà il percorso di uscita.'
          : 'Terminare la missione? Il robot dovrà essere riportato con il radiocomando.'), !ctl));
      break;
    }
    case 'GOING_TO_START':
    case 'ADVANCING':
    case 'GOING_TO_EXIT':
      h(s.state_label, '<span id="live-moving"></span>');
      p.insertAdjacentHTML('beforeend', '<p>Premi <b>STOP</b> in qualsiasi momento per fermare il robot.</p>');
      break;
    case 'SAFE_STOP':
      h('Robot fermo', 'Risolvi la causa, poi premi Riprendi. Se serve, guida il robot con il radiocomando.');
      if (s.checks.length) p.appendChild(checklist(s.checks.filter((c) => c.auto), false));
      p.appendChild(div('btn-col', [
        button('RIPRENDI', 'go big', () => send('resume', {}, 'Confermi che la situazione è sicura?'), !ctl),
        button('Interrompi missione (guida manuale)', 'warn', () =>
          send('abort', {}, 'Interrompere la missione?'), !ctl),
      ]));
      break;
    default:
      h(s.state_label);
  }
  updateLive(s);
}

function updateLive(s) {
  const el = document.getElementById('live-moving');
  if (el && s.progress) {
    el.textContent = s.progress.target_s !== null
      ? `Mancano ${Math.max(0, s.progress.target_s - s.progress.s).toFixed(1)} m - velocità max ${s.speed_limit} m/s`
      : `Velocità max ${s.speed_limit} m/s`;
  }
}

function checklist(checks, ctl) {
  const ul = document.createElement('ul');
  ul.className = 'checklist';
  checks.forEach((c) => {
    const li = document.createElement('li');
    li.className = (c.ok ? 'ok' : 'ko') + (c.auto ? '' : ' manual');
    li.innerHTML = `<span class="mark">${c.ok ? '✓' : (c.auto ? '✗' : '')}</span><span>${esc(c.label)}</span>` +
      `<span class="tag">${c.auto ? 'automatico' : 'tocca per confermare'}</span>`;
    if (!c.auto && ctl) li.addEventListener('click', () => send('set_check', { id: c.id, value: !c.ok }));
    ul.appendChild(li);
  });
  return ul;
}

function renderProgress(s) {
  const box = $('progress-box');
  if (!s.mission || !s.progress) { box.classList.add('hidden'); return; }
  box.classList.remove('hidden');
  const L = s.mission.length || 1;
  const pr = s.progress;
  $('prog-text').textContent = `Percorso: ${pr.s.toFixed(0)} / ${L.toFixed(0)} m` +
    (pr.cross_track !== null && pr.on_site ? ` (scostamento ${pr.cross_track.toFixed(1)} m)` : '');
  $('prog-remaining').textContent = `restano ${pr.remaining.toFixed(0)} m`;
  $('prog-bar').style.width = `${Math.min(100, (100 * pr.s) / L)}%`;
  const t = $('prog-target');
  if (pr.target_s !== null) { t.style.display = 'block'; t.style.left = `${Math.min(99, (100 * pr.target_s) / L)}%`; }
  else t.style.display = 'none';
}

// ------------------------------------------------------------------ map
let map = null, corridorLine = null, exitLine = null, robotMarker = null, targetMarker = null, mapMission = null;
let followRobot = true;
function initMap() {
  if (typeof L === 'undefined') { $('map').classList.add('hidden'); $('map-fallback').classList.remove('hidden'); return; }
  map = L.map('map', { zoomControl: true, attributionControl: false }).setView([43.685, 10.487], 17);
  L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png', { maxZoom: 20, maxNativeZoom: 19 }).addTo(map);
  map.on('dragstart', () => { followRobot = false; });
  map.on('dblclick', () => { followRobot = true; });
}
function renderMap(s) {
  if (!map) return;
  const name = s.mission ? s.mission.name : null;
  if (name !== mapMission) {
    mapMission = name;
    [corridorLine, exitLine].forEach((l) => l && map.removeLayer(l));
    corridorLine = exitLine = null;
    if (s.mission) {
      corridorLine = L.polyline(s.mission.corridor, { color: '#3a86ff', weight: 6 }).addTo(map);
      if (s.mission.exit.length) {
        const start = s.mission.corridor[s.mission.corridor.length - 1];
        exitLine = L.polyline([start, ...s.mission.exit], { color: '#f2a516', weight: 4, dashArray: '8 8' }).addTo(map);
      }
      map.fitBounds(corridorLine.getBounds(), { padding: [30, 30] });
      followRobot = false;
    }
  }
  const r = s.robot;
  if (r.lat !== null) {
    const ll = [r.lat, r.lon];
    if (!robotMarker) {
      robotMarker = L.circleMarker(ll, { radius: 10, color: '#fff', weight: 3, fillColor: '#2fb36b', fillOpacity: 1 }).addTo(map);
    } else robotMarker.setLatLng(ll);
    if (followRobot && ['ADVANCING', 'GOING_TO_START', 'GOING_TO_EXIT'].includes(s.state)) map.panTo(ll, { animate: false });
  }
  const tl = s.progress && s.progress.target_latlon;
  if (tl) {
    if (!targetMarker) targetMarker = L.circleMarker(tl, { radius: 8, color: '#f2a516', weight: 3, fillOpacity: 0 }).addTo(map);
    else targetMarker.setLatLng(tl);
  } else if (targetMarker) { map.removeLayer(targetMarker); targetMarker = null; }
}

// ------------------------------------------------------------------ camera
setInterval(() => {
  const box = $('camera-box');
  if (box.open && !box.classList.contains('hidden')) $('camera').src = `/api/camera.jpg?t=${Date.now()}`;
}, 1000);

// ------------------------------------------------------------------ wiring
$('btn-stop').addEventListener('click', () => send('stop'));
$('btn-take').addEventListener('click', async () => {
  const ok = await send('take_control', { force: false });
  if (!ok && snap && snap.controller_present &&
      window.confirm('Un altro dispositivo controlla il robot. Prendere comunque il controllo?')) {
    send('take_control', { force: true });
  }
});
document.querySelectorAll('[data-fault]').forEach((cb) =>
  cb.addEventListener('change', () => send('sim_fault', { name: cb.dataset.fault, value: cb.checked })));

// Keep the screen on where the browser allows it (needs HTTPS, or Chrome flags, on most devices).
async function wakeLock() {
  try { if ('wakeLock' in navigator) await navigator.wakeLock.request('screen'); } catch (e) { /* not available */ }
}
document.addEventListener('visibilitychange', () => { if (document.visibilityState === 'visible') wakeLock(); });

initMap();
loadMissions();
connect();
wakeLock();
