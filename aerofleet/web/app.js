/* AEROFLEET operator UI (Task D). Talks only to the HTTP/WebSocket API under /api/v1. */
'use strict';
{
const API = '/api/v1';
const $ = s => document.querySelector(s);
const esc = v => String(v ?? '').replace(/[&<>"']/g, c => ({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
const now = () => Date.now() / 1000;
const clone = o => JSON.parse(JSON.stringify(o));
const uid = () => Math.random().toString(16).slice(2, 6);
const hms = ts => new Date(ts * 1000).toISOString().slice(11, 19);
const SLOTC = ['#ff5a1f','#2f7de1','#17a673','#9b5de5','#d49a00','#e0457b','#00a3b4','#7a8590'];
const TERM = ['completed','failed','aborted'];
const DIRS = ['up','down','left','right','forward','back'];

const st = {cfg:null, order:[], drones:{}, tel:{}, pos:{}, snap:{}, safety:null, events:[], mevents:[], run:null, runPlan:null,
  missions:[], sel:null, view:'fleet', trail:{}, seenCrit:now(), landChk:true,
  ws:{up:false, attempt:0, next:0, lastMsg:0, sock:null, everUp:false},
  mid:null, spec:null, binds:{}, report:null, dirty:false, mode:'form', savedAt:null, jsonErr:null, picking:false,
  open:new WeakSet(), draw:false, drawSlot:null, sdraft:null,
  evf:{sev:new Set(['info','warning','critical']), src:'all', drone:'', q:''}, scen:{}};

/* ---------- API + toasts ---------- */
function toast(msg, kind='') {
  const t = document.createElement('div'); t.className = 'toast ' + kind; t.textContent = msg;
  $('#toasts').append(t); setTimeout(() => t.remove(), kind === 'crit' ? 6000 : 3200);
}
async function api(method, path, body) {
  let r;
  try { r = await fetch(API + path, {method, headers: body !== undefined ? {'Content-Type':'application/json'} : {}, body: body !== undefined ? JSON.stringify(body) : undefined}); }
  catch (e) { throw {code:'NETWORK', message:'The control server is not reachable. Is it running?'}; }
  const txt = await r.text(); let j = null; try { j = txt ? JSON.parse(txt) : null; } catch {}
  if (!r.ok) throw (j && j.message ? j : {code:'HTTP_' + r.status, message:`Request failed with status ${r.status}.`, details:{}});
  return j;
}
async function call(method, path, body) { try { return await api(method, path, body); } catch (e) { toast(e.message || 'Request failed', 'crit'); throw e; } }

/* ---------- geo: mission frame (cm, x right, y forward) <-> lat/lon ---------- */
const M_PER_DEG = 111320;
function toLL(x, y) {
  const g = st.cfg.geo, h = (g.heading_deg || 0) * Math.PI / 180;
  const e = (x * Math.cos(h) + y * Math.sin(h)) / 100, n = (-x * Math.sin(h) + y * Math.cos(h)) / 100;
  return [g.lat + n / M_PER_DEG, g.lon + e / (M_PER_DEG * Math.cos(g.lat * Math.PI / 180))];
}
function fromLL(lat, lon) {
  const g = st.cfg.geo, h = (g.heading_deg || 0) * Math.PI / 180;
  const n = (lat - g.lat) * M_PER_DEG * 100, e = (lon - g.lon) * M_PER_DEG * Math.cos(g.lat * Math.PI / 180) * 100;
  return [e * Math.cos(h) - n * Math.sin(h), e * Math.sin(h) + n * Math.cos(h)];
}
function baseMap(el) {
  const t = st.cfg.tiles;
  const m = L.map(el, {zoomSnap:0.25, maxZoom:23, attributionControl:true, zoomControl:true}).setView(toLL(0, 0), 20);
  L.tileLayer(t.url, {maxNativeZoom:t.max_zoom || 19, maxZoom:23, attribution:t.attribution}).addTo(m);
  return m;
}
const fenceR = () => (st.safety?.max_pad_radius_cm ?? 400);
const fenceBounds = (k = 1.08) => { const r = fenceR() * k; return L.latLngBounds([toLL(-r, -r), toLL(r, r), toLL(-r, r), toLL(r, -r)]); };

/* ---------- WebSocket with backoff ---------- */
function wsConnect() {
  const w = st.ws, proto = location.protocol === 'https:' ? 'wss' : 'ws';
  let sock;
  try { sock = new WebSocket(`${proto}://${location.host}${API}/ws`); } catch { return wsRetry(); }
  w.sock = sock;
  sock.onopen = () => { w.up = true; w.attempt = 0; w.lastMsg = now(); if (w.everUp) { toast('Live link restored. Event history refetched.'); refetch(); } w.everUp = true; renderWs(); };
  sock.onmessage = m => { w.lastMsg = now(); let msg; try { msg = JSON.parse(m.data); } catch { return; } onMsg(msg); };
  sock.onclose = () => { if (w.sock !== sock) return; w.up = false; w.sock = null; wsRetry(); renderWs(); };
  sock.onerror = () => {};
}
function wsRetry() { const w = st.ws; w.attempt++; const d = Math.min(8, 2 ** (w.attempt - 1)); w.next = now() + d; setTimeout(wsConnect, d * 1000); }
function onMsg({channel, data}) {
  if (channel === 'telemetry') { Object.assign(st.tel, data); }
  else if (channel === 'position') { Object.assign(st.pos, data); for (const [id, p] of Object.entries(data)) { const tr = st.trail[id] ??= [], l = tr[tr.length - 1]; if (!l || Math.hypot(l.x_cm - p.x_cm, l.y_cm - p.y_cm) > 4) { tr.push(p); if (tr.length > 80) tr.shift(); } } }
  else if (channel === 'snapshot') { Object.assign(st.snap, data); }
  else if (channel === 'event') { st.events.unshift(data); st.events.length = Math.min(st.events.length, 400); renderFeedSoon(); }
  else if (channel === 'run_status') { st.run = data; if (st.view === 'missions') renderRun(); renderRunPill(); }
  else if (channel === 'mission_event') { st.mevents.unshift(data); st.mevents.length = Math.min(st.mevents.length, 400); renderFeedSoon(); }
}
async function refetch() {
  try {
    const [ds, ev, sf, run] = await Promise.all([api('GET', '/drones'), api('GET', '/events?limit=200'), api('GET', '/safety'), api('GET', '/runs/latest')]);
    ds.forEach(s => { st.tel[s.config.drone_id] = s.telemetry; st.snap[s.config.drone_id] = {controlled_by:s.controlled_by, safety_flags:s.safety_flags}; });
    st.events = ev; st.safety = sf; if (run) st.run = run; renderFeed();
  } catch {}
}
function renderWs() {
  const w = st.ws, p = $('#wsPill'), b = $('#banner');
  p.classList.toggle('down', !w.up);
  p.lastElementChild.textContent = w.up ? 'Live · 5 Hz' : w.everUp ? `Reconnecting · try ${w.attempt}` : 'Connecting…';
  b.hidden = w.up || !w.everUp;
  if (!b.hidden) b.innerHTML = `<svg width="16" height="16" viewBox="0 0 16 16" aria-hidden="true"><path d="M8 1.5l7 12.5H1z" fill="none" stroke="currentColor" stroke-width="1.6"/><path d="M8 6v3.6M8 11v1.4" stroke="currentColor" stroke-width="1.6"/></svg><span>Live link to the control server is down. Telemetry below is ${Math.round(now() - w.lastMsg)} s old. Next reconnect in ${Math.max(0, Math.ceil(w.next - now()))} s. Emergency land all still works.</span>`;
}

/* ---------- fleet: readout, battery scale, tiles ---------- */
const online = id => st.tel[id] && st.tel[id].link !== 'disconnected';
const flags = id => st.snap[id]?.safety_flags || [];
const owner = id => st.snap[id]?.controlled_by || null;
function batClass(p) { const c = st.safety || {battery_warn_pct:25, battery_critical_pct:15}; return p <= c.battery_critical_pct ? 'c' : p <= c.battery_warn_pct ? 'w' : ''; }
function renderScale() {
  const ids = st.order, T = id => st.tel[id], live = ids.filter(online);
  const air = live.filter(id => T(id).height_cm > 1).length, issues = live.filter(id => ['stale','lost'].includes(T(id).link)).length;
  const low = [...live].sort((a, b) => T(a).battery_pct - T(b).battery_pct)[0], lowP = low ? T(low).battery_pct : 0;
  const alerts = live.filter(id => flags(id).length).length;
  $('#readout').innerHTML = `<div class="ro"><b>${live.length}/${ids.length}</b><span>drones online</span></div>
   <div class="ro"><b>${air}</b><span>airborne</span></div>
   <div class="ro ${batClass(lowP) === 'c' ? 'alert' : batClass(lowP) === 'w' ? 'warnr' : ''}"><b>${low ? lowP + '%' : '—'}</b><span>lowest battery${low ? ' · ' + esc(low) : ''}</span></div>
   <div class="ro ${issues ? 'alert' : ''}"><b>${issues}</b><span>link problems</span></div>
   <div class="ro ${alerts ? 'warnr' : ''}"><b>${alerts}</b><span>drones with safety flags</span></div>`;
  const c = st.safety || {battery_warn_pct:25, battery_critical_pct:15}, rows = [];
  let html = `<div class="rail"><div class="zone c" style="left:0;width:${c.battery_critical_pct}%"></div><div class="zone w" style="left:${c.battery_critical_pct}%;width:${c.battery_warn_pct - c.battery_critical_pct}%"></div></div><div class="ticks">${[0,10,20,30,40,50,60,70,80,90,100].map(v => `<span style="left:${v}%">${v}${v === 100 ? '%' : ''}</span>`).join('')}</div>`;
  let maxRow = 0;
  for (const id of [...live].sort((a, b) => T(a).battery_pct - T(b).battery_pct)) {
    const p = T(id).battery_pct; let r = 0; while (rows[r] != null && p - rows[r] < 7) r++; rows[r] = p; maxRow = Math.max(maxRow, r);
    html += `<button type="button" class="mk${st.sel === id ? ' sel' : ''}${['lost','stale'].includes(T(id).link) ? ' lc' : ''}" data-id="${esc(id)}" style="left:${p}%;--lift:${r * 22}px" title="${esc(id)} · ${p}%"><span class="lb">${esc(id.replace(/^\D+-?/, '') || id)}</span><span class="st"></span><span class="tip"></span></button>`;
  }
  const tr = $('#track'); tr.style.setProperty('--h', (74 + maxRow * 22) + 'px'); tr.innerHTML = html;
}
function buildTiles() {
  $('#tiles').innerHTML = st.order.map(id => `<div class="tile" role="button" tabindex="0" id="tile-${esc(id)}" data-id="${esc(id)}" aria-pressed="false">
    <div class="cam"><canvas width="384" height="216" aria-label="${esc(id)} camera"></canvas></div>
    <div class="tinfo"><div class="trow"><b>${esc(id)}</b><span class="badge"></span><span class="chip"></span></div>
    <div class="bat"><div class="batbar"><i></i></div><span class="batv num"></span></div>
    <dl class="mini"><div><dt>Height</dt><dd class="h"></dd></div><div><dt>Temp</dt><dd class="tp"></dd></div><div><dt>Control</dt><dd class="ls"></dd></div></dl></div></div>`).join('');
  document.querySelectorAll('.tile').forEach(el => {
    el.addEventListener('click', () => select(el.dataset.id));
    el.addEventListener('keydown', e => { if (e.key === 'Enter' || e.key === ' ') { e.preventDefault(); select(el.dataset.id); } });
  });
}
function updateTiles() {
  for (const id of st.order) {
    const el = document.getElementById('tile-' + id), t = st.tel[id]; if (!el || !t) continue;
    el.setAttribute('aria-pressed', st.sel === id);
    const crit = t.link === 'lost' || t.phase === 'emergency' || (t.link !== 'disconnected' && batClass(t.battery_pct) === 'c');
    el.classList.toggle('crit', crit); el.classList.toggle('frozen', !st.ws.up);
    const b = el.querySelector('.badge'); b.className = 'badge b-' + t.link; b.textContent = t.link;
    const ch = el.querySelector('.chip'); ch.className = 'chip ph-' + t.phase; ch.textContent = t.phase.replace('_', ' ');
    const bb = el.querySelector('.batbar'); bb.className = 'batbar ' + batClass(t.battery_pct); bb.firstElementChild.style.width = t.battery_pct + '%';
    el.querySelector('.batv').textContent = t.link === 'disconnected' ? '—' : t.battery_pct + '%';
    el.querySelector('.h').textContent = t.height_cm + ' cm';
    el.querySelector('.tp').textContent = t.link === 'disconnected' ? '—' : t.temp_high_c + ' °C';
    el.querySelector('.ls').textContent = owner(id) ? owner(id).replace('mission:', 'run ') : 'free';
  }
}

/* ---------- video: frame.jpg polling, decoded off the main thread ---------- */
const cams = {};
function camLoop(id) {
  const c = cams[id] ??= {img:null, at:0, age:99, busy:false, frame:0};
  if (c.busy || st.view !== 'fleet' || document.hidden) return;
  if (!online(id)) { c.age = 99; drawCam(id); return; }
  c.busy = true;
  fetch(`${API}/drones/${encodeURIComponent(id)}/frame.jpg`, {cache:'no-store'}).then(async r => {
    if (!r.ok) { c.age = 99; return; }
    const age = parseFloat(r.headers.get('X-Frame-Age') || '0'), fid = +r.headers.get('X-Frame-Id') || 0;
    if (fid === c.frame && c.img) { c.age = age; return; }
    const bmp = await createImageBitmap(await r.blob());
    c.img?.close?.(); c.img = bmp; c.at = now(); c.age = age; c.frame = fid;
  }).catch(() => { c.age = 99; }).finally(() => { c.busy = false; drawCam(id); });
}
function drawCam(id) {
  const cv = document.querySelector(`#tile-${CSS.escape(id)} canvas`); if (!cv) return;
  const c = cv.getContext('2d'), W = cv.width, H = cv.height, cam = cams[id] || {}, t = st.tel[id];
  const age = (cam.age ?? 99) + (cam.at ? now() - cam.at : 99);
  if (!cam.img || age > 1 || !online(id)) {
    c.fillStyle = '#07090c'; c.fillRect(0, 0, W, H);
    for (let i = 0; i < 900; i++) { const v = Math.random() * 40; c.fillStyle = `rgb(${v},${v},${v * 1.2})`; c.fillRect(Math.random() * W, Math.random() * H, 3, 3); }
    c.fillStyle = 'rgba(6,8,12,.6)'; c.fillRect(0, H / 2 - 28, W, 56);
    c.shadowColor = 'rgba(255,77,94,.8)'; c.shadowBlur = 14; c.fillStyle = '#ff6b78'; c.font = '600 22px Geist, system-ui, sans-serif'; c.textAlign = 'center'; c.fillText('NO SIGNAL', W / 2, H / 2 + 2); c.shadowBlur = 0;
    c.font = '12px "Geist Mono", ui-monospace, monospace'; c.fillStyle = '#8590a0';
    c.fillText(!online(id) ? 'drone disconnected' : cam.img ? `last frame ${age > 99 ? '>99' : age.toFixed(1)} s ago` : 'no video yet', W / 2, H / 2 + 20); c.textAlign = 'left';
    return;
  }
  c.drawImage(cam.img, 0, 0, W, H);
  const vg = c.createRadialGradient(W / 2, H / 2, H * .32, W / 2, H / 2, W * .72); vg.addColorStop(0, 'rgba(0,0,0,0)'); vg.addColorStop(1, 'rgba(0,0,0,.55)'); c.fillStyle = vg; c.fillRect(0, 0, W, H);
  c.fillStyle = 'rgba(0,0,0,.12)'; for (let y = 0; y < H; y += 3) c.fillRect(0, y, W, 1);
  c.fillStyle = 'rgba(4,6,9,.55)'; c.fillRect(0, 0, W, 22); c.fillRect(0, H - 22, W, 22);
  c.font = '500 12px "Geist Mono", ui-monospace, monospace'; c.fillStyle = '#e4e9f0'; c.fillText(id, 8, 15);
  if (Math.floor(Date.now() / 600) % 2) { c.fillStyle = '#ff4d5e'; c.beginPath(); c.arc(62, 11, 3.5, 0, 7); c.fill(); }
  c.fillStyle = '#8590a0'; c.fillText('REC', 70, 15);
  c.textAlign = 'right'; c.fillStyle = '#e4e9f0'; c.fillText(`${t?.battery_pct ?? 0}%  F${String(cam.frame).padStart(5, '0')}`, W - 8, 15);
  c.textAlign = 'left'; c.fillText(`ALT ${t?.height_cm ?? 0}`, 8, H - 7);
  c.textAlign = 'center'; c.fillText(`${Math.round(Math.hypot(t?.vgx || 0, t?.vgy || 0, t?.vgz || 0))} cm/s`, W / 2, H - 7);
  c.textAlign = 'right'; c.fillText(`HDG ${String(((t?.yaw_deg ?? 0) + 360) % 360).padStart(3, '0')}°`, W - 8, H - 7); c.textAlign = 'left';
}
setInterval(() => { if (st.view === 'fleet') st.order.forEach(camLoop); }, 125);

/* ---------- live map (Leaflet + OpenStreetMap) ---------- */
const fm = {map:null, drones:{}, trails:{}, plan:[], fence:null, trailsOn:true};
function droneIcon(id) {
  const t = st.tel[id], p = st.pos[id], sel = st.sel === id;
  const bad = t && (t.link === 'lost' || t.link === 'stale' || t.phase === 'emergency' || flags(id).some(f => f !== 'battery_low'));
  const col = sel ? '#ff6a1f' : bad ? '#ff4d5e' : '#4fd2ff', air = (p?.z_cm || 0) > 1;
  const rot = ((p?.yaw_deg || 0) + (st.cfg.geo.heading_deg || 0)) % 360;
  return L.divIcon({className:'', iconSize:[34, 34], iconAnchor:[17, 17], html:
    `<div class="dmk${sel ? ' sel' : ''}" style="--c:${col};opacity:${air ? 1 : .7}"><svg viewBox="-17 -17 34 34" style="transform:rotate(${rot}deg)"><g stroke="${col}" stroke-width="2" fill="none"><path d="M-9-9L9 9M9-9L-9 9"/><circle cx="-9" cy="-9" r="5"/><circle cx="9" cy="-9" r="5"/><circle cx="-9" cy="9" r="5"/><circle cx="9" cy="9" r="5"/><path d="M0 0V-16" stroke-width="2.6"/></g><circle r="3" fill="${col}"/></svg><b>${esc(sel ? id : id.replace(/^\D+-?/, ''))}</b>${air || sel ? `<small>${air ? Math.round(p.z_cm) + ' cm' : 'on pad'}</small>` : ''}</div>`});
}
function initFleetMap() {
  if (fm.map || !st.cfg) return;
  fm.map = baseMap('fleetMap');
  fm.fence = L.circle(toLL(0, 0), {radius:fenceR() / 100, color:'#ff4d5e', weight:1.3, dashArray:'6 6', fill:true, fillColor:'#4fd2ff', fillOpacity:.04}).addTo(fm.map);
  for (const p of st.cfg.pads) L.marker(toLL(p.x_cm, p.y_cm), {interactive:false, icon:L.divIcon({className:'padmk', html:String(p.pad_id), iconSize:[18, 18]})}).addTo(fm.map);
  fitFleet();
}
function fitFleet() { if (fm.map) fm.map.fitBounds(fenceBounds(1.6), {padding:[18, 18]}); }
function updateFleetMap() {
  if (!fm.map || st.view !== 'fleet') return;
  fm.fence.setRadius(fenceR() / 100);
  for (const id of st.order) {
    const p = st.pos[id];
    if (!p || !online(id)) { if (fm.drones[id]) { fm.drones[id].remove(); delete fm.drones[id]; } continue; }
    const ll = toLL(p.x_cm, p.y_cm);
    if (!fm.drones[id]) { fm.drones[id] = L.marker(ll, {icon:droneIcon(id), keyboard:false}).addTo(fm.map); fm.drones[id].on('click', () => select(id)); }
    else { fm.drones[id].setLatLng(ll); fm.drones[id].setIcon(droneIcon(id)); }
    const tr = (st.trail[id] || []).map(q => toLL(q.x_cm, q.y_cm));
    if (fm.trailsOn && tr.length > 1) { if (!fm.trails[id]) fm.trails[id] = L.polyline(tr, {color:st.sel === id ? '#ff6a1f' : '#4fd2ff', weight:2, opacity:.45, interactive:false}).addTo(fm.map); else fm.trails[id].setLatLngs(tr).setStyle({color:st.sel === id ? '#ff6a1f' : '#4fd2ff'}); }
    else if (fm.trails[id]) { fm.trails[id].remove(); delete fm.trails[id]; }
  }
  fm.plan.forEach(l => l.remove()); fm.plan = [];
  const r = st.run;
  if (r && !TERM.includes(r.state) && st.runPlan) Object.keys(r.slots).forEach((s, i) => {
    const p = st.runPlan[s]; if (!p || p.length < 2) return;
    fm.plan.push(L.polyline(p.map(q => toLL(q.x, q.y)), {color:SLOTC[i % 8], weight:1.6, opacity:.6, dashArray:'4 5', interactive:false}).addTo(fm.map));
  });
}
$('#mapStyle').addEventListener('click', e => { const b = e.target.closest('button'); if (!b) return; $('#fleetMap').classList.toggle('darktiles', b.dataset.v === 'dark'); $('#vMap').classList.toggle('darktiles', b.dataset.v === 'dark'); $('#mapStyle').querySelectorAll('button').forEach(x => x.setAttribute('aria-pressed', x === b)); });
$('#mapTrails').addEventListener('click', e => { fm.trailsOn = !fm.trailsOn; e.currentTarget.setAttribute('aria-pressed', fm.trailsOn); e.currentTarget.textContent = fm.trailsOn ? 'Trails on' : 'Trails off'; updateFleetMap(); });
$('#mapFit').addEventListener('click', fitFleet);

/* ---------- detail + commands ---------- */
function select(id) { st.sel = id; renderDetail(true); updateTiles(); renderScale(); updateFleetMap(); }
function renderDetail(full) {
  const id = st.sel, t = id && st.tel[id], d = id && st.drones[id], box = $('#detail');
  if (!t || !d) { box.innerHTML = '<p class="empty">Select a drone to see full telemetry and send commands.</p>'; return; }
  if (full || !box.querySelector('.tel')) {
    const c = d.config;
    box.innerHTML = `<div class="dhead"><div><h2>${esc(id)}</h2><p>${esc(c.ip)} · cmd ${c.cmd_port} · video ${c.local_video_port} · group ${esc((c.groups || []).join(', ') || '—')}</p></div><span class="badge" id="dLink"></span></div>
      <dl class="tel" id="dTel"></dl><div class="raw" id="dRaw"></div>
      <form class="cmdf" id="cmdf"><input id="cmdIn" autocomplete="off" spellcheck="false" placeholder="Tello SDK command, e.g. up 50" aria-label="Command"><button class="btn pri" type="submit">Send</button></form>
      <div class="quick">${['takeoff','land','up 50','down 50','forward 100','cw 90','flip f','battery?','streamoff','streamon'].map(c => `<button type="button" data-c="${c}">${c}</button>`).join('')}</div>
      <ol class="hist" id="hist"></ol>`;
    $('#cmdf').addEventListener('submit', e => { e.preventDefault(); const v = $('#cmdIn').value.trim(); if (v) { send(id, v); $('#cmdIn').value = ''; } });
    box.querySelectorAll('.quick button').forEach(b => b.addEventListener('click', () => send(id, b.dataset.c)));
    renderHist();
  }
  const Ld = $('#dLink'); Ld.className = 'badge b-' + t.link; Ld.textContent = t.link + (owner(id) ? ' · ' + owner(id).replace('mission:', 'run ') : '');
  const p = st.pos[id];
  const F = [['phase', t.phase], ['battery_pct', t.battery_pct + ' %'], ['height_cm', t.height_cm], ['tof_cm', t.tof_cm], ['baro_m', t.baro_m], ['motor_time_s', t.motor_time_s],
    ['pitch_deg', t.pitch_deg], ['roll_deg', t.roll_deg], ['yaw_deg', t.yaw_deg], ['vgx', t.vgx], ['vgy', t.vgy], ['vgz', t.vgz], ['agx', t.agx], ['agy', t.agy], ['agz', t.agz],
    ['temp_low_c', t.temp_low_c], ['temp_high_c', t.temp_high_c], ['stale', t.stale], ['mission_pad_id', t.mission_pad_id], ['pad_x_cm', t.pad_x_cm], ['pad_y_cm', t.pad_y_cm],
    ['pos x/y cm', p ? `${Math.round(p.x_cm)}, ${Math.round(p.y_cm)}` : '—'], ['pos source', p?.source || '—'], ['safety_flags', flags(id).join(', ') || 'none']];
  $('#dTel').innerHTML = F.map(([k, v]) => `<div><dt>${esc(k)}</dt><dd>${esc(v)}</dd></div>`).join('');
  $('#dRaw').textContent = t.raw || '(no state string yet)';
}
const hist = {};
function renderHist() {
  const el = $('#hist'); if (!el) return;
  el.innerHTML = (hist[st.sel] || []).map(r => `<li><span class="c">› ${esc(r.cmd)}</span><span class="${r.ok ? 'r-ok' : 'r-bad'}">${r.ok ? esc(r.response || 'ok') : esc(r.error)}</span><span>${r.latency_ms < 1000 ? Math.round(r.latency_ms) + ' ms' : (r.latency_ms / 1000).toFixed(1) + ' s'}${r.attempts > 1 ? ' ×' + r.attempts : ''}</span></li>`).join('') || '<li><span class="c" style="color:var(--mute)">No commands sent yet</span></li>';
}
async function send(id, cmd) {
  try {
    const r = await call('POST', `/drones/${encodeURIComponent(id)}/commands`, {cmd});
    (hist[id] ??= []).unshift(r); hist[id].length = Math.min(hist[id].length, 8);
    if (!r.ok) toast({invalid_command:`“${cmd}” is not a valid Tello command or is out of range.`, not_owner:`${id} is leased by a mission. Pause or abort the run to fly it by hand.`, timeout:`${id} did not answer after ${r.attempts} tries.`, not_connected:`${id} is not connected.`, rejected_by_safety:`Rejected by safety: ${r.response}.`, drone_error:`${id} replied “${r.response}”.`}[r.error] || r.error, 'crit');
  } catch {}
  if (st.sel === id) renderHist();
}

/* ---------- events ---------- */
function evRows() {
  const a = st.events.map(e => ({k:'fleet', ts:e.timestamp, sev:e.severity, type:e.type, who:e.drone_id || 'fleet', msg:e.message}));
  const b = st.mevents.map(e => ({k:'mission', ts:e.timestamp, sev:e.type === 'step_failed' || e.type === 'aborted' ? 'warning' : 'info', type:e.type, who:e.slot || e.run_id,
    msg:`run ${e.run_id}${e.step_id ? ' · step ' + e.step_id : ''}${e.slot ? ' · ' + e.slot : ''}${e.data?.barrier_id ? ' · barrier ' + e.data.barrier_id : ''}${e.data?.reason ? ' · ' + e.data.reason : ''}${e.data?.error ? ' · ' + e.data.error : ''}`}));
  return [...a, ...b].sort((x, y) => y.ts - x.ts);
}
let feedT = null;
function renderFeedSoon() { if (!feedT) feedT = setTimeout(() => { feedT = null; renderFeed(); if (st.view === 'events') renderEvents(); }, 150); }
function renderFeed() {
  $('#feed').innerHTML = evRows().slice(0, 30).map(r => `<li class="ev ${r.sev} src-${r.k}"><span class="t">${hms(r.ts)}</span><span class="ty">${esc(r.type)}</span><span class="m">${esc(r.msg)}</span></li>`).join('') || '<li class="empty">No events yet.</li>';
  const crit = st.events.filter(e => e.severity === 'critical' && e.timestamp > st.seenCrit).length, cnt = $('#evCnt');
  cnt.hidden = !crit || st.view === 'events'; cnt.textContent = crit;
}
function renderEvents() {
  const f = st.evf, q = f.q.toLowerCase();
  const rows = evRows().filter(r => f.sev.has(r.sev) && (f.src === 'all' || f.src === r.k) && (!f.drone || r.who === f.drone || r.msg.includes(f.drone)) && (!q || (r.type + ' ' + r.who + ' ' + r.msg).toLowerCase().includes(q))).slice(0, 400);
  $('#evBody').innerHTML = rows.map(r => `<tr class="${r.sev} src-${r.k}"><td class="t">${hms(r.ts)}</td><td class="ty"><span class="sevd ${r.sev}"></span>${esc(r.type)}</td><td class="mono">${esc(r.who)}</td><td class="m">${esc(r.msg)}</td></tr>`).join('') || '<tr><td colspan="4" class="empty">No events match these filters.</td></tr>';
}
$('#sevTog').addEventListener('click', e => { const b = e.target.closest('button'); if (!b) return; const s = st.evf.sev; s.has(b.dataset.s) ? s.delete(b.dataset.s) : s.add(b.dataset.s); b.setAttribute('aria-pressed', s.has(b.dataset.s)); renderEvents(); });
$('#evSrc').addEventListener('change', e => { st.evf.src = e.target.value; renderEvents(); });
$('#evDrone').addEventListener('change', e => { st.evf.drone = e.target.value; renderEvents(); });
$('#evQ').addEventListener('input', e => { st.evf.q = e.target.value; renderEvents(); });

/* ---------- scenarios + emergency ---------- */
function renderScen() {
  if (st.cfg?.mode !== 'mock') return;
  $('#scenCard').hidden = false;
  const s = st.scen, lostId = st.order.includes('TT-06') ? 'TT-06' : st.order[0], critId = st.order.includes('TT-02') ? 'TT-02' : st.order[1] || st.order[0];
  s.lostId = lostId; s.critId = critId;
  const wl = Math.max(0, Math.ceil((s.wsUntil || 0) - now()));
  $('#scen').innerHTML = `<button class="btn" type="button" data-x="lost">${s.lost ? `Restore ${esc(lostId)} link` : `Drop ${esc(lostId)} link`}<span class="on">${s.lost ? 'link cut' : ''}</span></button>
   <button class="btn" type="button" data-x="crit">${s.crit ? `Stop battery drain on ${esc(critId)}` : `Drain ${esc(critId)} to critical`}<span class="on">${s.crit ? 'draining' : ''}</span></button>
   <button class="btn" type="button" data-x="ws" ${wl ? 'disabled' : ''}>Drop WebSocket for 10 s<span class="on">${wl ? wl + ' s left' : ''}</span></button>`;
}
$('#scen').addEventListener('click', async e => {
  const b = e.target.closest('button'); if (!b) return; const s = st.scen;
  try {
    if (b.dataset.x === 'lost') { await call('POST', '/mock/scenarios/drone_lost', {drone_id:s.lostId, on:!s.lost}); s.lost = !s.lost; }
    if (b.dataset.x === 'crit') { await call('POST', '/mock/scenarios/battery_critical', {drone_id:s.critId, on:!s.crit}); s.crit = !s.crit; }
    if (b.dataset.x === 'ws') { await call('POST', '/mock/scenarios/ws_drop', {seconds:10}); s.wsUntil = now() + 10; }
  } catch {}
  renderScen();
});
$('#track').addEventListener('click', e => { const b = e.target.closest('.mk'); if (b) select(b.dataset.id); });
$('#eland').addEventListener('click', async () => {  // always enabled, one click, no confirmation, REST even when the WebSocket is down
  try {
    const r = await api('POST', '/fleet/emergency-land'), v = Object.values(r);
    const ok = v.filter(x => x.ok).length, off = v.filter(x => x.error === 'not_connected').length, bad = v.length - ok - off;
    toast(`Emergency stop sent to ${ok} drone${ok === 1 ? '' : 's'}${bad ? ` · ${bad} did not answer` : ''}${off ? ` · ${off} offline` : ''}.`, 'crit');
  } catch (e) { toast((e.message || 'Emergency land failed.') + ' Use the hand controllers.', 'crit'); }
});

/* ---------- missions: editor ---------- */
const DEF_ACT = {takeoff:{type:'takeoff'}, land:{type:'land'}, move:{type:'move', direction:'forward', distance_cm:100}, go:{type:'go', offset:{x:0, y:100, z:0}, speed_cms:50, pad_id:null},
  rotate:{type:'rotate', direction:'cw', degrees:90}, flip:{type:'flip', direction:'forward'}, hover:{type:'hover', duration_s:3}, set_speed:{type:'set_speed', speed_cms:50},
  barrier:{type:'barrier', barrier_id:'sync', participants:[{kind:'all', value:null}], timeout_s:60},
  formation:{type:'formation', kind:'line', spacing_cm:100, radius_cm:null, center_offset:{x:0, y:150, z:100}, altitude_stagger_cm:0, custom_offsets:{}, speed_cms:40}};
const ICON = {takeoff:'M4 16h12M10 13V4M6.5 7.5L10 4l3.5 3.5', land:'M4 16h12M10 3v9M6.5 8.5L10 12l3.5-3.5', move:'M3 10h13M12 6l4 4-4 4', go:'M4 15l4-5 3 2 5-7M12 5h4v4',
  rotate:'M15.5 7A6 6 0 1 0 16 12M16 3v4h-4', flip:'M4 13a6 6 0 0 1 12 0M16 13l-2.5-2M16 13l2-2.5', hover:'M10 2.5a7.5 7.5 0 1 0 0 15a7.5 7.5 0 0 0 0-15M10 6v4l3 2',
  set_speed:'M3 14a7 7 0 0 1 14 0M10 14l4-5', barrier:'M5 3v14M15 3v14M5 10h10',
  formation:'M8.2 5a1.8 1.8 0 1 0 3.6 0a1.8 1.8 0 1 0-3.6 0M2.7 14a1.8 1.8 0 1 0 3.6 0a1.8 1.8 0 1 0-3.6 0M13.7 14a1.8 1.8 0 1 0 3.6 0a1.8 1.8 0 1 0-3.6 0'};
const ico = t => `<span class="aico" aria-hidden="true"><svg viewBox="0 0 20 20" fill="none" stroke="currentColor" stroke-width="1.6" stroke-linecap="round" stroke-linejoin="round"><path d="${ICON[t] || ICON.move}"/></svg></span>`;
const tLabel = t => !t ? '?' : t.kind === 'all' ? 'all slots' : t.kind === 'group' ? 'group ' + t.value : t.value;
function sumOf(s) {
  const a = s.action || {};
  switch (a.type) {
    case 'takeoff': return 'Take off to 80 cm'; case 'land': return 'Land';
    case 'move': return `Move ${a.direction} ${a.distance_cm} cm`;
    case 'go': return `Go ${a.offset?.x ?? 0}, ${a.offset?.y ?? 0}, ${a.offset?.z ?? 0} cm at ${a.speed_cms} cm/s`;
    case 'rotate': return `Turn ${a.direction === 'cw' ? 'clockwise' : 'counter-clockwise'} ${a.degrees}°`;
    case 'flip': return `Flip ${a.direction}`; case 'hover': return `Hover for ${a.duration_s} s`;
    case 'set_speed': return `Set speed to ${a.speed_cms} cm/s`;
    case 'barrier': return `Wait at “${a.barrier_id}” for ${(a.participants || []).map(tLabel).join(', ') || 'nobody'}`;
    case 'formation': return `${(a.kind || '?')[0].toUpperCase() + (a.kind || '?').slice(1)} formation · ${a.kind === 'circle' ? `radius ${a.radius_cm} cm` : `spacing ${a.spacing_cm} cm`}${a.center_offset?.z ? ` · ${a.center_offset.z} cm high` : ''}`;
  }
  return a.type || 'Unknown action';
}
const subOf = s => `${s.step_id} · ${tLabel(s.target)} · if it fails: ${String(s.on_fail).replace('_', ' ')} · ${s.timeout_s} s`;
function S(id, tg, type, over = {}) { return {step_id:id, target:tg === 'all' ? {kind:'all', value:null} : {kind:'slot', value:tg}, action:{...clone(DEF_ACT[type]), ...over}, timeout_s:30, on_fail:type === 'takeoff' || type === 'land' ? 'land_all' : 'abort'}; }
const TPL = {
  blank:{name:'Blank mission', desc:'One slot that takes off and lands.', make:() => ({slots:['s1'], groups:{}, steps:[S('lift', 'all', 'takeoff'), S('down', 'all', 'land')]})},
  ring:{name:'Ring formation', desc:'Three drones form a circle, sync, turn and land.', make:() => ({slots:['s1','s2','s3'], groups:{}, steps:[S('lift', 'all', 'takeoff'), S('ring', 'all', 'formation', {kind:'circle', radius_cm:120, center_offset:{x:0, y:150, z:110}}), S('sync', 'all', 'barrier', {barrier_id:'ring'}), S('turn', 'all', 'rotate'), S('down', 'all', 'land')]})},
  sweep:{name:'Line sweep', desc:'Two drones line up and fly sideways together.', make:() => ({slots:['s1','s2'], groups:{}, steps:[S('lift', 'all', 'takeoff'), S('line', 'all', 'formation', {kind:'line', spacing_cm:200, center_offset:{x:0, y:200, z:120}}), S('sweep', 'all', 'go', {offset:{x:120, y:0, z:0}, speed_cms:40}), S('down', 'all', 'land')]})},
  grid:{name:'Grid show', desc:'Four drones form a staggered grid and land.', make:() => ({slots:['a','b','c','d'], groups:{}, steps:[S('lift', 'all', 'takeoff'), S('grid', 'all', 'formation', {kind:'grid', spacing_cm:130, center_offset:{x:0, y:120, z:100}, altitude_stagger_cm:20}), S('hold', 'all', 'hover'), S('down', 'all', 'land')]})}};

async function loadMissions() { try { st.missions = await call('GET', '/missions'); } catch { st.missions = []; } renderMList(); }
function renderMList() {
  const list = [...st.missions];
  if (st.spec && !list.some(m => m.mission_id === st.spec.mission_id)) list.push({mission_id:st.spec.mission_id, name:st.spec.name, updated_at:null});
  $('#mlist').innerHTML = list.map(m => `<li><button type="button" data-id="${esc(m.mission_id)}" aria-current="${m.mission_id === st.mid && !st.picking}">${esc(m.name)}<small>${esc(m.mission_id)} · ${m.updated_at ? 'saved ' + new Date(m.updated_at * 1000).toLocaleDateString(undefined, {month:'short', day:'numeric'}) : 'not saved'}</small></button></li>`).join('');
}
$('#mlist').addEventListener('click', e => { const b = e.target.closest('button'); if (b) openMission(b.dataset.id); });
$('#newM').addEventListener('click', () => { st.picking = true; st.draw = false; renderMList(); renderEditor(); renderVal(); });
function fromTemplate(key) {
  const t = TPL[key], id = key + '-' + uid();
  st.spec = {schema_version:'1.0', mission_id:id, name:t.name, description:t.desc, ...t.make()};
  st.mid = id; st.binds[id] = {}; st.dirty = true; st.savedAt = null; st.picking = false; st.jsonErr = null; st.open = new WeakSet();
  renderMList(); renderEditor(); queueVal();
}
async function openMission(id) {
  st.picking = false; st.draw = false;
  if (!st.missions.some(m => m.mission_id === id)) { renderMList(); renderEditor(); queueVal(); return; }
  try { st.spec = await call('GET', '/missions/' + encodeURIComponent(id)); } catch { return; }
  st.mid = id; st.binds[id] ??= defaultBinds(st.spec); st.dirty = false; st.jsonErr = null; st.open = new WeakSet();
  st.savedAt = st.missions.find(m => m.mission_id === id)?.updated_at;
  renderMList(); renderEditor(); queueVal();
}
function defaultBinds(spec) { // pre-fill free, online drones in order but leave the last slot open so the validator has something to say
  const free = st.order.filter(id => online(id) && !owner(id) && st.tel[id].phase === 'grounded' && st.tel[id].battery_pct > 30), b = {};
  spec.slots.slice(0, Math.max(1, spec.slots.length - 1)).forEach((s, i) => { if (free[i]) b[s] = free[i]; });
  return b;
}
const tgtVal = t => t?.kind === 'all' ? 'all' : t?.kind === 'group' ? 'group:' + t.value : 'slot:' + t?.value;
const valTgt = v => v === 'all' ? {kind:'all', value:null} : v.startsWith('group:') ? {kind:'group', value:v.slice(6)} : {kind:'slot', value:v.slice(5)};
function tgtOptions(sel) {
  const sp = st.spec, o = [['all', 'All slots'], ...Object.keys(sp.groups || {}).map(g => ['group:' + g, 'Group ' + g]), ...sp.slots.map(s => ['slot:' + s, 'Slot ' + s])];
  if (!o.some(x => x[0] === sel)) o.push([sel, sel + ' (missing)']);
  return o.map(([v, l]) => `<option value="${esc(v)}"${v === sel ? ' selected' : ''}>${esc(l)}</option>`).join('');
}
const opt = (vals, cur) => vals.map(v => `<option${v === cur ? ' selected' : ''}>${esc(v)}</option>`).join('');
const num = (k, v, l, w = 'w1', step = '1') => `<label class="fld ${w}"><span>${l}</span><input type="number" step="${step}" data-k="${k}" data-n="1" value="${esc(v ?? '')}"></label>`;
function paramFields(a) {
  switch (a.type) {
    case 'move': return `<label class="fld w2"><span>Direction</span><select data-k="action.direction">${opt(DIRS, a.direction)}</select></label>${num('action.distance_cm', a.distance_cm, 'Distance cm')}`;
    case 'go': return `${num('action.offset.x', a.offset?.x, 'Right cm')}${num('action.offset.y', a.offset?.y, 'Forward cm')}${num('action.offset.z', a.offset?.z, 'Up cm')}${num('action.speed_cms', a.speed_cms, 'Speed cm/s')}`;
    case 'rotate': return `<label class="fld w1"><span>Direction</span><select data-k="action.direction">${opt(['cw', 'ccw'], a.direction)}</select></label>${num('action.degrees', a.degrees, 'Degrees')}`;
    case 'flip': return `<label class="fld w2"><span>Direction</span><select data-k="action.direction">${opt(['left', 'right', 'forward', 'back'], a.direction)}</select></label>`;
    case 'hover': return num('action.duration_s', a.duration_s, 'Seconds', 'w1', '0.5');
    case 'set_speed': return num('action.speed_cms', a.speed_cms, 'Speed cm/s');
    case 'barrier': return `<label class="fld w2"><span>Barrier id</span><input data-k="action.barrier_id" value="${esc(a.barrier_id)}"></label><label class="fld w3"><span>Waits for</span><input data-k="action.participants" data-p="1" value="${esc((a.participants || []).map(tgtVal).join(', '))}"></label>${num('action.timeout_s', a.timeout_s, 'Wait s')}`;
    case 'formation': return `<label class="fld w1"><span>Shape</span><select data-k="action.kind">${opt(['line', 'circle', 'grid', 'custom'], a.kind)}</select></label>${num('action.spacing_cm', a.spacing_cm, 'Spacing cm')}${a.kind === 'circle' ? num('action.radius_cm', a.radius_cm, 'Radius cm') : ''}${num('action.center_offset.x', a.center_offset?.x, 'Centre x')}${num('action.center_offset.y', a.center_offset?.y, 'Centre y')}${num('action.center_offset.z', a.center_offset?.z, 'Altitude')}${num('action.altitude_stagger_cm', a.altitude_stagger_cm, 'Stagger cm')}${num('action.speed_cms', a.speed_cms, 'Speed cm/s')}`;
  }
  return '';
}
const issHTML = iss => iss.length ? `<div class="sissue">${iss.map(x => `<span class="${x.severity}">${esc(x.code)}: ${esc(x.message)}</span>`).join('')}</div>` : '';
function ecHTML(iss) { const e = iss.filter(x => x.severity === 'error').length, w = iss.length - e; return (e ? `<span class="ecount error">${e} error${e > 1 ? 's' : ''}</span>` : '') + (w ? `<span class="ecount warning">${w} warning${w > 1 ? 's' : ''}</span>` : ''); }
function stepHTML(s, i) {
  const iss = (st.report?.issues || []).filter(x => x.step_id === s.step_id), cls = iss.some(x => x.severity === 'error') ? 'err' : iss.length ? 'wrn' : '', open = st.open.has(s);
  return `<li class="step ${cls}" data-i="${i}" id="step-${esc(s.step_id)}">
   <div class="shead" data-toggle="1"><button type="button" class="grip" aria-label="Drag to reorder" title="Drag to reorder">⠿</button>${ico(s.action?.type)}
    <span class="ssum"><b>${esc(sumOf(s))}</b><small>${esc(subOf(s))}</small></span><span class="ec">${ecHTML(iss)}</span>
    <button type="button" class="grip" data-toggle="1" aria-expanded="${open}" aria-label="${open ? 'Collapse' : 'Edit'} step">${open ? '▴' : '▾'}</button></div>
   ${open ? `<div class="body"><div class="srow">
    <label class="fld w2"><span>Step id</span><input data-k="step_id" value="${esc(s.step_id)}"></label>
    <label class="fld w3"><span>Target</span><select data-k="target" data-t="1">${tgtOptions(tgtVal(s.target))}</select></label>
    <label class="fld w2"><span>Action</span><select data-k="action.type" data-a="1">${opt(Object.keys(DEF_ACT), s.action.type)}</select></label>
    <label class="fld w2"><span>If it fails</span><select data-k="on_fail">${opt(['abort', 'skip', 'land_all'], s.on_fail)}</select></label>
    ${num('timeout_s', s.timeout_s, 'Timeout s')}</div>
    ${paramFields(s.action) ? `<div class="srow">${paramFields(s.action)}</div>` : ''}
    <div class="srow"><span class="sact" style="margin-left:0"><button type="button" data-m="up" aria-label="Move step up" ${i === 0 ? 'disabled' : ''}>↑</button><button type="button" data-m="down" aria-label="Move step down" ${i === st.spec.steps.length - 1 ? 'disabled' : ''}>↓</button><button type="button" data-m="dup" aria-label="Duplicate step">⧉</button><button type="button" data-m="del" aria-label="Delete step">×</button></span></div></div>` : ''}
   <div class="iss">${issHTML(iss)}</div></li>`;
}
function renderEditor() {
  const sp = st.spec, ed = $('#editor');
  if (st.picking) { ed.innerHTML = `<h2 style="margin-bottom:6px">Start a new mission</h2><p class="sample" style="margin:0 0 14px">Pick a starting point. You can change everything afterwards.</p><div class="tpl">${Object.entries(TPL).map(([k, t]) => `<button type="button" data-tpl="${k}"><b>${esc(t.name)}</b><small>${esc(t.desc)}</small></button>`).join('')}</div>`; return; }
  if (!sp) { ed.innerHTML = '<p class="empty">Pick a mission on the left, or start a new one.</p>'; return; }
  const b = st.binds[st.mid] ||= {};
  ed.innerHTML = `<div class="ehead"><div class="nm"><input class="title" id="mName" value="${esc(sp.name)}" aria-label="Mission name"><input class="desc" id="mDesc" value="${esc(sp.description)}" placeholder="Add a description" aria-label="Description"></div>
    <div style="display:flex;gap:8px;align-items:center;flex-wrap:wrap"><span class="${st.dirty ? 'dirty' : 'sample'}" id="saveSt">${st.dirty ? 'Unsaved changes' : st.savedAt ? 'Saved ' + new Date(st.savedAt * 1000).toLocaleString(undefined, {month:'short', day:'numeric', hour:'2-digit', minute:'2-digit'}) : ''}</span>
    <div class="seg"><button type="button" data-mode="form" aria-pressed="${st.mode === 'form'}">Form</button><button type="button" data-mode="json" aria-pressed="${st.mode === 'json'}">JSON</button></div>
    <button class="btn pri" type="button" id="saveM">Save</button></div></div>
   ${st.mode === 'json' ? `<div class="json"><textarea id="jsonIn" spellcheck="false" aria-label="Mission JSON">${esc(JSON.stringify(sp, null, 2))}</textarea><div class="jerr" id="jerr">${esc(st.jsonErr || '')}</div></div>` : `
   <div class="card" style="margin-bottom:14px"><h3>Slots and drones</h3>
    <div style="display:grid;grid-template-columns:repeat(auto-fit,minmax(200px,1fr));gap:10px;margin-bottom:12px">
     <label class="fld"><span>Slots, comma separated</span><input id="mSlots" value="${esc(sp.slots.join(', '))}"></label>
     <label class="fld"><span>Groups, one per line: name = slot, slot</span><textarea id="mGroups" rows="2">${esc(Object.entries(sp.groups || {}).map(([g, m]) => `${g} = ${m.join(', ')}`).join('\n'))}</textarea></label></div>
    <div class="binds">${sp.slots.map((s, i) => `<label class="fld"><span class="slotk"><i class="sw" style="background:${SLOTC[i % 8]}"></i>${esc(s)}</span><select data-bind="${esc(s)}"><option value="">Choose a drone…</option>${st.order.map(id => { const t = st.tel[id]; return `<option value="${esc(id)}"${b[s] === id ? ' selected' : ''}${online(id) ? '' : ' disabled'}>${esc(id)} · ${!online(id) ? 'offline' : t.battery_pct + '% · ' + t.phase.replace('_', ' ')}${owner(id) ? ' · leased' : ''}</option>`; }).join('')}</select></label>`).join('')}</div></div>
   <div style="display:flex;justify-content:space-between;align-items:center;margin-bottom:8px"><h3>${sp.steps.length} step${sp.steps.length === 1 ? '' : 's'}</h3><button type="button" class="btn sm" id="expAll">${sp.steps.length && sp.steps.every(s => st.open.has(s)) ? 'Collapse all' : 'Expand all'}</button></div>
   <ol class="steps" id="steps">${sp.steps.map(stepHTML).join('')}</ol>
   <div class="addbar"><span>Add step</span>${Object.keys(DEF_ACT).map(t => `<button type="button" data-add="${t}">+ ${t.replace('_', ' ')}</button>`).join('')}</div>`}`;
}
function setPath(o, path, v) { const k = path.split('.'); let x = o; for (let i = 0; i < k.length - 1; i++) { x[k[i]] ??= {}; x = x[k[i]]; } x[k[k.length - 1]] = v; }
function changed() { st.dirty = true; const s = $('#saveSt'); if (s) { s.className = 'dirty'; s.textContent = 'Unsaved changes'; } queueVal(); renderMList(); }
function insertStep(s) { const sp = st.spec; let idx = sp.steps.length; if (s.action.type !== 'land') while (idx > 0 && sp.steps[idx - 1].action?.type === 'land') idx--; sp.steps.splice(idx, 0, s); return idx; }
function uniqId(base) { let n = 1; while (st.spec.steps.some(s => s.step_id === base + '-' + n)) n++; return base + '-' + n; }
$('#editor').addEventListener('input', e => {
  const el = e.target, sp = st.spec; if (!sp) return;
  if (el.id === 'mName') { sp.name = el.value; return changed(); }
  if (el.id === 'mDesc') { sp.description = el.value; return changed(); }
  if (el.id === 'jsonIn') {
    try { const o = JSON.parse(el.value); if (!o || !Array.isArray(o.slots) || !Array.isArray(o.steps)) throw new Error('The mission needs “slots” and “steps” arrays.'); st.spec = o; st.jsonErr = null; $('#jerr').textContent = ''; changed(); }
    catch (err) { const m = /position (\d+)/.exec(err.message); st.jsonErr = (m ? `Line ${el.value.slice(0, +m[1]).split('\n').length}: ` : '') + err.message; $('#jerr').textContent = st.jsonErr; }
    return;
  }
  if (el.id === 'mSlots') { sp.slots = [...new Set(el.value.split(',').map(s => s.trim()).filter(Boolean))]; return changed(); }
  if (el.id === 'mGroups') { const g = {}; el.value.split('\n').forEach(l => { const [n, m] = l.split('='); if (n && n.trim() && m != null) g[n.trim()] = m.split(',').map(s => s.trim()).filter(Boolean); }); sp.groups = g; return changed(); }
  const li = el.closest('.step'); if (!li || !el.dataset.k) return;
  const s = sp.steps[+li.dataset.i];
  let v = el.value;
  if (el.dataset.n) v = v === '' ? null : Number(v);
  if (el.dataset.p) v = v.split(',').map(x => x.trim()).filter(Boolean).map(x => x === 'all' ? {kind:'all', value:null} : x.startsWith('group:') ? {kind:'group', value:x.slice(6)} : {kind:'slot', value:x.replace(/^slot:/, '')});
  if (el.dataset.t) s.target = valTgt(v);
  else if (el.dataset.a) { s.action = clone(DEF_ACT[v]); changed(); renderEditor(); return; }
  else { if (el.dataset.k === 'step_id') li.id = 'step-' + v; setPath(s, el.dataset.k, v); }
  if (el.dataset.k === 'action.kind') { changed(); renderEditor(); return; }
  li.querySelector('.ssum b').textContent = sumOf(s); li.querySelector('.ssum small').textContent = subOf(s);
  changed();
});
$('#editor').addEventListener('change', e => {
  const el = e.target;
  if (el.dataset.bind != null) { st.binds[st.mid][el.dataset.bind] = el.value || undefined; queueVal(); }
  if (el.id === 'mSlots' || el.id === 'mGroups') renderEditor();
});
$('#editor').addEventListener('click', async e => {
  const b = e.target.closest('button,[data-toggle]'); if (!b) return; const sp = st.spec;
  if (b.dataset.tpl) { fromTemplate(b.dataset.tpl); return; }
  if (!sp) return;
  if (b.dataset.mode) { st.mode = b.dataset.mode; st.jsonErr = null; renderEditor(); return; }
  if (b.id === 'expAll') { const all = sp.steps.every(s => st.open.has(s)); sp.steps.forEach(s => all ? st.open.delete(s) : st.open.add(s)); renderEditor(); return; }
  if (b.dataset.add) { const s = S(uniqId(b.dataset.add.replace('_', '-')), 'all', b.dataset.add); insertStep(s); st.open.add(s); changed(); renderEditor(); document.getElementById('step-' + s.step_id)?.scrollIntoView({block:'nearest', behavior:'smooth'}); return; }
  if (b.id === 'saveM') {
    if (st.jsonErr) { toast('Fix the JSON error before saving.', 'crit'); return; }
    try { await call('PUT', '/missions/' + encodeURIComponent(sp.mission_id), sp); st.mid = sp.mission_id; st.binds[st.mid] ??= {}; st.dirty = false; st.savedAt = now(); await loadMissions(); renderEditor(); renderRun(); toast('Saved ' + sp.name); } catch {}
    return;
  }
  const li = b.closest('.step'); if (!li) return; const i = +li.dataset.i, s = sp.steps[i];
  if (b.dataset.toggle) { st.open.has(s) ? st.open.delete(s) : st.open.add(s); renderEditor(); return; }
  if (!b.dataset.m) return;
  if (b.dataset.m === 'del') sp.steps.splice(i, 1);
  if (b.dataset.m === 'dup') { const c = clone(s); c.step_id = uniqId(s.step_id.replace(/-\d+$/, '')); sp.steps.splice(i + 1, 0, c); st.open.add(c); }
  if (b.dataset.m === 'up' && i > 0) [sp.steps[i - 1], sp.steps[i]] = [sp.steps[i], sp.steps[i - 1]];
  if (b.dataset.m === 'down' && i < sp.steps.length - 1) [sp.steps[i + 1], sp.steps[i]] = [sp.steps[i], sp.steps[i + 1]];
  changed(); renderEditor();
});
{ /* drag to reorder */
  const ed = $('#editor'); let from = null;
  const clear = () => ed.querySelectorAll('.dropb,.dropa').forEach(x => x.classList.remove('dropb', 'dropa'));
  ed.addEventListener('pointerdown', e => { const g = e.target.closest('.grip:not([data-toggle])'); if (g) g.closest('.step').draggable = true; });
  ed.addEventListener('dragstart', e => { const li = e.target.closest?.('.step'); if (!li) return; from = +li.dataset.i; li.classList.add('dragging'); e.dataTransfer.effectAllowed = 'move'; e.dataTransfer.setData('text/plain', String(from)); });
  ed.addEventListener('dragover', e => { const li = e.target.closest('.step'); if (from == null || !li) return; e.preventDefault(); clear(); const r = li.getBoundingClientRect(); li.classList.add(e.clientY < r.top + r.height / 2 ? 'dropb' : 'dropa'); });
  ed.addEventListener('drop', e => { const li = e.target.closest('.step'); if (from == null || !li) return; e.preventDefault();
    const r = li.getBoundingClientRect(); let to = +li.dataset.i + (e.clientY < r.top + r.height / 2 ? 0 : 1); if (from < to) to--;
    const sp = st.spec, [m] = sp.steps.splice(from, 1); sp.steps.splice(to, 0, m); from = null; changed(); renderEditor(); });
  ed.addEventListener('dragend', () => { from = null; clear(); ed.querySelectorAll('.step[draggable=true]').forEach(x => { x.draggable = false; x.classList.remove('dragging'); }); });
}

/* ---------- validation panel (debounced POST /missions/validate) ---------- */
let vTimer = null, vSeq = 0;
function queueVal() { clearTimeout(vTimer); vTimer = setTimeout(runVal, 350); }
async function runVal() {
  if (!st.spec || st.picking) { st.report = null; renderVal(); renderRun(); return; }
  const seq = ++vSeq;
  try { const r = await api('POST', '/missions/validate', {mission:st.spec, bindings:st.binds[st.mid] || {}}); if (seq !== vSeq) return; st.report = r; }
  catch (e) { st.report = null; toast(e.message, 'crit'); }
  renderVal();
  if (st.mode === 'form' && st.report) document.querySelectorAll('#steps .step').forEach(li => {
    const s = st.spec.steps[+li.dataset.i]; if (!s) return;
    const iss = st.report.issues.filter(x => x.step_id === s.step_id);
    li.classList.toggle('err', iss.some(x => x.severity === 'error')); li.classList.toggle('wrn', !!iss.length && !iss.some(x => x.severity === 'error'));
    li.querySelector('.ec').innerHTML = ecHTML(iss); li.querySelector('.iss').innerHTML = issHTML(iss);
  });
  renderRun();
}
const vm = {map:null, layers:[], fence:null};
function renderVal() {
  const r = st.report, sp = st.spec;
  const show = !!(r && sp && !st.picking);
  $('#drawbar').hidden = !show; $('#vmapWrap').hidden = !show;
  if (!show) { $('#vtop').innerHTML = '<h3>Validation</h3><p class="empty">Open a mission to check it.</p>'; $('#vbottom').innerHTML = ''; return; }
  const errs = r.issues.filter(i => i.severity === 'error').length, warns = r.issues.length - errs, b = st.binds[st.mid] || {};
  if (!sp.slots.includes(st.drawSlot)) st.drawSlot = sp.slots[0] || null;
  $('#vtop').innerHTML = `<div class="vsum ${errs ? 'bad' : 'okk'}"><span class="big">${errs ? `${errs} error${errs > 1 ? 's' : ''}` : 'Ready to fly'}</span>${warns ? `<span class="chip ph-landing">${warns} warning${warns > 1 ? 's' : ''}</span>` : ''}</div>
   <div class="vstats"><div><b>${Math.floor(r.est_duration_s / 60)}:${String(Math.round(r.est_duration_s % 60)).padStart(2, '0')}</b><span>estimated flight time</span></div><div><b>${sp.steps.length}</b><span>steps across ${sp.slots.length} slot${sp.slots.length === 1 ? '' : 's'}</span></div></div>`;
  $('#drawbar').innerHTML = `<button class="btn sm${st.draw ? ' acc' : ''}" type="button" id="drawBtn" aria-pressed="${st.draw}">${st.draw ? 'Done drawing' : 'Draw waypoints'}</button>
    <label style="display:flex;gap:6px;align-items:center"><span class="sample">for</span><select id="drawSlot" aria-label="Slot to draw for">${sp.slots.map(s => `<option${s === st.drawSlot ? ' selected' : ''}>${esc(s)}</option>`).join('')}</select></label>
    <span class="sample">${st.draw ? 'Click the map to add a go step.' : 'Each click adds a go step.'}</span>`;
  $('#vmapWrap').classList.toggle('drawing', st.draw);
  $('#vbottom').innerHTML = `<div class="bused">${sp.slots.map((s, i) => { const id = b[s], have = id && online(id) ? st.tel[id].battery_pct : 0, use = r.est_battery_use_pct[s] || 0; return `<div><span class="slotk"><i class="sw" style="background:${SLOTC[i % 8]}"></i>${esc(s)}</span><div class="batbar ${use * 1.2 > have ? 'c' : ''}"><i style="width:${Math.min(100, have ? use / have * 100 : 100)}%"></i></div><span class="num">${use}% of ${id ? have + '%' : '—'}</span></div>`; }).join('')}</div>
   ${r.issues.length ? `<ul class="issues">${r.issues.map(x => `<li class="${x.severity}"><button type="button" data-step="${esc(x.step_id || '')}"><code>${esc(x.code)}${x.step_id ? ' · ' + esc(x.step_id) : ''}${x.slot ? ' · ' + esc(x.slot) : ''}</code>${esc(x.message)}</button></li>`).join('')}</ul>` : ''}`;
  drawPaths();
}
function drawPaths() {
  if (!st.report || !st.spec || $('#vmapWrap').hidden || st.view !== 'missions') return;
  if (!vm.map) {
    vm.map = baseMap('vMap');
    vm.fence = L.circle(toLL(0, 0), {radius:fenceR() / 100, color:'#ff4d5e', weight:1.2, dashArray:'5 5', fillColor:'#4fd2ff', fillOpacity:.03}).addTo(vm.map);
    for (const p of st.cfg.pads) L.marker(toLL(p.x_cm, p.y_cm), {interactive:false, icon:L.divIcon({className:'padmk', html:String(p.pad_id), iconSize:[18, 18]})}).addTo(vm.map);
    vm.map.fitBounds(fenceBounds(), {padding:[10, 10]});
    vm.map.on('click', e => { if (st.draw) { const [x, y] = fromLL(e.latlng.lat, e.latlng.lng); addWaypoint(x, y); } });
  }
  vm.map.invalidateSize(); vm.fence.setRadius(fenceR() / 100);
  vm.layers.forEach(l => l.remove()); vm.layers = [];
  st.spec.slots.forEach((sl, i) => {
    const p = st.report.est_paths[sl] || []; if (!p.length) return;
    const c = SLOTC[i % 8], hl = st.draw && sl === st.drawSlot, ll = p.map(q => toLL(q.x, q.y));
    vm.layers.push(L.polyline(ll, {color:c, weight:hl ? 4 : 2.6, opacity:st.draw && !hl ? .35 : 1, interactive:false}).addTo(vm.map));
    ll.slice(1, -1).forEach(q => vm.layers.push(L.circleMarker(q, {radius:2.5, color:c, fillColor:c, fillOpacity:1, weight:0, interactive:false}).addTo(vm.map)));
    vm.layers.push(L.circleMarker(ll[0], {radius:5, color:c, fillColor:'#0c1118', fillOpacity:1, weight:2, interactive:false}).addTo(vm.map));
    vm.layers.push(L.circleMarker(ll[ll.length - 1], {radius:5.5, color:c, fillColor:c, fillOpacity:1, weight:0, interactive:false}).bindTooltip(sl, {permanent:true, direction:'right', className:'', offset:[6, 0]}).addTo(vm.map));
  });
}
$('#vpanel').addEventListener('change', e => { if (e.target.id === 'drawSlot') { st.drawSlot = e.target.value; drawPaths(); } });
$('#vpanel').addEventListener('click', e => {
  if (e.target.closest('#drawBtn')) { st.draw = !st.draw; renderVal(); return; }
  const b = e.target.closest('button[data-step]'); if (!b || !b.dataset.step) return;
  st.mode = 'form';
  const s = st.spec.steps.find(x => x.step_id === b.dataset.step); if (s) st.open.add(s);
  renderEditor(); runVal();
  const li = document.getElementById('step-' + b.dataset.step);
  if (li) { li.scrollIntoView({behavior:'smooth', block:'center'}); li.classList.add('flash'); setTimeout(() => li.classList.remove('flash'), 1200); li.querySelector('.body input,.body select')?.focus({preventScroll:true}); }
});
async function addWaypoint(wx, wy) {
  const sp = st.spec, slot = st.drawSlot; if (!slot) return;
  let idx = sp.steps.length; while (idx > 0 && sp.steps[idx - 1].action?.type === 'land') idx--;
  let pre; try { pre = await api('POST', '/missions/validate', {mission:{...sp, steps:sp.steps.slice(0, idx)}, bindings:st.binds[st.mid] || {}}); } catch (e) { toast(e.message, 'crit'); return; }
  const path = pre.est_paths[slot] || [], last = path[path.length - 1] || {x:0, y:0, z:0};
  if (last.z <= 1) { toast(`“${slot}” is still on the ground at that point. Add a takeoff first.`, 'crit'); return; }
  const ox = Math.round((wx - last.x) / 10) * 10, oy = Math.round((wy - last.y) / 10) * 10;
  if (Math.abs(ox) <= 20 && Math.abs(oy) <= 20) { toast('That point is within 20 cm of the previous one.'); return; }
  if (Math.abs(ox) > 500 || Math.abs(oy) > 500) { toast('One go step can travel at most 500 cm per axis. Click closer to the last point.', 'crit'); return; }
  sp.steps.splice(idx, 0, {step_id:uniqId('wp'), target:{kind:'slot', value:slot}, action:{type:'go', offset:{x:ox, y:oy, z:0}, speed_cms:50, pad_id:null}, timeout_s:20, on_fail:'abort'});
  changed(); if (st.mode === 'form') renderEditor(); clearTimeout(vTimer); runVal();
}

/* ---------- run control ---------- */
function renderRun() {
  const box = $('#rpanel'), r = st.run, active = r && !TERM.includes(r.state);
  const saved = st.missions.some(m => m.mission_id === st.mid);
  const canStart = !active && st.report?.ok && !st.dirty && saved && !st.picking;
  const why = active ? '' : !st.spec || st.picking ? 'Open a mission to start it.' : !st.report?.ok ? 'Fix the errors above to start.' : st.dirty || !saved ? 'Save the mission to start it.' : '';
  const spec = r && r.mission_id === st.spec?.mission_id ? st.spec : null;
  const head = r ? `<div style="display:flex;gap:8px;align-items:center;flex-wrap:wrap"><span class="mono">run ${esc(r.run_id)}</span><span class="rstate rs-${esc(r.state)}">${esc(r.state)}</span><span class="sample">${esc(r.mission_id)} · ${Math.round((TERM.includes(r.state) ? r.updated_at : now()) - r.started_at)} s</span></div>` : '<p class="empty" style="padding:0">No run yet.</p>';
  box.innerHTML = `<h3>Run control</h3>${head}
   <div class="runc"><button class="btn acc" type="button" id="rStart" ${canStart ? '' : 'disabled'}>Start</button>
    <button class="btn" type="button" id="rPause" ${r?.state === 'running' ? '' : 'disabled'}>Pause</button>
    <button class="btn" type="button" id="rResume" ${r?.state === 'paused' ? '' : 'disabled'}>Resume</button>
    <button class="btn dng" type="button" id="rAbort" ${['running', 'paused'].includes(r?.state) ? '' : 'disabled'}>Abort</button>
    <label class="chk"><input type="checkbox" id="rLand" ${st.landChk ? 'checked' : ''}>Land on abort</label></div>
   ${why ? `<p class="sample" style="margin:0">${esc(why)}</p>` : ''}
   ${r ? `<div class="slots">${Object.values(r.slots).map((s, i) => { const cur = spec?.steps.find(x => x.step_id === s.current_step_id);
     const lbl = s.state === 'waiting_barrier' ? `waiting at ${cur?.action?.barrier_id || 'barrier'}` : s.state === 'executing' ? `${s.current_step_id}${cur ? ' · ' + cur.action.type : ''}` : s.state;
     return `<div class="sl ${esc(s.state)}"><span class="slotk"><i class="sw" style="background:${SLOTC[i % 8]}"></i>${esc(s.slot)} <span class="sample">→ ${esc(s.drone_id)}</span></span><span class="num">${s.steps_done}/${s.steps_total}</span><span class="ss">${esc(lbl)}</span><span></span><div class="pb"><i style="width:${s.steps_total ? s.steps_done / s.steps_total * 100 : 0}%"></i></div></div>`; }).join('')}</div>` : ''}
   ${r?.error ? `<p class="rerr">${esc(r.error)}</p>` : ''}`;
  document.querySelectorAll('#steps .step').forEach(li => { const s = st.spec?.steps[+li.dataset.i]; li.classList.toggle('live', !!(s && active && r.mission_id === st.mid && Object.values(r.slots).some(x => x.current_step_id === s.step_id))); });
}
$('#rpanel').addEventListener('change', e => { if (e.target.id === 'rLand') st.landChk = e.target.checked; });
$('#rpanel').addEventListener('click', async e => {
  const b = e.target.closest('button'); if (!b || b.disabled) return;
  try {
    if (b.id === 'rStart') { const plan = st.report ? clone(st.report.est_paths) : null; st.run = await call('POST', '/runs', {mission_id:st.mid, bindings:st.binds[st.mid]}); st.runPlan = plan; toast('Mission started'); }
    if (b.id === 'rPause') st.run = await call('POST', `/runs/${st.run.run_id}/pause`, {});
    if (b.id === 'rResume') st.run = await call('POST', `/runs/${st.run.run_id}/resume`, {});
    if (b.id === 'rAbort') st.run = await call('POST', `/runs/${st.run.run_id}/abort`, {land:st.landChk});
  } catch {}
  renderRun(); renderRunPill();
});
function renderRunPill() {
  const r = st.run, p = $('#runPill');
  if (!r) { p.hidden = true; return; }
  const sl = Object.values(r.slots), done = sl.reduce((a, s) => a + s.steps_done, 0), tot = sl.reduce((a, s) => a + s.steps_total, 0);
  p.hidden = false; p.innerHTML = `<span class="rstate rs-${esc(r.state)}">${esc(r.state)}</span><span>${esc(r.mission_id)} · ${done}/${tot}</span>`;
}

/* ---------- safety ---------- */
const SF = [['Battery', [['battery_warn_pct', 'Warn at', '%'], ['battery_critical_pct', 'Land at (critical)', '%']]], ['Temperature', [['temp_max_c', 'Land at', '°C']]],
  ['Link', [['link_stale_s', 'Stale after', 's'], ['link_lost_s', 'Lost after', 's'], ['link_lost_action', 'When lost', '']]],
  ['Geofence', [['max_height_cm', 'Ceiling', 'cm'], ['max_pad_radius_cm', 'Radius from pad centre', 'cm']]], ['Commands', [['command_rate_limit_hz', 'Rate limit per drone', 'Hz']]]];
function renderSafety() {
  if (!st.safety) return;
  const c = st.sdraft ||= {...st.safety}, dirty = JSON.stringify(c) !== JSON.stringify(st.safety);
  $('#sform').innerHTML = SF.map(([g, fs]) => `<fieldset><legend>${g}</legend><div class="sgroup">${fs.map(([k, l, u]) => k === 'link_lost_action' ?
    `<label class="fld"><span>${l}</span><select id="sf-${k}" data-k="${k}">${['land', 'hover', 'none'].map(v => `<option${c[k] === v ? ' selected' : ''}>${v}</option>`).join('')}</select></label>` :
    k === 'max_pad_radius_cm' ? `<label class="fld"><span>${l} (${u})</span><input id="sf-${k}" data-k="${k}" type="number" value="${c[k] ?? ''}" placeholder="off" ${c[k] == null ? 'disabled' : ''}><span class="chk" style="min-height:0"><input type="checkbox" id="sf-radon" ${c[k] != null ? 'checked' : ''}> enforce radius</span></label>` :
    `<label class="fld"><span>${l} (${u})</span><input id="sf-${k}" data-k="${k}" type="number" step="${/_s$|_hz$/.test(k) ? '0.1' : '1'}" value="${c[k]}"></label>`).join('')}</div></fieldset>`).join('') +
   `<div style="display:flex;gap:10px;align-items:center;flex-wrap:wrap"><button class="btn pri" type="submit" ${dirty ? '' : 'disabled'}>Apply to fleet</button><button class="btn" type="button" id="sfRevert" ${dirty ? '' : 'disabled'}>Discard changes</button><span class="${dirty ? 'dirty' : 'sample'}" id="sfState">${dirty ? 'Not applied yet' : 'Matches the server'}</span></div>`;
  renderRules();
}
function renderRules() {
  const c = st.safety; if (!c) return;
  const who = k => st.order.filter(id => flags(id).includes(k)).join(', ') || '—';
  $('#rules').innerHTML = [['Battery warning', `≤ ${c.battery_warn_pct}% · event only`, 'battery_low'], ['Battery critical', `≤ ${c.battery_critical_pct}% · land`, 'battery_critical'],
   ['Temperature', `≥ ${c.temp_max_c} °C · land`, 'temp_high'], ['Link lost', `> ${c.link_lost_s} s · ${c.link_lost_action}`, 'link_lost'],
   ['Geofence', `> ${c.max_height_cm} cm${c.max_pad_radius_cm != null ? ` or > ${c.max_pad_radius_cm} cm out` : ''} · land`, 'geofence']]
   .map(([n, d, k]) => `<tr><td><b style="font-weight:500">${n}</b><br><span class="sample">${esc(d)}</span></td><td>${esc(who(k))}</td></tr>`).join('');
}
$('#sform').addEventListener('input', e => {
  const el = e.target, c = st.sdraft;
  if (el.id === 'sf-radon') { c.max_pad_radius_cm = el.checked ? (st.safety.max_pad_radius_cm ?? 400) : null; renderSafety(); return; }
  if (el.dataset.k) c[el.dataset.k] = el.tagName === 'SELECT' ? el.value : el.value === '' ? null : Number(el.value);
  const dirty = JSON.stringify(c) !== JSON.stringify(st.safety);
  $('#sform [type=submit]').disabled = !dirty; $('#sfRevert').disabled = !dirty; const s = $('#sfState'); s.className = dirty ? 'dirty' : 'sample'; s.textContent = dirty ? 'Not applied yet' : 'Matches the server';
});
$('#sform').addEventListener('submit', async e => { e.preventDefault(); try { st.safety = await call('PUT', '/safety', st.sdraft); st.sdraft = {...st.safety}; renderSafety(); toast('Safety settings applied to the fleet'); queueVal(); } catch {} });
$('#sform').addEventListener('click', e => { if (e.target.id === 'sfRevert') { st.sdraft = {...st.safety}; renderSafety(); } });

/* ---------- routing + render loop ---------- */
const VIEWS = ['fleet', 'missions', 'events', 'safety'];
function route() {
  const v = VIEWS.includes(location.hash.slice(1)) ? location.hash.slice(1) : 'fleet'; st.view = v;
  VIEWS.forEach(x => { $('#v-' + x).hidden = x !== v; });
  document.querySelectorAll('.tabs a').forEach(a => a.setAttribute('aria-current', a.getAttribute('href') === '#' + v ? 'page' : 'false'));
  if (v === 'events') { st.seenCrit = now(); renderEvents(); }
  if (v === 'safety') renderSafety();
  if (v === 'missions') { renderVal(); renderRun(); requestAnimationFrame(drawPaths); }
  if (v === 'fleet') { renderScale(); updateTiles(); renderDetail(true); requestAnimationFrame(() => { fm.map?.invalidateSize(); updateFleetMap(); }); }
  renderFeed();
}
window.addEventListener('hashchange', route);
let tickN = 0;
setInterval(() => {
  tickN++;
  renderWs(); renderRunPill();
  $('#clock').textContent = new Date().toISOString().slice(11, 19) + ' UTC';
  if (!st.cfg) return;
  if (st.view === 'fleet') { updateTiles(); renderScale(); renderDetail(false); updateFleetMap(); if (tickN % 5 === 0) renderScen(); }
  if (st.view === 'missions' && tickN % 5 === 0) renderRun();
  if (st.view === 'safety' && tickN % 5 === 0) renderRules();
}, 200);

/* ---------- boot ---------- */
(async function boot() {
  try {
    const [cfg, ds, sf, ev, run] = await Promise.all([api('GET', '/config'), api('GET', '/drones'), api('GET', '/safety'), api('GET', '/events?limit=200'), api('GET', '/runs/latest')]);
    st.cfg = cfg; st.safety = sf; st.events = ev; st.run = run;
    ds.forEach(s => { const id = s.config.drone_id; st.order.push(id); st.drones[id] = s; st.tel[id] = s.telemetry; st.snap[id] = {controlled_by:s.controlled_by, safety_flags:s.safety_flags}; });
    try { Object.assign(st.pos, await api('GET', '/positions')); } catch {}
    st.sel = st.order.find(id => st.tel[id].height_cm > 1) || st.order[0] || null;
    $('#modePill').textContent = cfg.mode === 'mock' ? 'mock server' : 'live Tellos';
    $('#evDrone').innerHTML += st.order.map(id => `<option>${esc(id)}</option>`).join('');
    buildTiles(); initFleetMap(); renderScen();
    wsConnect();
    await loadMissions();
    if (st.missions.length) await openMission(st.missions.some(m => m.mission_id === 'courtyard-triangle') ? 'courtyard-triangle' : st.missions[0].mission_id);
    route();
  } catch (e) {
    $('#v-fleet').innerHTML = `<div class="wrap offline"><h2>Cannot reach the control server</h2><p>${esc(e.message || e)}</p><p>Start it with <code>python -m aerofleet.server</code>, then reload this page.</p></div>`;
    wsConnect();
  }
})();
}
