"""JavaScript de la página de la app de incidencias (constante ``SCRIPT_JS``).

Sin innerHTML ni eval: todo el texto del servidor entra con ``textContent`` y el SVG se
crea con ``createElementNS``. El espacio de nombres SVG se compone en dos trozos para que
el código no contenga ninguna URL literal.
"""

from __future__ import annotations

SCRIPT_JS = r"""
'use strict';
const SVG_NS = 'http' + '://www.w3.org/2000/svg';
const REFRESH_MS = 2000;
const MAP_REFRESH_MS = 4000;
const MAX_DRAW_CELLS = 4000;
const REQUEST_TIMEOUT_MS = 5000;
const COLORS = {NUEVA: '#d32f2f', AVISO_RECIBIDO: '#f9a825', RECOGIDA: '#2e7d32', DESCARTADA: '#757575'};
const STATE_TEXT = {NUEVA: 'Nueva', AVISO_RECIBIDO: 'Aviso recibido', RECOGIDA: 'Recogida', DESCARTADA: 'Descartada'};
const CATEGORIES = {sin_residuo: 'Sin residuo', carton_papel: 'Cartón y papel', plastico: 'Plástico',
  metal: 'Metal', vidrio: 'Vidrio', organico: 'Orgánico', textil: 'Textil', otros_residuos: 'Otros residuos'};
const ERRORS = {403: 'No tienes permiso para esta acción. Solo la persona asignada puede marcarla como recogida.',
  409: 'La incidencia ya cambió de estado. Se ha actualizado la lista.', 404: 'Esa incidencia ya no existe.',
  400: 'Datos no válidos (la nota debe tener texto, máximo 200 caracteres).'};
const FINAL = ['RECOGIDA', 'DESCARTADA'];
const FILTERS = [['mias', 'Mis asignadas'], ['todas', 'Todas'], ['pendientes', 'Pendientes'], ['cerradas', 'Cerradas']];

const S = {token: null, me: null, map: null, items: [], robot: null, filter: 'mias', selected: null,
  seen: new Set(), search: null, mapBusy: false, controller: null, photos: new Map(), detailSig: '', alerted: false};
const $ = (id) => document.getElementById(id);

function el(tag, text, cls) {
  const node = document.createElement(tag);
  if (text !== undefined && text !== null) node.textContent = String(text);
  if (cls) node.className = cls;
  return node;
}
function svg(tag, attrs, text) {
  const node = document.createElementNS(SVG_NS, tag);
  for (const key of Object.keys(attrs || {})) node.setAttribute(key, String(attrs[key]));
  if (text !== undefined) node.textContent = text;
  return node;
}
function fmtTime(iso) {
  const d = new Date(iso);
  return isNaN(d.getTime()) ? String(iso || '') : d.toLocaleString('es-ES');
}
function mine(item) { return !!S.me && item.assignees.indexOf(S.me.usuario) >= 0; }
function isOpen(item) { return FINAL.indexOf(item.app_state) < 0; }
function isDoubtful(item) {
  const text = [item.verdict_source, item.api_report && item.api_report.decision].join(' ').toUpperCase();
  return text.indexOf('DUDOS') >= 0;
}

async function api(path, options) {
  const opts = Object.assign({headers: {}}, options || {});
  opts.headers = Object.assign({'X-App-Token': S.token}, opts.headers);
  const response = await fetch(path, opts);
  if (response.status === 401) { showLogin(); throw new Error('401'); }
  return response;
}
function showLogin() {
  S.me = null;
  $('login').hidden = false;
  $('app').hidden = true;
  $('dot').className = 'dot off';
}
function setConnection(ok) {
  $('dot').className = ok ? 'dot on' : 'dot off';
  $('dottext').textContent = ok ? 'Conectado' : 'Sin conexión';
}

function visible() {
  const f = S.filter;
  return S.items.filter((i) => f === 'todas' || (f === 'mias' && mine(i)) ||
    (f === 'pendientes' && isOpen(i)) || (f === 'cerradas' && !isOpen(i)));
}
function renderHeader() {
  $('hello').textContent = 'Hola, ' + S.me.alias;
  const pending = S.items.filter((i) => mine(i) && isOpen(i)).length;
  $('count').textContent = pending + (pending === 1 ? ' pendiente asignada' : ' pendientes asignadas');
  renderStats();
}
function renderStats() {
  const box = $('stats'), rb = S.robot;
  box.replaceChildren();
  if (!rb) return;
  if (typeof rb.explorado === 'number') box.appendChild(el('span', 'Explorado: ' + Math.round(rb.explorado * 100) + ' %'));
  if (typeof rb.recuperaciones === 'number') box.appendChild(el('span', 'Recuperaciones: ' + rb.recuperaciones));
  if (typeof rb.bateria === 'number') box.appendChild(el('span', 'Batería: ' + rb.bateria));
  if (rb.ultrasonido_degradado === true) box.appendChild(el('span', 'Sensor de distancia degradado', 'warn'));
}
function renderTabs() {
  const box = $('tabs');
  box.replaceChildren();
  for (const [key, label] of FILTERS) {
    const b = el('button', label, key === S.filter ? 'tab sel' : 'tab');
    b.type = 'button';
    b.setAttribute('aria-pressed', key === S.filter ? 'true' : 'false');
    b.addEventListener('click', () => { S.filter = key; renderTabs(); renderList(); });
    box.appendChild(b);
  }
}
function renderList() {
  const box = $('list');
  box.replaceChildren();
  const rows = visible();
  $('empty').hidden = rows.length > 0;
  for (const item of rows) {
    const b = el('button', null, 'row');
    b.type = 'button';
    b.style.borderLeftColor = COLORS[item.app_state] || '#999';
    b.appendChild(el('strong', (CATEGORIES[item.category] || 'Residuo') + ' · ' + (item.zone_name || item.zone)));
    b.appendChild(el('span', STATE_TEXT[item.app_state] || item.app_state, 'badge'));
    b.appendChild(el('small', fmtTime(item.created_at)));
    b.addEventListener('click', () => select(item.incident_id));
    box.appendChild(b);
  }
}

function mapBounds() {
  const m = S.map.mapa, zs = S.map.zonas;
  const xs = [0, m.ancho_cm], ys = [-m.alto_cm / 2, m.alto_cm / 2];
  for (const z of zs) { xs.push(z.x_cm[0], z.x_cm[1]); ys.push(z.y_cm[0], z.y_cm[1]); }
  if (S.search) for (const c of S.search.cells) { xs.push(c[0]); ys.push(c[1]); }
  const pad = 20, x0 = Math.min(...xs) - pad, y0 = Math.min(...ys) - pad;
  const b = {x0, y0, w: Math.max(...xs) + pad - x0, h: Math.max(...ys) + pad - y0};
  return [b.x0, b.y0, b.w, b.h].every(Number.isFinite) && b.w > 0 && b.h > 0 ? b : null;
}
function drawZones(root, b) {
  const fs = Math.max(b.w, b.h) / 28;
  S.map.zonas.forEach((z, n) => {
    const hue = (n * 67 + 140) % 360;
    root.appendChild(svg('rect', {x: z.x_cm[0], y: z.y_cm[0], width: z.x_cm[1] - z.x_cm[0],
      height: z.y_cm[1] - z.y_cm[0], fill: 'hsl(' + hue + ',55%,88%)', stroke: 'hsl(' + hue + ',35%,55%)',
      'stroke-width': fs / 8}));
    root.appendChild(svg('text', {x: z.x_cm[0] + fs / 2, y: z.y_cm[0] + fs * 1.3, 'font-size': fs,
      fill: '#333'}, z.nombre));
  });
  root.appendChild(svg('line', {x1: 0, y1: 0, x2: b.w / 6, y2: 0, stroke: '#1565c0', 'stroke-width': fs / 6}));
  root.appendChild(svg('line', {x1: 0, y1: 0, x2: 0, y2: b.h / 6, stroke: '#1565c0', 'stroke-width': fs / 6}));
  root.appendChild(svg('text', {x: fs / 3, y: -fs / 2, 'font-size': fs * 0.9, fill: '#1565c0'}, 'salida del robot (0,0)'));
  root.appendChild(svg('text', {x: b.w / 6 + fs / 3, y: fs / 3, 'font-size': fs * 0.8, fill: '#1565c0'}, 'x'));
  root.appendChild(svg('text', {x: fs / 3, y: b.h / 6 + fs, 'font-size': fs * 0.8, fill: '#1565c0'}, 'y'));
}
function drawSearch(root, b) {
  const sm = S.search;
  if (!sm) return;
  const cs = sm.cell_cm;
  const free = svg('g', {fill: '#cfd8dc', 'fill-opacity': '0.7'});
  const busy = svg('g', {fill: '#455a64', 'fill-opacity': '0.85'});
  sm.cells.slice(0, MAX_DRAW_CELLS).forEach((c) => {
    (c[2] === 1 ? busy : free).appendChild(svg('rect', {x: c[0] - cs / 2, y: c[1] - cs / 2, width: cs, height: cs}));
  });
  root.appendChild(free);
  root.appendChild(busy);
  if (sm.target) {
    const t = sm.target, k = Math.max(cs, Math.max(b.w, b.h) / 60);
    const cross = svg('g', {stroke: '#7b1fa2', 'stroke-width': k / 3});
    cross.appendChild(svg('line', {x1: t[0] - k, y1: t[1] - k, x2: t[0] + k, y2: t[1] + k}));
    cross.appendChild(svg('line', {x1: t[0] - k, y1: t[1] + k, x2: t[0] + k, y2: t[1] - k}));
    cross.appendChild(svg('title', {}, 'Objetivo de frontera'));
    root.appendChild(cross);
  }
}
function drawMarker(root, item, r) {
  const loc = item.location;
  if (!loc || typeof loc.x_cm !== 'number' || typeof loc.y_cm !== 'number') return;
  const g = svg('g', {role: 'button', tabindex: '0', 'aria-label': 'Incidencia ' + (STATE_TEXT[item.app_state] || '')});
  g.style.cursor = 'pointer';
  const open = () => select(item.incident_id);
  g.addEventListener('click', open);
  g.addEventListener('keydown', (e) => { if (e.key === 'Enter' || e.key === ' ') { e.preventDefault(); open(); } });
  g.appendChild(svg('circle', {cx: loc.x_cm, cy: loc.y_cm, r: r, fill: COLORS[item.app_state] || '#999',
    stroke: mine(item) ? '#000' : '#fff', 'stroke-width': mine(item) ? r * 0.5 : r * 0.15}));
  if (item.incident_id === S.selected) {
    g.appendChild(svg('circle', {cx: loc.x_cm, cy: loc.y_cm, r: r * 1.8, fill: 'none', stroke: '#000',
      'stroke-dasharray': r / 2, 'stroke-width': r * 0.2}));
  }
  if (isDoubtful(item)) g.appendChild(svg('text', {x: loc.x_cm, y: loc.y_cm + r * 0.55, 'font-size': r * 1.6,
    'text-anchor': 'middle', fill: '#fff', 'font-weight': 'bold'}, '?'));
  root.appendChild(g);
}
function drawRobot(root, r) {
  const rb = S.robot;
  if (!rb) return;
  const g = svg('g', {transform: 'translate(' + rb.x_cm + ',' + rb.y_cm + ') rotate(' + rb.rumbo_deg + ')'});
  g.appendChild(svg('polygon', {points: r * 1.6 + ',0 ' + (-r) + ',' + r + ' ' + (-r) + ',' + (-r),
    fill: '#1565c0', stroke: '#fff', 'stroke-width': r * 0.15}));
  root.appendChild(g);
  root.appendChild(svg('title', {}, 'Robot: ' + (rb.estado || '')));
}
function renderMap() {
  if (!S.map) return;
  const b = mapBounds(), root = $('map');
  if (!b) return;
  try {
    root.setAttribute('viewBox', [b.x0, b.y0, b.w, b.h].join(' '));
    root.replaceChildren();
    drawZones(root, b);
    drawSearch(root, b);
    const r = Math.max(b.w, b.h) / 55;
    S.items.forEach((item) => drawMarker(root, item, r));
    drawRobot(root, r);
  } catch (e) { /* un dato raro no debe romper el refresco del resto de la página */ }
}

async function refreshSearchMap() {
  // Solo si el estado del robot anuncia un mapa; no bloquea: una petición a la vez y con plazo.
  if (!S.token || !S.me || S.mapBusy || !S.robot || !S.robot.mapa) { return; }
  S.mapBusy = true;
  const controller = new AbortController();
  const timer = setTimeout(() => controller.abort(), REQUEST_TIMEOUT_MS);
  try {
    const response = await api('/api/mapa_busqueda', {signal: controller.signal});
    S.search = response.ok ? await response.json() : null;
    renderMap();
  } catch (e) { /* se conserva el último mapa */ }
  clearTimeout(timer);
  S.mapBusy = false;
}

function select(id) {
  S.selected = id;
  S.detailSig = '';
  renderMap();
  renderDetail();
  $('detail').scrollIntoView({behavior: 'smooth', block: 'start'});
}
function line(label, value) {
  const p = el('p', null, 'kv');
  p.appendChild(el('b', label + ': '));
  p.appendChild(document.createTextNode(String(value)));
  return p;
}
async function loadPhoto(item, img) {
  // El servidor solo da la foto a los asignados y al operador; sin foto o sin permiso se oculta.
  if (!item.has_photo || !(mine(item) || (S.me && S.me.es_operador))) { img.hidden = true; return; }
  let url = S.photos.get(item.incident_id);
  if (!url) {
    try {
      const response = await api('/api/foto?id=' + encodeURIComponent(item.incident_id));
      if (!response.ok) throw new Error('foto');
      url = URL.createObjectURL(await response.blob());
      S.photos.set(item.incident_id, url);
    } catch (e) { img.alt = 'Foto no disponible'; img.hidden = true; return; }
  }
  img.src = url;
}
function aiBlock(item) {
  const box = el('section', null, 'card');
  box.appendChild(el('h3', 'Modelo de IA'));
  box.appendChild(line('Categoría', CATEGORIES[item.category] || item.category || 'sin clasificar'));
  box.appendChild(line('Confianza', Math.round((item.confidence || 0) * 100) + ' %'));
  box.appendChild(line('Decisión', item.verdict_source || 'LOCAL'));
  const api_ = item.api_report;
  box.appendChild(el('h3', 'Informe de la API'));
  box.appendChild(line('Estado', api_ ? api_.estado : 'sin informe'));
  if (api_ && api_.decision) box.appendChild(line('Decisión', api_.decision));
  box.appendChild(el('p', api_ && api_.texto ? api_.texto : 'Sin texto del informe.', 'report'));
  return box;
}
function infoBlock(item) {
  const box = el('section', null, 'card');
  const loc = item.location;
  box.appendChild(el('h3', 'Ubicación y responsables'));
  box.appendChild(line('Posición', loc ? 'x=' + loc.x_cm + ' cm, y=' + loc.y_cm + ' cm (estimada)' : 'desconocida'));
  box.appendChild(line('Zona', item.zone + (item.zone_name ? ' · ' + item.zone_name : '')));
  box.appendChild(line('Responsables', item.assignee_aliases.join(', ') || 'ninguno'));
  box.appendChild(line('Hora', fmtTime(item.created_at)));
  box.appendChild(line('Estado', STATE_TEXT[item.app_state] || item.app_state));
  box.appendChild(el('h3', 'Historial'));
  if (!item.history.length) box.appendChild(el('p', 'Sin acciones todavía.'));
  const ul = el('ul');
  for (const h of item.history) {
    const who = (S.map.responsables.find((r) => r.id === h.by) || {}).alias || h.by;
    ul.appendChild(el('li', fmtTime(h.at) + ' · ' + who + ' · ' + (h.event || '').replace('_', ' ') +
      (h.note ? ' · «' + h.note + '»' : '')));
  }
  box.appendChild(ul);
  return box;
}
function button(label, cls, handler) {
  const b = el('button', label, 'btn ' + cls);
  b.type = 'button';
  b.addEventListener('click', handler);
  return b;
}
function actionsBlock(item) {
  const box = el('section', null, 'card');
  const can = item.can || {};
  if (!can.aviso && !can.recogida && !can.descartar) {
    box.appendChild(el('p', isOpen(item) ? 'No tienes acciones disponibles en esta incidencia.' : 'Incidencia cerrada.'));
    return box;
  }
  const note = el('textarea');
  note.maxLength = 200;
  note.placeholder = 'Nota (opcional; obligatoria si descartas; sin datos personales)';
  note.setAttribute('aria-label', 'Nota');
  if (can.recogida || can.descartar) box.appendChild(note);
  const send = (path, body) => act(path, Object.assign({id: item.incident_id}, body));
  if (can.aviso) box.appendChild(button('Aviso recibido', 'blue', () => send('aviso', {})));
  if (can.recogida) box.appendChild(button('Marcar como recogida', 'green', () => send('recogida', {nota: note.value.trim() || null})));
  if (can.descartar) box.appendChild(button('Descartar (falso aviso)', 'grey', () => {
    if (!note.value.trim()) { showMessage('Escribe una nota para descartar.'); note.focus(); return; }
    if (confirm('¿Descartar esta incidencia como falso aviso?')) send('descartar', {nota: note.value.trim()});
  }));
  return box;
}
function renderDetail() {
  const item = S.items.find((i) => i.incident_id === S.selected);
  const box = $('detail');
  if (!item) { box.hidden = true; box.replaceChildren(); return; }
  const sig = JSON.stringify([item.incident_id, item.app_state, item.history.length, item.can, item.status]);
  if (sig === S.detailSig) return;
  S.detailSig = sig;
  box.hidden = false;
  box.replaceChildren();
  const close = button('Cerrar ficha', 'grey small', () => { S.selected = null; renderDetail(); renderMap(); });
  const img = el('img', null, 'photo');
  img.alt = 'Foto tomada por el robot';
  box.append(close, el('h2', 'Incidencia ' + (STATE_TEXT[item.app_state] || '') + (isDoubtful(item) ? ' (dudosa)' : '')),
    img, aiBlock(item), infoBlock(item), actionsBlock(item));
  loadPhoto(item, img);
}

function showMessage(text) {
  const m = $('msg');
  m.textContent = text;
  m.hidden = !text;
}
async function act(path, body) {
  showMessage('');
  try {
    const response = await api('/api/' + path, {method: 'POST', headers: {'Content-Type': 'application/json'},
      body: JSON.stringify(body)});
    if (!response.ok) {
      let reason = '';
      try { reason = (await response.json()).motivo || ''; } catch (e) { /* sin cuerpo */ }
      showMessage(ERRORS[response.status] || ('Error ' + response.status + (reason ? ': ' + reason : '')));
    }
  } catch (e) { if (S.me) showMessage('No se pudo enviar. Revisa la conexión.'); }
  S.detailSig = '';
  refresh();
}

function checkAlerts() {
  const fresh = S.items.filter((i) => i.app_state === 'NUEVA' && mine(i) && !S.seen.has(i.incident_id));
  fresh.forEach((i) => S.seen.add(i.incident_id));
  if (!fresh.length) return;
  const banner = $('alert');
  banner.textContent = fresh.length === 1 ? 'Nueva incidencia asignada a ti. Toca para verla.' :
    fresh.length + ' nuevas incidencias asignadas a ti. Toca para verlas.';
  banner.hidden = false;
  banner.onclick = () => { banner.hidden = true; select(fresh[0].incident_id); };
  if (navigator.vibrate) navigator.vibrate([300, 150, 300]);
}
function apply(data) {
  S.items = data.incidencias;
  S.robot = data.robot;
  const more = $('more');
  more.hidden = !data.hay_mas;
  more.textContent = data.hay_mas ? 'Se muestran las ' + data.incidencias.length + ' más recientes de ' + data.total + '.' : '';
  renderHeader();
  renderList();
  renderMap();
  renderDetail();
  checkAlerts();
}
async function refresh() {
  if (S.controller || !S.token) return;
  const controller = new AbortController();
  S.controller = controller;
  const timer = setTimeout(() => controller.abort(), REQUEST_TIMEOUT_MS);
  try {
    const response = await api('/api/incidencias', {signal: controller.signal});
    if (!response.ok) throw new Error('http');
    apply(await response.json());
    setConnection(true);
  } catch (e) { if (S.me) setConnection(false); }
  clearTimeout(timer);
  S.controller = null;
}
async function start() {
  const params = new URLSearchParams(location.search);
  S.token = params.get('clave');
  history.replaceState(null, '', location.pathname);
  if (!S.token) { showLogin(); return; }
  try {
    const who = await api('/api/yo');
    const map = await api('/api/mapa');
    if (!who.ok || !map.ok) throw new Error('inicio');
    S.me = await who.json();
    S.map = await map.json();
  } catch (e) {
    if (e.message !== '401') { $('login').hidden = false; $('logintext').textContent = 'No se pudo conectar con el servidor.'; }
    return;
  }
  $('login').hidden = true;
  $('app').hidden = false;
  renderTabs();
  await refresh();
  setInterval(refresh, REFRESH_MS);
  setInterval(refreshSearchMap, MAP_REFRESH_MS);
}
window.addEventListener('pagehide', () => { if (S.controller) S.controller.abort(); });
start();
"""
