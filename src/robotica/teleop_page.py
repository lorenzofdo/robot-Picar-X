"""Página única del mando PiCar-X para móvil: HTML, CSS y JS embebidos.

Sin recursos externos. Los datos del servidor se escriben siempre con
``textContent``. El token llega por ``?clave=...``, se guarda solo en memoria,
se limpia de la URL y se envía en la cabecera ``X-Panel-Token``.
"""

PAGE_HTML = r"""<!DOCTYPE html>
<html lang="es">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, maximum-scale=1, user-scalable=no, viewport-fit=cover">
<title>Mando PiCar-X</title>
<style>
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
html,body{margin:0;background:#0c0e12;color:#f2f4f8;font-family:system-ui,-apple-system,"Segoe UI",Roboto,Arial,sans-serif;font-size:17px;line-height:1.3}
body{padding:8px 10px calc(112px + env(safe-area-inset-bottom));overscroll-behavior:none}
h1{font-size:13px;letter-spacing:.14em;text-transform:uppercase;margin:4px 2px 6px;color:#aeb6c4}
h2{font-size:12px;letter-spacing:.12em;text-transform:uppercase;margin:0 0 6px;color:#aeb6c4}
button{font:inherit;min-height:48px;min-width:48px;padding:8px 14px;border-radius:12px;border:2px solid #4b5568;background:#1d2330;color:#f2f4f8;font-weight:700}
button:active{background:#38425a}
button:disabled{opacity:.45}
button:focus-visible,input:focus-visible{outline:3px solid #ffd54a;outline-offset:2px}
.caja{background:#161b25;border-radius:16px;padding:10px 12px;margin:8px 0}
.peq{font-size:14px;color:#c4cbd8;word-break:break-word}
.fila{display:flex;flex-wrap:wrap;gap:8px;align-items:center}
.fila>button{flex:1 1 90px}
#aviso_token,#sinconexion,#banner_parada{display:none;border-radius:14px;padding:12px;margin:8px 0;font-weight:800;text-align:center}
#aviso_token{background:#8a4300;color:#fff;font-size:18px}
#sinconexion{background:#b00020;color:#fff;font-size:30px;letter-spacing:.05em}
#banner_parada{background:#c40000;color:#fff;font-size:20px;border:3px solid #fff}
#banner_parada button{display:block;width:100%;margin-top:8px;background:#fff;color:#7a0000;border-color:#fff}
#video_caja{position:relative;background:#000;border-radius:14px;overflow:hidden;aspect-ratio:4/3;max-height:46vh;margin:0 auto;width:100%}
#video{width:100%;height:100%;object-fit:contain;display:block}
#video_msg{position:absolute;inset:0;display:flex;align-items:center;justify-content:center;text-align:center;color:#ffd54a;font-weight:700;padding:10px;pointer-events:none}
.sup{position:absolute;font-size:15px;font-weight:800;padding:3px 8px;border-radius:8px;background:rgba(0,0,0,.65);color:#fff}
#ov_dist{left:6px;top:6px}
#ov_vel{right:6px;top:6px}
#ov_bloq{left:6px;bottom:6px}
#ov_fps{right:6px;bottom:6px;font-weight:600;font-size:13px}
.c_ok{color:#5dff9a!important}.c_av{color:#ffd54a!important}.c_mal{color:#ff6b5e!important}
#zona{display:flex;gap:10px;justify-content:space-around;align-items:flex-start;flex-wrap:wrap}
.panel_joy{flex:1 1 170px;text-align:center}
.joy{position:relative;width:min(44vw,200px);height:min(44vw,200px);margin:4px auto;border-radius:50%;background:#10141c;border:3px solid #56627a;touch-action:none;user-select:none;-webkit-user-select:none}
.joy .mando{position:absolute;left:50%;top:50%;width:30%;height:30%;margin:-15% 0 0 -15%;border-radius:50%;background:#5aa0ff;border:3px solid #fff;pointer-events:none}
#joy_cam .mando{background:#c28bff}
input[type=range]{width:100%;height:40px;accent-color:#5aa0ff}
#parada_barra{position:fixed;left:0;right:0;bottom:0;z-index:50;padding:8px 10px calc(8px + env(safe-area-inset-bottom));background:linear-gradient(to top,#0c0e12 75%,rgba(12,14,18,0))}
#parada{display:block;width:100%;min-height:84px;font-size:38px;letter-spacing:.08em;font-weight:900;background:#d00000;color:#fff;border:3px solid #fff;border-radius:18px}
#parada:active{background:#8a0000}
#insp_foto{display:block;max-width:100%;max-height:30vh;border-radius:10px;margin-top:6px}
.spin{display:inline-block;width:16px;height:16px;border:3px solid #5aa0ff;border-top-color:transparent;border-radius:50%;animation:g 0.8s linear infinite;vertical-align:-3px;margin-right:6px}
@keyframes g{to{transform:rotate(360deg)}}
@media (orientation:landscape) and (max-height:520px){
 #video_caja{max-height:58vh;width:auto;height:58vh}
 .joy{width:min(30vh,170px);height:min(30vh,170px)}
 #parada{min-height:64px;font-size:30px}
 body{padding-bottom:88px}
}
</style>
</head>
<body>
<h1>Mando PiCar-X</h1>
<div id="aviso_token" role="alert">Sin acceso: abre la URL con ?clave=... que sale en la terminal</div>
<div id="sinconexion" role="alert">SIN CONEXI&Oacute;N</div>
<div id="banner_parada" role="alert"><span id="parada_motivo">PARADA</span><button id="rearmar" type="button" aria-label="Rearmar el robot tras la parada">Rearmar</button></div>

<div id="video_caja">
<img id="video" alt="Vista de la c&aacute;mara del robot">
<div id="video_msg" aria-live="polite">Esperando c&aacute;mara...</div>
<div class="sup" id="ov_dist" aria-label="Distancia al obst&aacute;culo">-- cm</div>
<div class="sup" id="ov_vel" aria-label="Velocidad">0 %</div>
<div class="sup" id="ov_bloq" aria-label="Bloqueo">-</div>
<div class="sup" id="ov_fps" aria-label="Fotogramas por segundo y edad">-</div>
</div>

<div class="caja" id="zona">
<div class="panel_joy"><h2>Conducir</h2>
<div class="joy" id="joy_drive" role="application" aria-label="Joystick de conducci&oacute;n: arriba adelante, abajo atr&aacute;s, lados girar"><div class="mando"></div></div>
<div class="peq" id="drive_txt">acelerador 0.00 &middot; direcci&oacute;n 0.00</div></div>
<div class="panel_joy"><h2>C&aacute;mara</h2>
<div class="joy" id="joy_cam" role="application" aria-label="Joystick de c&aacute;mara: pan y tilt"><div class="mando"></div></div>
<div class="peq" id="cam_txt">pan 0&deg; &middot; tilt 0&deg;</div></div>
</div>

<div class="caja">
<h2>Velocidad</h2>
<input type="range" id="vel" min="0" max="100" value="100" step="1" aria-label="Velocidad, porcentaje del tope">
<div class="peq" id="vel_txt">50 % del tope</div>
<div class="fila" style="margin-top:6px">
<button type="button" data-vel="25" aria-label="Velocidad lenta">Lenta</button>
<button type="button" data-vel="50" aria-label="Velocidad media">Media</button>
<button type="button" data-vel="100" aria-label="Velocidad r&aacute;pida">R&aacute;pida</button>
</div>
<div class="fila" style="margin-top:8px">
<button type="button" id="cam_centrar" aria-label="Centrar la c&aacute;mara">Centrar</button>
<button type="button" id="cam_suelo" aria-label="Mirar al suelo">Mirar suelo</button>
<button type="button" id="cam_frente" aria-label="Mirar al frente">Al frente</button>
</div>
</div>

<div class="caja">
<h2>Estado</h2>
<div class="peq" id="st_sup">Supervisor: -</div>
<div class="peq" id="st_cond">Conductor: -</div>
<div class="peq" id="st_rechazo" aria-live="polite">&Uacute;ltimo rechazo: ninguno</div>
</div>

<div class="caja">
<h2>Inspecci&oacute;n IA</h2>
<div class="fila">
<button type="button" id="insp_local" aria-label="Inspeccionar con IA local">Inspeccionar (local)</button>
<button type="button" id="insp_api" aria-label="Inspeccionar con IA local y API externa">Inspeccionar + API</button>
</div>
<div id="insp_estado" aria-live="polite" style="margin-top:8px;font-weight:700">Sin inspecci&oacute;n</div>
<div class="peq" id="insp_det"></div>
<div class="peq" id="insp_api_txt"></div>
<img id="insp_foto" alt="Foto de la &uacute;ltima inspecci&oacute;n" hidden>
</div>

<div id="parada_barra"><button id="parada" type="button" aria-label="PARADA de emergencia">PARADA</button></div>

<script>
"use strict";
var DRIVE_MS = 100, CAM_MS = 100, POLL_MS = 300, POLL_TIMEOUT_MS = 1000, LOST_MS = 1500;
var FRAME_MS = 110, FRAME_TIMEOUT_MS = 2500, CAM_LIM = 35, CAM_RATE = 70, CAM_FLOOR = -30;
var token = new URLSearchParams(location.search).get("clave") || "";
if (location.search && window.history && history.replaceState) { history.replaceState(null, "", location.pathname); }
var cliente = randomId(), seq = 0;  /* seq crece en cada orden: el robot descarta las atrasadas */
var tope = 0.6, apiDisponible = false, authBad = token === "";
var lastEstadoOk = Date.now(), lastSeq = null, lastInspEstado = null;

function $(id) { return document.getElementById(id); }
function put(id, text) { $(id).textContent = (text === undefined || text === null) ? "" : String(text); }
function show(id, on) { $(id).style.display = on ? "block" : "none"; }
function clamp(v, lo, hi) { return Math.max(lo, Math.min(hi, v)); }
function randomId() {
  if (window.crypto && crypto.randomUUID) { return crypto.randomUUID().replace(/[^A-Za-z0-9]/g, "").slice(0, 12); }
  var abc = "abcdefghijklmnopqrstuvwxyz0123456789", s = "m";
  for (var i = 0; i < 11; i++) { s += abc.charAt(Math.floor(Math.random() * abc.length)); }
  return s;
}

function api(method, path, body, timeoutMs) {
  var ctl = new AbortController();
  var timer = setTimeout(function () { ctl.abort(); }, timeoutMs || 1500);
  var opts = { method: method, headers: { "X-Panel-Token": token }, signal: ctl.signal, cache: "no-store" };
  if (body !== undefined) { opts.headers["Content-Type"] = "application/json"; opts.body = JSON.stringify(body); }
  return fetch(path, opts).then(function (r) { clearTimeout(timer); noteAuth(r.status); return r; },
    function (e) { clearTimeout(timer); throw e; });
}
function noteAuth(status) {
  if (status === 401 || status === 403) { authBad = true; } else if (status === 200 && token) { authBad = false; }
  show("aviso_token", authBad);
}
function apiJson(method, path, body) {
  return api(method, path, body).then(function (r) {
    return r.json().then(function (j) { return { status: r.status, data: j || {} }; }, function () { return { status: r.status, data: {} }; });
  });
}

/* ---------- Conducción ---------- */
var stick = { x: 0, y: 0, on: false }, keys = {}, driveTimer = null, driving = false;
var velocidad = 1.0, lastReject = "";

function sendDrive(a, d) {
  apiJson("POST", "/api/mando", { acelerador: a, direccion: d, velocidad: velocidad, cliente: cliente, seq: ++seq }).then(function (r) {
    if (r.data && r.data.aceptada === false) { lastReject = String(r.data.motivo || r.status); }
    else if (r.status >= 400) { lastReject = "HTTP " + r.status; }
    else { lastReject = ""; }
    put("st_rechazo", "Último rechazo: " + (lastReject || "ninguno"));
  }, function () { put("st_rechazo", "Último rechazo: sin respuesta del robot"); });
}
function keyVector() {
  var y = (keys.w || keys.arrowup ? 1 : 0) - (keys.s || keys.arrowdown ? 1 : 0);
  var x = (keys.d || keys.arrowright ? 1 : 0) - (keys.a || keys.arrowleft ? 1 : 0);
  return { x: x, y: y };
}
function currentDrive() {
  if (stick.on) { return { x: stick.x, y: stick.y }; }
  return keyVector();
}
function isActive() {
  var k = keyVector();
  return stick.on || k.x !== 0 || k.y !== 0;
}
function driveTick() {
  if (!isActive()) { stopDriving(); return; }
  var v = currentDrive();
  put("drive_txt", "acelerador " + v.y.toFixed(2) + " · dirección " + v.x.toFixed(2));
  sendDrive(+v.y.toFixed(3), +v.x.toFixed(3));
}
function startDriving() {
  if (driving) { return; }
  driving = true;
  driveTick();
  driveTimer = setInterval(driveTick, DRIVE_MS);
}
function stopDriving() {
  var was = driving;
  driving = false;
  if (driveTimer !== null) { clearInterval(driveTimer); driveTimer = null; }
  put("drive_txt", "acelerador 0.00 · dirección 0.00");
  if (was) { sendDrive(0, 0); }
}
function releaseAll() {
  stick.on = false; stick.x = 0; stick.y = 0; keys = {};
  moveKnob("joy_drive", 0, 0);
  camStick.on = false; moveKnob("joy_cam", 0, 0);
  stopDriving();
}

/* ---------- Joysticks táctiles ---------- */
function moveKnob(id, x, y) {
  var joy = $(id), k = joy.firstElementChild, r = joy.clientWidth / 2 * 0.7;
  k.style.transform = "translate(" + (x * r).toFixed(1) + "px," + (-y * r).toFixed(1) + "px)";
}
function makeStick(id, state, onChange, onEnd) {
  var el = $(id), pid = null;
  function update(ev) {
    var b = el.getBoundingClientRect(), r = b.width / 2;
    var dx = (ev.clientX - (b.left + r)) / r, dy = -(ev.clientY - (b.top + r)) / r;
    var m = Math.sqrt(dx * dx + dy * dy);
    if (m > 1) { dx /= m; dy /= m; }
    if (Math.abs(dx) < 0.08) { dx = 0; }
    if (Math.abs(dy) < 0.08) { dy = 0; }
    state.x = dx; state.y = dy;
    moveKnob(id, dx, dy);
    onChange();
  }
  function end(ev) {
    if (pid === null || (ev && ev.pointerId !== pid)) { return; }
    pid = null; state.on = false; state.x = 0; state.y = 0;
    moveKnob(id, 0, 0);
    onEnd();
  }
  el.addEventListener("pointerdown", function (ev) {
    if (pid !== null) { return; }
    ev.preventDefault();
    pid = ev.pointerId;
    try { el.setPointerCapture(pid); } catch (e) { /* sin captura */ }
    state.on = true;
    update(ev);
  });
  el.addEventListener("pointermove", function (ev) { if (ev.pointerId === pid) { ev.preventDefault(); update(ev); } });
  el.addEventListener("pointerup", end);
  el.addEventListener("pointercancel", end);
  el.addEventListener("lostpointercapture", end);
}
makeStick("joy_drive", stick, function () { startDriving(); }, function () { stopDriving(); });

/* ---------- Cámara pan/tilt ---------- */
var camStick = { x: 0, y: 0, on: false }, cam = { pan: 0, tilt: 0 }, camSent = { pan: null, tilt: null }, camTimer = null, camLast = 0;
function showCam() { put("cam_txt", "pan " + Math.round(cam.pan) + "° · tilt " + Math.round(cam.tilt) + "°"); }
function sendCam() {
  if (camSent.pan === cam.pan && camSent.tilt === cam.tilt) { return; }
  camSent = { pan: cam.pan, tilt: cam.tilt };
  apiJson("POST", "/api/camara", { pan: cam.pan, tilt: cam.tilt }).then(function (r) {
    if (r.data && r.data.aceptada === false) { put("st_rechazo", "Cámara rechazada: " + (r.data.motivo || r.status)); }
  }, function () {});
}
function setCam(pan, tilt) {
  cam = { pan: clamp(Math.round(pan * 10) / 10, -CAM_LIM, CAM_LIM), tilt: clamp(Math.round(tilt * 10) / 10, -CAM_LIM, CAM_LIM) };
  showCam(); sendCam();
}
function camTick() {
  var now = Date.now(), dt = Math.min((now - camLast) / 1000, 0.3);
  camLast = now;
  if (!camStick.on) { clearInterval(camTimer); camTimer = null; return; }
  setCam(cam.pan - camStick.x * CAM_RATE * dt, cam.tilt + camStick.y * CAM_RATE * dt);
}
makeStick("joy_cam", camStick, function () {
  if (camTimer === null) { camLast = Date.now(); camTimer = setInterval(camTick, CAM_MS); }
}, function () { if (camTimer !== null) { clearInterval(camTimer); camTimer = null; } });
$("cam_centrar").addEventListener("click", function () { setCam(0, 0); });
$("cam_suelo").addEventListener("click", function () { setCam(cam.pan, CAM_FLOOR); });
$("cam_frente").addEventListener("click", function () { setCam(cam.pan, 0); });

/* ---------- Velocidad ---------- */
function setVel(pct) {
  pct = clamp(Math.round(pct), 0, 100);
  $("vel").value = String(pct);
  velocidad = pct / 100;
  put("vel_txt", pct + " % del tope (real " + Math.round(velocidad * tope * 100) + " %)");
}
$("vel").addEventListener("input", function () { setVel(Number($("vel").value)); });
Array.prototype.forEach.call(document.querySelectorAll("button[data-vel]"), function (b) {
  b.addEventListener("click", function () { setVel(Number(b.getAttribute("data-vel"))); });
});
setVel(50);

/* ---------- Teclado (PC) ---------- */
function keyName(ev) { return String(ev.key || "").toLowerCase(); }
var DRIVE_KEYS = { w: 1, a: 1, s: 1, d: 1, arrowup: 1, arrowdown: 1, arrowleft: 1, arrowright: 1 };
window.addEventListener("keydown", function (ev) {
  var k = keyName(ev);
  if (k === " " || k === "spacebar") { ev.preventDefault(); doStop(); return; }
  if (!DRIVE_KEYS[k] || (ev.target && ev.target.type === "range")) { return; }
  ev.preventDefault();
  keys[k] = true;
  startDriving();
});
window.addEventListener("keyup", function (ev) {
  var k = keyName(ev);
  if (!DRIVE_KEYS[k]) { return; }
  delete keys[k];
  if (!isActive()) { stopDriving(); }
});

/* ---------- Parada y rearme ---------- */
function doStop() {
  releaseAll();
  put("parada_motivo", "PARADA enviada...");
  fetch("/api/parada", { method: "POST", headers: { "X-Panel-Token": token, "Content-Type": "application/json" }, body: JSON.stringify({ motivo: "PARADA desde el mando" }), cache: "no-store" })
    .then(function () {}, function () { put("st_rechazo", "PARADA: sin respuesta del robot; usa el interruptor de la HAT"); });
}
$("parada").addEventListener("click", doStop);
$("rearmar").addEventListener("click", function () {
  if (!window.confirm("¿Zona despejada? Se rearmará el robot y podrá moverse de nuevo.")) { return; }
  apiJson("POST", "/api/rearmar", {}).then(function (r) {
    if (r.data && r.data.aceptada === false) { put("st_rechazo", "Rearme rechazado: " + (r.data.motivo || r.status)); }
  }, function () { put("st_rechazo", "Rearme: sin respuesta del robot"); });
});

/* ---------- Vídeo ---------- */
var frameUrl = null, frameAt = 0, frameTimes = [];
function frameInfo() {
  var now = Date.now();
  while (frameTimes.length && now - frameTimes[0] > 2000) { frameTimes.shift(); }
  var fps = frameTimes.length / 2;
  var age = frameAt ? ((now - frameAt) / 1000).toFixed(1) + " s" : "-";
  put("ov_fps", fps.toFixed(1) + " fps · edad " + age);
}
function frameLoop() {
  var next = function () { setTimeout(frameLoop, FRAME_MS); };
  if (document.hidden || token === "") { next(); return; }
  api("GET", "/api/fotograma", undefined, FRAME_TIMEOUT_MS).then(function (r) {
    if (r.status === 204) { put("video_msg", "Esperando cámara..."); return null; }
    if (r.status === 200) { return r.blob(); }
    put("video_msg", r.status === 503 ? "La cámara ha fallado" : "Sin imagen (HTTP " + r.status + ")");
    return null;
  }).then(function (blob) {
    if (!blob) { return; }
    var url = URL.createObjectURL(blob), old = frameUrl;
    $("video").src = url; frameUrl = url;
    if (old) { URL.revokeObjectURL(old); }
    frameAt = Date.now(); frameTimes.push(frameAt);
    put("video_msg", "");
  }).catch(function () { put("video_msg", "Sin imagen: error de red"); }).then(function () { frameInfo(); next(); });
}

/* ---------- Estado ---------- */
function setCls(id, cls) { $(id).className = "sup " + cls; }
function renderEstado(s) {
  if (typeof s.tope_velocidad === "number" && s.tope_velocidad > 0) { tope = s.tope_velocidad; setVel(Number($("vel").value)); }
  apiDisponible = s.api_disponible === true;
  $("insp_api").disabled = !apiDisponible;
  $("insp_api").title = apiDisponible ? "" : "API externa no disponible";
  var d = s.distancia_cm;
  put("ov_dist", typeof d === "number" ? d.toFixed(0) + " cm" : "-- cm");
  setCls("ov_dist", typeof d !== "number" ? "c_av" : (d < 20 ? "c_mal" : (d < 45 ? "c_av" : "c_ok")));
  var v = typeof s.velocidad === "number" ? s.velocidad : 0;
  put("ov_vel", Math.round(v * 100) + " %");
  var par = s.parada, bloq = s.bloqueo;
  put("ov_bloq", par ? "PARADA" : (bloq ? String(bloq) : "LIBRE"));
  setCls("ov_bloq", par ? "c_mal" : (bloq === "SIN_DISTANCIA" ? "c_av" : (bloq ? "c_mal" : "c_ok")));
  show("banner_parada", par !== null && par !== undefined);
  if (par) { put("parada_motivo", "PARADA: " + par); }
  put("st_sup", "Supervisor: " + (s.supervisor === undefined || s.supervisor === null ? "-" : s.supervisor));
  var c = s.conductor;
  put("st_cond", !c ? "Conductor: nadie" : (c === cliente ? "Conductor: tú" : "Conductor: otro móvil tiene el mando"));
  renderInsp(s.inspeccion);
}
function renderInsp(i) {
  var est = $("insp_estado");
  est.textContent = "";
  put("insp_det", ""); put("insp_api_txt", "");
  if (!i || typeof i !== "object") { est.textContent = "Sin inspección"; return; }
  var busy = i.estado === "EN_CURSO";
  $("insp_local").disabled = busy; if (busy || !apiDisponible) { $("insp_api").disabled = true; }
  if (busy) {
    var sp = document.createElement("span"); sp.className = "spin"; est.appendChild(sp);
    est.appendChild(document.createTextNode("Inspeccionando..."));
  } else if (i.estado === "LISTA") {
    est.textContent = "Inspección lista";
    var l = i.local;
    if (l) {
      var conf = typeof l.confianza === "number" ? Math.round(l.confianza * 100) + " %" : "-";
      put("insp_det", "Decisión: " + l.decision + " · categoría: " + l.categoria + " · confianza: " + conf);
    }
    if (i.api) { put("insp_api_txt", "API (" + i.api.estado + "): " + (i.api.texto || "")); }
  } else if (i.estado === "FALLO") {
    est.textContent = "Inspección fallida";
    put("insp_det", "Motivo: " + (i.motivo || "-"));
  } else { est.textContent = String(i.estado || "-"); }
  if (i.seq !== lastSeq || i.estado !== lastInspEstado) {
    var refresh = i.seq !== lastSeq || i.estado === "LISTA";
    lastSeq = i.seq; lastInspEstado = i.estado;
    if (refresh && i.estado !== "EN_CURSO") { loadInspPhoto(); }
  }
}
var inspUrl = null;
function loadInspPhoto() {
  api("GET", "/api/inspeccion/foto", undefined, 4000).then(function (r) {
    if (r.status !== 200) { $("insp_foto").hidden = true; return null; }
    return r.blob();
  }).then(function (b) {
    if (!b) { return; }
    var u = URL.createObjectURL(b), old = inspUrl;
    $("insp_foto").src = u; $("insp_foto").hidden = false; inspUrl = u;
    if (old) { URL.revokeObjectURL(old); }
  }).catch(function () {});
}
function inspect(useApi) {
  apiJson("POST", "/api/inspeccionar", { usar_api: useApi }).then(function (r) {
    if (r.status === 409) { put("insp_det", "Ya hay una inspección en curso"); }
    else if (r.data && r.data.aceptada === false) { put("insp_det", "Rechazada: " + (r.data.motivo || r.status)); }
  }, function () { put("insp_det", "Inspección: sin respuesta del robot"); });
}
$("insp_local").addEventListener("click", function () { inspect(false); });
$("insp_api").addEventListener("click", function () { if (apiDisponible) { inspect(true); } });

var pollBusy = false;
function poll() {
  if (pollBusy || token === "") { return; }
  pollBusy = true;
  api("GET", "/api/estado", undefined, POLL_TIMEOUT_MS).then(function (r) {
    if (r.status !== 200) { return null; }
    return r.json();
  }).then(function (s) {
    if (s && typeof s === "object") { lastEstadoOk = Date.now(); renderEstado(s); }
  }).catch(function () {}).then(function () { pollBusy = false; });
}
function checkLink() {
  show("sinconexion", token !== "" && Date.now() - lastEstadoOk > LOST_MS);
  show("aviso_token", authBad);
  frameInfo();
}

/* ---------- Seguridad al ocultar/perder foco ---------- */
document.addEventListener("visibilitychange", function () { if (document.hidden) { releaseAll(); } });
window.addEventListener("pagehide", releaseAll);
window.addEventListener("blur", releaseAll);

setInterval(poll, POLL_MS);
setInterval(checkLink, 250);
show("aviso_token", authBad);
poll(); frameLoop();
</script>
</body>
</html>
"""
