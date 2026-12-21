"""Mapa de residuos: dibujo SVG compartido y página completa ``/mapa``.

``MAP_DRAW_JS`` dibuja la pista, las bahías, el robot (con su rastro) y cada
residuo en su posición; lo usan el mapa pequeño del panel principal y la página
``/mapa``. Todo dato del robot se escribe con ``textContent`` o atributos SVG,
nunca como HTML.

La página ``/mapa`` **no envía latidos**: es para revisar las incidencias desde
otro dispositivo o después de la misión. En el móvil que supervisa, el mapa
pequeño del panel principal evita cambiar de pestaña (cambiar de pestaña para el
robot por pérdida de enlace, que es lo seguro).
"""

MAP_DRAW_JS = r"""
var MAP_COLORS = { carton_papel: "#b07d3a", plastico: "#e0a800", metal: "#7d8590", vidrio: "#2e9b57",
  organico: "#6b4f2a", textil: "#c2185b", otros_residuos: "#7b1fa2" };
var MAP_LABELS = { carton_papel: "Cartón/papel", plastico: "Plástico", metal: "Metal", vidrio: "Vidrio",
  organico: "Orgánico", textil: "Textil", otros_residuos: "Otros" };
var SVG_NS = "http://www.w3.org/2000/svg";
function mapColor(cat) { return MAP_COLORS[cat] || "#d9352b"; }
function mapLabel(cat) { return MAP_LABELS[cat] || (cat ? String(cat) : "Sin clase"); }
function svgEl(name, attrs) {
  var el = document.createElementNS(SVG_NS, name);
  for (var k in attrs) { if (Object.prototype.hasOwnProperty.call(attrs, k)) { el.setAttribute(k, String(attrs[k])); } }
  return el;
}
function num(v) { return typeof v === "number" && isFinite(v); }
// Coordenadas de la pista: x hacia delante, y a la izquierda (cm). En el SVG, y hacia arriba.
function drawMap(svg, track, pose, trail, incidents, selectedId, onSelect) {
  while (svg.firstChild) { svg.removeChild(svg.firstChild); }
  var pts = [];
  var line = (track && track.linea) || [], bays = (track && track.bahias) || [];
  line.forEach(function (p) { pts.push(p); });
  bays.forEach(function (b) { pts.push([b.x_cm, b.y_cm]); });
  (incidents || []).forEach(function (i) { if (i.posicion && num(i.posicion.x_cm)) { pts.push([i.posicion.x_cm, i.posicion.y_cm]); } });
  if (pose && num(pose.x_cm)) { pts.push([pose.x_cm, pose.y_cm]); }
  if (!pts.length) { pts = [[0, 0], [100, 50]]; }
  var minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
  pts.forEach(function (p) { minX = Math.min(minX, p[0]); maxX = Math.max(maxX, p[0]); minY = Math.min(minY, p[1]); maxY = Math.max(maxY, p[1]); });
  var m = 25, w = Math.max(60, maxX - minX + 2 * m), h = Math.max(60, maxY - minY + 2 * m);
  svg.setAttribute("viewBox", (minX - m) + " " + (-maxY - m) + " " + w + " " + h);
  var size = Math.max(w, h) / 130;
  if (line.length > 1) {
    var d = "M" + line.map(function (p) { return p[0] + " " + (-p[1]); }).join(" L");
    svg.appendChild(svgEl("path", { d: d, fill: "none", stroke: "#1b1b1f", "stroke-width": 2 * size, "stroke-linecap": "round", "stroke-linejoin": "round", opacity: 0.85 }));
    svg.appendChild(svgEl("circle", { cx: line[0][0], cy: -line[0][1], r: 2.2 * size, fill: "#fff", stroke: "#1b1b1f", "stroke-width": 0.8 * size }));
  }
  bays.forEach(function (b) {
    var g = svgEl("g", { transform: "translate(" + b.x_cm + " " + (-b.y_cm) + ") rotate(" + (-(b.heading_deg || 0)) + ")" });
    g.appendChild(svgEl("rect", { x: -3 * size, y: -8 * size, width: 6 * size, height: 16 * size, rx: size, fill: "#cfd8ff", stroke: "#3a4bd6", "stroke-width": 0.6 * size }));
    svg.appendChild(g);
    var t = svgEl("text", { x: b.x_cm, y: -b.y_cm - 10 * size, "font-size": 5 * size, "text-anchor": "middle", fill: "#3a4bd6" });
    t.textContent = b.id;
    svg.appendChild(t);
  });
  if (trail && trail.length > 1) {
    svg.appendChild(svgEl("polyline", { points: trail.map(function (p) { return p[0] + "," + (-p[1]); }).join(" "), fill: "none", stroke: "#4a6cf7", "stroke-width": 1.2 * size, "stroke-dasharray": (2 * size) + " " + (1.5 * size), opacity: 0.7 }));
  }
  (incidents || []).forEach(function (inc) {
    if (!inc.posicion || !num(inc.posicion.x_cm) || !num(inc.posicion.y_cm)) { return; }
    var open = inc.estado === "pendiente";
    var c = svgEl("circle", { cx: inc.posicion.x_cm, cy: -inc.posicion.y_cm, r: (inc.id === selectedId ? 5 : 3.8) * size,
      fill: open ? mapColor(inc.categoria) : "#fff", stroke: mapColor(inc.categoria), "stroke-width": (open ? 0.8 : 1.6) * size });
    c.style.cursor = "pointer";
    var title = svgEl("title", {});
    title.textContent = mapLabel(inc.categoria) + " · " + (inc.estado || "");
    c.appendChild(title);
    if (onSelect) { c.addEventListener("click", function () { onSelect(inc.id); }); }
    svg.appendChild(c);
  });
  if (pose && num(pose.x_cm) && num(pose.y_cm)) {
    var r = svgEl("g", { transform: "translate(" + pose.x_cm + " " + (-pose.y_cm) + ") rotate(" + (-(pose.heading_deg || 0)) + ")" });
    r.appendChild(svgEl("polygon", { points: (7 * size) + ",0 " + (-5 * size) + "," + (5 * size) + " " + (-5 * size) + "," + (-5 * size), fill: "#4a6cf7", stroke: "#fff", "stroke-width": 0.8 * size }));
    svg.appendChild(r);
  }
}
"""

MAP_HTML = """<!DOCTYPE html>
<html lang="es">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Mapa de residuos</title>
<style>
*{box-sizing:border-box}
[hidden]{display:none!important}
body{margin:0;padding:0 12px 40px;background:#f2f2f0;color:#1b1b1f;font-family:system-ui,-apple-system,"Segoe UI",Roboto,Arial,sans-serif;font-size:16px;line-height:1.35}
h1{font-size:22px;margin:16px 4px 4px}
.sub{font-size:13px;color:#4a4a52;margin:0 4px 10px}
.caja{border-radius:18px;padding:14px 16px;margin:10px 0;background:#fff;box-shadow:0 1px 2px rgba(20,20,30,.05),0 6px 18px rgba(20,20,30,.06)}
.caja h2{font-family:ui-monospace,Menlo,Consolas,monospace;font-size:11px;letter-spacing:.14em;text-transform:uppercase;margin:0 0 8px;color:#4a4a52}
#mapa{width:100%;height:auto;max-height:65vh;background:#fafaf7;border-radius:12px;display:block}
.fila{display:flex;flex-wrap:wrap;gap:8px;align-items:center}
button{font:inherit;border:0;border-radius:12px;padding:10px 14px;background:#e9e9ef;color:#1b1b1f;cursor:pointer}
button.prim{background:#2e9b57;color:#fff}
button.sec{background:#7d8590;color:#fff}
button.sel{outline:3px solid #4a6cf7}
.ley{display:inline-flex;align-items:center;gap:5px;font-size:13px;margin-right:10px}
.punto{width:12px;height:12px;border-radius:50%;display:inline-block}
#lista{list-style:none;padding:0;margin:0}
#lista li{padding:10px;border-radius:12px;margin:4px 0;background:#f6f6f8;cursor:pointer;display:flex;gap:10px;align-items:center}
#lista li.activa{background:#e3e8ff}
#detalle img{max-width:100%;border-radius:12px;display:block;margin:8px 0}
.peq{font-size:13px;color:#3d3d45}
.aviso{background:#fff6e0;border-radius:12px;padding:10px;font-size:14px;margin:8px 0}
</style>
</head>
<body>
<h1>Mapa de residuos</h1>
<p class="sub" id="sub">Cargando...</p>
<div class="aviso">Esta p&aacute;gina no env&iacute;a latidos. En el m&oacute;vil que supervisa la misi&oacute;n usad el mapa del panel principal: si cambi&aacute;is de pesta&ntilde;a, el robot se para por p&eacute;rdida de enlace.</div>
<div class="caja"><svg id="mapa" xmlns="http://www.w3.org/2000/svg" role="img" aria-label="Plano de la pista con los residuos"></svg>
<div class="peq" id="pose_txt"></div><div id="leyenda" class="fila" style="margin-top:8px"></div></div>
<div class="caja"><h2>Incidencias</h2>
<div class="fila" style="margin-bottom:8px"><button type="button" id="f_pend" class="sel">Pendientes</button><button type="button" id="f_todas">Todas</button>
<span style="flex:1"></span><button type="button" id="csv">Exportar CSV</button><button type="button" id="geo">Exportar GeoJSON</button></div>
<ul id="lista"></ul><div class="peq" id="lista_txt"></div></div>
<div class="caja" id="detalle" hidden><h2>Detalle</h2><div id="det_txt"></div><img id="det_foto" alt="Foto de la incidencia" hidden>
<div class="peq" id="det_sinfoto"></div>
<div class="fila" id="det_botones"><button type="button" class="prim" id="b_ret">Residuo retirado</button><button type="button" class="sec" id="b_desc">Descartar (falsa alarma)</button></div>
<div class="peq" id="det_res" aria-live="polite"></div></div>
<script>
"use strict";
__MAP_DRAW_JS__
var token = new URLSearchParams(location.search).get("clave") || "";
if (token && window.history && history.replaceState) { history.replaceState(null, "", location.pathname); }
var track = null, incidents = [], pose = null, trail = [], selected = null, onlyOpen = true, photoUrl = null;
function $(id) { return document.getElementById(id); }
function call(method, path, body) {
  var opts = { method: method, headers: { "X-Panel-Token": token }, cache: "no-store" };
  if (body !== undefined) { opts.headers["Content-Type"] = "application/json"; opts.body = JSON.stringify(body); }
  return fetch(path, opts);
}
function hora(iso) { var d = new Date(iso); return isNaN(d.getTime()) ? "-" : d.toLocaleString("es-ES"); }
function visible() { return incidents.filter(function (i) { return !onlyOpen || i.estado === "pendiente"; }); }
function redraw() {
  drawMap($("mapa"), track, pose, trail, visible(), selected, select);
  var list = $("lista"); while (list.firstChild) { list.removeChild(list.firstChild); }
  var items = visible();
  items.forEach(function (inc) {
    var li = document.createElement("li");
    if (inc.id === selected) { li.className = "activa"; }
    var dot = document.createElement("span"); dot.className = "punto"; dot.style.background = mapColor(inc.categoria);
    var txt = document.createElement("span");
    var conf = (typeof inc.confianza === "number") ? " " + Math.round(inc.confianza * 100) + " %" : "";
    txt.textContent = mapLabel(inc.categoria) + conf + " \\u00b7 " + (inc.estacion || "-") + " \\u00b7 " + hora(inc.hora) + " \\u00b7 " + (inc.estado || "-") + (inc.posicion ? "" : " \\u00b7 sin posici\\u00f3n");
    li.appendChild(dot); li.appendChild(txt);
    li.addEventListener("click", function () { select(inc.id); });
    list.appendChild(li);
  });
  $("lista_txt").textContent = items.length ? "" : (onlyOpen ? "No hay incidencias pendientes." : "No hay incidencias.");
  var pend = incidents.filter(function (i) { return i.estado === "pendiente"; }).length;
  $("sub").textContent = (track ? track.nombre + " \\u00b7 " : "Sin plano de pista \\u00b7 ") + pend + " pendiente(s) de " + incidents.length;
}
function legend() {
  var box = $("leyenda");
  Object.keys(MAP_LABELS).forEach(function (k) {
    var s = document.createElement("span"); s.className = "ley";
    var d = document.createElement("span"); d.className = "punto"; d.style.background = MAP_COLORS[k];
    var t = document.createElement("span"); t.textContent = MAP_LABELS[k];
    s.appendChild(d); s.appendChild(t); box.appendChild(s);
  });
  var r = document.createElement("span"); r.className = "ley"; r.textContent = "\\u25b2 robot \\u00b7 \\u25cb cerrada \\u00b7 \\u25cf pendiente";
  box.appendChild(r);
}
function select(id) {
  selected = id; redraw();
  var inc = incidents.filter(function (i) { return i.id === id; })[0];
  if (!inc) { $("detalle").hidden = true; return; }
  $("detalle").hidden = false;
  var lines = [mapLabel(inc.categoria) + ((typeof inc.confianza === "number") ? " (" + Math.round(inc.confianza * 100) + " %)" : ""),
    "Motivo: " + (inc.motivo || "-") + " \\u00b7 Bah\\u00eda: " + (inc.estacion || "-"),
    "Detectada: " + hora(inc.hora) + " \\u00b7 Estado: " + (inc.estado || "-") + (inc.cerrada ? " (" + hora(inc.cerrada) + ")" : ""),
    inc.posicion ? "Posici\\u00f3n: x " + inc.posicion.x_cm + " cm, y " + inc.posicion.y_cm + " cm (" + inc.posicion.fuente + ")" : "Sin posici\\u00f3n",
    inc.nota ? "Nota: " + inc.nota : ""];
  var box = $("det_txt"); while (box.firstChild) { box.removeChild(box.firstChild); }
  lines.forEach(function (l) { if (l) { var p = document.createElement("div"); p.textContent = l; box.appendChild(p); } });
  $("det_botones").hidden = inc.estado !== "pendiente";
  $("det_res").textContent = "";
  $("det_foto").hidden = true; $("det_sinfoto").textContent = inc.con_foto ? "Cargando foto..." : "Sin foto";
  if (photoUrl) { URL.revokeObjectURL(photoUrl); photoUrl = null; }
  if (inc.con_foto) {
    call("GET", "/api/mapa/foto?id=" + encodeURIComponent(inc.id)).then(function (r) {
      if (!r.ok) { throw new Error(String(r.status)); }
      return r.blob();
    }).then(function (b) {
      if (selected !== id) { return; }
      photoUrl = URL.createObjectURL(b); $("det_foto").src = photoUrl; $("det_foto").hidden = false; $("det_sinfoto").textContent = "";
    }, function () { $("det_sinfoto").textContent = "La foto no est\\u00e1 disponible."; });
  }
}
function closeIncident(status) {
  if (!selected) { return; }
  var label = status === "retirada" ? "retirada" : "descartada";
  if (!window.confirm("\\u00bfMarcar la incidencia como " + label + "? No se puede deshacer.")) { return; }
  call("POST", "/api/mapa/estado", { id: selected, estado: status }).then(function (r) { return r.json(); }).then(function (d) {
    $("det_res").textContent = d.accepted ? "Marcada como " + label + "." : "No se pudo: " + (d.reason || "-");
    loadIncidents();
  }, function () { $("det_res").textContent = "No se pudo enviar."; });
}
function download(path, name) {
  call("GET", path).then(function (r) { if (!r.ok) { throw new Error(); } return r.blob(); }).then(function (b) {
    var a = document.createElement("a"); a.href = URL.createObjectURL(b); a.download = name;
    document.body.appendChild(a); a.click(); setTimeout(function () { URL.revokeObjectURL(a.href); a.remove(); }, 1000);
  }, function () { window.alert("No se pudo exportar."); });
}
function loadIncidents() {
  call("GET", "/api/mapa/incidencias").then(function (r) { return r.json(); }).then(function (d) {
    incidents = Array.isArray(d.incidencias) ? d.incidencias : []; redraw();
    if (selected) { var still = incidents.filter(function (i) { return i.id === selected; })[0]; if (still) { select(selected); } }
  }, function () {});
}
function pollPose() {
  call("GET", "/api/estado").then(function (r) { return r.json(); }).then(function (s) {
    var p = s && s.pose;
    if (p && typeof p.x_cm === "number") {
      pose = p;
      var last = trail[trail.length - 1];
      if (!last || Math.abs(last[0] - p.x_cm) + Math.abs(last[1] - p.y_cm) > 1) { trail.push([p.x_cm, p.y_cm]); if (trail.length > 400) { trail.shift(); } }
      $("pose_txt").textContent = "Robot: x " + p.x_cm + " cm, y " + p.y_cm + " cm (" + p.source + ") \\u00b7 " + (s.phase_label || "");
    } else { $("pose_txt").textContent = "Posici\\u00f3n del robot: no disponible (sin odometr\\u00eda); las incidencias se sit\\u00faan en su bah\\u00eda."; }
    redraw();
  }, function () { $("pose_txt").textContent = "Sin conexi\\u00f3n con el robot."; });
}
$("f_pend").addEventListener("click", function () { onlyOpen = true; $("f_pend").className = "sel"; $("f_todas").className = ""; redraw(); });
$("f_todas").addEventListener("click", function () { onlyOpen = false; $("f_todas").className = "sel"; $("f_pend").className = ""; redraw(); });
$("b_ret").addEventListener("click", function () { closeIncident("retirada"); });
$("b_desc").addEventListener("click", function () { closeIncident("descartada"); });
$("csv").addEventListener("click", function () { download("/api/mapa/exportar.csv", "incidencias.csv"); });
$("geo").addEventListener("click", function () { download("/api/mapa/exportar.geojson", "incidencias.geojson"); });
legend();
call("GET", "/api/mapa").then(function (r) { if (r.status === 403) { $("sub").textContent = "Clave no v\\u00e1lida: abrid el mapa desde el enlace del panel."; } return r.json(); })
  .then(function (d) { track = d && d.pista ? d.pista : null; redraw(); }, function () {});
loadIncidents(); pollPose();
setInterval(pollPose, 1000); setInterval(loadIncidents, 3000);
</script>
</body>
</html>
""".replace("__MAP_DRAW_JS__", MAP_DRAW_JS)
