"""Página única de la app de incidencias (``PAGE_HTML``): móvil, español, sin recursos externos."""

from __future__ import annotations

from robotica.incident_app_script import SCRIPT_JS

_CSS = """
*{box-sizing:border-box}
body{margin:0;font:16px/1.4 system-ui,sans-serif;background:#f4f6f8;color:#1b1b1b}
header{position:sticky;top:0;z-index:2;background:#0d47a1;color:#fff;padding:10px 14px}
header h1{margin:0;font-size:1.15rem}
.status{display:flex;gap:8px;align-items:center;font-size:.9rem}
#stats{font-size:.85rem;flex-wrap:wrap;margin-top:2px}
#stats .warn{background:#ffb300;color:#000;border-radius:10px;padding:1px 8px;font-weight:700}
.dot{width:12px;height:12px;border-radius:50%;display:inline-block}
.dot.on{background:#66bb6a}.dot.off{background:#ef5350}
main{padding:10px;max-width:760px;margin:0 auto}
#alert{display:block;width:100%;background:#d32f2f;color:#fff;border:0;border-radius:8px;padding:14px;
 font-size:1.05rem;font-weight:700;margin-bottom:10px}
#msg{background:#fff3cd;border:1px solid #e0b100;border-radius:8px;padding:10px;margin:8px 0}
#map{width:100%;height:auto;max-height:55vh;background:#fff;border:1px solid #cfd8dc;border-radius:8px}
.note{font-size:.8rem;color:#555;margin:4px 0 10px}
#tabs{display:flex;gap:6px;overflow-x:auto;margin:8px 0}
.tab{flex:0 0 auto;border:1px solid #90a4ae;background:#fff;border-radius:18px;padding:8px 14px;font-size:.95rem}
.tab.sel{background:#0d47a1;color:#fff;border-color:#0d47a1}
.row{display:block;width:100%;text-align:left;background:#fff;border:1px solid #cfd8dc;
 border-left:8px solid #999;border-radius:8px;padding:10px;margin:6px 0;font-size:1rem}
.row small{display:block;color:#555}
.badge{margin-left:8px;font-size:.8rem;background:#eceff1;border-radius:10px;padding:2px 8px}
.card{background:#fff;border:1px solid #cfd8dc;border-radius:8px;padding:10px;margin:8px 0}
.card h3{margin:.2rem 0 .4rem;font-size:1rem}
.kv{margin:.2rem 0}.report{white-space:pre-wrap;background:#f4f6f8;border-radius:6px;padding:8px}
.photo{width:100%;max-height:50vh;object-fit:contain;background:#000;border-radius:8px}
textarea{width:100%;min-height:64px;font:inherit;margin-bottom:8px}
.btn{display:block;width:100%;border:0;border-radius:8px;padding:14px;margin:6px 0;font-size:1rem;color:#fff;font-weight:600}
.btn.blue{background:#1565c0}.btn.green{background:#2e7d32}.btn.grey{background:#546e7a}
.btn.small{padding:8px;width:auto;display:inline-block}
button:focus-visible,g:focus-visible,textarea:focus-visible{outline:3px solid #ffb300;outline-offset:2px}
#login{padding:24px;text-align:center;font-size:1.1rem}
[hidden]{display:none!important}
"""

_BODY = """
<header>
 <h1 id="hello">App de incidencias</h1>
 <div class="status"><span id="count"></span><span class="dot off" id="dot"></span><span id="dottext">Sin conexión</span></div>
 <div class="status" id="stats" aria-live="polite"></div>
</header>
<main>
 <p id="login" role="alert"><span id="logintext">Abre el enlace con tu clave personal (?clave=...)</span></p>
 <div id="app" hidden>
  <button id="alert" type="button" hidden></button>
  <p id="msg" role="alert" hidden></p>
  <p id="more" class="note" hidden></p>
  <svg id="map" role="img" aria-label="Mapa de la zona con las incidencias" viewBox="0 0 400 300"></svg>
  <p class="note">Posición estimada por odometría. Rojo: nueva. Ámbar: aviso recibido. Verde: recogida.
   Gris: descartada. Borde negro grueso: asignada a ti. «?»: dudosa. Triángulo azul: robot. Mapa de búsqueda: gris claro libre, gris oscuro ocupado,
   cruz morada objetivo.</p>
  <div id="tabs" role="group" aria-label="Filtros"></div>
  <p id="empty" hidden>No hay incidencias en este filtro.</p>
  <div id="list"></div>
  <article id="detail" hidden aria-live="polite"></article>
 </div>
</main>
"""

PAGE_HTML = (
    '<!DOCTYPE html>\n<html lang="es">\n<head>\n<meta charset="utf-8">\n'
    '<meta name="viewport" content="width=device-width, initial-scale=1">\n'
    '<meta name="referrer" content="no-referrer">\n<title>Incidencias de limpieza</title>\n'
    f"<style>{_CSS}</style>\n</head>\n<body>{_BODY}<script>{SCRIPT_JS}</script>\n</body>\n</html>\n"
)
