"""Página única del panel web de H3: HTML, CSS y JS embebidos, sin dependencias.

Los datos del robot se escriben siempre con ``textContent`` (nunca con HTML
interpretado) para evitar XSS. El token llega por ``?clave=...``, se guarda en
memoria y en ``sessionStorage`` de la pestaña (para sobrevivir a una recarga) y se envía
en la cabecera ``X-Panel-Token``.
"""

PAGE_HTML = """<!DOCTYPE html>
<html lang="es">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Panel Von Doom - X</title>
<style>
*{box-sizing:border-box}
[hidden]{display:none!important}
body{margin:0;padding:0 14px 210px;background:#f5f3ee;color:#141414;font-family:system-ui,-apple-system,"Segoe UI",Roboto,"Helvetica Neue",Arial,sans-serif;font-size:17px;line-height:1.35}
h1,h2,.h4_tit,.sec_tit,#hora_g,#fase_g,#off_estado,#vel_valor,#pausa_motivo,#inicio,#parada,#botonera button,#reiniciar,#seguir,#sortear,#rearmar,.modo_btn,#rampa_caja,#revisada_caja,#enlace,#oculta,#sim,.et{font-family:"Bebas Neue","Oswald","Roboto Condensed","Arial Narrow",sans-serif-condensed,Impact,sans-serif;font-stretch:condensed;text-transform:uppercase}
h1{font-size:68px;line-height:.9;letter-spacing:.01em;font-weight:900;color:#141414;margin:18px 4px 6px}
h1 small{display:block;font-size:15px;line-height:1.2;letter-spacing:.16em;color:#55555c;font-weight:700;margin-top:8px}
button small{display:block;font-size:13px;line-height:1.2;letter-spacing:.02em;font-weight:600;text-transform:none;margin-top:2px;font-family:system-ui,-apple-system,"Segoe UI",Roboto,Arial,sans-serif;font-stretch:normal}
.mi{display:block;font-size:28px;line-height:1.1;margin-bottom:2px;text-transform:none}
.sec_tit{font-size:20px;letter-spacing:.06em;font-weight:700;color:#55555c;margin:22px 4px 2px}
.rejilla{display:grid;grid-template-columns:1fr 1fr;gap:12px;margin:12px 0}
.caja{border-radius:24px;padding:16px 18px;margin:12px 0;background:#fff;min-width:0}
.rejilla .caja{margin:0}
.t_ancho{grid-column:1 / 3}
.t_lila{background:#b9a6ff}
.t_rosa{background:#ff9ad5}
.caja h2{font-size:22px;letter-spacing:.04em;font-weight:700;margin:0 0 8px;color:#141414}
.valor{font-size:22px;font-weight:800;word-break:break-word}
.peq{font-size:14px;color:#26262c;word-break:break-word}
.ok{background:#cdeedb;box-shadow:inset 0 0 0 2px #2e9b57}
.aviso{background:#fff0b3;box-shadow:inset 0 0 0 2px #e69a00}
.mal{background:#ffd9d2;box-shadow:inset 0 0 0 4px #d9352b}
#fin_prueba{display:none;background:#141414;color:#fff;padding:16px;font-size:30px;font-weight:700;text-align:center;border-radius:24px;margin:12px 0}
#fin_prueba .peq{color:#fff;font-size:16px;font-weight:400;margin-top:6px}
#enlace{display:none;background:#b00020;color:#fff;padding:16px;font-size:26px;font-weight:700;text-align:center;border-radius:24px;margin:12px 0;text-transform:none}
#enlace .peq{color:#fff}
#cab{position:relative;margin:12px 0;padding:20px 22px;border-radius:28px;text-align:left;color:#141414;background:#b9a6ff}
#cab.f_ok{background:#8fd6a8}
#cab.f_aviso{background:#ffd84d}
#cab.f_mal{background:#ff6a3d}
.peq.f_mal{color:#b3261e;font-weight:600}
.et{font-size:15px;letter-spacing:.12em;font-weight:700}
#hora_g{font-size:62px;font-weight:700;line-height:1;letter-spacing:.01em}
#fase_g{font-size:32px;letter-spacing:.04em;font-weight:700;margin-top:8px;word-break:break-word}
#cab .valor{font-size:18px;font-weight:700}
#cab .peq{color:#141414;margin-top:4px}
#parada_barra{position:fixed;left:0;right:0;bottom:0;z-index:50;padding:8px 14px calc(10px + env(safe-area-inset-bottom));background:linear-gradient(to top,#f5f3ee 80%,rgba(245,243,238,0))}
#parada_ayuda{font-size:12px;font-weight:700;text-align:center;color:#55555c;margin-top:4px}
#latido_fijo{font-family:ui-monospace,SFMono-Regular,Menlo,Consolas,monospace;font-size:13px;font-weight:700;padding:5px 10px;margin-bottom:6px;border-radius:999px;text-align:center;background:#fff}
#latido_fijo.ok{background:#cdeedb;color:#0a4d21;box-shadow:inset 0 0 0 2px #2e9b57}
#latido_fijo.mal{background:#ffd9d2;color:#8a0018;box-shadow:inset 0 0 0 2px #d9352b}
#parada{display:block;width:100%;min-height:96px;font-size:48px;font-weight:700;letter-spacing:.08em;background:#d9352b;color:#fff;border:0;border-radius:28px;box-shadow:0 6px 20px rgba(217,53,43,.45)}
#parada:active{background:#8a0000}
#inicio_motivo{min-height:1.4em;font-size:14px;color:#6a4400;margin:2px 4px;font-weight:600;text-transform:none}
#botonera{display:grid;grid-template-columns:1fr 1fr;gap:12px;margin:12px 0}
#botonera button{min-height:72px;font-size:26px;font-weight:700;border:0;border-radius:28px;letter-spacing:.05em}
#inicio{grid-column:1 / 3;min-height:92px;font-size:34px;border-radius:999px;background:#141414;color:#fff}
#pausa{background:#ebe9e4;color:#141414}
#examinar{background:#2f6bff;color:#fff}
#terminar{grid-column:1 / 3;background:#ebe9e4;color:#141414}
#reloj_aviso,#api_previa{font-weight:700;color:#8a0018}
#botonera button:disabled{background:#e4e1da;color:#55555c}
#botonera_motivo{grid-column:1 / 3}
#inicio_motivo{grid-column:1 / 3}
#h4_caja{margin:12px 0;display:grid;gap:12px}
#pausa_motivo{font-size:28px;font-weight:700;letter-spacing:.04em;padding:12px;border-radius:24px;background:#ffd84d;color:#141414;border:3px solid #141414;text-align:center}
.h4_grupo{border-radius:24px;padding:16px}
#modo_caja{background:#b9a6ff}
#vel_caja{background:#ffd84d}
.h4_tit{font-size:22px;font-weight:700;color:#141414;margin-bottom:8px;letter-spacing:.05em}
.h4_fila{display:flex;gap:8px;align-items:stretch}
.h4_fila button{flex:1;min-height:64px;font-size:20px;font-weight:800;border:3px solid #141414;border-radius:20px;background:#fff;color:#141414}
.h4_fila button.sel{background:#141414;color:#fff}
#modo_caja .h4_fila{display:grid;grid-template-columns:1fr 1fr}
#modo_caja .modo_btn{border-radius:24px;padding:10px 6px;border-width:0}
#modo_caja .modo_btn[data-modo="LINEA"]{background:#8fd6a8}
#modo_caja .modo_btn[data-modo="RAMPA"]{background:#ffd84d}
#modo_caja .modo_btn[data-modo="RECTO"]{background:#ff9ad5}
#modo_caja .modo_btn[data-modo="SORTEAR"]{background:#9db8ff}
#modo_caja .modo_btn.sel{background:#141414;color:#fff;box-shadow:0 0 0 4px #fff}
#modo_caja .modo_btn:disabled{opacity:.55}
.h4_fila button:disabled{border-color:#8d8d93;color:#4a4a52;background:#ebe9e4}
#vel_valor{flex:2;display:flex;align-items:center;justify-content:center;font-size:42px;font-weight:700;min-height:64px}
#vel_rango{width:100%;min-height:48px;margin-top:6px;accent-color:#141414}
#vel_auto{margin-top:6px;padding:8px;border-radius:14px;background:#fff;color:#141414;font-weight:800}
#reiniciar{display:block;width:100%;min-height:64px;font-size:20px;font-weight:800;border:0;border-radius:999px;background:#ebe9e4;color:#141414}
#reiniciar:disabled{background:#e4e1da;color:#55555c}
[data-armado]{background:#ffb000!important;color:#141414!important;box-shadow:0 0 0 4px #141414!important}
button:focus-visible,input:focus-visible{outline:4px solid #141414;outline-offset:3px}
#obst_caja{display:none;background:#ffd84d;border-radius:24px;padding:16px;margin:12px 0;box-shadow:inset 0 0 0 4px #141414}
#obst_caja h2{font-size:24px;color:#141414}
#obst_foto,.miniatura{display:block;max-width:100%;height:auto;border-radius:16px;background:#e4e1da}
.miniatura{width:96px;min-height:48px;float:left;margin:0 10px 6px 0}
#obst_botones{display:grid;grid-template-columns:1fr 1fr;gap:12px;margin-top:10px}
#obst_botones button{min-height:72px;font-size:20px;font-weight:800;border:0;border-radius:999px;color:#fff}
#seguir{background:#141414}
#sortear{background:#2f6bff}
#obst_botones button{padding:8px 6px}
#c_offline{border-radius:24px;padding:16px 18px;margin:12px 0;background:#ebe9e4}
#c_offline.ok{background:#cdeedb;box-shadow:inset 0 0 0 2px #2e9b57}
#c_offline.mal{background:#ffd9d2;box-shadow:inset 0 0 0 4px #d9352b}
#c_offline h2{font-size:22px;font-weight:700;letter-spacing:.04em;margin:0 0 6px}
#off_estado{font-size:36px;font-weight:700;letter-spacing:.03em}
#off_enlace_banner{display:none;background:#b00020;color:#fff;border-radius:16px;padding:12px;margin:8px 0;font-weight:700}
#off_enlace_banner.vuelto{background:#8a5a00}
#off_foto{max-width:100%;height:auto;border-radius:16px;display:block;margin-top:6px}
#lista_off,#lista_off_enlace,#lista_examenes{margin:4px 0 0;padding-left:20px}
#lista_examenes{padding-left:0;list-style:none}
#lista_examenes li{border-top:1px solid #ebe9e4;padding:10px 0;overflow:hidden}
.off_fotos_tit{margin-top:12px;font-weight:800;font-size:15px;color:#141414}
#off_fotos{margin:4px 0}
.wifi{display:inline-block;font-size:12px;font-weight:800;letter-spacing:.04em;padding:2px 10px;border-radius:999px;margin-left:6px;vertical-align:middle;text-transform:uppercase;font-family:system-ui,-apple-system,"Segoe UI",Roboto,Arial,sans-serif}
.wifi_ok{background:#8fd6a8;color:#0a3a1c}
.wifi_no{background:#ff6a3d;color:#141414}
.wifi_q{background:#ebe9e4;color:#3d3d45}
#c_sensores{background:#8fd6a8}
#c_sensores .peq{color:#141414}
#s_dist{font-size:30px;font-weight:800}
.sens3{display:grid;grid-template-columns:1fr 1fr 1fr;gap:8px;margin:8px 0}
.sens3 div{background:#fff;border-radius:16px;padding:10px 4px;text-align:center;font-weight:700;border:3px solid transparent}
.sens3 .LINE{border-color:#141414}.sens3 .MARK{border-color:#e69a00;background:#fff4d6}.sens3 .INVALID{border-color:#d9352b}
#barra_obst{height:16px;border-radius:8px;background:#fff;overflow:hidden;margin:6px 0}
#barra_obst_in{height:100%;width:0;background:#141414}
#barra_obst.si #barra_obst_in{background:#d9352b}
#obst_si_no{font-weight:800}
#fases{display:flex;flex-wrap:wrap;gap:6px;list-style:none;margin:6px 0;padding:0}
#fases li{flex:1 1 30%;min-width:96px;border-radius:14px;padding:8px 6px;background:#f5f3ee;font-size:13px;text-align:center;border:3px solid transparent}
#fases li.actual{border-color:#2f6bff;background:#2f6bff;color:#fff;font-weight:800}
#fases li.actual .peq{color:#fff}
#fases li.hecha{background:#cdeedb}
#c_supervisor{display:none}
#c_supervisor input[type=text]{width:100%;min-height:48px;font-size:18px;padding:6px 12px;border:2px solid #141414;border-radius:14px;margin:6px 0}
#rearmar{display:block;width:100%;min-height:64px;font-size:20px;font-weight:800;background:#b00020;color:#fff;border:0;border-radius:999px}
#rearmar:disabled{background:#e4e1da;color:#55555c}
#foto{display:block;max-width:100%;height:auto;border-radius:16px}
#lista_inc,#lista_ev,#lista_misiones{margin:0;padding-left:20px}
.btn_informe{margin-left:8px;padding:10px 14px;min-height:48px;font-size:14px;font-weight:700;background:#141414;color:#fff;border:0;border-radius:999px;cursor:pointer}
#oculta{display:none;background:#8a4300;color:#fff;padding:14px;font-size:26px;font-weight:700;text-align:center;border-radius:24px;margin:12px 0}
#revisada_caja{display:none;background:#b00020;color:#fff;border-radius:24px;padding:16px;margin:12px 0;font-size:24px;font-weight:700}
#revisada_caja .peq{color:#fff;text-transform:none}
#revisada{text-transform:none}
#rampa_caja{display:none;background:#ffd84d;color:#141414;border-radius:24px;padding:16px;margin:12px 0;font-size:24px;font-weight:700;box-shadow:inset 0 0 0 4px #141414}
#rampa_caja .peq{color:#141414;text-transform:none}
#rampa{display:block;width:100%;min-height:80px;margin-top:10px;font-size:30px;font-weight:700;letter-spacing:.05em;background:#141414;color:#fff;border:0;border-radius:999px}
#revisada{display:block;width:100%;min-height:64px;margin-top:10px;font-size:22px;font-weight:700;background:#fff;color:#8a0018;border:0;border-radius:999px}
#frec.ok{color:#0a5a28;box-shadow:none;background:transparent}#frec.mal{color:#b00020;box-shadow:none;background:transparent}
#bateria_baja,#avisos{color:#8a3a00;font-weight:700}
#api_error{color:#8a0018;font-weight:700;font-size:17px;margin-bottom:6px}
#sello_aviso{color:#8a0018;font-weight:700;font-size:18px}
#sim{background:#8a4300;color:#fff;padding:10px;font-size:22px;font-weight:700;text-align:center;border-radius:24px;margin:12px 0;border:3px dashed #fff}
#patrulla_tabla{width:100%;border-collapse:collapse;margin-top:8px;font-size:14px}
#patrulla_tabla th{font-size:11px;letter-spacing:.1em;text-transform:uppercase;text-align:left;color:#4a4a52;padding:4px 6px}
#patrulla_tabla td{padding:6px;border-top:1px solid #ebe9e4;word-break:break-word}
#patrulla_tabla tr.p_ok td:nth-child(3){color:#0a5a28;font-weight:700}
#patrulla_tabla tr.p_inc td:nth-child(3){color:#b00020;font-weight:700}
#vistas_caja{margin:4px 0 8px}
#vistas_caja .conm{display:flex;gap:8px;margin:6px 0}
#vistas_caja button{flex:1;min-height:48px;font-size:17px;font-weight:700;border:2px solid #141414;border-radius:999px;background:#fff;color:#141414}
#vistas_caja button[aria-pressed="true"]{background:#141414;color:#fff}
#vistas_caja button:disabled{border-color:#8a8a92;color:#4a4a52;background:#ebe9e4}
#vistas_caja button[aria-pressed="true"]:disabled{background:#4a4a52;color:#fff}
.car{clear:both;margin:8px 0 0;padding:10px;background:#f5f3ee;border-radius:20px}
.car_cab{display:flex;align-items:center;gap:8px}
.car_cab button{min-width:52px;min-height:52px;font-size:28px;font-weight:700;border:0;border-radius:999px;background:#141414;color:#fff}
.car_pose{flex:1;text-align:center;font-weight:700;word-break:break-word}
.car_foto{margin:6px 0;min-height:120px;border-radius:16px;background:#e4e1da;touch-action:pan-y}
.car_foto img{display:block;max-width:100%;height:auto;margin:0 auto;border-radius:16px}
.car_ref{display:inline-block;font-size:12px;font-weight:700;padding:2px 10px;border-radius:999px;background:#2f6bff;color:#fff}
.car_wifi{margin-left:0;margin-right:6px}
.car_pts{display:flex;justify-content:center;gap:2px}
.car_pts button{width:28px;height:28px;border:0;background:transparent;padding:0;position:relative}
.car_pts button::after{content:"";position:absolute;left:8px;top:8px;width:12px;height:12px;border-radius:50%;background:#8a8a92}
.car_pts button.actual::after{background:#141414;box-shadow:0 0 0 2px #fff,0 0 0 4px #141414}
#msg{min-height:1.4em;font-size:15px;color:#5c3d00;font-weight:600;margin:6px 4px}
.diag .caja{padding:12px 16px;border-radius:20px}
.diag .caja h2{font-size:17px;color:#55555c}
.diag .peq{font-size:13px}
.diag .valor{font-size:17px}
#mapa_copiar{margin-top:8px;min-height:48px;border:0;border-radius:999px;padding:8px 16px;font-size:15px;font-weight:700;background:#ebe9e4;color:#141414}
@media (max-width:360px){#hora_g{font-size:50px}#parada{font-size:40px}}
/* Tema Von Doom (16-dic): estilo bento de la referencia UI/UX con la paleta de Dr. Doom
   (verde capa, acero de armadura, latón). Solo apariencia: ids, textos y comportamiento intactos.
   Los colores de estado (OK/aviso/fallo, PARADA, ENLACE) no cambian. */
:root{--fondo:#f0f1ed;--tinta:#121814;--verde:#1f4d2b;--verde_os:#0e2415;--verde_cl:#a8cfb1;--acero:#c5cbd1;--acero_cl:#e2e5e7;--acero_os:#363c42;--laton:#d6b35a;--gris_txt:#5a6066}
html,body{overflow-x:hidden}
body{background:var(--fondo);color:var(--tinta);-webkit-font-smoothing:antialiased;text-rendering:optimizeLegibility}
h1,#hora_g,#vel_valor,#fase_g,#pausa_motivo,#off_estado,#parada{font-family:Impact,"Bebas Neue","Oswald","Roboto Condensed","Arial Narrow",sans-serif-condensed,sans-serif;font-weight:400;font-stretch:condensed}
h1{display:inline-block;white-space:nowrap;font-size:min(124px,25vw);line-height:.86;letter-spacing:-.01em;color:var(--verde_os);text-shadow:none;transform:scaleX(.62);transform-origin:left top;margin:20px 2px 0}
h1 small{transform:scaleX(1.6129);transform-origin:left top;font-family:system-ui,-apple-system,"Segoe UI",Roboto,Arial,sans-serif;font-stretch:normal;text-transform:none;font-size:16px;font-weight:500;letter-spacing:0;color:var(--gris_txt);border-top:0;padding-top:0;margin:10px 0 6px}
#hora_g,#vel_valor,#s_dist,#off_estado,.valor,#latido_fijo,#fases li,.sens3 div{font-variant-numeric:tabular-nums}
#hora_g{display:inline-block;font-size:104px;line-height:.9;letter-spacing:0;transform:scaleX(.7);transform-origin:left top;margin:4px 0 -4px}
#fase_g{font-size:40px;letter-spacing:.01em;line-height:1;margin-top:6px}
.et,.sec_tit,.h4_tit,.caja h2,#c_offline h2,.off_fotos_tit{font-family:system-ui,-apple-system,"Segoe UI",Roboto,Arial,sans-serif;font-stretch:normal;text-transform:none;font-size:15px;font-weight:700;letter-spacing:.01em;color:var(--tinta)}
.caja h2,#c_offline h2{display:block;margin:0 0 8px}
.caja h2::before,#c_offline h2::before{content:none}
.et{color:var(--gris_txt);font-weight:600}
.h4_tit{display:flex;align-items:center;gap:8px;letter-spacing:.06em;margin:0 2px 10px}
.sec_tit{font-size:18px;margin:30px 4px 8px;padding-top:0;border-top:0}
.caja{background:#fff;border-radius:22px;box-shadow:none}
.caja.ok,#c_offline.ok{box-shadow:inset 0 0 0 2px #2e9b57}
.caja.aviso{box-shadow:inset 0 0 0 2px #e69a00}
.caja.mal,#c_offline.mal{box-shadow:inset 0 0 0 4px #d9352b}
.t_lila{background:var(--acero)}
.t_rosa{background:var(--laton)}
#c_sensores{background:var(--verde_cl)}
#c_offline{background:var(--acero_cl);border-radius:22px}
.valor{letter-spacing:-.01em;line-height:1.15}
#cab{background:var(--acero);border-radius:26px;padding:20px 22px 22px;box-shadow:none}
#sim{display:block;width:fit-content;margin:6px 0 10px;padding:8px 16px;border:0;border-radius:999px;background:var(--acero_os);color:#fff;font-family:system-ui,-apple-system,"Segoe UI",Roboto,Arial,sans-serif;font-stretch:normal;font-size:15px;font-weight:700;text-transform:none}
#enlace,#fin_prueba,#oculta,#revisada_caja,#rampa_caja,#obst_caja{border-radius:22px}
#botonera button,#reiniciar,#rearmar,#rampa,#revisada,#obst_botones button,.modo_btn,#vistas_caja button{font-family:system-ui,-apple-system,"Segoe UI",Roboto,Arial,sans-serif;font-stretch:normal;letter-spacing:.02em}
#botonera button{font-size:22px;font-weight:700;border-radius:18px}
button small{font-weight:500;opacity:.85}
#inicio{min-height:86px;font-size:26px;border-radius:18px;background:var(--verde_os);color:#fff;box-shadow:0 10px 22px -12px rgba(14,36,21,.7)}
#inicio:disabled{box-shadow:none}
#pausa,#terminar{background:var(--acero_cl);color:var(--tinta)}
#examinar{background:var(--acero_os);color:#fff}
#botonera button:disabled,#reiniciar:disabled,#rearmar:disabled{background:#e6e8e6;color:#6f757b}
#reiniciar{border-radius:18px;font-size:20px;background:var(--acero_cl);color:var(--tinta)}
#rearmar,#rampa,#revisada,#obst_botones button{border-radius:18px}
#seguir,.btn_informe,.car_cab button{background:var(--verde_os)}
#sortear{background:var(--acero_os)}
#modo_caja{background:transparent;padding:0}
#modo_caja .h4_tit,#modo_caja .peq{color:var(--tinta)}
#modo_caja .h4_fila{gap:10px}
#modo_caja .modo_btn{display:flex;flex-direction:column;align-items:center;justify-content:center;min-height:124px;padding:14px 8px;border:0;border-radius:22px;font-size:18px;font-weight:700;box-shadow:none}
#modo_caja .modo_btn .mi{font-size:40px;margin-bottom:6px}
#modo_caja .modo_btn[data-modo="LINEA"]{background:var(--verde);color:#fff}
#modo_caja .modo_btn[data-modo="RAMPA"]{background:var(--laton);color:var(--tinta)}
#modo_caja .modo_btn[data-modo="RECTO"]{background:var(--acero);color:var(--tinta)}
#modo_caja .modo_btn[data-modo="SORTEAR"]{background:var(--acero_os);color:#fff}
#modo_caja .modo_btn.sel{background:var(--verde_os);color:#fff;box-shadow:0 0 0 3px var(--fondo),0 0 0 7px var(--laton)}
#modo_caja .modo_btn:disabled{opacity:.5}
#vel_caja{background:var(--acero_cl);border-radius:22px;padding:18px}
#vel_caja .h4_fila button{border:0;border-radius:18px;background:#fff;color:var(--tinta);font-size:30px;min-height:72px}
#vel_valor{font-size:72px;letter-spacing:0;transform:scaleX(.75)}
#vel_rango{accent-color:var(--verde)}
#pausa_motivo{font-size:36px;letter-spacing:.02em;border:0;border-radius:22px;background:var(--laton);color:var(--tinta)}
#off_estado{font-size:40px;letter-spacing:.01em}
.sens3 div{border-radius:14px}
#fases li{border-radius:999px;font-weight:700;background:var(--acero_cl)}
#fases li.actual{background:var(--verde);border-color:var(--verde)}
.car_ref{background:var(--verde)}
#parada_barra{background:linear-gradient(to top,var(--fondo) 80%,rgba(240,241,237,0));backdrop-filter:blur(6px);-webkit-backdrop-filter:blur(6px)}
#parada{font-size:58px;letter-spacing:.06em;border-radius:22px;box-shadow:0 12px 26px -10px rgba(217,53,43,.7),inset 0 -4px 0 rgba(0,0,0,.18)}
#lista_examenes li,#patrulla_tabla td{border-top-color:rgba(18,24,20,.08)}
#msg{border-left:3px solid var(--verde);padding-left:10px}
#msg:empty{border-left-color:transparent}
#botonera button,#reiniciar,#rearmar,#rampa,#revisada,#obst_botones button,.h4_fila button,#vistas_caja button,.car_cab button,.btn_informe,#mapa_copiar,#parada{transition:transform .12s ease,box-shadow .2s ease,background-color .2s ease,color .2s ease;-webkit-tap-highlight-color:transparent;touch-action:manipulation}
#botonera button:active:not(:disabled),#reiniciar:active:not(:disabled),#rearmar:active:not(:disabled),#rampa:active,#revisada:active,#obst_botones button:active,.h4_fila button:active:not(:disabled),#vistas_caja button:active:not(:disabled),.car_cab button:active,#parada:active{transform:scale(.97)}
@media (prefers-reduced-motion:reduce){*{transition:none!important}}
@media (max-width:360px){#hora_g{font-size:84px}#parada{font-size:46px}#vel_valor{font-size:60px}}
</style>
</head>
<body>
<h1>VON DOOM - X<small>panel de la prueba H4</small></h1>
<div id="sim" role="status" hidden>SIMULACI&Oacute;N &mdash; no hay robot</div>
<div id="fin_prueba" role="status">PRUEBA TERMINADA<div class="peq">El programa del robot se ha cerrado y ha guardado las evidencias. Para otra prueba, l&aacute;ncelo de nuevo en la terminal.</div></div>
<div id="enlace" role="alert">ENLACE PERDIDO &mdash; la parada autom&aacute;tica est&aacute; prevista pero no confirmada. Use el interruptor de la HAT.<div class="peq" id="ultimo"></div></div>
<div id="oculta" role="alert"></div>
<div id="cab" role="status"><div class="et">Hora robot</div><div id="hora_g">-</div><div id="fase_g">-</div><div class="valor" id="ronda"></div><div class="peq" id="hora"></div><div class="peq" id="reloj_aviso" role="alert" hidden></div></div>
<div id="msg" aria-live="polite"></div>
<div id="botonera">
<button id="inicio" type="button" disabled>INICIO<br><small>empezar la prueba</small></button>
<button id="pausa" type="button" disabled>PAUSA<br><small>parar un momento; luego CONTINUAR</small></button>
<button id="examinar" type="button" disabled>EXAMINAR<br><small>foto + veredicto ahora</small></button>
<button id="terminar" type="button" hidden>FIN DE PRUEBA<br><small>parar todo, cerrar y guardar evidencias</small></button>
<div id="inicio_motivo" aria-live="polite">Esperando enlace con el robot...</div>
</div>
<div id="h4_caja" hidden>
<div id="pausa_motivo" role="status" aria-live="polite" hidden></div>
<div id="modo_caja" class="h4_grupo" role="group" aria-labelledby="modo_tit" hidden><div class="h4_tit" id="modo_tit"><span aria-hidden="true">🧭</span> MODO</div>
<div class="h4_fila"><button type="button" class="modo_btn" data-modo="LINEA" aria-pressed="false"><span class="mi" aria-hidden="true">🛣️</span>L&Iacute;NEA<br><small>sigue la cinta negra</small></button><button type="button" class="modo_btn" data-modo="RAMPA" aria-pressed="false"><span class="mi" aria-hidden="true">⛰️</span>RAMPA<br><small>recto; SUBIR al llegar</small></button><button type="button" class="modo_btn" data-modo="RECTO" aria-pressed="false"><span class="mi" aria-hidden="true">➡️</span>RECTO<br><small>recto, para ante obst&aacute;culos</small></button></div>
<div class="peq" id="modo_txt" aria-live="polite"></div></div>
<div id="vel_caja" class="h4_grupo" role="group" aria-labelledby="vel_tit" hidden><div class="h4_tit" id="vel_tit"><span aria-hidden="true">⚡</span> VELOCIDAD</div>
<div class="h4_fila"><button type="button" id="vel_menos" aria-label="Bajar velocidad 0,05">&minus;</button><div id="vel_valor" aria-live="polite">-</div><button type="button" id="vel_mas" aria-label="Subir velocidad 0,05">+</button></div>
<input type="range" id="vel_rango" min="0.2" max="1" step="0.05" value="0.4" aria-label="Velocidad">
<div id="vel_auto" role="status" hidden>Buscando la l&iacute;nea (velocidad m&iacute;nima)</div></div>
<button type="button" id="reiniciar" hidden>REINICIAR<br><small>empezar la misi&oacute;n de cero</small></button>
<div class="peq" id="h4_res" aria-live="polite"></div>
</div>
<div id="rampa_caja" role="alert"><span id="rampa_titulo">Parado ante algo: &iquest;es la rampa?</span><div class="peq" id="rampa_txt"></div><button id="rampa" type="button">ES UNA RAMPA: SUBIR<br><small>el robot sube recto con m&aacute;s potencia</small></button><div class="peq" id="rampa_res" aria-live="polite"></div></div>
<div id="revisada_caja" role="alert"><span id="revisada_titulo">INCIDENCIA ABIERTA: revisad la bah&iacute;a</span><div class="peq" id="revisada_hora"></div><button id="revisada" type="button">Incidencia revisada<br><small>la bah&iacute;a ya se revis&oacute; (no mueve el robot)</small></button><div class="peq" id="revisada_res" aria-live="polite"></div></div>
<div class="caja" id="c_parada"><h2>Estado de parada</h2><div class="valor" id="parada_estado">-</div><div class="peq" id="parada_det"></div></div>
<div class="caja" id="c_stopinfo" hidden><h2>Parada aplicada</h2><div class="valor" id="stop_ms"></div><div class="peq" id="stop_enlace"></div></div>
<div id="obst_caja" role="group" aria-labelledby="obst_titulo"><h2 id="obst_titulo">Obst&aacute;culo delante</h2>
<div aria-live="polite"><div class="valor" id="obst_estado">-</div></div>
<img id="obst_foto" alt="Foto del obst&aacute;culo" hidden>
<div class="peq" id="obst_local"></div><div class="peq" id="obst_api"></div>
<div id="obst_botones"><button id="seguir" type="button">QUIETO<br><small>esperar; sigue solo al quitarlo</small></button><button id="sortear" type="button" hidden>ESQUIVAR<br><small>rodear el obst&aacute;culo</small></button></div>
<div class="peq" id="obst_res" aria-live="polite"></div></div>
<div class="caja" id="c_supervisor"><h2>Supervisor sin armar</h2><div class="peq" id="sup_txt"></div>
<div id="rearm_form"><label for="rearm_nombre" class="peq">Su nombre (2-40 letras)</label><input id="rearm_nombre" type="text" maxlength="40" autocomplete="off">
<label class="peq" for="rearm_confirmo"><input id="rearm_confirmo" type="checkbox"> Zona despejada, interruptor de la HAT accesible y persona supervisando</label>
<button id="rearmar" type="button">REARMAR<br><small>desbloquear tras la parada (no mueve el robot)</small></button></div><div class="peq" id="rearm_res" aria-live="polite"></div></div>
<div class="caja" id="c_sensores"><h2>Sensores en vivo</h2>
<div class="valor" id="s_dist">-</div><div id="barra_obst"><div id="barra_obst_in"></div></div><div class="peq">Obst&aacute;culo: <span id="obst_si_no">-</span></div>
<div class="sens3" id="s_grises"><div id="s_g0">-</div><div id="s_g1">-</div><div id="s_g2">-</div></div>
<div class="peq" id="s_bat"></div><div class="peq" id="s_vel"></div></div>
<div class="caja" id="c_examenes"><h2>FOTOS CON WIFI &middot; Ex&aacute;menes</h2>
<div id="vistas_caja" role="group" aria-labelledby="vistas_tit" hidden><div class="peq" id="vistas_tit">Fotos por examen</div>
<div class="conm"><button type="button" id="vistas_frente" aria-pressed="false" aria-label="Fotos: solo frente">Fotos: Frente</button><button type="button" id="vistas_varias" aria-pressed="false" aria-label="Fotos: varias direcciones">Fotos: Varias</button></div>
<div class="peq" id="vistas_txt" aria-live="polite"></div></div>
<ol id="lista_examenes"></ol><div class="peq" id="ex_txt">Sin ex&aacute;menes con wifi</div><div class="peq">Las fotos sin wifi (al perderse el enlace o sin Internet) est&aacute;n abajo, en FOTOS SIN WIFI.</div></div>
<section id="c_offline" aria-labelledby="off_titulo"><h2 id="off_titulo">SIN CONEXI&Oacute;N &middot; Internet</h2>
<div id="off_estado" role="status" aria-live="polite">-</div><div class="peq" id="off_desde"></div>
<div id="off_enlace_banner" role="alert"><span id="off_enlace_txt"></span><ul id="lista_off_enlace"></ul></div>
<div class="peq" id="off_api"></div><div class="peq" id="off_local"></div>
<div class="peq">&Uacute;ltima foto tomada antes de perder la conexi&oacute;n:</div>
<img id="off_foto" alt="&Uacute;ltima foto antes de perder la conexi&oacute;n" hidden><div class="peq" id="off_foto_txt">Sin foto</div>
<div class="off_fotos_tit" id="off_fotos_tit">FOTOS SIN WIFI</div><div id="off_fotos"></div><div class="peq" id="off_fotos_txt">Ninguna foto tomada sin wifi</div>
<div class="peq">Eventos (el m&aacute;s reciente primero):</div><ol id="lista_off"></ol><div class="peq" id="off_ev_txt">Sin eventos</div></section>
<div class="rejilla">
<div class="caja" id="c_dist"><h2>Distancia</h2><div class="valor" id="dist">-</div><div class="peq" id="dist_det"></div></div>
<div class="caja t_lila"><h2>Decisi&oacute;n local</h2><div class="valor" id="dec">-</div><div class="peq" id="dec_det"></div></div>
<div class="caja t_rosa t_ancho"><h2>Misi&oacute;n</h2><div class="valor" id="fase">-</div><div class="peq" id="motivo"></div><div class="peq" id="mov"></div></div>
</div>
<div class="caja" id="c_api"><h2>API externa</h2><div class="peq" id="api_previa" hidden role="alert"></div><div class="peq" id="api_error" hidden role="alert"></div><div class="valor" id="api">-</div><div class="peq" id="api_det"></div></div>
<div class="caja" id="c_progreso"><h2>Progreso en la pista</h2><ol id="fases"></ol><div class="peq" id="prog_txt"></div></div>
<div class="diag">
<div class="sec_tit">Diagn&oacute;stico y registros</div>
<div class="caja" id="c_patrulla" hidden><h2>Patrulla</h2><div class="valor" id="pat_res">-</div><div class="peq" id="pat_det"></div><table id="patrulla_tabla"><thead><tr><th>Bah&iacute;a</th><th>Trayecto</th><th>Decisi&oacute;n</th><th>Inspecci&oacute;n</th></tr></thead><tbody id="patrulla_cuerpo"></tbody></table></div>
<div class="caja" id="c_vigilancia" hidden><h2>Vigilancia del suelo</h2><div class="valor" id="vig_res">-</div><div class="peq" id="vig_det"></div><div class="peq" id="vig_peligro"></div><div class="peq" id="vig_espera" hidden></div><div class="peq">Ojo: la cámara no protege ante bordes ni agua; solo los grises (precipicio) paran.</div><ol id="vig_lista"></ol></div>
<div class="caja" id="c_odometria" hidden><h2>Odometr&iacute;a</h2><div class="valor" id="odo_dist">-</div><div class="peq" id="odo_pos"></div><div class="peq" id="odo_aviso">Posici&oacute;n ESTIMADA sin encoders: la deriva crece con el recorrido</div></div>
<div class="caja" id="c_sello" hidden><h2>Sello de ejecuci&oacute;n</h2><div class="peq" id="sello_aviso" hidden></div><div class="peq" id="sello_txt"></div><div class="peq" id="sello_ensayo" hidden></div></div>
<div class="caja"><h2>Conexi&oacute;n robot</h2><div class="valor" id="con">-</div><div class="peq" id="evento"></div><div class="peq" id="bateria"></div><div class="peq" id="bateria_baja"></div><div class="peq" id="avisos"></div><div class="peq" id="intervalo_med"></div><div class="peq" id="frec">Actualizaci&oacute;n del estado: esperando datos...</div></div>
<div class="caja"><h2>Historial de eventos</h2><ol id="lista_ev"></ol><div class="peq" id="ev_txt">Sin eventos</div></div>
<div class="caja"><h2>&Uacute;ltima inspecci&oacute;n</h2><img id="foto" alt="Foto de la &uacute;ltima inspecci&oacute;n" hidden><div class="peq" id="foto_txt">Sin foto</div><div class="peq" id="foto_hora"></div></div>
<div class="caja"><h2>Incidencias</h2><ol id="lista_inc"></ol><div class="peq" id="inc_txt">Sin incidencias</div></div>
<div class="caja" id="mapa_caja" hidden><h2>Mapa de residuos</h2><svg id="mapa_mini" xmlns="http://www.w3.org/2000/svg" role="img" aria-label="Plano de la pista con el robot y los residuos" style="width:100%;height:auto;max-height:260px;background:#fafaf7;border-radius:12px;display:block"></svg>
<div class="peq" id="mapa_txt"></div><div class="peq">Para revisar y cerrar incidencias, abrid el mapa completo <b>en otro dispositivo</b> (aqu&iacute;, cambiar de pesta&ntilde;a para el robot).</div>
<button type="button" id="mapa_copiar">Copiar enlace del mapa</button><span class="peq" id="mapa_copiado"></span></div>
<div class="caja" id="c_misiones"><h2>Misiones anteriores</h2><ol id="lista_misiones"></ol><div class="peq" id="misiones_txt">Sin misiones anteriores</div></div>
</div>
<div id="parada_barra"><div id="latido_fijo" class="mal" role="status">Latido m&oacute;vil: esperando latidos...</div><button id="parada" type="button">PARADA</button><div id="parada_ayuda">parar el robot YA (luego REARMAR y CONTINUAR)</div></div>
<script>
"use strict";
// Sondeo cada 300 ms (antes 500): si una respuesta de la wifi se retrasa o se pierde, la siguiente
// sigue llegando antes de 1 s (en H3 un tramo llegó a 1229 ms con 500 ms). Como mucho 2 sondeos
// a la vez para no amontonar peticiones si la red va lenta.
var HEARTBEAT_MS = 250, POLL_MS = 300, LOST_MS = 1000, ROBOT_LINK_MS = 500, TIMEOUT_MS = 800, HIDDEN_NOTE_MS = 5000;
var MAX_POLLS_IN_FLIGHT = 2, pollsInFlight = 0, UPDATE_LIMIT_MS = 1000;
var token = new URLSearchParams(location.search).get("clave") || "";
// Recargar la página no debe dejar el panel sin token: se guarda en sessionStorage
// (solo esta pestaña; se borra al cerrarla). Nunca en almacenamiento persistente.
try {
  if (token) { sessionStorage.setItem("uax_clave", token); }
  else { token = sessionStorage.getItem("uax_clave") || ""; }
} catch (e) { /* almacenamiento bloqueado: el token sigue solo en memoria */ }
if (token && window.history && history.replaceState) { history.replaceState(null, "", location.pathname); }
var lastOk = Date.now(), lastDataTime = "sin datos", lost = false;
var beatOkAt = 0, stateOkAt = 0, instanceId = null, noteTimer = null;

function $(id) { return document.getElementById(id); }
function put(id, text) { $(id).textContent = (text === undefined || text === null || text === "") ? "-" : String(text); }
function mark(id, cls) { $(id).className = "caja " + cls; }

var tabId = randomId();
try {
  var nav = window.performance && performance.getEntriesByType && performance.getEntriesByType("navigation")[0];
  if (nav && nav.type === "reload") { tabId = sessionStorage.getItem("uax_tab") || tabId; }
  sessionStorage.setItem("uax_tab", tabId);
} catch (e) { /* Sin almacenamiento se conserva el identificador solo hasta recargar. */ }

function call(method, path, body) {
  var ctl = new AbortController();
  var timer = setTimeout(function () { ctl.abort(); }, TIMEOUT_MS);
  var opts = { method: method, headers: { "X-Panel-Token": token }, signal: ctl.signal, cache: "no-store" };
  opts.headers["X-Panel-Client"] = tabId;
  if (body !== undefined) { opts.headers["Content-Type"] = "application/json"; opts.body = JSON.stringify(body); }
  return fetch(path, opts).then(function (r) {
    clearTimeout(timer);
    return r.json().then(function (j) { return { status: r.status, data: j }; });
  }, function (e) { clearTimeout(timer); throw e; });
}

var PHASE_CLASS = { "RAMPA": "f_aviso", "BAH\\u00cdA LIMPIA": "f_ok", "INCIDENCIA REVISADA": "f_ok", "INCIDENCIA ABIERTA": "f_mal", "PARADA": "f_mal", "ESPERANDO INICIO PARA SEGUIR": "f_aviso", "OBST\\u00c1CULO": "f_aviso", "ESPERA": "f_aviso" };
var WINDOW_MS = 60000, arrivals = [], BEAT_WINDOW_MS = 10000, beatArrivals = [], srvBeatAge = null, linkConn = false;

function hhmmss(iso) {
  if (typeof iso !== "string" || iso === "") { return "-"; }
  var d = new Date(iso);
  if (isNaN(d.getTime())) { return iso.slice(0, 19); }
  function p(n) { return (n < 10 ? "0" : "") + n; }
  return p(d.getHours()) + ":" + p(d.getMinutes()) + ":" + p(d.getSeconds());
}

function show(id, on) { $(id).hidden = !on; }

function randomId() {
  if (window.crypto && crypto.randomUUID) { return crypto.randomUUID().replace(/[^A-Za-z0-9_-]/g, ""); }
  var abc = "abcdefghijklmnopqrstuvwxyz0123456789", s = "i";
  for (var i = 0; i < 24; i++) { s += abc.charAt(Math.floor(Math.random() * abc.length)); }
  return s;
}

var linkPaused = false, resumeReady = false;

function renderStop(s) {
  var on = s.stop_latched === true;
  linkPaused = s.link_paused === true;
  var manual = s.paused === true;
  var stopNote = s.continua === true ? "PARADA exige rearmar antes de CONTINUAR." : "PARADA termina la misi\u00f3n.";
  resumeReady = linkPaused ? s.link_resume_ready === true : (manual && s.resume_ready !== false);
  $("inicio").setAttribute("data-paso", (linkPaused || manual) ? "REANUDAR" : "INICIO");
  paintInicio();
  if (manual && !linkPaused) {
    put("parada_estado", "PAUSA MANUAL");
    put("parada_det", "Robot parado en pausa. Pulse CONTINUAR para seguir. " + stopNote);
    mark("c_parada", "aviso");
    return;
  }
  if (linkPaused) {
    put("parada_estado", "PAUSA: SE PERDI\\u00d3 EL ENLACE");
    put("parada_det", resumeReady ? "Enlace recuperado. Robot parado y desarmado: pulse CONTINUAR para seguir la misma ronda."
      : "Robot parado y desarmado. Cuando vuelva la wifi, espere 1 s y pulse CONTINUAR. " + stopNote);
    mark("c_parada", "aviso");
    return;
  }
  put("parada_estado", on ? "PARADA ENCLAVADA" : "Sin parada");
  put("parada_det", on ? "Fuente: " + (s.stop_source || "-") + " | Motivo: " + (s.stop_reason || "-") : "");
  mark("c_parada", on ? "mal" : "ok");
}

function renderDistance(s) {
  var st = s.distance_state || "-";
  var cm = (typeof s.distance_cm === "number") ? s.distance_cm.toFixed(1) + " cm" : "sin valor";
  put("dist", cm + " (" + st + ")");
  put("dist_det", "Medida: " + (s.distance_observed_at || "-"));
  mark("c_dist", st === "FRESH" ? "ok" : (st === "-" ? "aviso" : "mal"));
}

function renderApiError(s) {
  var e = (s.api_error && typeof s.api_error === "object") ? s.api_error : null;
  var on = !!(e && typeof e.linea === "string" && e.linea);
  show("api_error", on);
  if (on) { put("api_error", e.linea); }
}

function renderStamp(s) {
  var st = (s.sello && typeof s.sello === "object") ? s.sello : null;
  show("c_sello", !!st);
  if (!st) { return; }
  var modified = st.arbol === "MODIFICADO", files = Array.isArray(st.archivos_modificados) ? st.archivos_modificados.join(", ") : "";
  show("sello_aviso", modified);
  if (modified) { put("sello_aviso", "CÓDIGO MODIFICADO respecto al commit: lo ejecutado no coincide con el repositorio (" + st.archivos_total + " archivos): " + files); }
  put("sello_txt", "Código: " + String(st.sha || "desconocido").slice(0, 12) + " · Árbol: " + (st.arbol || "-") + " · Config: " + String(st.config_sha256 || "-").slice(0, 12) + " · Velocidad: " + (st.velocidad === undefined ? "-" : st.velocidad));
  show("sello_ensayo", !!st.api_fallo_forzado);
  if (st.api_fallo_forzado) { put("sello_ensayo", "ENSAYO: fallo de API forzado (" + st.api_fallo_forzado + "); no hay llamadas reales a la API"); }
  mark("c_sello", modified ? "mal" : "ok");
}

var PREFLIGHT_HELP = { CLAVE_RECHAZADA: "la clave de la API no es v\u00e1lida o fue rechazada (401/403)", CUOTA_AGOTADA: "cuota de la API agotada (429)", SIN_RED: "sin red hacia la API", SIN_CONFIGURACION: "faltan proveedor, modelo o clave de la API", MODELS_NO_DISPONIBLE: "la API no deja listar modelos: la prueba no es concluyente", RESPUESTA_ATIPICA: "respuesta inesperada de la API" };
var CLOCK_LIMIT_S = 60;

function renderPreflight(s) {
  var st = obj(s.sello), pf = st ? obj(st.api_preflight) : null;
  var bad = !!(pf && pf.ok === false);
  show("api_previa", bad);
  if (!bad) { return; }
  var why = typeof pf.reason === "string" && pf.reason ? pf.reason : "MOTIVO_DESCONOCIDO";
  put("api_previa", "PRUEBA PREVIA DE LA API FALL\u00d3 (" + why + "): " + (PREFLIGHT_HELP[why] || "la API puede no responder") + ". La misi\u00f3n sigue con la decisi\u00f3n local; las fotos se reintentan.");
}

function renderClock(s) {
  // Hora de la Pi (server_time, viva en cada sondeo) frente a la del m\u00f3vil; el retardo de red es despreciable frente a 60 s.
  var piMs = typeof s.server_time === "string" ? Date.parse(s.server_time) : NaN;
  var st = obj(s.sello), rel = st ? obj(st.reloj) : null, noNtp = !!(rel && rel.ntp_sincronizado === false);
  var diffS = isNaN(piMs) ? null : Math.round((piMs - Date.now()) / 1000);
  var off = diffS !== null && Math.abs(diffS) > CLOCK_LIMIT_S;
  show("reloj_aviso", off);
  if (!off) { return; }
  put("reloj_aviso", "HORA DE LA PI DESAJUSTADA: va " + Math.abs(diffS) + " s " + (diffS > 0 ? "por delante" : "por detr\u00e1s") + " del m\u00f3vil" + (noNtp ? " (la Pi no tiene NTP sincronizado)" : "") + ". Las horas de evidencias e informes pueden no cuadrar.");
}

var myIntents = {}, myIntentOrder = [], seenRejects = {}, seenRejectOrder = [];

function rememberIntent(id, label) {
  myIntents[id] = label; myIntentOrder.push(id);
  if (myIntentOrder.length > 32) { delete myIntents[myIntentOrder.shift()]; }
}

function watchRejections(s) {
  // Los rechazos de la misión llegan como eventos START_REJECTED:<id>:<motivo> / COMMAND_REJECTED:<id>:<motivo>.
  var list = arr(s.events);
  for (var i = 0; i < list.length; i++) {
    var ev = list[i] && typeof list[i].event === "string" ? list[i].event : "";
    var m = /^(START_REJECTED|COMMAND_REJECTED):([A-Za-z0-9_-]{1,64}):([A-Z0-9_]{1,64})$/.exec(ev);
    if (!m || !myIntents[m[2]] || seenRejects[ev]) { continue; }
    seenRejects[ev] = true; seenRejectOrder.push(ev);
    if (seenRejectOrder.length > 64) { delete seenRejects[seenRejectOrder.shift()]; }
    put("msg", m[1] === "START_REJECTED" ? rejectText(m[3]) : myIntents[m[2]] + " rechazado (" + m[3] + "): " + (CMD_HELP[m[3]] || "reint\u00e9ntelo."));
  }
}

function renderApi(s) {
  renderApiError(s); renderPreflight(s);
  var down = s.api_state === "UNAVAILABLE" || s.api_state === "API_NO_DISPONIBLE";
  var partial = s.api_state === "PARTIAL";
  var reps = Array.isArray(s.api_reports) ? s.api_reports : [], okCount = 0;
  for (var i = 0; i < reps.length; i++) {
    if (reps[i] && reps[i].state === "AVAILABLE") { okCount++; }
  }
  var countTxt = reps.length ? " (" + okCount + "/" + reps.length + " fotos)" : "";
  var r = (s.api_report && typeof s.api_report === "object") ? s.api_report : null, txt = "";
  var ms = (r && typeof r.latency_ms === "number") ? " | " + r.latency_ms.toFixed(0) + " ms" : "";
  var at = r && (r.at || r.observed_at || r.reported_at);
  var hora = at ? " | Hora: " + hhmmss(at) : "";
  if (s.api_state === "RETRYING") {
    put("api", "API_NO_DISPONIBLE \\u00b7 reintentando (intento " + (s.api_attempts === undefined ? "-" : s.api_attempts) + ", pr\\u00f3ximo en " + (typeof s.api_next_retry_s === "number" ? s.api_next_retry_s.toFixed(1) : "-") + " s) \\u00b7 se conserva la decisi\\u00f3n local" + countTxt);
    put("api_det", "");
    mark("c_api", "aviso");
    return;
  }
  if (partial) {
    put("api", "PARCIAL \\u00b7 algunas fotos pendientes o fallidas" + countTxt);
  } else {
    put("api", (down ? "API_NO_DISPONIBLE (" + ((r && r.reason) || "-") + ")" : (s.api_state || "-")) + countTxt);
  }
  if (down) {
    txt = "Motivo: " + ((r && r.reason) || "-") + ms;
  } else if (r) {
    txt = "Riesgo: " + (r.riesgo || "-") + " | Observaci\\u00f3n: " + (r.observacion || "-") + " | Recomendaci\\u00f3n: " + (r.recomendacion || "-") + " | Motivo: " + (r.reason || "-") + ms;
  }
  put("api_det", txt ? txt + hora : (reps.length ? "Fotos con respuesta API: " + okCount + "/" + reps.length : ""));
  mark("c_api", down ? "mal" : (s.api_state === "AVAILABLE" ? "ok" : "aviso"));
}

function secs(v) { return (typeof v === "number") ? v.toFixed(1).replace(".", ",") + " s" : "-"; }

function patrolRow(b) {
  var tr = document.createElement("tr"), dec = String(b.decision || "-");
  var det = (dec === "INCIDENCIA" ? " " + (b.categoria || "") : "");
  var cells = [b.id, secs(b.trayecto_s), dec + det, secs(b.inspeccion_s)];
  tr.className = dec === "OK" ? "p_ok" : (dec === "INCIDENCIA" ? "p_inc" : "");
  for (var i = 0; i < cells.length; i++) {
    var td = document.createElement("td");
    td.textContent = (cells[i] === undefined || cells[i] === null || cells[i] === "") ? "-" : String(cells[i]);
    tr.appendChild(td);
  }
  return tr;
}

function bayStage(p) {
  if (p.tramo === "TRAYECTO") { return "yendo a la bahía"; }
  if (p.tramo === "INSPECCION") { return "inspeccionando bahía"; }
  return "en la bahía";
}

function renderPatrol(s) {
  var p = (s.patrulla && typeof s.patrulla === "object") ? s.patrulla : null;
  show("c_patrulla", p !== null);
  if (p === null) { return; }
  var rows = Array.isArray(p.bahias) ? p.bahias : [], body = $("patrulla_cuerpo");
  while (body.firstChild) { body.removeChild(body.firstChild); }
  for (var i = 0; i < rows.length; i++) { body.appendChild(patrolRow(rows[i] || {})); }
  var state = String(p.estado || "-") + (p.motivo ? " (" + p.motivo + ")" : "");
  put("pat_res", "Bahías revisadas " + (p.bahias_revisadas || 0) + "/" + (p.bahias_previstas || 0));
  put("pat_det", state + " · incidencias " + (p.incidencias || 0) + " · tiempo total " + secs(p.total_s)
    + (typeof p.bahia_actual === "number" ? " · " + bayStage(p) + " " + p.bahia_actual : "")
    + (p.volver_salida === true ? " · salida " + (p.salida_alcanzada === true ? "alcanzada" : "pendiente") : ""));
  mark("c_patrulla", p.estado === "INTERRUMPIDA" ? "mal" : (p.estado === "COMPLETA" && !p.incidencias ? "ok" : "aviso"));
}

function renderFloor(s) {
  var v = (s.vigilancia && typeof s.vigilancia === "object") ? s.vigilancia : null;
  show("c_vigilancia", v !== null);
  if (v === null) { return; }
  var health = String(v.salud || "-"), cliff = String(v.precipicio || "off");
  var det = (v.ultima_deteccion && typeof v.ultima_deteccion === "object") ? v.ultima_deteccion : null;
  put("vig_res", "Modo " + (v.modo || "-") + " · cámara " + health + (typeof v.edad_s === "number" ? " (dato de hace " + v.edad_s.toFixed(1) + " s)" : ""));
  put("vig_det", "Pan " + (typeof v.pan === "number" ? v.pan.toFixed(0) : "-") + "° · tilt " + (typeof v.tilt === "number" ? v.tilt.toFixed(0) : "-")
    + "° · última detección: " + (det ? det.categoria + " (" + (typeof det.confianza === "number" ? det.confianza.toFixed(2) : "-") + ")" : "ninguna"));
  var cliffText = cliff === "NO_DISPONIBLE" ? "NO DISPONIBLE" : cliff;
  put("vig_peligro", "Suelo: " + (v.peligro || "-") + " · precipicio: " + cliffText);
  var waiting = v.espera_arranque === true;
  show("vig_espera", waiting);
  put("vig_espera", waiting ? "Parado: esperando la primera imagen de la cámara (FLOOR_WATCH_WAIT)" : "");
  var list = Array.isArray(v.residuos_en_ruta) ? v.residuos_en_ruta : [], ol = $("vig_lista");
  while (ol.firstChild) { ol.removeChild(ol.firstChild); }
  for (var i = list.length - 1; i >= 0; i--) {
    var r = list[i] || {}, li = document.createElement("li");
    li.className = "peq";
    li.textContent = "Residuo en ruta: " + (r.categoria || "-") + " (" + (typeof r.confianza === "number" ? r.confianza.toFixed(2) : "-") + ") · " + (r.tramo || "ruta") + " +" + (typeof r.t_s === "number" ? r.t_s.toFixed(1) : "-") + " s";
    ol.appendChild(li);
  }
  var watching = v.modo === "avisar" || v.modo === "exigir";
  var offWhileDriving = health === "OFF" && watching && v.en_marcha === true && !waiting;
  var bad = cliff === "STOP" || cliff === "NO_DISPONIBLE" || offWhileDriving
    || (health !== "OK" && health !== "SLOW" && health !== "OFF");
  mark("c_vigilancia", bad ? "mal" : (waiting || list.length || v.peligro === "WARN" || cliff === "WARN" ? "aviso" : "ok"));
}

function renderOdometry(s) {
  var o = (s.odometria && typeof s.odometria === "object") ? s.odometria : null;
  show("c_odometria", o !== null);
  if (o === null) { return; }
  function cm(v) { return (typeof v === "number") ? v.toFixed(0) : "-"; }
  put("odo_dist", "Distancia recorrida: " + cm(o.distancia_cm) + " cm (" + (o.fuente || "estimada") + ")");
  put("odo_pos", "x " + cm(o.x) + " cm · y " + cm(o.y) + " cm · rumbo " + cm(o.theta_deg) + "°");
}

function renderHeader(s) {
  var label = (typeof s.phase_label === "string" && s.phase_label) ? s.phase_label : (s.mission_phase || "-");
  var hasRound = typeof s.ronda === "number" && typeof s.rondas === "number";
  put("fase_g", label);
  $("cab").className = PHASE_CLASS[label] || "";
  // Misión continua: cada REINICIAR abre una ronda nueva y no hay total fijo (no «3/1»).
  put("ronda", hasRound ? "Ronda " + s.ronda + (s.continua === true ? "" : "/" + s.rondas) : "");
  $("ronda").style.display = hasRound ? "block" : "none";
}

function renderEvents(s) {
  var ol = $("lista_ev"), list = Array.isArray(s.events) ? s.events : [];
  while (ol.firstChild) { ol.removeChild(ol.firstChild); }
  for (var i = list.length - 1; i >= 0; i--) {
    var e = list[i] || {}, li = document.createElement("li");
    li.className = "peq";
    li.textContent = hhmmss(e.t) + " " + (e.event === undefined ? "-" : e.event);
    ol.appendChild(li);
  }
  put("ev_txt", list.length ? "" : "Sin eventos");
}

function renderAck(s) {
  var on = s.waiting_incident_ack === true;
  var reviewed = s.final_state === "INCIDENCIA_REVISADA" && !!s.incident_ack_at;
  $("revisada_caja").style.display = on || reviewed ? "block" : "none";
  $("revisada").style.display = on ? "block" : "none";
  put("revisada_titulo", reviewed && !on ? "INCIDENCIA REVISADA" : "INCIDENCIA ABIERTA: revisad la bah\u00eda");
  put("revisada_hora", reviewed ? "Revisada a las " + hhmmss(s.incident_ack_at) : "");
}

function renderRamp(s) {
  var offer = s.ramp_offered === true, climbing = s.motion_state === "RAMP";
  $("rampa_caja").style.display = offer || climbing ? "block" : "none";
  $("rampa").style.display = offer ? "block" : "none";
  put("rampa_titulo", climbing ? "SUBIENDO LA RAMPA" : "Parado ante algo: \u00bfes la rampa?");
  var pct = (typeof s.ramp_speed === "number") ? Math.round(s.ramp_speed * 100) + " %" : "-";
  var secs = (typeof s.ramp_max_s === "number") ? s.ramp_max_s.toFixed(1) + " s" : "-";
  put("rampa_txt", climbing ? "Potencia " + pct + " durante " + secs + " como m\u00e1ximo. PARADA sigue funcionando."
    : "Si NO es la rampa, no pulse: el robot sigue parado. Subir\u00e1 recto al " + pct + " como mucho " + secs + ".");
}

function renderStopInfo(s) {
  var ms = (typeof s.stop_applied_ms === "number") ? s.stop_applied_ms : null;
  var age = (typeof s.link_lost_age_s === "number") ? s.link_lost_age_s : null;
  show("c_stopinfo", ms !== null || age !== null);
  put("stop_ms", ms !== null ? "Parada aplicada en " + ms.toFixed(0) + " ms (software)" + (s.stop_requested_at ? " \\u00b7 pedida a las " + hhmmss(s.stop_requested_at) : "") : "");
  put("stop_enlace", age !== null ? "latido perdido a los " + age.toFixed(1) + " s" : "");
}

function renderBattery(s) {
  var v = (typeof s.battery_v === "number") ? s.battery_v : null;
  put("bateria", v !== null ? "Bater\\u00eda " + v.toFixed(2).replace(".", ",") + " V" : "");
  put("bateria_baja", v !== null && s.battery_low === true ? "BATER\\u00cdA BAJA" : "");
  var avisos = [];
  if (typeof s.sensor_warning === "string" && s.sensor_warning) { avisos.push(s.sensor_warning); }
  if (typeof s.light_warning === "string" && s.light_warning) { avisos.push(s.light_warning); }
  if (s.telemetry_ok === false) { avisos.push("AVISO: la telemetr\\u00eda ha dejado de guardarse; la misi\\u00f3n sigue"); }
  put("avisos", avisos.join(" | "));
}

function renderFreq() {
  var now = Date.now(), el = $("frec");
  while (arrivals.length && now - arrivals[0] > WINDOW_MS) { arrivals.shift(); }
  if (!arrivals.length) { el.textContent = "Actualizaci\\u00f3n del estado: esperando datos..."; el.className = "peq"; return; }
  var sum = 0, max = 0;
  for (var i = 1; i < arrivals.length; i++) { var d = arrivals[i] - arrivals[i - 1]; sum += d; if (d > max) { max = d; } }
  var age = now - arrivals[arrivals.length - 1];
  if (age > max) { max = age; }
  var mean = arrivals.length > 1 ? Math.round(sum / (arrivals.length - 1)) : 0;
  el.textContent = "Actualizaci\\u00f3n del estado (sondeo): hace " + age + " ms \\u00b7 intervalo medio " + mean + " ms \\u00b7 m\\u00e1ximo " + max + " ms (\\u00faltimos 60 s)";
  el.className = "peq " + (max <= 1000 ? "ok" : "mal");
}

function renderBeatFreq() {
  var now = Date.now(), el = $("latido_fijo");
  while (beatArrivals.length && now - beatArrivals[0] > BEAT_WINDOW_MS) { beatArrivals.shift(); }
  var srvTxt = (typeof srvBeatAge === "number") ? srvBeatAge.toFixed(2) + " s" : "-";
  if (!beatArrivals.length) {
    el.textContent = "Latido m\\u00f3vil: esperando latidos... \\u00b7 servidor " + srvTxt;
    el.className = "mal";
    return;
  }
  var maxGap = 0;
  for (var i = 1; i < beatArrivals.length; i++) {
    var d = beatArrivals[i] - beatArrivals[i - 1];
    if (d > maxGap) { maxGap = d; }
  }
  var age = now - beatArrivals[beatArrivals.length - 1];
  if (age > maxGap) { maxGap = age; }
  var span = now - beatArrivals[0];
  var hz = beatArrivals.length > 1 && span > 0 ? ((beatArrivals.length - 1) * 1000 / span).toFixed(1) : (age < LOST_MS ? (1000 / HEARTBEAT_MS).toFixed(1) : "0.0");
  var ok = linkConn === true && maxGap < ROBOT_LINK_MS && typeof srvBeatAge === "number" && srvBeatAge <= 0.5;
  el.textContent = "Latido m\\u00f3vil: " + hz + " Hz \\u00b7 m\\u00e1x " + maxGap + " ms \\u00b7 servidor " + srvTxt;
  el.className = ok ? "ok" : "mal";
}

var PHASES = ["ESPERANDO", "EN_RUTA", "OBSTACULO", "BAHIA", "INSPECCION", "FIN"];
var PHASE_TXT = { ESPERANDO: "Esperando", EN_RUTA: "En ruta", OBSTACULO: "Obst\u00e1culo", BAHIA: "Bah\u00eda", INSPECCION: "Inspecci\u00f3n", FIN: "Fin" };
var INTERNET_TXT = { OK: "INTERNET OK", SIN_INTERNET: "SIN INTERNET", SIN_API: "SIN API (no configurada)", DESCONOCIDO: "INTERNET: sin datos" };
var KIND_TXT = { INTERNET_PERDIDO: "Internet perdido", INTERNET_RECUPERADO: "Internet recuperado", API_INTENTO: "Intento de API", API_OK: "API respondi\u00f3", API_FALLO: "API fall\u00f3", ENLACE_PERDIDO: "Enlace con el m\u00f3vil perdido", ENLACE_PAUSA: "Robot en pausa por enlace", ENLACE_REANUDADO: "Misi\u00f3n reanudada", VEREDICTO_LOCAL: "Veredicto local" };
var ORIGIN_TXT = { OBSTACULO: "Obst\u00e1culo", MANUAL: "Manual", BAHIA: "Bah\u00eda", ENLACE: "Al perder el wifi" };

// Foto SIN WIFI: tomada al perder el enlace con el móvil (origen ENLACE) o con la Pi sin Internet.
function isNoWifiExam(x) {
  return !!x && (x.origin === "ENLACE" || x.internet_at_capture === "SIN_INTERNET");
}
var CMD_HELP = { MUST_BE_STOPPED: "El robot debe estar parado para examinar.", AVOID_DISABLED: "Sortear est\u00e1 desactivado en esta misi\u00f3n.", OTHER_CONTROLLER: "Otra pesta\u00f1a tiene el mando.", VIEWS_UNAVAILABLE: "El examen con varias vistas no est\u00e1 activado en esta misi\u00f3n.", COMMANDS_UNAVAILABLE: "El robot no admite esta orden ahora.", TOO_MANY_PENDING_COMMANDS: "Demasiadas \u00f3rdenes pendientes: espere un momento.", MISSION_NOT_FINISHED: "La misi\u00f3n a\u00fan no ha terminado: FIN DE PRUEBA solo sirve con el robot en reposo final. Para parar ahora use PARADA.", INVALID_COMMAND: "Este robot no admite esa orden (versi\u00f3n antigua del programa)." };
var manualPaused = false, stoppedNow = false, runningNow = false, avoidOn = false, askOn = false, askExamId = "", lostSeenAt = 0, wasLost = false;
var thumbs = {}, thumbOrder = [], thumbBusy = {}, examKey = null, offKey = null, progKey = null;

function fx(v, d) { return (typeof v === "number" && isFinite(v)) ? v.toFixed(d) : "-"; }
function obj(v) { return (v && typeof v === "object" && !Array.isArray(v)) ? v : null; }
function arr(v) { return Array.isArray(v) ? v : []; }
function el(tag, cls, text) { var e = document.createElement(tag); if (cls) { e.className = cls; } if (text !== undefined) { e.textContent = text; } return e; }
function clear(node) { while (node.firstChild) { node.removeChild(node.firstChild); } }

// --- Confirmaci\u00f3n NO bloqueante: 1.er toque = bot\u00f3n "armado" 4 s; 2.\u00ba toque = ejecuta. Sin di\u00e1logos nativos:
// un di\u00e1logo nativo congela el JS y con \u00e9l los latidos (el robot vería el enlace ca\u00eddo). ---
var ARM_MS = 4000, armedEl = null, armTimer = null, armQ = "";

function paintBtn(b) {
  var armed = armedEl === b;
  var main = armed ? "\u00bfSEGURO? TOCA OTRA VEZ" : b._main, sub = armed ? armQ : b._sub, ico = b._ico || "";
  var key = ico + "|" + main + "|" + sub;
  if (b._key === key) { return; }
  b._key = key; clear(b);
  if (ico) { var i = el("span", "mi", ico); i.setAttribute("aria-hidden", "true"); b.appendChild(i); }
  b.appendChild(document.createTextNode(main));
  if (sub) { b.appendChild(document.createElement("br")); b.appendChild(el("small", "", sub)); }
}

function setLabel(b, main, sub, ico) {
  b._main = main; b._sub = sub || ""; if (ico !== undefined) { b._ico = ico; }
  paintBtn(b);
}

function disarm() {
  var old = armedEl;
  armedEl = null; armQ = "";
  if (armTimer !== null) { clearTimeout(armTimer); armTimer = null; }
  if (old) { old.removeAttribute("data-armado"); paintBtn(old); }
}

function confirmTap(b, question, action) {
  if (armedEl === b) { disarm(); put("msg", ""); action(); return; }
  disarm();
  armedEl = b; armQ = question;
  b.setAttribute("data-armado", "1");
  paintBtn(b);
  put("msg", question + " (toque otra vez en 4 s para confirmar)");
  armTimer = setTimeout(disarm, ARM_MS);
}

function paintInicio() {
  var cont = linkPaused || manualPaused || puedeContinuar;
  setLabel($("inicio"), cont ? "CONTINUAR" : "INICIO", cont ? "seguir tras la pausa" : "empezar la prueba");
}

var MODO_INFO = { LINEA: ["L\u00cdNEA", "sigue la cinta negra", "\\ud83d\\udee3\\ufe0f"], RAMPA: ["RAMPA", "recto; SUBIR al llegar", "\u26f0\ufe0f"],
  RECTO: ["RECTO", "recto, para ante obst\u00e1culos", "\u27a1\ufe0f"], SORTEAR: ["SORTEAR", "recto, rodea obst\u00e1culos", "\u21aa\ufe0f"] };

function initLabels() {
  setLabel($("pausa"), "PAUSA", "parar un momento; luego CONTINUAR");
  setLabel($("examinar"), "EXAMINAR", "foto + veredicto ahora");
  setLabel($("terminar"), "FIN DE PRUEBA", "parar todo, cerrar y guardar evidencias");
  setLabel($("reiniciar"), "REINICIAR", "empezar la misi\u00f3n de cero");
  setLabel($("seguir"), "QUIETO", "esperar; sigue solo al quitarlo");
  setLabel($("sortear"), "ESQUIVAR", "rodear el obst\u00e1culo");
  setLabel($("rampa"), "ES UNA RAMPA: SUBIR", "el robot sube recto con m\u00e1s potencia");
  setLabel($("revisada"), "Incidencia revisada", "la bah\u00eda ya se revis\u00f3 (no mueve el robot)");
  var btns = document.querySelectorAll(".modo_btn");
  for (var k = 0; k < btns.length; k++) {
    var inf = MODO_INFO[btns[k].getAttribute("data-modo")];
    if (inf) { setLabel(btns[k], inf[0], inf[1], inf[2]); }
  }
  paintInicio();
}

function setThumb(img, name) {
  if (typeof name !== "string" || !/^[A-Za-z0-9_.-]{1,80}$/.test(name)) { img.hidden = true; img.removeAttribute("src"); img.dataset.name = ""; return; }
  img.dataset.name = name;
  if (thumbs[name]) { img.src = thumbs[name]; img.hidden = false; return; }
  img.hidden = true;
  if (thumbBusy[name]) { return; }
  thumbBusy[name] = true;
  fetch("/api/foto?nombre=" + encodeURIComponent(name), { headers: { "X-Panel-Token": token }, cache: "no-store" }).then(function (r) {
    if (r.status !== 200) { return null; }
    return r.blob();
  }).then(function (b) {
    delete thumbBusy[name];
    if (!b) { return; }
    thumbs[name] = URL.createObjectURL(b); thumbOrder.push(name);
    if (thumbOrder.length > 64) { var old = thumbOrder.shift(); URL.revokeObjectURL(thumbs[old]); delete thumbs[old]; }
    if (img.dataset.name === name) { img.src = thumbs[name]; img.hidden = false; }
  }).catch(function () { delete thumbBusy[name]; });
}

function localText(l) {
  l = obj(l);
  if (!l) { return "Local: sin dato"; }
  return "Local: " + (l.decision || "-") + (l.category ? " (" + l.category + ")" : "") + " \u00b7 conf " + fx(l.confidence, 2) + (l.reason ? " \u00b7 " + l.reason : "");
}

function apiText(a) {
  a = obj(a);
  if (!a) { return "API: sin dato"; }
  var t = "API: " + (a.state || "-");
  if (a.reason) { t += " (" + a.reason + ")"; }
  if (a.state === "RETRYING" || a.state === "PENDING") { t += " \u00b7 intento " + (a.attempts === undefined ? "-" : a.attempts) + (typeof a.next_at_s === "number" ? " \u00b7 pr\u00f3ximo en " + a.next_at_s.toFixed(1) + " s" : ""); }
  var r = obj(a.report);
  if (r) { t += " | Observaci\u00f3n: " + (r.observacion || "-") + " | Riesgo: " + (r.riesgo || "-") + " | Recomendaci\u00f3n: " + (r.recomendacion || "-"); }
  return t;
}

function renderButtons(s) {
  var prog = obj(s.progress), phase = prog && typeof prog.phase === "string" ? prog.phase : "";
  var sens = obj(s.sensors), op = obj(s.obstacle_prompt);
  manualPaused = s.paused === true;
  var examining = !!(op && op.state === "EXAMINING");
  var speedZero = !!(sens && (sens.speed === 0 || sens.speed_reason === "PARADO"));
  stoppedNow = manualPaused || phase === "ESPERANDO" || phase === "FIN" || speedZero || s.stop_latched === true;
  runningNow = !manualPaused && s.stop_latched !== true && phase !== "" && phase !== "ESPERANDO" && phase !== "FIN" && !speedZero;
  $("pausa").disabled = !runningNow || document.hidden;
  $("examinar").disabled = !stoppedNow || examining || document.hidden;
  setLabel($("examinar"), examining ? "EXAMINANDO..." : "EXAMINAR", "foto + veredicto ahora");
  setLabel($("pausa"), manualPaused ? "EN PAUSA" : "PAUSA", manualPaused ? "pulse CONTINUAR para seguir" : "parar un momento; luego CONTINUAR");
  // TERMINAR solo aparece cuando la misión dice que ya puede cerrarse (reposo final).
  $("terminar").hidden = s.can_finish !== true;
  $("terminar").disabled = s.can_finish !== true || document.hidden;
}

function renderObstacle(s) {
  var op = obj(s.obstacle_prompt), st = op ? op.state : "NONE";
  askExamId = st === "ASK" && op && typeof op.exam_id === "string" ? op.exam_id : "";
  askOn = st === "ASK"; avoidOn = !!(op && op.avoid_enabled === true);
  var on = st === "EXAMINING" || st === "ASK" || st === "AVOIDING";
  $("obst_caja").style.display = on ? "block" : "none";
  $("seguir").hidden = st !== "ASK";
  $("sortear").hidden = !(st === "ASK" && avoidOn);
  $("obst_botones").style.display = st === "ASK" ? "grid" : "none";
  if (!on) { return; }
  put("obst_estado", st === "EXAMINING" ? "Examinando el obst\u00e1culo (robot parado)..." : (st === "AVOIDING" ? "Sorteando el obst\u00e1culo" : "El robot est\u00e1 parado ante un obst\u00e1culo"));
  var exam = null, list = arr(s.exams);
  for (var i = 0; i < list.length; i++) { if (list[i] && op && list[i].id === op.exam_id) { exam = list[i]; break; } }
  if (!exam && st !== "EXAMINING" && list.length) { exam = list[0]; }
  setThumb($("obst_foto"), exam ? exam.photo : null);
  put("obst_local", exam ? localText(exam.local) : (st === "EXAMINING" ? "Examinando…" : "Local: sin dato"));
  put("obst_api", exam ? apiText(exam.api) : (st === "EXAMINING" ? "Examinando…" : "API: sin dato"));
}

function renderOffline(s) {
  var o = obj(s.offline), net = o && typeof o.internet === "string" ? o.internet : "DESCONOCIDO";
  put("off_estado", INTERNET_TXT[net] || net);
  $("c_offline").className = net === "OK" ? "ok" : (net === "SIN_INTERNET" ? "mal" : "");
  put("off_desde", o && o.since ? "Desde las " + hhmmss(o.since) : "");
  var pre = o ? obj(o.last_photo_before_loss) : null;
  setThumb($("off_foto"), pre ? pre.photo : null);
  put("off_foto_txt", pre ? "Tomada a las " + hhmmss(pre.at) : "Sin foto");
  var exams = arr(s.exams), last = exams.length ? obj(exams[0]) : null;
  put("off_api", last ? apiText(last.api) : "API: sin intentos");
  put("off_local", last ? "Veredicto del modelo local (sin conexi\u00f3n): " + localText(last.local).replace("Local: ", "") : "Veredicto del modelo local: sin dato");
  var events = o ? arr(o.events) : [], key = JSON.stringify(events);
  if (key === offKey) { return; }
  offKey = key;
  var ol = $("lista_off"), ul = $("lista_off_enlace"), recent = [];
  clear(ol); clear(ul);
  for (var i = 0; i < events.length; i++) {
    var e = obj(events[i]) || {}, text = hhmmss(e.at) + " " + (KIND_TXT[e.kind] || e.kind || "-") + (e.detail ? ": " + e.detail : "");
    ol.appendChild(el("li", "peq", text));
    if (typeof e.kind === "string" && e.kind.indexOf("ENLACE_") === 0) { recent.push(text); }
  }
  for (var j = 0; j < recent.length && j < 6; j++) { ul.appendChild(el("li", "peq", recent[j])); }
  put("off_ev_txt", events.length ? "" : "Sin eventos");
}

// Fotos de ex\u00e1menes tomadas SIN internet (examen o vista): carrusel en SIN CONEXI\u00d3N. El DOM solo se
// reconstruye si cambian las fotos; los veredictos (local y API) se repintan en el sitio en cada sondeo.
function offlineItems(s) {
  var items = [], list = arr(s.exams);
  for (var i = 0; i < list.length; i++) {
    var x = obj(list[i]); if (!x) { continue; }
    var net = x.internet_at_capture, views = arr(x.views), base = (ORIGIN_TXT[x.origin] || x.origin || "Examen") + " " + hhmmss(x.at);
    if (!views.length) {
      if (isNoWifiExam(x)) { items.push({ pose: base, photo: x.photo, local: x.local, api: x.api, internet_at_capture: net }); }
      continue;
    }
    for (var j = 0; j < views.length; j++) {
      var v = obj(views[j]); if (!v) { continue; }
      if (x.origin !== "ENLACE" && wifiOf(v, net) !== "SIN_INTERNET") { continue; }
      items.push({ pose: base + " \u00b7 " + (typeof v.pose === "string" && v.pose ? v.pose : "Vista " + (j + 1)), photo: v.photo, local: v.local, api: v.api, floor_reference: v.floor_reference, internet_at_capture: "SIN_INTERNET" });
    }
  }
  return items;
}

function renderOffPhotos(s) {
  var items = offlineItems(s).slice(0, PANEL_LIST_MAX), holder = $("off_fotos"), names = [];
  for (var i = 0; i < items.length; i++) { names.push([items[i].pose, items[i].photo || ""]); }
  var key = JSON.stringify(names);
  carData[OFF_CAR_ID] = items;
  show("off_fotos_txt", items.length === 0);
  if (key !== offPhotoKey || (items.length && !holder.firstChild)) {
    offPhotoKey = key;
    clear(holder);
    if (items.length) { holder.appendChild(buildCar(OFF_CAR_ID, items)); }
    return;
  }
  if (items.length && holder.firstChild) { paintCar(holder.firstChild, OFF_CAR_ID); }
}

function renderLinkBanner() {
  var b = $("off_enlace_banner"), now = Date.now();
  if (lost) { wasLost = true; lostSeenAt = 0; b.className = ""; b.style.display = "block"; put("off_enlace_txt", "Sin enlace con el robot: est\u00e1 en PAUSA. Cuando vuelva la wifi pulse CONTINUAR."); return; }
  if (wasLost) { wasLost = false; lostSeenAt = now; }
  if (lostSeenAt && now - lostSeenAt < 60000) { b.className = "vuelto"; b.style.display = "block"; put("off_enlace_txt", "Enlace recuperado. Esto fue lo que pas\u00f3:"); }
  else { b.style.display = "none"; }
}

function renderSensors(s) {
  var z = obj(s.sensors) || {}, dist = typeof z.distance_cm === "number" ? z.distance_cm : (typeof s.distance_cm === "number" ? s.distance_cm : null);
  put("s_dist", dist !== null ? "Distancia: " + dist.toFixed(1) + " cm" : "Distancia: sin valor");
  var obst = z.obstacle === true;
  put("obst_si_no", z.obstacle === undefined ? "sin dato" : (obst ? "S\u00cd" : "NO"));
  $("barra_obst").className = obst ? "si" : "";
  $("barra_obst_in").style.width = dist !== null ? Math.max(4, Math.min(100, 100 - dist)) + "%" : "0";
  var g = arr(z.gray), cls = arr(z.gray_class), names = ["Izq", "Cen", "Der"];
  for (var i = 0; i < 3; i++) {
    var c = typeof cls[i] === "string" ? cls[i] : "";
    $("s_g" + i).textContent = names[i] + ": " + fx(g[i], 0) + (c ? " " + c : "");
    $("s_g" + i).className = c;
  }
  var bat = typeof z.battery_v === "number" ? z.battery_v : (typeof s.battery_v === "number" ? s.battery_v : null);
  put("s_bat", "Bater\u00eda: " + (bat !== null ? bat.toFixed(2).replace(".", ",") + " V" : "sin dato"));
  put("s_vel", "Velocidad mandada: " + (typeof z.speed === "number" ? Math.round(z.speed * 100) + " %" : "-") + " \u00b7 motivo: " + (z.speed_reason || "-"));
}

function renderProgress(s) {
  var p = obj(s.progress), phase = p && typeof p.phase === "string" ? p.phase : "";
  var times = {}, list = p ? arr(p.phases) : [];
  for (var i = 0; i < list.length; i++) { var f = obj(list[i]); if (f && typeof f.name === "string") { times[f.name] = f; } }
  var el_s = p && typeof p.elapsed_s === "number" ? p.elapsed_s : null;
  var key = JSON.stringify([phase, times, el_s !== null ? Math.floor(el_s) : null]);
  if (key === progKey) { return; }
  progKey = key;
  var ol = $("fases"), cur = PHASES.indexOf(phase);
  clear(ol);
  for (var k = 0; k < PHASES.length; k++) {
    var n = PHASES[k], t = times[n], li = el("li", k === cur ? "actual" : (k < cur ? "hecha" : ""), PHASE_TXT[n]);
    if (k === cur) { li.setAttribute("aria-current", "step"); }
    if (t && typeof t.start_s === "number") {
      var end = typeof t.end_s === "number" ? t.end_s : el_s;
      li.appendChild(el("div", "peq", "desde " + fx(t.start_s, 1) + " s" + (typeof end === "number" ? " \u00b7 " + (end - t.start_s).toFixed(1) + " s" : "")));
    }
    ol.appendChild(li);
  }
  put("prog_txt", phase ? "Fase actual: " + (PHASE_TXT[phase] || phase) + (el_s !== null ? " \u00b7 tiempo total " + fx(el_s, 1) + " s" : "") : "Sin datos de progreso");
}

var carIdx = {}, carData = {}, carNet = {}, swipeX = null, swipeId = "", OFF_CAR_ID = "__sin_wifi", offPhotoKey = null;

// Marca CON WIFI / SIN WIFI de una foto: OK = con internet al capturarla, SIN_INTERNET = sin internet; el resto, "WIFI ?".
function wifiKind(v) {
  if (v === "OK") { return ["CON WIFI", "wifi_ok"]; }
  if (v === "SIN_INTERNET") { return ["SIN WIFI", "wifi_no"]; }
  if (typeof v === "string" && v) { return ["WIFI ?", "wifi_q"]; }
  return null;
}

function setWifi(node, v, extra) {
  var k = wifiKind(v);
  if (!k) { node.hidden = true; node.textContent = ""; return; }
  node.hidden = false; node.textContent = k[0];
  node.className = "wifi " + k[1] + (extra ? " " + extra : "");
  node.setAttribute("aria-label", k[0] === "CON WIFI" ? "Foto tomada con wifi" : (k[0] === "SIN WIFI" ? "Foto tomada sin wifi" : "Wifi al tomar la foto: sin dato"));
}

function wifiOf(v, fallback) { return (v && typeof v.internet_at_capture === "string" && v.internet_at_capture) ? v.internet_at_capture : fallback; }

function carCount(id) { return arr(carData[id]).length; }

function paintCar(box, id) {
  var views = arr(carData[id]), n = views.length;
  if (!n) { return; }
  var i = carIdx[id];
  if (typeof i !== "number" || i < 0 || i >= n) { i = 0; carIdx[id] = 0; }
  var v = obj(views[i]) || {};
  var pose = typeof v.pose === "string" && v.pose ? v.pose : "Vista " + (i + 1);
  box.querySelector(".car_pose").textContent = pose + " (" + (i + 1) + "/" + n + ")";
  var img = box.querySelector("img");
  img.alt = "Foto de la vista " + pose;
  setThumb(img, v.photo);
  box.querySelector(".car_local").textContent = localText(v.local);
  box.querySelector(".car_api").textContent = apiText(v.api);
  box.querySelector(".car_ref").hidden = v.floor_reference !== true;
  setWifi(box.querySelector(".car_wifi"), wifiOf(v, carNet[id]), "car_wifi");
  var pts = box.querySelectorAll(".car_pts button");
  for (var k = 0; k < pts.length; k++) {
    pts[k].className = k === i ? "actual" : "";
    if (k === i) { pts[k].setAttribute("aria-current", "true"); } else { pts[k].removeAttribute("aria-current"); }
  }
}

function buildCar(id, views) {
  var box = el("div", "car"), cab = el("div", "car_cab");
  box.setAttribute("role", "group"); box.setAttribute("aria-label", "Vistas del examen");
  box.dataset.exam = id;
  var prev = el("button", "car_prev", "\\u2039"), next = el("button", "car_next", "\\u203a");
  prev.type = "button"; next.type = "button";
  prev.setAttribute("aria-label", "Vista anterior"); next.setAttribute("aria-label", "Vista siguiente");
  prev.dataset.dir = "-1"; next.dataset.dir = "1";
  var pose = el("div", "car_pose"); pose.setAttribute("aria-live", "polite");
  cab.appendChild(prev); cab.appendChild(pose); cab.appendChild(next);
  box.appendChild(cab);
  var foto = el("div", "car_foto"), img = document.createElement("img");
  img.hidden = true; img.alt = "";
  foto.appendChild(img); box.appendChild(foto);
  var pts = el("div", "car_pts");
  for (var k = 0; k < views.length; k++) {
    var b = el("button", ""), vk = obj(views[k]) || {};
    b.type = "button"; b.dataset.i = String(k);
    b.setAttribute("aria-label", "Ver vista " + (k + 1) + ": " + (typeof vk.pose === "string" && vk.pose ? vk.pose : "sin nombre"));
    pts.appendChild(b);
  }
  box.appendChild(pts);
  var wf = el("span", "wifi car_wifi"); wf.hidden = true;
  box.appendChild(wf);
  box.appendChild(el("span", "car_ref", "ref. suelo"));
  box.appendChild(el("div", "peq car_local"));
  box.appendChild(el("div", "peq car_api"));
  paintCar(box, id);
  return box;
}

function stepCar(id, delta, absolute) {
  var n = carCount(id);
  if (!n) { return; }
  var i = typeof carIdx[id] === "number" ? carIdx[id] : 0;
  carIdx[id] = absolute ? Math.max(0, Math.min(n - 1, delta)) : (i + delta + n) % n;
  var boxes = document.querySelectorAll(".car");
  for (var k = 0; k < boxes.length; k++) { if (boxes[k].dataset.exam === id) { paintCar(boxes[k], id); } }
}

function carBoxOf(node) { return node && node.closest ? node.closest(".car") : null; }

function bindCar(root) {
  root.addEventListener("click", function (ev) {
    var b = ev.target && ev.target.closest ? ev.target.closest("button") : null, box = carBoxOf(b);
    if (!b || !box) { return; }
    if (b.dataset.dir) { stepCar(box.dataset.exam, parseInt(b.dataset.dir, 10), false); }
    else if (b.dataset.i) { stepCar(box.dataset.exam, parseInt(b.dataset.i, 10), true); }
  });
  root.addEventListener("touchstart", function (ev) {
    var box = carBoxOf(ev.target), t = ev.touches && ev.touches[0];
    swipeX = box && t ? t.clientX : null; swipeId = box ? box.dataset.exam : "";
  }, { passive: true });
  root.addEventListener("touchend", function (ev) {
    var t = ev.changedTouches && ev.changedTouches[0];
    if (swipeX === null || !t) { return; }
    var dx = t.clientX - swipeX, id = swipeId;
    swipeX = null;
    if (Math.abs(dx) >= 40) { stepCar(id, dx < 0 ? 1 : -1, false); }
  }, { passive: true });
}
bindCar($("lista_examenes"));
bindCar($("off_fotos"));

function viewsControl() {
  return !document.hidden && Date.now() - beatOkAt < LOST_MS;
}

function renderViewsMode(s) {
  var vm = obj(s.views_mode), on = !!(vm && vm.available === true);
  $("vistas_caja").hidden = !on;
  if (!on) { return; }
  var varias = vm.mode === "VARIAS", mando = viewsControl();
  $("vistas_frente").setAttribute("aria-pressed", varias ? "false" : "true");
  $("vistas_varias").setAttribute("aria-pressed", varias ? "true" : "false");
  $("vistas_frente").disabled = !mando; $("vistas_varias").disabled = !mando;
  var poses = arr(vm.poses).filter(function (p) { return typeof p === "string"; });
  put("vistas_txt", "Modo actual: " + (varias ? "VARIAS" + (poses.length ? " (" + poses.join(", ") + ")" : "") : "FRENTE") +
    ". Afecta al pr\\u00f3ximo examen." + (mando ? "" : " Solo la pesta\\u00f1a con el mando puede cambiarlo."));
}

function renderExams(s) {
  renderViewsMode(s);
  var list = arr(s.exams).filter(function (x) { return !isNoWifiExam(obj(x)); }).slice(0, PANEL_LIST_MAX),
      key = examStructKey(list);
  if (key === examKey) { updateExamsInPlace(list); return; }
  examKey = key;
  var ol = $("lista_examenes");
  clear(ol);
  carData = {}; carNet = {}; examRefs = [];
  for (var i = 0; i < list.length; i++) {
    var x = obj(list[i]); if (!x) { examRefs.push(null); continue; }
    var views = arr(x.views), multi = views.length > 0, id = typeof x.id === "string" && x.id ? x.id : "anon" + (anonSeq++);
    var li = document.createElement("li");
    if (!multi) {
      var img = el("img", "miniatura");
      img.alt = "Foto del examen " + (x.id || ""); img.hidden = true;
      li.appendChild(img); setThumb(img, x.photo);
    }
    carNet[id] = x.internet_at_capture;
    var head = el("div", "valor", (ORIGIN_TXT[x.origin] || x.origin || "-") + " \u00b7 " + hhmmss(x.at)), wf = el("span", "wifi");
    setWifi(wf, x.internet_at_capture); head.appendChild(wf);
    li.appendChild(head);
    var locEl = el("div", "peq", (multi ? "Resultado global. " : "") + localText(x.local)), apiEl = el("div", "peq", apiText(x.api));
    li.appendChild(locEl); li.appendChild(apiEl);
    var box = null;
    if (multi) { carData[id] = views; box = buildCar(id, views); li.appendChild(box); }
    examRefs.push({ id: id, multi: multi, loc: locEl, api: apiEl, box: box });
    ol.appendChild(li);
  }
  put("ex_txt", list.length ? "" : "Sin ex\u00e1menes con wifi");
}

var examRefs = [], anonSeq = 0;

// Solo cambia la estructura (ids, fotos, n\u00ba y nombres de vistas): ah\u00ed se reconstruye el DOM.
function examStructKey(list) {
  return JSON.stringify(list.map(function (e) {
    var x = obj(e);
    if (!x) { return null; }
    return [x.id || "", x.origin || "", x.at || "", x.photo || "", x.internet_at_capture || "", arr(x.views).map(function (w) { var v = obj(w) || {}; return [v.pose || "", v.photo || "", v.internet_at_capture || ""]; })];
  }));
}

// Mismos ejemplares: se actualizan los textos y la vista activa sin recrear botones.
function updateExamsInPlace(list) {
  for (var i = 0; i < list.length && i < examRefs.length; i++) {
    var x = obj(list[i]), r = examRefs[i];
    if (!x || !r) { continue; }
    r.loc.textContent = (r.multi ? "Resultado global. " : "") + localText(x.local);
    r.api.textContent = apiText(x.api);
    carNet[r.id] = x.internet_at_capture;
    if (r.box) { carData[r.id] = arr(x.views); paintCar(r.box, r.id); }
  }
}

function sendViews(path, label) { sendCmd(path, label); }
$("vistas_frente").addEventListener("click", function () { sendViews("/api/vistas_frente", "FOTOS FRENTE"); });
$("vistas_varias").addEventListener("click", function () { sendViews("/api/vistas_varias", "FOTOS VARIAS"); });

var REARM_HELP = {
  LATCH_NEEDS_CLI: "este bloqueo no se libera desde el panel; rearme por terminal con sudo --rearmar --confirmado-por NOMBRE.",
  MISSION_ARMED: "la misión está armada; rearme por terminal con sudo --rearmar --confirmado-por NOMBRE.",
  CONFIRMATION_REQUIRED: "marque la casilla de confirmación.",
  INVALID_NAME: "nombre no válido (2-40 letras, espacios o guion).",
  NOT_LATCHED: "no hay parada enclavada.",
  REARM_PENDING: "ya hay una petición en curso."
};

function renderSupervisor(s) {
  var sup = obj(s.supervisor), on = !!(sup && sup.latched === true);
  $("c_supervisor").style.display = on ? "block" : "none";
  if (!on) { return; }
  var pending = sup.rearm_pending === true, allowed = sup.panel_rearm_allowed === true;
  $("rearm_form").style.display = allowed ? "block" : "none";
  if (allowed) {
    put("sup_txt", "El supervisor est\u00e1 enclavado" + (sup.latch_reason ? " (" + sup.latch_reason + ")" : "") + ". El robot no arrancar\u00e1 hasta rearmarlo: escriba su nombre, confirme y pulse REARMAR.");
  } else {
    put("sup_txt", "Bloqueo por " + (sup.latch_reason || "motivo desconocido") + ": rearme por terminal (sudo /usr/local/lib/uax-robot/uax-supervisor.sh --rearmar --confirmado-por NOMBRE)");
  }
  $("rearmar").disabled = pending;
  if (pending) { put("rearm_res", "Petici\u00f3n enviada: esperando al supervisor..."); }
}

function renderH4(s) {
  renderButtons(s); renderObstacle(s); renderOffline(s); renderLinkBanner();
  renderSensors(s); renderProgress(s); renderExams(s); renderOffPhotos(s); renderSupervisor(s); renderContinua(s);
}

// --- Misi\\u00f3n continua: CONTINUAR, modo, velocidad y reinicio (se ocultan si la misi\\u00f3n no env\\u00eda las claves) ---
var puedeContinuar = false, velTarget = null, velTimer = null, velInfo = null, modoActual = "", VEL_STEP = 0.05, VEL_DEBOUNCE_MS = 500;
var PAUSA_TXT = { LINEA_PERDIDA: "L\\u00ednea perdida", BAHIA: "En la bah\\u00eda", PARADA: "Parada: rearmar y continuar", ENLACE: "Enlace perdido: pausa",
  MANUAL: "Pausa manual", CAMBIO_MODO: "Cambio de modo: pulse CONTINUAR" };
var H4_HELP = { INVALID_MODE: "Modo no v\\u00e1lido.", INVALID_SPEED: "Velocidad fuera de rango.", UNAVAILABLE: "Esta misi\\u00f3n no admite ese mando.", OTHER_CONTROLLER: "Otra pesta\\u00f1a tiene el mando." };

function fmtVel(v) { return v.toFixed(2).replace(".", ","); }

function renderContinua(s) {
  var modo = obj(s.modo), vel = obj(s.velocidad), tieneReinicio = typeof s.puede_reiniciar === "boolean";
  puedeContinuar = s.puede_continuar === true;
  $("inicio").setAttribute("data-empezado", s.ha_empezado === false ? "no" : "si");
  paintInicio();
  var motivo = typeof s.motivo_pausa === "string" && s.motivo_pausa !== "" ? s.motivo_pausa : "";
  show("pausa_motivo", motivo !== "");
  if (motivo) { put("pausa_motivo", PAUSA_TXT[motivo] || motivo); }
  renderModo(modo); renderVel(vel);
  show("reiniciar", tieneReinicio);
  $("reiniciar").disabled = s.puede_reiniciar !== true || document.hidden;
  setLabel($("reiniciar"), "REINICIAR", s.puede_reiniciar === true ? "empezar la misi\u00f3n de cero" : "disponible despu\u00e9s de pulsar INICIO");
  show("h4_caja", !!(modo || vel || tieneReinicio || motivo));
}

function renderModo(modo) {
  show("modo_caja", !!modo);
  if (!modo) { modoActual = ""; return; }
  modoActual = typeof modo.actual === "string" ? modo.actual : "";
  var pend = typeof modo.pendiente === "string" ? modo.pendiente : "", btns = document.querySelectorAll(".modo_btn");
  for (var i = 0; i < btns.length; i++) {
    var m = btns[i].getAttribute("data-modo"), on = m === modoActual;
    btns[i].className = "modo_btn" + (on ? " sel" : "");
    btns[i].setAttribute("aria-pressed", on ? "true" : "false");
    btns[i].disabled = document.hidden;
  }
  put("modo_txt", "Modo actual: " + (modoActual || "-") + (pend && pend !== modoActual ? " \\u00b7 pendiente: " + pend + " (vale al CONTINUAR)" : ""));
}

function renderVel(vel) {
  show("vel_caja", !!vel);
  if (!vel || typeof vel.actual !== "number") { velInfo = null; return; }
  var mn = typeof vel.min === "number" ? vel.min : 0.2, mx = typeof vel.max === "number" ? vel.max : 1.0;
  velInfo = { min: mn, max: mx };
  var rango = $("vel_rango");
  rango.min = String(mn); rango.max = String(mx);
  if (velTimer === null) { velTarget = null; rango.value = String(vel.actual); }
  put("vel_valor", fmtVel(velTarget === null ? vel.actual : velTarget));
  show("vel_auto", vel.auto === "RECUPERACION");
  var off = document.hidden;
  $("vel_menos").disabled = off; $("vel_mas").disabled = off; rango.disabled = off;
}

function sendValue(path, label, key, value, prefix) {
  var id = (prefix + "-" + randomId()).slice(0, 64), body = { id: id, intent_id: id };
  body[key] = value;
  rememberIntent(id, label);
  put("h4_res", label + ": enviando...");
  call("POST", path, body).then(function (r) {
    var d = r.data || {}, reason = d.reason || r.status;
    put("h4_res", d.accepted === true ? label + " aceptado." : label + " rechazado (" + reason + "): " + (H4_HELP[reason] || CMD_HELP[reason] || "reint\\u00e9ntelo."));
  }, function () { put("h4_res", "No se pudo enviar " + label + "."); });
}

function setVelTarget(v) {
  if (!velInfo || typeof v !== "number" || !isFinite(v)) { return; }
  velTarget = Math.round(Math.min(velInfo.max, Math.max(velInfo.min, v)) * 100) / 100;
  put("vel_valor", fmtVel(velTarget));
  $("vel_rango").value = String(velTarget);
  if (velTimer !== null) { clearTimeout(velTimer); }
  velTimer = setTimeout(function () {
    var v2 = velTarget; velTimer = null;
    if (v2 !== null) { sendValue("/api/velocidad", "VELOCIDAD " + fmtVel(v2), "velocidad", v2, "vel"); }
  }, VEL_DEBOUNCE_MS);
}

function velBase() { return velTarget !== null ? velTarget : parseFloat($("vel_rango").value); }
$("vel_menos").addEventListener("click", function () { setVelTarget(velBase() - VEL_STEP); });
$("vel_mas").addEventListener("click", function () { setVelTarget(velBase() + VEL_STEP); });
$("vel_rango").addEventListener("input", function () { setVelTarget(parseFloat($("vel_rango").value)); });

var modoBtns = document.querySelectorAll(".modo_btn");
for (var mi = 0; mi < modoBtns.length; mi++) {
  modoBtns[mi].addEventListener("click", function (ev) {
    var m = ev.currentTarget.getAttribute("data-modo");
    if (m === modoActual) { return; }
    var go = function () { sendValue("/api/modo", "MODO " + m, "modo", m, "modo"); };
    if (!runningNow) { disarm(); go(); return; }
    confirmTap(ev.currentTarget, "Cambiar a " + m + ": el robot parar\\u00e1 y habr\\u00e1 que pulsar CONTINUAR", go);
  });
}

$("reiniciar").addEventListener("click", function () {
  confirmTap($("reiniciar"), "\\u00bfReiniciar la misi\\u00f3n? El robot parar\\u00e1.", doReiniciar);
});

function doReiniciar() {
  var id = ("reiniciar-" + randomId()).slice(0, 64);
  rememberIntent(id, "REINICIAR");
  put("h4_res", "REINICIAR: enviando...");
  call("POST", "/api/reiniciar", { id: id }).then(function (r) {
    var d = r.data || {}, reason = d.reason || r.status;
    put("h4_res", d.accepted === true ? "REINICIAR aceptado: espere y pulse INICIO." : "REINICIAR rechazado (" + reason + "): " + (H4_HELP[reason] || CMD_HELP[reason] || "reint\\u00e9ntelo."));
  }, function () { put("h4_res", "No se pudo enviar REINICIAR."); });
}

function sendCmd(path, label, extra, id) {
  put("msg", label + ": enviando...");
  id = id || randomId();
  rememberIntent(id, label);
  call("POST", path, { id: id }).then(function (r) {
    var d = r.data || {}, reason = d.reason || r.status;
    var text = d.accepted === true ? label + " aceptado." : label + " rechazado (" + reason + "): " + (CMD_HELP[reason] || "reint\u00e9ntelo.");
    if (d.accepted === true && path === "/api/terminar") { finishedOk = true; }
    put("msg", text);
    if (extra) { put(extra, text); }
  }, function () { put("msg", "No se pudo enviar " + label + "."); });
}

$("pausa").addEventListener("click", function () { sendCmd("/api/pausa", "PAUSA"); });
$("examinar").addEventListener("click", function () { sendCmd("/api/examinar", "EXAMINAR"); });
$("terminar").addEventListener("click", function () {
  confirmTap($("terminar"), "\u00bfFIN DE PRUEBA? Se parar\u00e1 todo y se guardar\u00e1n las evidencias", function () {
    sendCmd("/api/terminar", "FIN DE PRUEBA", undefined, ("terminar-" + randomId()).slice(0, 64));
  });
});
$("seguir").addEventListener("click", function () {
  confirmTap($("seguir"), "\u00bfEl obst\u00e1culo ya est\u00e1 retirado de delante del robot?", function () {
    sendCmd("/api/seguir", "SEGUIR", "obst_res");
  });
});
$("sortear").addEventListener("click", function () {
  confirmTap($("sortear"), "\u00bfEsquivar el obst\u00e1culo? Compruebe que hay espacio alrededor", function () {
    if (!askExamId || !/^[A-Za-z0-9_-]{1,40}$/.test(askExamId)) { put("obst_res", "Espere a la pregunta del obst\u00e1culo."); return; }
    sendCmd("/api/sortear", "SORTEAR", "obst_res", ("sortear-" + askExamId + "-" + randomId()).slice(0, 64));
  });
});
$("rearmar").addEventListener("click", function () {
  var name = $("rearm_nombre").value.trim();
  if (name.length < 2 || name.length > 40 || !/^[A-Za-z\u00c1\u00c9\u00cd\u00d3\u00da\u00dc\u00d1\u00e1\u00e9\u00ed\u00f3\u00fa\u00fc\u00f1 -]+$/.test(name) || !/[A-Za-z\u00c1\u00c9\u00cd\u00d3\u00da\u00dc\u00d1\u00e1\u00e9\u00ed\u00f3\u00fa\u00fc\u00f1]/.test(name)) { put("rearm_res", "Escriba un nombre de 2 a 40 letras."); return; }
  if (!$("rearm_confirmo").checked) { put("rearm_res", "Marque la casilla: zona despejada, interruptor de la HAT accesible y persona supervisando."); return; }
  put("rearm_res", "Enviando...");
  call("POST", "/api/rearmar", { nombre: name, confirmo: true }).then(function (r) {
    var d = r.data || {}, why = d.reason || r.status;
    put("rearm_res", d.accepted === true ? "Rearme pedido: " + why : "No aceptado: " + (REARM_HELP[why] || why));
  }, function () { put("rearm_res", "No se pudo enviar la petici\u00f3n."); });
});

function render(s) {
  show("sim", s.simulated === true);
  linkConn = s.link_connected === true;
  srvBeatAge = (typeof s.panel_heartbeat_age_s === "number") ? s.panel_heartbeat_age_s : null;
  renderHeader(s); renderEvents(s); renderAck(s); renderRamp(s); renderStopInfo(s); renderBattery(s);
  trackPose(s); renderPatrol(s); renderFloor(s); renderOdometry(s);
  put("fase", s.mission_phase);
  put("motivo", s.mission_reason);
  put("mov", "Movimiento: " + (s.motion_state || "-") + (typeof s.elapsed_s === "number" ? " | " + s.elapsed_s.toFixed(1) + " s" : ""));
  put("hora_g", hhmmss(s.recorded_at || s.server_time));
  put("hora", "Hora robot: " + (s.recorded_at || s.server_time || "-"));
  put("dec", s.local_decision);
  var conf = (typeof s.local_confidence === "number") ? s.local_confidence.toFixed(2) : "-";
  var lat = (typeof s.local_latency_ms === "number") ? s.local_latency_ms.toFixed(0) + " ms" : "-";
  var cat = s.local_category ? "Clase: " + s.local_category + " | " : "";
  var why = s.local_reason ? " | Motivo: " + s.local_reason + (s.local_reason === "IMAGEN_OSCURA" ? " (falta luz: la c\\u00e1mara ve casi negro)" : "") : "";
  var decAt = s.local_decision_at || s.local_observed_at;
  put("dec_det", cat + "Confianza: " + conf + " | Latencia: " + lat + why + (decAt ? " | Hora: " + hhmmss(decAt) : ""));
  put("con", s.link_connected === false ? "Enlace del robot: DESCONECTADO" : (s.link_connected === true ? "Enlace del robot: CONECTADO" : "-"));
  put("evento", s.waiting_round_confirmation === true ? "Coloca el robot en la salida y pulsa R en la terminal" : (s.last_event ? "Evento: " + s.last_event : ""));
  renderStop(s); renderDistance(s); renderApi(s); renderStamp(s); renderBeatFreq(); renderH4(s);
  renderClock(s); watchRejections(s);
}

var photoKey = null, photoUrl = null, photoBusy = false, photoRetryAt = 0, PHOTO_RETRY_MS = 10000, INC_MS = 5000, PHOTO_TIMEOUT_MS = 4000;

function photoKeyOf(s) {
  return JSON.stringify([s.local_photos, s.local_decision, s.local_category, s.local_confidence]);
}

function showPhoto(url) {
  var img = $("foto");
  if (photoUrl) { URL.revokeObjectURL(photoUrl); }
  photoUrl = url;
  if (url) { img.src = url; img.hidden = false; put("foto_txt", ""); put("foto_hora", "Foto recibida a las " + hhmmss(new Date().toISOString())); }
  else { img.hidden = true; img.removeAttribute("src"); put("foto_txt", "Sin foto"); put("foto_hora", ""); }
}

function loadPhoto(key) {
  if (photoBusy) { return; }
  photoBusy = true;
  var ctl = new AbortController();
  var timer = setTimeout(function () { ctl.abort(); }, PHOTO_TIMEOUT_MS);
  fetch("/api/foto", { headers: { "X-Panel-Token": token }, cache: "no-store", signal: ctl.signal }).then(function (r) {
    if (r.status === 200) { return r.blob().then(function (b) { photoKey = key; showPhoto(URL.createObjectURL(b)); }); }
    if (r.status === 404) { photoKey = key; showPhoto(null); return; }
    photoRetryAt = Date.now() + PHOTO_RETRY_MS;
  }).catch(function () { photoRetryAt = Date.now() + PHOTO_RETRY_MS; }).then(function () { clearTimeout(timer); photoBusy = false; });
}

function maybePhoto(s) {
  var key = photoKeyOf(s);
  if (key !== photoKey && Date.now() >= photoRetryAt) { loadPhoto(key); }
}

function renderIncidents(list) {
  var ol = $("lista_inc");
  while (ol.firstChild) { ol.removeChild(ol.firstChild); }
  for (var i = 0; i < list.length; i++) {
    var it = list[i], li = document.createElement("li");
    var conf = (typeof it.confianza === "number") ? it.confianza.toFixed(2) : "-";
    li.className = "peq";
    li.textContent = (it.hora || "-") + " | " + (it.estacion || "-") + " | " + (it.categoria || "-") + " | conf " + conf + " | " + (it.estado || "-") + " | " + (it.id || "-");
    ol.appendChild(li);
  }
  put("inc_txt", list.length ? "" : "Sin incidencias");
}

__MAP_DRAW_JS__
var mapTrack = null, mapIncidents = [], mapTrail = [], mapReady = false, mapPose = null;
var SHOW_MAP = false;  // H4: el mapa de residuos no se muestra en el panel (sigue en /mapa)
function loadMap() {
  if (!SHOW_MAP) { return; }
  fetch("/api/mapa", { headers: { "X-Panel-Token": token }, cache: "no-store" }).then(function (r) {
    if (r.status !== 200) { return null; }
    return r.json();
  }).then(function (d) {
    if (!d) { return; }
    mapTrack = d.pista || null; mapReady = true; $("mapa_caja").hidden = false;
    drawMini();
  }).catch(function () {});
}
function drawMini() {
  if (!mapReady) { return; }
  var open = mapIncidents.filter(function (i) { return i.estado === "pendiente"; });
  drawMap($("mapa_mini"), mapTrack, mapPose, mapTrail, open, null, null);
  put("mapa_txt", (mapPose ? "Robot: x " + mapPose.x_cm + " cm, y " + mapPose.y_cm + " cm (" + mapPose.source + ")" : "Posici\u00f3n del robot no disponible") + " \u00b7 " + open.length + " residuo(s) pendiente(s)");
}
$("mapa_copiar").addEventListener("click", function () {
  var url = location.origin + "/mapa?clave=" + encodeURIComponent(token);
  var done = function () { put("mapa_copiado", " Copiado: p\u00e9galo en el otro dispositivo."); };
  if (navigator.clipboard && navigator.clipboard.writeText) { navigator.clipboard.writeText(url).then(done, function () { window.prompt("Copia este enlace:", url); }); }
  else { window.prompt("Copia este enlace:", url); }
});
function trackPose(s) {
  var p = s && s.pose;
  if (!p || typeof p.x_cm !== "number") { mapPose = null; drawMini(); return; }
  mapPose = p;
  var last = mapTrail[mapTrail.length - 1];
  if (!last || Math.abs(last[0] - p.x_cm) + Math.abs(last[1] - p.y_cm) > 1) { mapTrail.push([p.x_cm, p.y_cm]); if (mapTrail.length > 300) { mapTrail.shift(); } }
  drawMini();
}
function pollMapIncidents() {
  if (!mapReady || document.hidden) { return; }
  fetch("/api/mapa/incidencias", { headers: { "X-Panel-Token": token }, cache: "no-store" }).then(function (r) {
    return r.status === 200 ? r.json() : null;
  }).then(function (d) { if (d && Array.isArray(d.incidencias)) { mapIncidents = d.incidencias; drawMini(); } }).catch(function () {});
}

function pollIncidents() {
  pollMapIncidents();
  if (document.hidden) { return; }
  fetch("/api/incidencias", { headers: { "X-Panel-Token": token }, cache: "no-store" }).then(function (r) {
    return r.json().then(function (j) {
      if (r.status === 200 && j && Array.isArray(j.incidencias)) {
        renderIncidents(j.incidencias);
        if (j.error) { put("inc_txt", "Incidencias no disponibles"); }
      }
    });
  }).catch(function () {});
}

function openReport(missionId) {
  if (!/^[A-Za-z0-9_-]{1,64}$/.test(missionId)) { return; }
  var win = window.open("about:blank", "_blank");
  if (!win) {
    put("msg", "Permita ventanas emergentes para ver el informe.");
    return;
  }
  try { win.opener = null; } catch (e) {}
  put("msg", "Abriendo informe " + missionId + "...");
  fetch("/api/misiones/" + encodeURIComponent(missionId) + "/informe", {
    headers: { "X-Panel-Token": token },
    cache: "no-store"
  }).then(function (r) {
    if (r.status !== 200) {
      if (win && !win.closed) { try { win.close(); } catch (e) {} }
      put("msg", "No se pudo abrir el informe (" + r.status + ").");
      return;
    }
    return r.blob().then(function (b) {
      var blob = new Blob([b], { type: "text/html;charset=utf-8" });
      var url = URL.createObjectURL(blob);
      if (win && !win.closed) { win.location.replace(url); }
      setTimeout(function () { URL.revokeObjectURL(url); }, 600000);
      put("msg", "Informe " + missionId + " abierto.");
    });
  }).catch(function () {
    if (win && !win.closed) { try { win.close(); } catch (e) {} }
    put("msg", "No se pudo abrir el informe.");
  });
}

var PANEL_LIST_MAX = 5;  // informes y exámenes: solo los 5 más recientes (sin scroll infinito)

function renderMissions(list) {
  list = list.slice(0, PANEL_LIST_MAX);
  var ol = $("lista_misiones");
  while (ol.firstChild) { ol.removeChild(ol.firstChild); }
  for (var i = 0; i < list.length; i++) {
    var m = list[i] || {}, li = document.createElement("li"), span = document.createElement("span");
    var bays = Array.isArray(m.bays) ? m.bays : [], bayParts = [];
    for (var j = 0; j < bays.length; j++) {
      var b = bays[j] || {};
      bayParts.push((b.station_id || "-") + ": " + (b.final_state || b.local_decision || "-"));
    }
    var rounds = (typeof m.rounds_completed === "number" ? m.rounds_completed : "-") + "/" + (typeof m.rounds_total === "number" ? m.rounds_total : "-");
    var inc = typeof m.incidents_total === "number" ? m.incidents_total : "-";
    var api = (typeof m.api_calls_ok === "number" ? m.api_calls_ok : 0) + "/" + (typeof m.api_calls_total === "number" ? m.api_calls_total : 0);
    var sim = m.simulated === true ? " [SIM]" : "";
    li.className = "peq";
    span.textContent = (m.mission_id || "-") + sim + " | " + (m.outcome || "-") + " | rondas " + rounds + (bayParts.length ? " | " + bayParts.join(", ") : "") + " | inc " + inc + " | API " + api;
    li.appendChild(span);
    if (m.has_report_html === true && typeof m.mission_id === "string") {
      var btn = document.createElement("button");
      btn.type = "button";
      btn.className = "btn_informe";
      btn.textContent = "Ver informe";
      (function (id) {
        btn.addEventListener("click", function () { openReport(id); });
      })(m.mission_id);
      li.appendChild(btn);
    }
    ol.appendChild(li);
  }
  put("misiones_txt", list.length ? "" : "Sin misiones anteriores");
}

function pollMissions() {
  if (document.hidden) { return; }
  fetch("/api/misiones", { headers: { "X-Panel-Token": token }, cache: "no-store" }).then(function (r) {
    return r.json().then(function (j) {
      if (r.status === 200 && j && Array.isArray(j.missions)) {
        renderMissions(j.missions);
      }
    });
  }).catch(function () {});
}

function resetView() {
  mapTrail = [];
  render({}); renderIncidents([]); photoKey = null; showPhoto(null); pollMissions();
}

function onInstance(id) {
  if (typeof id !== "string" || id === "") { return; }
  if (instanceId !== null && id !== instanceId) {
    resetView();
    put("msg", "Nueva misi\\u00f3n conectada");
  }
  instanceId = id;
}

function startBlockReason() {
  var now = Date.now();
  if (document.hidden) { return "Pesta\\u00f1a en segundo plano: vuelva a esta pesta\\u00f1a."; }
  if (now - beatOkAt >= LOST_MS) { return "Sin latidos aceptados por el robot en el \\u00faltimo segundo."; }
  if (now - stateOkAt >= LOST_MS) { return "Sin estado reciente del robot (m\\u00e1s de 1 s)."; }
  if (manualPaused && !linkPaused && !resumeReady) { return "Pausa: el robot a\u00fan se est\u00e1 deteniendo; espere para CONTINUAR."; }
  if (linkPaused && !resumeReady) { return "Enlace recuper\\u00e1ndose: espere 1 s de latido estable para CONTINUAR."; }
  return "";
}

function updateStart() {
  var why = startBlockReason();
  $("inicio").disabled = why !== "";
  $("inicio_motivo").textContent = why;
}

var REJECT_HELP = {
  LINK_NOT_STABLE: "El enlace acaba de volver. Espere un segundo con esta pesta\\u00f1a visible y pulse CONTINUAR otra vez.",
  LINK_NOT_ALIVE: "El robot no ve latidos recientes de esta pesta\\u00f1a. Mantenga esta pesta\\u00f1a visible, espere a que el enlace est\\u00e9 vivo y pulse INICIO otra vez.",
  STOP_LATCHED: "Hay una parada enclavada. Rev\\u00edsela y rearme antes de iniciar.",
  MISSION_ENDED: "La misi\\u00f3n ya termin\\u00f3: no se puede iniciar otra ronda. Pulse FIN DE PRUEBA para cerrar y guardar las evidencias y lance una misi\\u00f3n nueva.",
  NO_LINE_UNDER_ROBOT: "El robot no ve la l\\u00ednea debajo. Col\\u00f3quelo sobre la cinta (los grises deben marcar L\\u00cdNEA) y pulse otra vez."
};

function rejectText(reason) {
  var help = REJECT_HELP[reason] || "El robot no ha aceptado el inicio. Compruebe el estado y reint\\u00e9ntelo.";
  return "INICIO RECHAZADO (" + reason + "): " + help;
}

function onVisibility() {
  var note = $("oculta");
  if (document.hidden) { return; }
  lastRecvAt = null;  // el hueco de la pestaña oculta no es un fallo del enlace: sin falso SUPERA 1 s
  note.textContent = "PESTA\\u00d1A EN SEGUNDO PLANO: el robot se parar\\u00e1";
  note.style.display = "block";
  if (noteTimer) { clearTimeout(noteTimer); }
  noteTimer = setTimeout(function () { note.style.display = "none"; }, HIDDEN_NOTE_MS);
  beat(); poll(); pollMissions(); updateStart();
}

var finishedOk = false;  // FIN DE PRUEBA aceptado: el programa se cierra; su silencio no es un corte de wifi
function checkLink() {
  var gap = Date.now() - lastOk;
  lost = gap > LOST_MS;
  $("enlace").style.display = lost && !finishedOk ? "block" : "none";
  $("fin_prueba").style.display = lost && finishedOk ? "block" : "none";
  updateStart();
  renderLinkBanner();
  put("ultimo", "\\u00daltimo dato: " + lastDataTime);
  renderFreq();
  renderBeatFreq();
}

var INTERVAL_FLUSH_MS = 5000, MAX_IVALS = 1000;
var lastRecvAt = null, ivals = [], lostPolls = 0;
function recordInterval() {
  var now = performance.now();
  if (lastRecvAt !== null) { ivals.push(now - lastRecvAt); if (ivals.length > MAX_IVALS) { ivals.shift(); } }
  lastRecvAt = now;
}
function pct(sorted, p) { return sorted[Math.min(sorted.length - 1, Math.max(0, Math.ceil(p * sorted.length) - 1))]; }
function r1(v) { return Math.round(v * 10) / 10; }
function flushIntervals() {
  var n = ivals.length, lostNow = lostPolls;
  if (n === 0 && lostNow === 0) { return; }
  var sorted = ivals.slice().sort(function (a, b) { return a - b; }), sum = 0, i;
  for (i = 0; i < n; i++) { sum += sorted[i]; }
  var batch = n ? { n: n, media_ms: r1(sum / n), p50_ms: r1(pct(sorted, 0.5)), p95_ms: r1(pct(sorted, 0.95)), max_ms: r1(sorted[n - 1]), perdidas: Math.min(lostNow, MAX_IVALS), nominal_ms: POLL_MS }
                  : { n: 0, media_ms: 0, p50_ms: 0, p95_ms: 0, max_ms: 0, perdidas: Math.min(lostNow, MAX_IVALS), nominal_ms: POLL_MS };
  ivals = []; lostPolls = 0;
  put("intervalo_med", (batch.max_ms > UPDATE_LIMIT_MS ? "SUPERA 1 s · " : "") + "Intervalo recibido (5 s): media " + batch.media_ms + " ms · p95 " + batch.p95_ms + " ms · máx " + batch.max_ms + " ms · pérdidas " + batch.perdidas);
  $("intervalo_med").className = "peq" + (batch.max_ms > UPDATE_LIMIT_MS ? " f_mal" : "");
  call("POST", "/api/panel-intervalos", batch).then(function () {}, function () {});
}

function poll() {
  if (document.hidden) { lastRecvAt = null; return; }
  if (pollsInFlight >= MAX_POLLS_IN_FLIGHT) { return; }
  pollsInFlight++;
  call("GET", "/api/estado").then(function (r) {
    pollsInFlight--;
    if (r.status !== 200) { lostPolls++; }
    if (r.status === 200) {
      recordInterval();
      if (lost) { put("msg", "Contacto recuperado: latidos y sondeo reanudados."); }
      onInstance(r.data.instance_id);
      lastOk = stateOkAt = Date.now(); arrivals.push(lastOk); lastDataTime = r.data.server_time || new Date().toISOString(); render(r.data); maybePhoto(r.data); updateStart(); }
    else { put("msg", "Acceso denegado (token) o error " + r.status); }
  }, function () { pollsInFlight--; lostPolls++; });
}

function beat() {
  if (document.hidden) { return; }
  call("POST", "/api/latido", {}).then(function (r) {
    if (r.status !== 200 || !r.data) { return; }
    if (r.data.reason === "OTHER_CONTROLLER") {
      beatOkAt = 0;
      put("msg", "Otra pestaña tiene el mando. PARADA sigue disponible aquí.");
      updateStart();
    } else if (r.data.accepted === true) {
      lastOk = beatOkAt = Date.now(); beatArrivals.push(lastOk); renderBeatFreq();
    }
  }, function () {});
}

$("parada").addEventListener("click", function () {
  put("msg", "Enviando PARADA...");
  call("POST", "/api/parada", { id: randomId() }).then(function (r) {
    put("msg", "PARADA: " + (r.data.reason || r.status));
  }, function () { put("msg", "No se pudo contactar con el robot: deber\\u00eda detenerse por p\\u00e9rdida de enlace, pero no est\\u00e1 confirmado. Use el interruptor de la HAT."); });
});

$("rampa").addEventListener("click", function () {
  confirmTap($("rampa"), "\u00bfLo de delante es la RAMPA? Subir\u00e1 con m\u00e1s potencia; si es una caja o pared, espere", doRampa);
});

function doRampa() {
  put("rampa_res", "Enviando...");
  call("POST", "/api/rampa", {}).then(function (r) {
    var d = r.data || {};
    put("rampa_res", (d.accepted === true ? "Rampa confirmada: " : "No aceptada: ") + (d.reason || r.status));
  }, function () { put("rampa_res", "No se pudo enviar la confirmaci\u00f3n."); });
}

$("revisada").addEventListener("click", function () {
  confirmTap($("revisada"), "\\u00bfLa bah\\u00eda ya ha sido revisada? Esto no mueve el robot", doRevisada);
});

function doRevisada() {
  put("revisada_res", "Enviando...");
  call("POST", "/api/revisada", {}).then(function (r) {
    var d = r.data || {};
    put("revisada_res", (d.accepted === true ? "Revisada: " : "No aceptada: ") + (d.reason || r.status));
  }, function () { put("revisada_res", "No se pudo enviar la confirmaci\\u00f3n."); });
}

$("inicio").addEventListener("click", function () {
  confirmTap($("inicio"), "\\u00bfZona despejada y persona junto al robot?", doInicio);
});

function doInicio() {
  var startId = (((linkPaused || manualPaused || puedeContinuar) ? "reanudar-" : "") + randomId()).slice(0, 64);
  rememberIntent(startId, "INICIO");
  call("POST", "/api/inicio", { id: startId }).then(function (r) {
    var ok = r.data && r.data.accepted === true, reason = (r.data && r.data.reason) || r.status;
    put("msg", ok ? "INICIO: " + reason : rejectText(reason));
  }, function () { put("msg", "No se pudo enviar INICIO."); });
}

initLabels();
document.addEventListener("visibilitychange", onVisibility);
setInterval(beat, HEARTBEAT_MS);
setInterval(poll, POLL_MS);
setInterval(flushIntervals, INTERVAL_FLUSH_MS);
setInterval(checkLink, 250);
setInterval(pollIncidents, INC_MS);
beat(); poll(); pollIncidents(); loadMap();
setInterval(pollMissions, INC_MS);
beat(); poll(); pollIncidents(); pollMissions(); loadMap();
</script>
</body>
</html>
"""

from robotica.web_map_page import MAP_DRAW_JS  # noqa: E402 - dibujo compartido con /mapa

PAGE_HTML = PAGE_HTML.replace("__MAP_DRAW_JS__", MAP_DRAW_JS)
