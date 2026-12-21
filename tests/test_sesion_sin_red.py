"""Sesión de clase sin red ni RTC: hora, preparar_sesion --sin-red, P04 sin Internet, evidencias (solo POSIX)."""

import importlib.util
import os
import shutil
import stat
import subprocess
import sys
import tarfile
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SH = shutil.which("sh")
POSIX = os.name == "posix" and SH is not None
SCRIPTS = ("preparar_sesion", "ensayo_mision", "p04_sin_internet", "red_internet", "recoger_evidencias")
MISSION_JSON = ('{"tool": "mission", "ronda": 1, "rondas": 1, "outcome": "ROUTE_COMPLETED", '
                '"final": {"elapsed_s": 5.5, "distance_cm": 31.5, "local_latency_ms": 90}}')


def ejecutable(ruta: Path, texto: str) -> Path:
    ruta.write_text("#!/bin/sh\n" + texto, encoding="utf-8", newline="\n")
    ruta.chmod(ruta.stat().st_mode | stat.S_IXUSR)
    return ruta


def cargar_check_sesion():
    spec = importlib.util.spec_from_file_location("check_sesion_sr", ROOT / "tools" / "check_sesion.py")
    modulo = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = modulo
    spec.loader.exec_module(modulo)
    return modulo


class CheckSesionHoraTests(unittest.TestCase):
    def test_ntp_no_sincronizado_es_aviso(self):
        modulo = cargar_check_sesion()
        for salida in ("NTPSynchronized=no", "NTPSynchronized=no\n", ""):
            with self.subTest(salida=salida):
                self.assertEqual(modulo.check_hora(0, salida).status, "AVISO")

    def test_ntp_sincronizado_es_ok(self):
        modulo = cargar_check_sesion()
        self.assertEqual(modulo.check_hora(0, "NTPSynchronized=yes").status, "OK")

    def test_timedatectl_que_falla_es_aviso(self):
        modulo = cargar_check_sesion()
        self.assertEqual(modulo.check_hora(1, "NTPSynchronized=yes").status, "AVISO")


@unittest.skipUnless(POSIX, "requiere sh nativo de POSIX")
class BaseSesion(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(prefix="sinred")
        self.addCleanup(tmp.cleanup)
        self.tmp = Path(tmp.name)
        self.repo = self.tmp / "repo"
        for sub in ("scripts", "tools", "datos", "deploy/supervisor", "models/actual"):
            (self.repo / sub).mkdir(parents=True)
        for nombre in SCRIPTS:
            shutil.copy(ROOT / "scripts" / f"{nombre}.sh", self.repo / "scripts")
        for nombre in ("resumen_ensayos.py", "mediciones.py"):
            shutil.copy(ROOT / "tools" / nombre, self.repo / "tools")
        shutil.copy(ROOT / "sesion.env.example", self.repo)
        self.fakes = self.tmp / "fakes"
        self.fakes.mkdir()
        self.si = self.tmp / "si.txt"
        self.si.write_text("s\n", encoding="utf-8")

    def ejecutar(self, nombre, *args, entrada="", **env):
        entorno = {**os.environ, **{k: str(v) for k, v in env.items()}}
        return subprocess.run([SH, str(self.repo / "scripts" / f"{nombre}.sh"), *args], input=entrada,
                              capture_output=True, text=True, env=entorno, cwd=self.tmp, timeout=60)


class PrepararSesionTests(BaseSesion):
    def setUp(self):
        super().setUp()
        (self.repo / "datos" / "sesion.env").write_text(
            f'UAX_PANEL_TOKEN=tok\nUAX_PYTHON={self.fakes / "py"}\n', encoding="utf-8")
        ejecutable(self.fakes / "py", "exit 0\n")
        self.td_log = self.tmp / "td.log"
        self.td = ejecutable(self.fakes / "td", f'echo "$*" >> "{self.td_log}"\n[ "$1" = show ] && echo no\nexit 0\n')
        self.git_fetch_falla = ejecutable(
            self.fakes / "git", 'case "$*" in *fetch*) exit 1 ;; *rev-parse*) echo abc123 ;; esac\nexit 0\n')
        (self.repo / "models" / "actual" / "model.tflite").write_bytes(b"modelo")
        self.sha = ejecutable(self.fakes / "sha", 'echo "1540eb0eaacf03c9d12eafe3f336b4556c78487c80a26cdd37528454964369d9  $1"\n')
        self.sensores = ejecutable(self.fakes / "sens.sh", 'echo \'{"value": 31.5}\'\n')
        self.pinctrl = ejecutable(self.fakes / "pinctrl", 'echo "25: ip    pu | hi // GPIO25 = input"\n')
        self.stat = ejecutable(self.fakes / "stat", 'echo "admin 1770"\n')
        self.lib = self.tmp / "lib"
        self.lib.mkdir()
        for f in ("uax-mcu-hold.sh", "uax-supervisor.sh"):
            (self.repo / "deploy" / "supervisor" / f).write_text(f"#!/bin/sh\n# {f}\n", encoding="utf-8")
            shutil.copy(self.repo / "deploy" / "supervisor" / f, self.lib / f)
        (self.tmp / "run" / "ctl").mkdir(parents=True)
        (self.repo / "cal.json").write_text("{}", encoding="utf-8")
        self.py_cal = ejecutable(self.fakes / "pycal", "echo 2026-12-01\n")
        self.date_log = self.tmp / "date.log"
        self.fecha = ejecutable(
            self.fakes / "fecha",
            f'[ "$1" = -s ] && {{ echo "$*" >> "{self.date_log}"; exit 0; }}\n'
            'case "$1" in +%Y) echo 2026 ;; +%Y-%m-%d) echo 2026-12-10 ;; *) echo "2026-12-10 10:00:00 CET" ;; esac\n')

    def entorno(self, **extra):
        base = dict(
            GIT_CMD=self.git_fetch_falla, TIMEDATECTL_CMD=self.td, SUDO="env", NTP_ESPERA_S=1, PINCTRL_CMD=self.pinctrl,
            VCGENCMD_CMD="no-existe-3", QRENCODE_CMD="no-existe-4", HOSTNAME_CMD="echo 10.0.0.9", SYSTEMCTL_CMD="true",
            SENSORS_SH=self.sensores, RUN_DIR=self.tmp / "run", VENV_PY=self.fakes / "py", SHA256_CMD=self.sha,
            EXTERNAL_SH=self.fakes / "no.sh", STAT_CMD=self.stat, SUPERVISOR_LIB_DIR=self.lib,
            CALIBRACION_JSON=self.repo / "cal.json", PYTHON_BIN=self.py_cal, DATE_CMD=self.fecha)
        base.update(extra)
        return base

    def test_hora_se_ofrece_sin_preguntar_por_ntp(self):
        res = self.ejecutar("preparar_sesion", "--sin-red", entrada="s\n09:30\n2026-12-03\n", **self.entorno())
        log = self.td_log.read_text(encoding="utf-8")
        self.assertNotIn("set-ntp true", log)
        self.assertIn("-s 2026-12-03 09:30:00", self.date_log.read_text(encoding="utf-8"))
        self.assertNotIn("set-ntp true", res.stdout)
        self.assertIn("Hora puesta a mano", res.stdout)

    def test_hora_a_mano_con_ntp_sin_sincronizar_tambien_sin_flag(self):
        res = self.ejecutar("preparar_sesion", entrada="n\n", **self.entorno())
        self.assertIn("Poner la hora a mano", res.stdout)
        self.assertFalse(self.date_log.exists())

    def test_sin_red_acaba_en_todo_listo_si_el_hardware_esta_bien(self):
        res = self.ejecutar("preparar_sesion", "--sin-red", entrada="n\n", **self.entorno())
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        self.assertIn("Todo listo.", res.stdout)
        self.assertNotIn("Falta", res.stdout)  # el modelo se busca en models/actual
        self.assertIn("git fetch", res.stdout)

    def test_modelo_que_no_cuadra_con_metadata_es_fallo(self):
        # La misión da INCIDENCIA en todas las fotos si model.tflite no cuadra con metadata.json.
        import hashlib
        import json as _json

        shutil.copytree(ROOT / "src" / "robotica", self.repo / "src" / "robotica")
        actual = self.repo / "models" / "actual"
        (actual / "labels.txt").write_text("\n".join(["carton_papel", "metal", "organico", "otros_residuos",
                                                       "plastico", "sin_residuo", "vidrio"]) + "\n",
                                          encoding="utf-8")
        clases = (actual / "labels.txt").read_text(encoding="utf-8").split()
        meta = {"clases": clases, "archivos": {"model_int8.tflite": {"sha256": "0" * 64}}}
        (actual / "metadata.json").write_text(_json.dumps(meta), encoding="utf-8")
        env = self.entorno(VENV_PY=sys.executable)
        res = self.ejecutar("preparar_sesion", "--sin-red", entrada="n\n", **env)
        self.assertEqual(res.returncode, 1, res.stdout)
        self.assertIn("Modelo y metadata.json NO cuadran", res.stdout)
        meta["archivos"]["model_int8.tflite"]["sha256"] = hashlib.sha256(b"modelo").hexdigest()
        (actual / "metadata.json").write_text(_json.dumps(meta), encoding="utf-8")
        res = self.ejecutar("preparar_sesion", "--sin-red", entrada="n\n", **env)
        self.assertIn("Modelo y etiquetas: cuadra con metadata.json", res.stdout)

    def test_bateria_ilegible_es_aviso_y_baja_es_fallo(self):
        # Una lectura vacía o con texto no es «batería baja» (bloquearía «Todo listo» sin motivo).
        vacia = ejecutable(self.fakes / "bat_vacia", "exit 0\n")
        res = self.ejecutar("preparar_sesion", "--sin-red", entrada="n\n", **self.entorno(BATTERY_PY=vacia))
        self.assertEqual(res.returncode, 0, res.stdout)
        self.assertIn("No se pudo leer la batería", res.stdout)
        baja = ejecutable(self.fakes / "bat_baja", "echo 6.8\n")
        res = self.ejecutar("preparar_sesion", "--sin-red", entrada="n\n", **self.entorno(BATTERY_PY=baja))
        self.assertEqual(res.returncode, 1, res.stdout)
        self.assertIn("Batería 6.8 V (< 7,0 V)", res.stdout)
        bien = ejecutable(self.fakes / "bat_bien", "echo 8.1\n")
        res = self.ejecutar("preparar_sesion", "--sin-red", entrada="n\n", **self.entorno(BATTERY_PY=bien))
        self.assertIn("Batería 8.1 V", res.stdout)

    def test_sin_red_git_fetch_y_api_son_aviso_pero_sin_flag_son_fallo(self):
        (self.repo / "datos" / "sesion.env").write_text(
            f'UAX_PANEL_TOKEN=tok\nUAX_PYTHON={self.fakes / "py"}\nUAX_API_KEY=k\n', encoding="utf-8")
        api_mala = ejecutable(self.fakes / "api.sh", "exit 1\n")
        con = self.ejecutar("preparar_sesion", "--sin-red", entrada="n\n", **self.entorno(EXTERNAL_SH=api_mala))
        self.assertEqual(con.returncode, 0, con.stdout)
        self.assertIn("! git fetch", con.stdout)
        self.assertIn("! La API NO responde", con.stdout)
        sin = self.ejecutar("preparar_sesion", entrada="n\n", **self.entorno(EXTERNAL_SH=api_mala))
        self.assertEqual(sin.returncode, 1)
        self.assertIn("✘ git fetch falla", sin.stdout)
        self.assertIn("✘ La API NO responde", sin.stdout)

    def test_supervisor_desactualizado_es_fallo_con_comando_de_reinstalacion(self):
        (self.lib / "uax-supervisor.sh").write_text("#!/bin/sh\n# viejo\n", encoding="utf-8")
        res = self.ejecutar("preparar_sesion", "--sin-red", entrada="n\n", **self.entorno())
        self.assertEqual(res.returncode, 1)
        self.assertIn("✘ uax-supervisor.sh DIFIERE", res.stdout)
        self.assertIn("sudo sh scripts/install_services.sh", res.stdout)
        self.assertNotIn("Todo listo", res.stdout)

    def test_supervisor_no_instalado_es_fallo(self):
        shutil.rmtree(self.lib)
        res = self.ejecutar("preparar_sesion", "--sin-red", entrada="n\n", **self.entorno())
        self.assertEqual(res.returncode, 1)
        self.assertIn("sudo sh scripts/install_services.sh", res.stdout)

    def test_ano_anterior_a_2026_es_fallo(self):
        fecha = ejecutable(self.fakes / "fecha", 'case "$1" in +%Y) echo 1970 ;; *) echo 1970-01-01 ;; esac\n')
        res = self.ejecutar("preparar_sesion", "--sin-red", entrada="n\n", **self.entorno(DATE_CMD=fecha))
        self.assertEqual(res.returncode, 1)
        self.assertIn("anterior a 2026", res.stdout)


class EnsayoMisionTests(BaseSesion):
    def setUp(self):
        super().setUp()
        (self.repo / "datos" / "sesion.env").write_text(
            'UAX_PANEL_TOKEN=tok\nBOTON_ARGS="--boton-falso x"\nSERVO_ARGS="--servo-falso"\n', encoding="utf-8")
        self.mision = ejecutable(self.fakes / "mission.sh", f"echo \"ARGS: $*\"\necho '{MISSION_JSON}'\n")

    def lanzar(self, *args, **env):
        return self.ejecutar("ensayo_mision", "--ensayo", "7", "--banco", "--persona", "Ana", *args,
                             MISSION_SH=self.mision, HOSTNAME_CMD="echo 10.0.0.9", ENTRADA_CONFIRMACION=self.si, **env)

    def test_aborta_si_el_ano_es_anterior_a_2026(self):
        fecha = ejecutable(self.fakes / "fecha", 'case "$1" in +%Y) echo 1970 ;; *) echo 1970-01-01 ;; esac\n')
        res = self.lanzar(DATE_CMD=fecha)
        self.assertEqual(res.returncode, 1)
        self.assertIn("1970", res.stderr)
        self.assertIn("sudo date -s", res.stderr)
        self.assertFalse((self.repo / "datos" / "ensayos").exists())

    def test_intervenciones_se_anota_en_notas(self):
        res = self.lanzar("--intervenciones", "2", "--notas", "bateria baja")
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        csv_texto = (self.repo / "datos" / "ensayos.csv").read_text(encoding="utf-8-sig")
        self.assertIn("intervenciones=2", csv_texto)
        self.assertIn("bateria baja", csv_texto)
        sys.path.insert(0, str(ROOT / "tools"))
        import comparar_ensayos
        self.assertEqual(comparar_ensayos.extraer_intervenciones("bateria baja; intervenciones=2"), "2")

    def test_intervenciones_sin_notas(self):
        res = self.lanzar("--intervenciones", "0")
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        self.assertIn("intervenciones=0", (self.repo / "datos" / "ensayos.csv").read_text(encoding="utf-8-sig"))

    def test_intervenciones_invalido(self):
        for valor in ("-1", "a", ""):
            with self.subTest(valor=valor):
                res = self.lanzar("--intervenciones", valor)
                self.assertEqual(res.returncode, 2)

    def test_aviso_final_pide_distancia_parada(self):
        res = self.lanzar()
        self.assertIn("--ensayo distancia_parada", res.stdout)
        self.assertNotIn("distancia_frenado", res.stdout)


class P04YRedInternetTests(BaseSesion):
    def falsos(self, con_ruta=True, con_ipv6=False):
        estado = self.tmp / "ruta_cortada"
        estado.touch(exist_ok=True)
        if con_ruta:
            estado.unlink()
        activa6 = self.tmp / "ipv6_activa"
        if con_ipv6:
            activa6.touch()
        mkdir_rutas = self.tmp / "rutas_lan"
        mkdir_rutas.mkdir(exist_ok=True)
        ip = ejecutable(self.fakes / "ip", f"""
echo "$*" >> "{self.tmp}/ip.log"
cortada="{estado}"
activa6="{activa6}"
rutas="{mkdir_rutas}"
v4="default via 192.168.1.1 dev wlan0 metric 600"
v6="default via fe80::1 dev wlan0 proto ra metric 600 pref medium"
case "$*" in
  "route show default") [ -e "$cortada" ] || echo "$v4" ;;
  "-6 route show default") [ "${{FALLA_LEER_IPV6:-0}}" != 1 ] || exit 1; [ ! -e "$activa6" ] || echo "$v6" ;;
  "route del default"*) touch "$cortada" ;;
  "route add default"*) [ "${{FALLA_RESTAURAR_IPV4:-0}}" != 1 ] || exit 1; rm -f "$cortada" ;;
  "-6 route del default"*) rm -f "$activa6" ;;
  "-6 route add default"*) touch "$activa6" ;;
  "route add "*) printf '%s\n' "${{*#route add }}" > "$rutas/$(printf '%s' "$3" | tr / _)";;
  "route del "*) [ "${{FALLA_BORRAR_LAN:-}}" != "$3" ] || exit 1; rm -f "$rutas/$(printf '%s' "$3" | tr / _)";;
  "route show "*) f="$rutas/$(printf '%s' "$3" | tr / _)"; [ ! -f "$f" ] || cat "$f";;
  "-4 addr") echo "    inet 192.168.1.50/24 scope global wlan0" ;;
esac
""")
        ping = ejecutable(self.fakes / "ping", f'case "$*" in *8.8.8.8*) [ ! -e "{estado}" ] ;; *) exit 0 ;; esac\n')
        return {"SUDO": "env", "IP_CMD": ip, "PING_CMD": ping, "DATOS_P04": self.repo / "datos" / "p04"}

    def ip_log(self):
        p = self.tmp / "ip.log"
        return p.read_text(encoding="utf-8") if p.exists() else ""

    def test_p04_help_incluye_ejemplo_de_linea(self):
        res = self.ejecutar("p04_sin_internet", "--help")
        self.assertEqual(res.returncode, 0)
        self.assertIn("--mision -- --ensayo", res.stdout)
        self.assertIn("--linea", res.stdout)

    def test_p04_sin_ruta_por_defecto_es_estado_valido(self):
        res = self.ejecutar("p04_sin_internet", "--persona", "Ana", entrada="\n\n\nn\n", **self.falsos(con_ruta=False))
        self.assertNotEqual(res.returncode, 1, res.stdout + res.stderr)
        self.assertIn("Ya sin Internet", res.stdout)
        self.assertNotIn("Nada que hacer", res.stderr)
        self.assertNotIn("route del", self.ip_log())

    def test_p04_mision_sin_ruta_por_defecto_lanza_la_mision(self):
        mision = ejecutable(self.fakes / "ensayo.sh", f'echo "$*" > "{self.tmp}/args.txt"\n')
        res = self.ejecutar("p04_sin_internet", "--persona", "Ana", "--mision", "--", "--ensayo", "3", "--linea",
                            MISION_SH=mision, **self.falsos(con_ruta=False))
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        self.assertEqual((self.tmp / "args.txt").read_text().strip(), "--ensayo 3 --linea")

    def test_red_internet_estado(self):
        con = self.ejecutar("red_internet", "estado", **self.falsos(con_ruta=True))
        self.assertEqual(con.returncode, 0, con.stderr)
        self.assertIn("CON Internet", con.stdout)
        sin = self.ejecutar("red_internet", "estado", **self.falsos(con_ruta=False))
        self.assertIn("SIN Internet", sin.stdout)

    def test_red_internet_cortar_y_restaurar_desde_otra_terminal(self):
        env = self.falsos(con_ruta=True)
        cortar = self.ejecutar("red_internet", "cortar", **env)
        self.assertEqual(cortar.returncode, 0, cortar.stdout + cortar.stderr)
        self.assertIn("route del default via 192.168.1.1", self.ip_log())
        self.assertIn("route add 192.168.0.0/16 via 192.168.1.1 dev wlan0", self.ip_log())
        self.assertTrue((self.repo / "datos" / "p04" / "ruta_default.txt").read_text().strip())
        self.assertIn("SIN Internet", self.ejecutar("red_internet", "estado", **env).stdout)
        restaurar = self.ejecutar("red_internet", "restaurar", **env)
        self.assertEqual(restaurar.returncode, 0, restaurar.stdout + restaurar.stderr)
        self.assertIn("route add default via 192.168.1.1 dev wlan0 metric 600", self.ip_log())
        self.assertIn("route del 192.168.0.0/16 via 192.168.1.1 dev wlan0", self.ip_log())
        self.assertIn("CON Internet", self.ejecutar("red_internet", "estado", **env).stdout)

    def test_red_internet_cortar_dos_veces_no_pierde_la_ruta_guardada(self):
        env = self.falsos(con_ruta=True)
        self.ejecutar("red_internet", "cortar", **env)
        again = self.ejecutar("red_internet", "cortar", **env)
        self.assertEqual(again.returncode, 0, again.stdout + again.stderr)
        self.ejecutar("red_internet", "restaurar", **env)
        self.assertIn("CON Internet", self.ejecutar("red_internet", "estado", **env).stdout)

    def test_red_internet_corta_y_restaura_ipv6_sin_ipv4(self):
        env = self.falsos(con_ruta=False, con_ipv6=True)
        estado = self.ejecutar("red_internet", "estado", **env)
        self.assertIn("ruta por defecto IPv6", estado.stdout)
        self.assertEqual(self.ejecutar("red_internet", "cortar", **env).returncode, 0)
        self.assertIn("-6 route del default via fe80::1", self.ip_log())
        self.assertIn("SIN Internet", self.ejecutar("red_internet", "estado", **env).stdout)
        self.assertEqual(self.ejecutar("red_internet", "cortar", **env).returncode, 0)
        self.assertEqual(self.ejecutar("red_internet", "restaurar", **env).returncode, 0)
        self.assertIn("ruta por defecto IPv6", self.ejecutar("red_internet", "estado", **env).stdout)
        self.assertNotIn("route add 192.168.0.0/16", self.ip_log())

    def test_red_internet_si_falla_restaurar_conserva_respaldo_y_rutas_lan(self):
        env = self.falsos(con_ipv6=True)
        self.assertEqual(self.ejecutar("red_internet", "cortar", **env).returncode, 0)
        ruta = Path(env["DATOS_P04"]) / "ruta_default.txt"
        copia = ruta.read_bytes()
        intento = self.ejecutar("red_internet", "restaurar", FALLA_RESTAURAR_IPV4=1, **env)
        self.assertNotEqual(intento.returncode, 0)
        self.assertEqual(ruta.read_bytes(), copia)
        self.assertNotIn("route del 192.168.0.0/16", self.ip_log())
        self.assertEqual(self.ejecutar("red_internet", "restaurar", **env).returncode, 0)
        self.assertIn("CON Internet", self.ejecutar("red_internet", "estado", **env).stdout)
        self.assertEqual(self.ip_log().count("-6 route add default"), 1)

    def test_red_internet_si_falla_limpieza_lan_se_puede_reintentar(self):
        env = self.falsos()
        self.assertEqual(self.ejecutar("red_internet", "cortar", **env).returncode, 0)
        intento = self.ejecutar("red_internet", "restaurar", FALLA_BORRAR_LAN="172.16.0.0/12", **env)
        self.assertNotEqual(intento.returncode, 0)
        self.assertIn("172.16.0.0/12", (Path(env["DATOS_P04"]) / "rutas_añadidas.txt").read_text(
            encoding="utf-8"))
        self.assertEqual(self.ejecutar("red_internet", "restaurar", **env).returncode, 0)
        self.assertEqual(self.ip_log().count("route add default"), 1)

    def test_red_internet_no_toca_rutas_si_no_puede_leer_ipv6(self):
        env = self.falsos()
        intento = self.ejecutar("red_internet", "cortar", FALLA_LEER_IPV6=1, **env)
        self.assertNotEqual(intento.returncode, 0)
        self.assertNotIn("route del", self.ip_log())
        self.assertNotIn("route add", self.ip_log())

    def test_red_internet_preserva_respaldo_si_reaparece_una_ruta(self):
        env = self.falsos(con_ipv6=True)
        self.assertEqual(self.ejecutar("red_internet", "cortar", **env).returncode, 0)
        ruta = Path(env["DATOS_P04"]) / "ruta_default.txt"
        copia = ruta.read_bytes()
        (self.tmp / "ipv6_activa").touch()  # red regenerada entre el corte y un segundo comando
        intento = self.ejecutar("red_internet", "cortar", **env)
        self.assertNotEqual(intento.returncode, 0)
        self.assertEqual(ruta.read_bytes(), copia)
        self.assertEqual(self.ejecutar("red_internet", "restaurar", **env).returncode, 0)
        self.assertNotIn("-6 route add default", self.ip_log())

    def test_red_internet_restaurar_sin_corte_previo_es_inocuo(self):
        res = self.ejecutar("red_internet", "restaurar", **self.falsos(con_ruta=True))
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        self.assertNotIn("route add default", self.ip_log())

    def test_red_internet_argumento_invalido(self):
        for args in ((), ("borrar",)):
            res = self.ejecutar("red_internet", *args, **self.falsos())
            self.assertEqual(res.returncode, 2)
            self.assertIn("Uso", res.stdout + res.stderr)
        self.assertEqual(self.ejecutar("red_internet", "--help").returncode, 0)


TOOLS = ("date", "mkdir", "cat", "tr", "head", "rm", "ls", "find", "grep", "sed", "awk",
         "mktemp", "tar", "gzip", "du", "cut", "wc", "dirname", "uname", "df", "sha256sum", "cp", "mv")


class EvidenciasTests(BaseSesion):
    def setUp(self):
        super().setUp()
        self.bin = self.tmp / "bin"
        self.bin.mkdir()
        for tool in TOOLS:
            real = shutil.which(tool)
            if real:
                (self.bin / tool).symlink_to(real)
        self.salida = self.tmp / "salida"

    def correr(self, *args, extra_path=None, **env):
        ruta = str(self.bin) + (os.pathsep + str(extra_path) if extra_path else "")
        return subprocess.run([SH, str(self.repo / "scripts" / "recoger_evidencias.sh"), *args],
                              capture_output=True, text=True, cwd=self.repo, timeout=60,
                              env={"PATH": ruta, "TMPDIR": str(self.tmp), **env})

    def test_sha_incluye_models_subcarpeta(self):
        (self.repo / "models" / "actual" / "model.tflite").write_bytes(b"abc")
        res = self.correr("sistema", "--salida", str(self.salida))
        self.assertEqual(res.returncode, 0, res.stderr)
        sha = next(self.salida.glob("*-sistema")) / "models-sha256.txt"
        self.assertIn("models/actual/model.tflite", sha.read_text())
        self.assertIn("OK     models-sha256", (sha.parent / "RESUMEN.txt").read_text())

    def test_scp_usa_pi_host_o_la_ip_junto_a_raspberrypi_local(self):
        (self.repo / "datos" / "x.txt").write_text("hola", encoding="utf-8")
        res = self.correr("empaquetar", "--salida", str(self.salida), PI_HOST="admin@10.1.2.3")
        self.assertEqual(res.returncode, 0, res.stderr)
        self.assertIn("scp admin@10.1.2.3:", res.stdout)
        hostname = ejecutable(self.fakes / "hostname", 'echo "192.168.7.9 fe80::1"\n')
        res = self.correr("empaquetar", "--salida", str(self.salida), extra_path=self.fakes)
        self.assertIn("admin@192.168.7.9:", res.stdout)
        self.assertIn("admin@raspberrypi.local:", res.stdout)

    def test_nombre_por_defecto_sesion_h4_con_fecha(self):
        (self.repo / "datos" / "x.txt").write_text("hola", encoding="utf-8")
        res = self.correr("empaquetar", "--salida", str(self.salida))
        self.assertEqual(res.returncode, 0, res.stderr)
        paquete = next(self.salida.glob("sesion-h4-????-??-??-*.tar.gz"))
        self.assertRegex(paquete.name, r"^sesion-h4-\d{4}-\d{2}-\d{2}-\d{8}-\d{6}\.tar\.gz$")

    def test_log_con_clave_se_incluye_censurado_sin_tocar_el_original(self):
        clave = "A1b2C3d4E5f6G7h8I9"
        log = self.repo / "datos" / "mision.log"
        log.write_text(f"Panel: http://10.0.0.9:8080/?clave={clave}\nUAX_API_KEY=secreto123\nlinea normal\n", encoding="utf-8")
        res = self.correr("empaquetar", "--salida", str(self.salida))
        self.assertEqual(res.returncode, 0, res.stderr)
        self.assertEqual(log.read_text(encoding="utf-8").count(clave), 1)
        paquete = next(self.salida.glob("*.tar.gz"))
        with tarfile.open(paquete) as tar:
            miembros = [m for m in tar.getmembers() if m.name.endswith("mision.log")]
            self.assertEqual(len(miembros), 1)
            texto = tar.extractfile(miembros[0]).read().decode("utf-8")
        self.assertNotIn(clave, texto)
        self.assertNotIn("secreto123", texto)
        self.assertIn("?clave=CENSURADO", texto)
        self.assertIn("linea normal", texto)
        self.assertIn("censurad", res.stderr)


class GitignoreTests(unittest.TestCase):
    @unittest.skipUnless(shutil.which("git"), "requiere git")
    def test_salidas_de_sesion_ignoradas_y_readme_no(self):
        def ignorado(ruta):
            return subprocess.run(["git", "-C", str(ROOT), "check-ignore", "-q", "--no-index", ruta]).returncode == 0
        for ruta in ("mediciones_2026-12-10.csv", "bench_stop_20261210-1.txt", "comparacion_h4.md",
                     "sesiones/2026-12-10/datos_h4/x.csv"):
            with self.subTest(ruta=ruta):
                self.assertTrue(ignorado(ruta))
        for ruta in ("sesiones/2026-12-10/README.md", "sesiones/2026-11-24/README.md"):
            with self.subTest(ruta=ruta):
                self.assertFalse(ignorado(ruta))


if __name__ == "__main__":
    unittest.main()
