"""Pruebas de los scripts de sesión con comandos falsos inyectados (solo POSIX)."""

import contextlib
import io
import json
import os
import random
import shutil
import stat
import subprocess
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SH = shutil.which("sh")
POSIX = os.name == "posix" and SH is not None
SCRIPTS = ("preparar_sesion", "ensayo_mision", "p04_sin_internet", "prueba_api")

MISSION_JSON = (
    '{"tool": "mission", "ronda": 1, "rondas": 1, "outcome": "ROUTE_COMPLETED", '
    '"final": {"elapsed_s": 5.5, "distance_cm": 31.5, "local_latency_ms": 90}}'
)
INFER_JSON = (
    '{"resultados": [{"decision": "INCIDENCIA", "categoria": "plastic", "confianza": 0.91, '
    '"latencia_ms": {"mediana": 80.0, "p95": 95.0}}]}'
)
API_JSON = '{"state": "AVAILABLE", "reason": "ok", "latency_ms": 700.0, "report": {"riesgo": "bajo"}}'


def escribir_ejecutable(ruta: Path, texto: str) -> Path:
    ruta.write_text("#!/bin/sh\n" + texto, encoding="utf-8", newline="\n")
    ruta.chmod(ruta.stat().st_mode | stat.S_IXUSR)
    return ruta


API_FALSA = {"UAX_API_KEY": "k", "UAX_API_PROVIDER": "openai", "UAX_API_MODEL": "m", "UAX_API_URL": "https://x.test",
             "API_PREFLIGHT": "0"}


@unittest.skipUnless(POSIX, "requiere sh nativo de POSIX")

class SintaxisTests(unittest.TestCase):
    def test_sh_n_y_help(self):
        for nombre in SCRIPTS:
            ruta = ROOT / "scripts" / f"{nombre}.sh"
            with self.subTest(script=nombre):
                self.assertEqual(subprocess.run([SH, "-n", str(ruta)]).returncode, 0)
                res = subprocess.run([SH, str(ruta), "--help"], capture_output=True, text=True, timeout=30)
                self.assertEqual(res.returncode, 0, res.stderr)
                self.assertIn("Uso", res.stdout)


@unittest.skipUnless(POSIX, "requiere sh nativo de POSIX")
class ScriptsConFalsosTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory(prefix="sesion")
        self.addCleanup(tmp.cleanup)
        self.tmp = Path(tmp.name)
        self.repo = self.tmp / "repo"
        for sub in ("scripts", "tools", "datos"):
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
        (self.repo / "datos" / "sesion.env").write_text(
            'UAX_PANEL_TOKEN=tok123\nBOTON_ARGS="--boton-falso x"\nSERVO_ARGS="--servo-falso"\n',
            encoding="utf-8")

    def ejecutar(self, nombre, *args, entrada="", **env):
        entorno = {**os.environ, **{k: str(v) for k, v in env.items()}}
        return subprocess.run(
            [SH, str(self.repo / "scripts" / f"{nombre}.sh"), *args],
            input=entrada, capture_output=True, text=True, env=entorno, cwd=self.tmp, timeout=60)

    # ---- ensayo_mision
    def test_fallo_api_local_no_necesita_claves(self):
        res = self.ejecutar("ensayo_mision", "--ensayo", "4", "--api", "--persona", "Ana",
                            "--", "--api-fallo-forzado", "timeout",
                            MISSION_SH=self.mision_falsa(), HOSTNAME_CMD="echo 10.0.0.9",
                            UAX_API_KEY="", ENTRADA_CONFIRMACION=self.si)
        self.assertEqual(res.returncode, 0, res.stderr)
        self.assertIn("--api-externa --api-fallo-forzado timeout", res.stdout)

    def mision_falsa(self, codigo=0):
        return escribir_ejecutable(
            self.fakes / "mission.sh", f"echo \"ARGS: $*\"\necho '{MISSION_JSON}'\nexit {codigo}\n")

    def test_bahia_de_sesion_env_llega_a_la_mision_y_los_args_extra_mandan(self):
        sesion = self.repo / "datos" / "sesion.env"
        sesion.write_text(sesion.read_text(encoding="utf-8") + "BAHIA_MODO=cruce\nBAHIA_CONFIRMACION_S=0.1\n",
                          encoding="utf-8")
        mision = escribir_ejecutable(self.fakes / "bahia.sh", f"printf 'ARG:%s\\n' \"$@\"\necho '{MISSION_JSON}'\n")
        res = self.ejecutar("ensayo_mision", "--previo", "1", "--linea", "--simulado", "--persona", "Ana",
                            "--", "--bahia-confirmacion-s", "0.2",
                            MISSION_SH=mision, HOSTNAME_CMD="echo 10.0.0.9", ENTRADA_CONFIRMACION=self.si)
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        argv = [l[4:] for l in res.stdout.splitlines() if l.startswith("ARG:")]
        self.assertEqual(argv[argv.index("--bahia-modo") + 1], "cruce")
        posiciones = [i for i, a in enumerate(argv) if a == "--bahia-confirmacion-s"]
        self.assertEqual([argv[i + 1] for i in posiciones], ["0.1", "0.2"])  # el último (args tras --) manda

    def test_bahia_invalida_en_sesion_env_aborta(self):
        sesion = self.repo / "datos" / "sesion.env"
        base = sesion.read_text(encoding="utf-8")
        mision = self.mision_falsa()
        for extra in ("BAHIA_MODO=banda\n", "BAHIA_CONFIRMACION_S=0,1\n", "BAHIA_CONFIRMACION_S=1.2.3\n"):
            with self.subTest(extra=extra):
                sesion.write_text(base + extra, encoding="utf-8")
                res = self.ejecutar("ensayo_mision", "--previo", "1", "--linea", "--simulado", "--persona", "Ana",
                                    MISSION_SH=mision, HOSTNAME_CMD="echo 10.0.0.9", ENTRADA_CONFIRMACION=self.si)
                self.assertEqual(res.returncode, 2, res.stdout + res.stderr)
                self.assertNotIn("ARGS:", res.stdout)

    def test_puerto_coincide_en_url_y_argv_real_o_simulado(self):
        casos = [
            ("", (), (), "8080"),
            ("8081", ("--simulado",), (), "8081"),
            ("8081", (), ("--panel-puerto", "8082"), "8082"),
            ("8081", ("--simulado",), ("--panel-puerto=08083",), "8083"),
        ]
        mision = escribir_ejecutable(
            self.fakes / "puertos.sh",
            f"printf 'ARG:%s\\n' \"$@\"\necho '{MISSION_JSON}'\n",
        )
        for puerto_env, modo, extra, esperado in casos:
            with self.subTest(puerto_env=puerto_env, extra=extra):
                res = self.ejecutar("ensayo_mision", "--ensayo", "puerto", "--persona", "Ana",
                                    *modo, "--", *extra, "--extra=con espacios",
                                    PUERTO_PANEL=puerto_env, MISSION_SH=mision,
                                    HOSTNAME_CMD="echo 10.0.0.9", ENTRADA_CONFIRMACION=self.si)
                self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
                self.assertIn(f"http://10.0.0.9:{esperado}/?clave=tok123", res.stdout)
                argv = [l[4:] for l in res.stdout.splitlines() if l.startswith("ARG:")]
                self.assertEqual(argv.count("--panel-puerto"), 1)
                self.assertEqual(argv[argv.index("--panel-puerto") + 1], esperado)
                self.assertIn("--extra=con espacios", argv)

    def test_puerto_invalido_o_ambiguo_aborta_antes_de_publicar_url(self):
        for puerto_env, extra in [
            ("0", ()), ("65536", ()), ("número", ()), ("8080", ("--panel-puerto",)),
            ("8080", ("--panel-puerto=",)), ("8080", ("--panel-pu=8081",)),
            ("8080", ("--panel-puerto=8081", "--panel-puerto", "8082")),
        ]:
            with self.subTest(puerto_env=puerto_env, extra=extra):
                res = self.ejecutar("ensayo_mision", "--ensayo", "invalido", "--persona", "Ana",
                                    "--", *extra, PUERTO_PANEL=puerto_env, MISSION_SH=self.mision_falsa(),
                                    HOSTNAME_CMD="echo 10.0.0.9", ENTRADA_CONFIRMACION=self.si)
                self.assertEqual(res.returncode, 2, res.stdout + res.stderr)
                self.assertIn("puerto", res.stderr.lower())
                self.assertNotIn("Panel (", res.stdout)
                self.assertNotIn("ARGS:", res.stdout)

    def test_ensayo_crea_log_y_fila(self):
        res = self.ejecutar("ensayo_mision", "--ensayo", "5", "--suelo", "--rondas", "2", "--api",
                            "--persona", "Ana", "--notas", "nota", "--", "--extra",
                            MISSION_SH=self.mision_falsa(), HOSTNAME_CMD="echo 10.0.0.9",
                            UAX_API_KEY="k", UAX_API_PROVIDER="openai", UAX_API_MODEL="m", UAX_API_URL="u",
                            ENTRADA_CONFIRMACION=self.si)
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        logs = list((self.repo / "datos" / "ensayos").glob("ensayo_5_*.log"))
        self.assertEqual(len(logs), 1)
        texto = logs[0].read_text(encoding="utf-8")
        for esperado in ("--estacion-por-obstaculo 3", "--duracion-s 20", "--rondas 2", "--api-externa",
                         "--boton-falso x", "--servo-falso", "--extra", "--ultrasonido D2:D3"):
            self.assertIn(esperado, texto)
        self.assertIn("http://10.0.0.9:8080/?clave=tok123", res.stdout)
        self.assertIn("distancia_parada", res.stdout)
        self.assertIn("Tras cada ronda: coloca el robot en la salida y pulsa R", res.stdout)
        self.assertIn("Zona despejada", res.stdout)
        csv_texto = (self.repo / "datos" / "ensayos.csv").read_text(encoding="utf-8-sig")
        self.assertIn("ROUTE_COMPLETED", csv_texto)
        self.assertIn(",suelo,Ana,", csv_texto)

    def test_ensayo_banco_sin_estacion_y_error_de_mision_anota_igual(self):
        res = self.ejecutar("ensayo_mision", "--ensayo", "6", "--banco", "--persona", "Luis",
                            MISSION_SH=self.mision_falsa(3), HOSTNAME_CMD="echo 10.0.0.9",
                            ENTRADA_CONFIRMACION=self.si)
        self.assertEqual(res.returncode, 3)
        log = next((self.repo / "datos" / "ensayos").glob("ensayo_6_*.log"))
        texto = log.read_text(encoding="utf-8")
        self.assertIn("--duracion-s 8", texto)
        self.assertNotIn("--estacion-por-obstaculo", texto)
        self.assertTrue((self.repo / "datos" / "ensayos.csv").exists())

    def test_ensayo_simulado_lanza_la_mision_simulada_sin_hardware(self):
        res = self.ejecutar("ensayo_mision", "--ensayo", "11", "--suelo", "--simulado", "--api",
                            "--persona", "Ana", "--notas", "ensayo en casa",
                            MISSION_SH=self.mision_falsa(), HOSTNAME_CMD="echo 10.0.0.9",
                            UAX_API_KEY="k", UAX_API_PROVIDER="openai", UAX_API_MODEL="m", UAX_API_URL="u",
                            ENTRADA_CONFIRMACION=self.si)
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        log = next((self.repo / "datos" / "ensayos").glob("ensayo_11_*.log"))
        orden = next(l for l in log.read_text(encoding="utf-8").splitlines() if l.startswith("ARGS:"))
        for esperado in ("--simulado", "--modo esperar", "--duracion-s 20", "--estacion-por-obstaculo 3",
                         "--sim-caja-cm 100", "--api-externa"):
            self.assertIn(esperado, orden)
        for ausente in ("--ultrasonido", "--cableado-verificado", "--zona-despejada-confirmada",
                        "--interruptor-hat-accesible", "--avance-fisico-supervisado", "--boton-falso",
                        "--servo-falso", "--modelo-dir"):
            self.assertNotIn(ausente, orden)
        # Mantiene la lista y la confirmación «s», con texto de simulación.
        self.assertIn("SIMULACIÓN", res.stdout)
        self.assertNotIn("Mano en el interruptor de la HAT", res.stdout)
        self.assertIn("Escribe s para confirmar", res.stdout)
        csv_texto = (self.repo / "datos" / "ensayos.csv").read_text(encoding="utf-8-sig")
        self.assertIn("[SIMULADO] ensayo en casa", csv_texto)
        # Sin la «s» sigue sin lanzar nada.
        marca = self.tmp / "lanzada"
        mision = escribir_ejecutable(self.fakes / "m2.sh", f'touch "{marca}"\n')
        no = self.tmp / "no.txt"
        no.write_text("n\n", encoding="utf-8")
        res = self.ejecutar("ensayo_mision", "--ensayo", "12", "--simulado", "--persona", "Ana",
                            MISSION_SH=mision, ENTRADA_CONFIRMACION=no)
        self.assertEqual(res.returncode, 2)
        self.assertFalse(marca.exists())

    def test_ensayo_real_no_pasa_simulado(self):
        res = self.ejecutar("ensayo_mision", "--ensayo", "13", "--banco", "--persona", "Ana",
                            MISSION_SH=self.mision_falsa(), HOSTNAME_CMD="echo 10.0.0.9",
                            ENTRADA_CONFIRMACION=self.si)
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        log = next((self.repo / "datos" / "ensayos").glob("ensayo_13_*.log"))
        texto = log.read_text(encoding="utf-8")
        self.assertNotIn("--simulado", texto)
        self.assertIn("--ultrasonido D2:D3", texto)

    def test_ensayo_sin_confirmacion_aborta_sin_lanzar(self):
        marca = self.tmp / "lanzada"
        mision = escribir_ejecutable(self.fakes / "m.sh", f'touch "{marca}"\n')
        for respuesta in ("n\n", "\n", "si\n", ""):
            no = self.tmp / "no.txt"
            no.write_text(respuesta, encoding="utf-8")
            with self.subTest(respuesta=respuesta):
                res = self.ejecutar("ensayo_mision", "--ensayo", "8", "--persona", "Ana",
                                    MISSION_SH=mision, HOSTNAME_CMD="echo 10.0.0.9", ENTRADA_CONFIRMACION=no)
                self.assertEqual(res.returncode, 2, res.stdout + res.stderr)
                self.assertFalse(marca.exists())

    def test_ensayo_rechaza_sin_supervisor_salvo_confirmado(self):
        marca = self.tmp / "lanzada"
        mision = escribir_ejecutable(self.fakes / "m.sh", f'touch "{marca}"\n')
        for flag in ("--sin-s=Pepe", "--sin-supervisor-autorizado-por=Pepe"):
            res = self.ejecutar("ensayo_mision", "--ensayo", "9", "--persona", "Ana", "--", flag,
                                MISSION_SH=mision, ENTRADA_CONFIRMACION=self.si)
            self.assertEqual(res.returncode, 2)
            self.assertFalse(marca.exists())
        res = self.ejecutar("ensayo_mision", "--ensayo", "9", "--persona", "Ana", "--",
                            "--sin-supervisor-autorizado-por", "Pepe",
                            MISSION_SH=mision, ENTRADA_CONFIRMACION=self.si)
        self.assertEqual(res.returncode, 2)
        self.assertFalse(marca.exists())
        res = self.ejecutar("ensayo_mision", "--ensayo", "9", "--persona", "Ana",
                            "--sin-supervisor-confirmado", "--", "--sin-supervisor-autorizado-por", "Pepe",
                            MISSION_SH=mision, HOSTNAME_CMD="echo 10.0.0.9", ENTRADA_CONFIRMACION=self.si)
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        self.assertIn("SIN SUPERVISOR", res.stdout)
        self.assertTrue(marca.exists())

    def test_ensayo_ctrl_c_sin_fichero_de_estado(self):
        mision = escribir_ejecutable(
            self.fakes / "m.sh", f"echo '{MISSION_JSON}'\nkill -TERM $PPID\nsleep 1\n")
        res = self.ejecutar("ensayo_mision", "--ensayo", "10", "--persona", "Ana",
                            MISSION_SH=mision, HOSTNAME_CMD="echo 10.0.0.9", ENTRADA_CONFIRMACION=self.si)
        self.assertEqual(res.returncode, 130, res.stdout + res.stderr)
        self.assertIn("Misión detenida con Ctrl+C: el log y la fila del ensayo se han guardado.", res.stdout)
        self.assertNotIn("terminó con código", res.stdout)
        self.assertIn("ROUTE_COMPLETED", (self.repo / "datos" / "ensayos.csv").read_text(encoding="utf-8-sig"))

    def test_ensayo_api_sin_configurar_explica_que_falta(self):
        marca = self.tmp / "lanzada"
        mision = escribir_ejecutable(self.fakes / "m.sh", f'touch "{marca}"\n')
        res = self.ejecutar("ensayo_mision", "--ensayo", "14", "--api", "--persona", "Ana",
                            MISSION_SH=mision, UAX_API_KEY="k",
                            ENTRADA_CONFIRMACION=self.si)
        self.assertEqual(res.returncode, 1)
        self.assertIn("UAX_API_PROVIDER", res.stderr)
        self.assertIn("UAX_API_MODEL", res.stderr)
        self.assertIn("nano datos/sesion.env", res.stderr)
        self.assertNotIn("API_NOT_CONFIGURED", res.stderr)
        self.assertFalse(marca.exists())

    def test_ensayo_avisa_boton_desactivado_y_sin_terminal(self):
        (self.repo / "datos" / "sesion.env").write_text("UAX_PANEL_TOKEN=tok\nBOTON_ARGS=\n", encoding="utf-8")
        res = self.ejecutar("ensayo_mision", "--ensayo", "15", "--persona", "Ana",
                            MISSION_SH=self.mision_falsa(), ENTRADA_CONFIRMACION=self.tmp / "no_existe")
        self.assertIn("BOTÓN USR DESACTIVADO", res.stderr)
        self.assertEqual(res.returncode, 2)
        self.assertIn("no hay terminal interactiva", res.stderr)
        self.assertNotIn("no se confirmó", res.stderr)

    def test_ensayo_sin_resumen_muestra_cola_del_log_y_explica_causas(self):
        mision = escribir_ejecutable(
            self.fakes / "m.sh",
            "echo 'RONDAS_REQUIRE_KEYBOARD'\necho 'OSError: Address already in use'\n"
            "echo 'LOCAL_MODEL_NOT_LOADABLE'\necho 'SUPERVISOR_NOT_READY'\nexit 4\n")
        res = self.ejecutar("ensayo_mision", "--ensayo", "16", "--persona", "Ana",
                            MISSION_SH=mision, HOSTNAME_CMD="echo 10.0.0.9", ENTRADA_CONFIRMACION=self.si)
        self.assertEqual(res.returncode, 4)
        self.assertIn("La misión no dejó resumen: revisa el log", res.stderr)
        self.assertIn("(últimas 15 líneas:)", res.stderr)
        for esperado in ("SSH en una terminal normal", "Cierra la misión anterior", "pasos 3.2-3.4", "preparar_sesion.sh"):
            self.assertIn(esperado, res.stderr)
        self.assertIn("SIN_RESUMEN", (self.repo / "datos" / "ensayos.csv").read_text(encoding="utf-8-sig"))

    def test_ensayo_exporta_uax_python(self):
        (self.repo / "datos" / "sesion.env").write_text(
            "UAX_PANEL_TOKEN=tok\nBOTON_ARGS=x\nUAX_PYTHON=/venv/py\n", encoding="utf-8")
        mision = escribir_ejecutable(self.fakes / "m.sh", f"echo \"PY=$UAX_PYTHON\"\necho '{MISSION_JSON}'\n")
        res = self.ejecutar("ensayo_mision", "--ensayo", "17", "--persona", "Ana",
                            MISSION_SH=mision, HOSTNAME_CMD="echo 10.0.0.9", ENTRADA_CONFIRMACION=self.si)
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        self.assertIn("PY=/venv/py", res.stdout)

    def test_ensayo_sin_numero_falla(self):
        res = self.ejecutar("ensayo_mision", "--banco", "--persona", "Ana")
        self.assertEqual(res.returncode, 2)

    # ---- modo línea (H4)
    def test_ensayo_linea_arma_la_orden_del_reto(self):
        (self.repo / "calibracion_grises.json").write_text("{}", encoding="utf-8")
        env = self.repo / "datos" / "sesion.env"
        res = self.ejecutar("ensayo_mision", "--ensayo", "3", "--linea", "--persona", "Ana",
                            MISSION_SH=self.mision_falsa(), ENTRADA_CONFIRMACION=self.si)
        self.assertIn("falta --servo-verificado", res.stderr)
        env.write_text(env.read_text(encoding="utf-8").replace("--servo-falso", "--servo-falso --servo-verificado"),
                       encoding="utf-8")
        res = self.ejecutar("ensayo_mision", "--intento", "3", "--linea", "--api", "--persona", "Ana",
                            "--", "--linea-kp", "0.8",
                            MISSION_SH=self.mision_falsa(), HOSTNAME_CMD="echo 10.0.0.9",
                            UAX_API_KEY="k", UAX_API_PROVIDER="openai", UAX_API_MODEL="m", UAX_API_URL="u",
                            ENTRADA_CONFIRMACION=self.si)
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        log = next((self.repo / "datos" / "ensayos").glob("ensayo_intento3_*.log"))
        orden = next(l for l in log.read_text(encoding="utf-8").splitlines() if l.startswith("ARGS:"))
        for esperado in ("--modo linea", "--calibracion-grises calibracion_grises.json", "--grises A0,A1,A2",
                         "--servo-falso", "--servo-verificado", "--duracion-s 60", "--exigir-estacion",
                         "--modelo-dir models/actual",
                         "--api-externa", "--linea-kp 0.8", "--ultrasonido D2:D3", "--boton-falso x"):
            self.assertIn(esperado, orden)
        for ausente in ("--modo esperar", "--estacion-por-obstaculo"):
            self.assertNotIn(ausente, orden)
        self.assertIn("pista despejada, bloque en la pista, bahía marcada, sin personas en la pista", res.stdout)

    def test_ensayo_linea_sin_calibracion_o_sin_servo_aborta(self):
        marca = self.tmp / "lanzada"
        mision = escribir_ejecutable(self.fakes / "m.sh", f'touch "{marca}"\n')
        res = self.ejecutar("ensayo_mision", "--ensayo", "4", "--linea", "--persona", "Ana",
                            MISSION_SH=mision, ENTRADA_CONFIRMACION=self.si)
        self.assertEqual(res.returncode, 1)
        self.assertIn("Calibra primero: sh scripts/calibrate_grayscale.sh", res.stderr)
        self.assertIn("calibrate_grayscale.sh", res.stderr)
        self.assertIn("--con-marca si BAHIA_MODO=marca", res.stderr)
        (self.repo / "calibracion_grises.json").write_text("{}", encoding="utf-8")
        (self.repo / "datos" / "sesion.env").write_text("UAX_PANEL_TOKEN=tok\nBOTON_ARGS=x\nSERVO_ARGS=\n",
                                                        encoding="utf-8")
        res = self.ejecutar("ensayo_mision", "--ensayo", "4", "--linea", "--persona", "Ana",
                            MISSION_SH=mision, ENTRADA_CONFIRMACION=self.si)
        self.assertEqual(res.returncode, 1)
        self.assertIn("SERVO_ARGS vacío", res.stderr)
        self.assertFalse(marca.exists())

    def test_ensayo_linea_simulado_no_exige_calibracion_ni_hardware(self):
        res = self.ejecutar("ensayo_mision", "--ensayo", "5", "--linea", "--simulado", "--persona", "Ana",
                            MISSION_SH=self.mision_falsa(), HOSTNAME_CMD="echo 10.0.0.9",
                            ENTRADA_CONFIRMACION=self.si)
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        log = next((self.repo / "datos" / "ensayos").glob("ensayo_5_*.log"))
        orden = next(l for l in log.read_text(encoding="utf-8").splitlines() if l.startswith("ARGS:"))
        for esperado in ("--simulado", "--modo linea", "--servo-verificado", "--duracion-s 60"):
            self.assertIn(esperado, orden)
        self.assertNotIn("--ultrasonido", orden)

    def test_linea_lleva_siempre_la_api_aunque_se_escriba_tras_el_separador(self):
        (self.repo / "calibracion_grises.json").write_text("{}", encoding="utf-8")
        for extra in ((), ("--api",)):
            with self.subTest(extra=extra):
                res = self.ejecutar("ensayo_mision", "--ensayo", "16", "--linea", "--persona", "Ana",
                                    "--", "--servo-verificado", *extra,
                                    MISSION_SH=self.mision_falsa(), HOSTNAME_CMD="echo 10.0.0.9",
                                    ENTRADA_CONFIRMACION=self.si, **API_FALSA)
                self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
                orden = next(l for l in res.stdout.splitlines() if l.startswith("ARGS:"))
                self.assertEqual(orden.split().count("--api-externa"), 1)
                self.assertNotIn(" --api ", orden + " ")

    def test_linea_sin_api_configurada_no_lanza(self):
        (self.repo / "calibracion_grises.json").write_text("{}", encoding="utf-8")
        res = self.ejecutar("ensayo_mision", "--ensayo", "17", "--linea", "--persona", "Ana",
                            "--", "--servo-verificado", MISSION_SH=self.mision_falsa(),
                            HOSTNAME_CMD="echo 10.0.0.9", ENTRADA_CONFIRMACION=self.si, UAX_API_KEY="")
        self.assertEqual(res.returncode, 1)
        self.assertIn("UAX_API_KEY", res.stderr)

    def test_linea_relanza_la_mision_si_se_cae(self):
        (self.repo / "calibracion_grises.json").write_text("{}", encoding="utf-8")
        cuenta = self.fakes / "veces"
        mision = escribir_ejecutable(self.fakes / "cae.sh", (
            f"echo x >> {cuenta}\necho '{MISSION_JSON}'\n"
            f"[ $(wc -l < {cuenta}) -ge 2 ] && exit 0\nexit 1\n"))
        res = self.ejecutar("ensayo_mision", "--ensayo", "18", "--linea", "--persona", "Ana",
                            "--", "--servo-verificado", MISSION_SH=mision, HOSTNAME_CMD="echo 10.0.0.9",
                            ENTRADA_CONFIRMACION=self.si, **API_FALSA)
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        self.assertEqual(cuenta.read_text().count("x"), 2)
        self.assertIn("Relanzo", res.stdout)

    def test_ensayo_linea_duracion_y_modelo_se_pueden_sobrescribir(self):
        (self.repo / "calibracion_grises.json").write_text("{}", encoding="utf-8")
        res = self.ejecutar("ensayo_mision", "--ensayo", "15", "--linea", "--persona", "Ana",
                            "--", "--servo-verificado",
                            MISSION_SH=self.mision_falsa(), HOSTNAME_CMD="echo 10.0.0.9",
                            ENTRADA_CONFIRMACION=self.si, DURACION_LINEA_S="50", MODELO_DIR="models/otro",
                            **API_FALSA)
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        log = next((self.repo / "datos" / "ensayos").glob("ensayo_15_*.log"))
        orden = next(l for l in log.read_text(encoding="utf-8").splitlines() if l.startswith("ARGS:"))
        self.assertIn("--duracion-s 50", orden)
        self.assertNotIn("--duracion-s 60", orden)
        self.assertIn("--modelo-dir models/otro", orden)

    def test_check_sesion_sh_pasa_modelo_dir_por_defecto_y_sobrescrito(self):
        shutil.copy(ROOT / "scripts" / "check_sesion.sh", self.repo / "scripts")
        py = escribir_ejecutable(self.fakes / "python3", 'echo "PY: $*"\n')
        for extra, esperado in (({}, "--modelo-dir models/actual"), ({"MODELO_DIR": "models/x"}, "--modelo-dir models/x")):
            with self.subTest(extra=extra):
                entorno = {**os.environ, **extra, "PATH": f"{py.parent}{os.pathsep}{os.environ['PATH']}"}
                res = subprocess.run([SH, str(self.repo / "scripts" / "check_sesion.sh")], capture_output=True,
                                     text=True, env=entorno, cwd=self.tmp, timeout=30)
                self.assertIn(esperado, res.stdout, res.stderr)

    def test_calibrate_grayscale_escribe_en_la_raiz_salvo_salida_explicita(self):
        shutil.copy(ROOT / "scripts" / "calibrate_grayscale.sh", self.repo / "scripts")
        py = escribir_ejecutable(self.fakes / "python3", 'echo "PY: $*"\n')
        entorno = {**os.environ, "PATH": f"{py.parent}{os.pathsep}{os.environ['PATH']}"}
        script = str(self.repo / "scripts" / "calibrate_grayscale.sh")
        res = subprocess.run([SH, script, "--con-marca"], capture_output=True, text=True, env=entorno,
                             cwd=self.tmp, timeout=30)
        self.assertIn(f"--salida {self.repo}/calibracion_grises.json --con-marca", res.stdout, res.stderr)
        res = subprocess.run([SH, script, "--salida", "otra.json"], capture_output=True, text=True,
                             env=entorno, cwd=self.tmp, timeout=30)
        self.assertTrue(res.stdout.strip().endswith("--salida otra.json"), res.stdout)

    def test_ensayo_intento_y_previo_se_distinguen_en_el_nombre(self):
        # --intento N -> intentoN y --previo N -> previoN: el log y la fila del CSV no se confunden.
        casos = (("--intento", "7", "intento7"), ("--previo", "2", "previo2"),
                 ("--intento", "intento3", "intento3"), ("--previo", "previo1", "previo1"),
                 ("--ensayo", "7", "7"))
        for opcion, valor, nombre in casos:
            with self.subTest(opcion=opcion, valor=valor):
                res = self.ejecutar("ensayo_mision", opcion, valor, "--banco", "--persona", "Ana",
                                    MISSION_SH=self.mision_falsa(), HOSTNAME_CMD="echo 10.0.0.9",
                                    ENTRADA_CONFIRMACION=self.si)
                self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
                self.assertEqual(len(list((self.repo / "datos" / "ensayos").glob(f"ensayo_{nombre}_*.log"))), 1)
        csv_texto = (self.repo / "datos" / "ensayos.csv").read_text(encoding="utf-8-sig")
        for nombre in ("intento7", "previo2", "intento3", "previo1"):
            self.assertIn(f",{nombre},", csv_texto)
        self.assertNotIn("intentointento", csv_texto)
        self.assertNotIn("previoprevio", csv_texto)

    def test_ensayo_intento_y_previo_validan_el_valor(self):
        for opcion in ("--intento", "--previo"):
            with self.subTest(opcion=opcion):
                res = self.ejecutar("ensayo_mision", opcion, "1;rm", "--banco", "--persona", "Ana",
                                    ENTRADA_CONFIRMACION=self.si)
                self.assertEqual(res.returncode, 2)

    def test_ensayo_linea_args_aceptados_por_el_parser_real_de_la_mision(self):
        # La orden que arma --linea (real y simulada) la acepta el parser de mission_cli y pasa
        # su validación de combinaciones (sin lanzar nada: se sustituyen las comprobaciones de ficheros).
        import sys
        sys.path.insert(0, str(ROOT / "src"))
        from unittest import mock
        from robotica import mission_cli

        (self.repo / "calibracion_grises.json").write_text("{}", encoding="utf-8")
        (self.repo / "datos" / "sesion.env").write_text(
            "UAX_PANEL_TOKEN=tok123456789012345678901234567890\n"
            'BOTON_ARGS="--parada-boton-hat --nivel-activo-boton-hat lo"\n'
            'SERVO_ARGS="--servo-direccion P1 --invertir-direccion --offset-direccion 0 --servo-verificado"\n', encoding="utf-8")
        mision = escribir_ejecutable(
            self.fakes / "mission.sh",
            f"for a in \"$@\"; do printf 'ARG:%s\\n' \"$a\"; done\necho '{MISSION_JSON}'\n")
        for simulado in (False, True):
            with self.subTest(simulado=simulado):
                extra = ("--simulado",) if simulado else ()
                res = self.ejecutar("ensayo_mision", "--linea", "--intento", "1", "--api", *extra,
                                    "--persona", "Ana", MISSION_SH=mision, HOSTNAME_CMD="echo 10.0.0.9",
                                    UAX_API_KEY="k", UAX_API_PROVIDER="openai", UAX_API_MODEL="m",
                                    UAX_API_URL="u", ENTRADA_CONFIRMACION=self.si)
                self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
                log = sorted((self.repo / "datos" / "ensayos").glob("ensayo_intento1_*.log"))[-1]
                argv = [l[4:] for l in log.read_text(encoding="utf-8").splitlines() if l.startswith("ARG:")]
                errores = io.StringIO()
                try:
                    with contextlib.redirect_stderr(errores):
                        args = mission_cli._parser().parse_args(argv)  # noqa: SLF001
                except SystemExit:
                    self.fail(f"mission_cli rechaza la orden de --linea: {errores.getvalue()} {argv}")
                self.assertEqual(args.modo, "linea")
                self.assertEqual(args.duracion_s, mission_cli.MAX_DURATION_LINE_S)
                self.assertTrue(args.exigir_estacion and args.servo_verificado and args.api_externa)
                self.assertEqual(args.simulado, simulado)
                if not simulado:
                    self.assertEqual(str(args.modelo_dir), "models/actual")
                    self.assertEqual(str(args.calibracion_grises), "calibracion_grises.json")
                    self.assertEqual(args.grises, "A0,A1,A2")
                    self.assertTrue(args.parada_boton_hat)
                with mock.patch.dict(os.environ, {"UAX_PANEL_TOKEN": "tok123456789012345678901234567890"}), \
                        mock.patch.object(mission_cli, "_check_line_setup", return_value=None), \
                        mock.patch.object(mission_cli, "_check_model", return_value=None), \
                        mock.patch.object(mission_cli, "_check_api_config", return_value=None):
                    self.assertIsNone(mission_cli._validate(args))  # noqa: SLF001
                for p in log.parent.glob("ensayo_intento1_*.log"):
                    p.unlink()

    # ---- p04
    def falsos_p04(self, infer_ok=True, del_ok=True, ping_siempre=False):
        borrar = f'touch "{self.tmp}/borrada"; exit 0' if del_ok else "exit 1"
        ip =escribir_ejecutable(self.fakes / "ip", f"""
registro="{self.tmp}/ip.log"
echo "$*" >> "$registro"
case "$*" in
  "route show default")
    if [ -e "{self.tmp}/borrada" ] && [ -n "$REPONE" ] && [ ! -e "{self.tmp}/repuesta" ]; then
      touch "{self.tmp}/repuesta"; rm -f "{self.tmp}/borrada"
    fi
    [ -e "{self.tmp}/borrada" ] || echo "default via 192.168.1.1 dev wlan0 metric 600" ;;
  "-6 route show default") [ -n "$V6" ] && [ ! -e "{self.tmp}/borrada6" ] && echo "default via fe80::1 dev wlan0 proto ra metric 600 expires 1500sec pref medium" ;;
  "-6 route del default"*) touch "{self.tmp}/borrada6" ;;
  "-6 route add default"*) touch "{self.tmp}/restaurada6"; rm -f "{self.tmp}/borrada6" ;;
  "-4 addr") echo "    inet 192.168.1.50/24 brd 192.168.1.255 scope global wlan0" ;;
  "route show 10.0.0.0/8") [ -n "$EXISTE_10" ] && echo "10.0.0.0/8 via 1.1.1.1 dev eth0" ;;
  "route show "*) ;;
  "route get "*) echo "$3 via 192.168.1.1 dev wlan0" ;;
  "route del default"*) {borrar} ;;
  "route add default"*) touch "{self.tmp}/restaurada"; rm -f "{self.tmp}/borrada" ;;
esac
""")
        ping = escribir_ejecutable(
            self.fakes / "ping",
            "exit 0\n" if ping_siempre else
            f'case "$*" in *8.8.8.8*) [ -e "{self.tmp}/restaurada" ] ;; *) exit 0 ;; esac\n')
        infer = escribir_ejecutable(
            self.fakes / "infer.sh", f"echo '{INFER_JSON}'\n" + ("" if infer_ok else "exit 1\n"))
        return {"SUDO": "env", "IP_CMD": ip, "PING_CMD": ping, "INFER_SH": infer,
                "DATOS_P04": self.repo / "datos" / "p04", "PYTHON_BIN": shutil.which("python3") or "python3"}

    def llamadas_ip(self):
        return (self.tmp / "ip.log").read_text(encoding="utf-8").splitlines()

    def test_p04_restaura_la_ruta_aunque_falle_la_inferencia(self):
        res = self.ejecutar("p04_sin_internet", "--persona", "Ana", entrada="s\n\n\nn\n",
                            **self.falsos_p04(infer_ok=False))
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        llamadas = self.llamadas_ip()
        self.assertIn("route del default via 192.168.1.1 dev wlan0 metric 600", llamadas)
        redes = ("10.0.0.0/8", "172.16.0.0/12", "192.168.0.0/16")
        pos_del = llamadas.index("route del default via 192.168.1.1 dev wlan0 metric 600")
        for red in redes:
            self.assertLess(llamadas.index(f"route add {red} via 192.168.1.1 dev wlan0"), pos_del)
        pos_add = llamadas.index("route add default via 192.168.1.1 dev wlan0 metric 600")
        self.assertGreater(pos_add, pos_del)
        self.assertEqual(llamadas[-3:], [f"route del {r} via 192.168.1.1 dev wlan0" for r in redes])
        self.assertEqual(
            (self.repo / "datos" / "p04" / "rutas_añadidas.txt").read_text(encoding="utf-8").split(), list(redes))
        self.assertTrue((self.tmp / "restaurada").exists())
        self.assertIn("Internet de vuelta", res.stdout)
        self.assertIn("caso1", (self.repo / "datos" / "p04" / "resumen.md").read_text(encoding="utf-8"))

    def test_p04_tabla_con_datos_reales_de_json(self):
        res = self.ejecutar("p04_sin_internet", entrada="s\n\n\nn\n", **self.falsos_p04())
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        self.assertIn("| caso1 | INCIDENCIA | plastic | 0.910 | 80.0 | 95.0 |", res.stdout)
        self.assertEqual(len(list((self.repo / "datos" / "p04").glob("caso*_*.json"))), 2)

    def test_p04_restaura_si_falla_el_borrado(self):
        res = self.ejecutar("p04_sin_internet", entrada="s\n", **self.falsos_p04(del_ok=False))
        self.assertEqual(res.returncode, 1)
        self.assertTrue((self.tmp / "restaurada").exists())
        self.assertIn("route del 192.168.0.0/16 via 192.168.1.1 dev wlan0", self.llamadas_ip())

    def test_p04_no_borra_rutas_que_ya_existian_y_comprueba_ssh(self):
        res = self.ejecutar("p04_sin_internet", entrada="s\n\n\nn\n", EXISTE_10="1",
                            SSH_CONNECTION="10.0.0.52 5000 10.0.0.2 22", **self.falsos_p04())
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        llamadas = self.llamadas_ip()
        self.assertNotIn("route add 10.0.0.0/8 via 192.168.1.1 dev wlan0", llamadas)
        self.assertNotIn("route del 10.0.0.0/8 via 192.168.1.1 dev wlan0", llamadas)
        self.assertIn("route get 10.0.0.52", llamadas)
        self.assertIn("route del 172.16.0.0/12 via 192.168.1.1 dev wlan0", llamadas)

    def test_p04_vuelve_a_quitar_la_ruta_repuesta_por_networkmanager(self):
        res = self.ejecutar("p04_sin_internet", entrada="s\n\n\nn\n", REPONE="1", **self.falsos_p04())
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        borrados = [l for l in self.llamadas_ip() if l.startswith("route del default")]
        self.assertGreaterEqual(len(borrados), 2)
        self.assertIn("la quito otra vez", res.stderr)
        self.assertIn("| caso1 | INCIDENCIA |", res.stdout)
        self.assertNotIn("NO_VALIDO", res.stdout)
        self.assertTrue((self.tmp / "restaurada").exists())

    def test_p04_quita_y_restaura_la_ruta_ipv6(self):
        res = self.ejecutar("p04_sin_internet", entrada="s\n\n\nn\n", V6="1", **self.falsos_p04())
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        llamadas = self.llamadas_ip()
        self.assertIn("-6 route del default via fe80::1 dev wlan0 proto ra metric 600 pref medium", llamadas)
        self.assertIn("-6 route add default via fe80::1 dev wlan0 proto ra metric 600 pref medium", llamadas)
        self.assertTrue((self.tmp / "restaurada6").exists())

    def test_p04_con_internet_persistente_marca_no_valido_y_restaura(self):
        res = self.ejecutar("p04_sin_internet", entrada="s\n\n\nn\n", **self.falsos_p04(ping_siempre=True))
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        self.assertIn("| caso1 | NO_VALIDO", res.stdout)
        self.assertEqual(list((self.repo / "datos" / "p04").glob("caso*_*.json")), [])
        resumen = (self.repo / "datos" / "p04" / "resumen.md").read_text(encoding="utf-8")
        self.assertIn("NO_VALIDO", resumen)
        self.assertIn("Había Internet", resumen)
        self.assertTrue((self.tmp / "restaurada").exists())

    def test_p04_cancelado_no_toca_nada(self):
        res = self.ejecutar("p04_sin_internet", entrada="n\n", **self.falsos_p04())
        self.assertEqual(res.returncode, 1)
        self.assertNotIn("route del default via 192.168.1.1 dev wlan0 metric 600", self.llamadas_ip())
        self.assertFalse(any(l.startswith(("route add", "route del", "-6 route del")) for l in self.llamadas_ip()))


    # ---- p04 --mision (decisión integrada con LAN, sin Internet)
    def falsa_mision_p04(self, codigo=0):
        return escribir_ejecutable(self.fakes / "ensayo.sh", f"""
echo "$*" > "{self.tmp}/mision_args.txt"
[ -e "{self.tmp}/borrada" ] && touch "{self.tmp}/mision_sin_ruta"
mkdir -p "{self.repo}/datos/telemetria/mision_20990101-000000"
exit {codigo}
""")

    def p04_mision(self, *args, codigo=0, **kw):
        extra = self.falsos_p04(**kw)
        return self.ejecutar("p04_sin_internet", "--persona", "Ana", *args, entrada="s\n",
                             MISION_SH=self.falsa_mision_p04(codigo), **extra)

    def resumen_p04(self):
        return (self.repo / "datos" / "p04" / "resumen.md").read_text(encoding="utf-8")

    def test_p04_mision_restaura_la_ruta_aunque_la_mision_falle(self):
        res = self.p04_mision("--mision", "--", "--ensayo", "5", "--banco", "--rondas", "1", codigo=3)
        self.assertEqual(res.returncode, 3, res.stdout + res.stderr)
        self.assertEqual((self.tmp / "mision_args.txt").read_text().strip(), "--ensayo 5 --banco --rondas 1")
        self.assertTrue((self.tmp / "mision_sin_ruta").exists())
        self.assertTrue((self.tmp / "restaurada").exists())
        self.assertIn("route del 192.168.0.0/16 via 192.168.1.1 dev wlan0", self.llamadas_ip())
        self.assertIn("Internet de vuelta", res.stdout)

    def test_p04_mision_escribe_el_resumen(self):
        res = self.p04_mision("--mision", "--", "--ensayo", "5")
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        resumen = self.resumen_p04()
        self.assertIn("sin_internet_verificado: sí", resumen)
        self.assertIn("LAN_ip: 192.168.1.50", resumen)
        self.assertIn("LAN_puerta_enlace_alcanzable: sí", resumen)
        self.assertIn("codigo_salida_mision: 0", resumen)
        self.assertIn("datos/telemetria/mision_20990101-000000", resumen)
        self.assertNotIn("tok123", res.stdout + res.stderr + resumen)

    def test_p04_mision_registra_codigo_de_fallo(self):
        self.p04_mision("--mision", "--", "--ensayo", "5", codigo=4)
        self.assertIn("codigo_salida_mision: 4", self.resumen_p04())

    def test_p04_mision_no_se_lanza_si_sigue_habiendo_internet(self):
        res = self.p04_mision("--mision", "--", "--ensayo", "5", ping_siempre=True)
        self.assertEqual(res.returncode, 1, res.stdout + res.stderr)
        self.assertFalse((self.tmp / "mision_args.txt").exists())
        self.assertIn("NO_VALIDO", res.stdout + res.stderr)
        self.assertIn("sin_internet_verificado: no", self.resumen_p04())
        self.assertTrue((self.tmp / "restaurada").exists())

    def test_p04_mision_rechaza_api_externa_sin_fallo_forzado(self):
        for api in ("--api-externa", "--api"):
            with self.subTest(api=api):
                res = self.p04_mision("--mision", "--", "--ensayo", "5", api)
                self.assertEqual(res.returncode, 2, res.stdout + res.stderr)
                self.assertIn("api-fallo-forzado", res.stderr)
                self.assertFalse((self.tmp / "mision_args.txt").exists())
                self.assertFalse((self.tmp / "ip.log").exists())

    def test_p04_mision_acepta_api_externa_con_fallo_forzado(self):
        res = self.p04_mision("--mision", "--", "--ensayo", "5", "--api", "--api-fallo-forzado", "error")
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        self.assertIn("--api-fallo-forzado error", (self.tmp / "mision_args.txt").read_text())

    def test_p04_mision_exige_argumentos_y_documenta_ejemplos(self):
        res = self.p04_mision("--mision")
        self.assertEqual(res.returncode, 2, res.stdout + res.stderr)
        ayuda = self.ejecutar("p04_sin_internet", "--help").stdout
        self.assertIn("--mision -- --ensayo", ayuda)
        self.assertIn("--rondas 1", ayuda)

    # ---- prueba_api
    def test_prueba_api_guarda_dos_salidas(self):
        externo = escribir_ejecutable(self.fakes / "ext.sh", f"echo '{API_JSON}'\n")
        capturas = self.repo / "capturas" / "mision"
        capturas.mkdir(parents=True)
        (capturas / "f.jpg").write_bytes(b"x")
        (self.repo / "datos" / "sesion.env").write_text(
            "UAX_API_PROVIDER=openai\nUAX_API_MODEL=m\nUAX_API_KEY=secreta\n", encoding="utf-8")
        ensayos = self.repo / "datos" / "ensayos"
        ensayos.mkdir()
        (ensayos / "ensayo_1_x.log").write_text(MISSION_JSON + "\n", encoding="utf-8")
        res = self.ejecutar("prueba_api", EXTERNAL_SH=externo,
                            PYTHON_BIN=shutil.which("python3") or "python3")
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        self.assertEqual(len(list((self.repo / "datos" / "api").glob("*.json"))), 2)
        self.assertIn("| real | AVAILABLE | ok | 700.0 | bajo |", res.stdout)
        self.assertIn("31.5", res.stdout)
        self.assertNotIn("secreta", res.stdout + res.stderr)

    def test_prueba_api_rutas_con_espacios(self):
        externo = escribir_ejecutable(self.fakes / "ext.sh", f"echo '{API_JSON}'\n")
        datos = self.tmp / "mis datos"
        capturas = self.tmp / "mis capturas"
        (datos / "ensayos").mkdir(parents=True)
        capturas.mkdir()
        (capturas / "f 1.jpg").write_bytes(b"x")
        (datos / "sesion.env").write_text(
            "UAX_API_PROVIDER=openai\nUAX_API_MODEL=m\nUAX_API_KEY=secreta\n", encoding="utf-8")
        (datos / "ensayos" / "ensayo 1 x.log").write_text(MISSION_JSON + "\n", encoding="utf-8")
        res = self.ejecutar("prueba_api", EXTERNAL_SH=externo, DATOS_DIR=datos, CAPTURAS_DIR=capturas,
                            PYTHON_BIN=shutil.which("python3") or "python3")
        self.assertEqual(res.returncode, 0, res.stdout + res.stderr)
        self.assertIn("31.5", res.stdout)
        self.assertEqual(len(list((datos / "api").glob("*.json"))), 2)

    def test_prueba_api_muestra_la_causa_del_fallo(self):
        externo = escribir_ejecutable(
            self.fakes / "ext.sh", 'echo \'{"state": "UNAVAILABLE", "reason": "HTTP_401 clave rechazada"}\'\n')
        capturas = self.repo / "capturas" / "mision"
        capturas.mkdir(parents=True)
        (capturas / "f.jpg").write_bytes(b"x")
        (self.repo / "datos" / "sesion.env").write_text(
            "UAX_API_PROVIDER=openai\nUAX_API_MODEL=m\nUAX_API_KEY=secreta\n", encoding="utf-8")
        res = self.ejecutar("prueba_api", "--distancia-cm", "20", EXTERNAL_SH=externo,
                            PYTHON_BIN=shutil.which("python3") or "python3")
        self.assertIn("| real | UNAVAILABLE | HTTP_401 clave rechazada |", res.stdout)

    # ---- preparar_sesion
    def test_preparar_sesion_hora_a_mano_git_roto_python_y_aviso_camara(self):
        ordenes = self.tmp / "td.log"
        td = escribir_ejecutable(
            self.fakes / "td", f'echo "$*" >> "{ordenes}"\n[ "$1" = show ] && echo no\nexit 0\n')
        git = escribir_ejecutable(
            self.fakes / "git", 'case "$*" in *status*) echo "fatal: repo roto" >&2; exit 128 ;; esac\nexit 0\n')
        fecha = escribir_ejecutable(
            self.fakes / "fecha",
            f'echo "date $*" >> "{ordenes}"\ncase "$1" in +%Y) echo 2026 ;; +%Y-%m-%d) echo 2026-12-03 ;; '
            f'-s) exit 0 ;; *) echo "2026-12-03 09:30:00 UTC" ;; esac\n')
        res = self.ejecutar(
            "preparar_sesion", entrada="s\n09:30\n2026-12-03\n", GIT_CMD=git, TIMEDATECTL_CMD=td, DATE_CMD=fecha,
            SUDO="env", NTP_ESPERA_S=1, PINCTRL_CMD="no-existe-2", VCGENCMD_CMD="no-existe-3",
            QRENCODE_CMD="no-existe-4", HOSTNAME_CMD="echo", SYSTEMCTL_CMD="false",
            SENSORS_SH=self.tmp / "no.sh", RUN_DIR=self.tmp / "run", VENV_PY=self.tmp / "nopy",
            MODEL_FILE=self.tmp / "nomodel", EXTERNAL_SH=self.fakes / "no.sh")
        texto = ordenes.read_text(encoding="utf-8")
        self.assertNotIn("set-ntp true", texto)  # sin red no se intenta NTP (10-dic)
        self.assertIn("set-ntp false", texto)
        self.assertIn("date -s 2026-12-03 09:30:00", texto)
        self.assertIn("TLS", res.stdout)
        self.assertIn("✘ git status falla", res.stdout)
        self.assertIn("fatal: repo roto", res.stdout)
        self.assertIn("no importa ai_edge_litert", res.stdout)
        self.assertIn("rpicam-still falla con 'busy'", res.stdout)

    def test_preparar_sesion_clave_api_vacia_es_no_configurada(self):
        for linea in ("UAX_API_KEY=", 'UAX_API_KEY=""'):
            (self.repo / "datos" / "sesion.env").write_text(
                f"UAX_PANEL_TOKEN=tok\n{linea}\n", encoding="utf-8")
            with self.subTest(linea=linea):
                res = self.ejecutar(
                    "preparar_sesion", GIT_CMD="false", TIMEDATECTL_CMD="no-existe-1", PINCTRL_CMD="no-existe-2",
                    VCGENCMD_CMD="no-existe-3", QRENCODE_CMD="no-existe-4", HOSTNAME_CMD="echo",
                    SYSTEMCTL_CMD="false", SENSORS_SH=self.tmp / "no.sh", RUN_DIR=self.tmp / "run",
                    VENV_PY=self.tmp / "nopy", MODEL_FILE=self.tmp / "nomodel",
                    EXTERNAL_SH=self.fakes / "no_debe_llamarse.sh")
                self.assertIn("Sin UAX_API_KEY", res.stdout)

    def calibracion_valida(self, destino):
        from robotica import grayscale_calibration as gc
        medias = {"SUELO": (1200.0, 1300.0, 400.0), "LINEA": (400.0, 450.0, 1300.0)}
        rng = random.Random(1)
        estado = {}

        def prompt(superficie):
            estado["s"] = superficie

        def lector():
            return {n: rng.gauss(m, 4.0) for n, m in zip(("izquierdo", "central", "derecho"), medias[estado["s"]])}

        cal = gc.calibrate(lector, {"izquierdo": "A0", "central": "A1", "derecho": "A2"}, samples=20,
                           interval_s=0.0, prompt=prompt, sleep=lambda s: None)
        gc.save_calibration(destino, cal)

    def preparar_calibracion(self, calibracion):
        shutil.copytree(ROOT / "src", self.repo / "src", ignore=shutil.ignore_patterns("__pycache__"),
                        dirs_exist_ok=True)
        return self.ejecutar(
            "preparar_sesion", GIT_CMD="false", TIMEDATECTL_CMD="no-existe-1", PINCTRL_CMD="no-existe-2",
            VCGENCMD_CMD="no-existe-3", QRENCODE_CMD="no-existe-4", HOSTNAME_CMD="echo",
            SYSTEMCTL_CMD="false", SENSORS_SH=self.tmp / "no.sh", RUN_DIR=self.tmp / "run",
            VENV_PY=self.tmp / "nopy", MODEL_FILE=self.tmp / "nomodel", EXTERNAL_SH=self.fakes / "no.sh",
            CALIBRACION_JSON=calibracion, PYTHON_BIN=shutil.which("python3") or shutil.which("python") or "python3")

    def test_preparar_sesion_calibracion_ausente_valida_e_invalida(self):
        calibracion = self.repo / "calibracion_grises.json"
        res = self.preparar_calibracion(calibracion)
        self.assertIn("✘ Falta", res.stdout)
        self.assertIn("necesaria para el modo línea (H4)", res.stdout)
        calibracion.write_text("{no es json", encoding="utf-8")
        res = self.preparar_calibracion(calibracion)
        self.assertIn("no es válida", res.stdout)
        self.calibracion_valida(calibracion)
        res = self.preparar_calibracion(calibracion)
        self.assertIn("válida (A0,A1,A2), creada: 20", res.stdout)
        self.assertNotIn("no es válida", res.stdout)
        self.assertEqual(json.loads(calibracion.read_text(encoding="utf-8"))["version"], 1)

    def test_prueba_api_sin_clave_explica(self):
        res = self.ejecutar("prueba_api")
        self.assertEqual(res.returncode, 1)
        self.assertIn("nano datos/sesion.env", res.stderr)


if __name__ == "__main__":
    unittest.main()
