"""Música mientras el robot se mueve: arranca al moverse, se corta al parar, nunca afecta al motor."""

import shutil
import tempfile
import unittest
from pathlib import Path

from robotica.motion_music import MotionMusic, build_motion_music
from robotica.robot_hat_motion_backend import RobotHatV4MotionBackend


class FakeProc:
    def __init__(self, cmd) -> None:
        self.cmd = cmd
        self.running = True
        self.terminated = False

    def poll(self):
        return None if self.running else 0

    def terminate(self) -> None:
        self.terminated = True
        self.running = False

    def wait(self, timeout=None):
        return 0

    def kill(self) -> None:
        self.running = False


class FakeMotor:
    def __init__(self, *_a) -> None:
        self.speeds: list[float] = []

    def speed(self, value: float) -> None:
        self.speeds.append(value)


class FakeSdk:
    Motor = FakeMotor

    @staticmethod
    def PWM(pin):  # noqa: N802
        return pin

    @staticmethod
    def Pin(pin):  # noqa: N802
        return pin


class MotionMusicTests(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = Path(tempfile.mkdtemp())
        self.addCleanup(shutil.rmtree, self.tmp, True)
        self.song = self.tmp / "tema.mp3"
        self.song.write_bytes(b"ID3")
        self.procs: list[FakeProc] = []
        self.exits: list = []

    def make(self, path=None, which=lambda name: f"/usr/bin/{name}", speaker=lambda: None) -> MotionMusic:
        def popen(cmd, **_kw):
            proc = FakeProc(cmd)
            self.procs.append(proc)
            return proc
        self.now = 0.0
        return MotionMusic(path or self.song, popen=popen, which=which, enable_speaker=speaker,
                           register_exit=self.exits.append, monotonic=lambda: self.now, start_thread=False)

    def move(self, music: MotionMusic, moving: bool) -> None:
        music.set_moving(moving)
        music.step()

    def test_starts_when_moving_and_stops_when_stopped(self) -> None:
        music = self.make()
        music.set_moving(True)
        self.assertEqual(self.procs, [])  # set_moving no lanza nada: lo hace el hilo
        music.step()
        self.assertEqual(len(self.procs), 1)
        self.assertEqual(self.procs[0].cmd, ["/usr/bin/mpg123", "-q", "--loop", "-1", str(self.song)])
        self.move(music, True)  # sigue en marcha: no relanza
        self.assertEqual(len(self.procs), 1)
        self.move(music, False)
        self.assertTrue(self.procs[0].terminated)

    def test_restarts_wav_after_it_ends_while_moving(self) -> None:
        wav = self.tmp / "tema.wav"
        wav.write_bytes(b"RIFF")
        music = self.make(wav)
        self.move(music, True)
        self.assertEqual(self.procs[0].cmd[0], "/usr/bin/aplay")
        self.now = 30.0
        self.procs[0].running = False  # terminó la canción
        music.step()
        self.assertEqual(len(self.procs), 2)

    def test_player_dying_instantly_disables_music(self) -> None:
        music = self.make()
        self.move(music, True)
        for _ in range(5):
            self.procs[-1].running = False  # muere al instante (archivo corrupto, altavoz ocupado)
            music.step()
        self.assertFalse(music.available)
        self.assertLessEqual(len(self.procs), 3)

    def test_missing_file_or_player_disables_music(self) -> None:
        self.assertFalse(self.make(self.tmp / "no.mp3").available)
        self.assertFalse(self.make(which=lambda _n: None).available)
        bad = self.tmp / "tema.ogg"
        bad.write_bytes(b"x")
        self.assertFalse(self.make(bad).available)
        self.assertIsNone(build_motion_music(None))

    def test_player_failure_never_raises(self) -> None:
        def broken(_cmd, **_kw):
            raise OSError("sin audio")
        music = MotionMusic(self.song, popen=broken, which=lambda n: n, enable_speaker=lambda: None,
                            register_exit=self.exits.append, start_thread=False)
        music.set_moving(True)  # no lanza
        music.step()
        self.assertFalse(music.available)

    def test_speaker_failure_is_tolerated(self) -> None:
        def no_speaker():
            raise RuntimeError("sin pinctrl")
        self.assertTrue(self.make(speaker=no_speaker).available)

    def test_close_is_registered_and_stops_player(self) -> None:
        music = self.make()
        self.move(music, True)
        self.assertEqual(self.exits, [music.close])
        music.close()
        self.assertTrue(self.procs[0].terminated)


class BackendHookTests(unittest.TestCase):
    def make(self, hook):
        return RobotHatV4MotionBackend(sdk_loader=lambda: FakeSdk, on_motion=hook)

    def test_hook_reports_forward_backward_and_stop(self) -> None:
        events: list[bool] = []
        backend = self.make(events.append)
        backend.drive_forward(0.3)
        backend.drive_backward(0.3)
        backend.stop()
        self.assertEqual(events, [True, True, False])

    def test_failing_hook_never_breaks_motion_or_stop(self) -> None:
        def boom(_moving):
            raise RuntimeError("altavoz")
        backend = self.make(boom)
        backend.drive_forward(0.3)
        backend.stop()
        self.assertEqual(backend._left_motor.speeds[-1], 0)

    def test_no_hook_by_default(self) -> None:
        backend = RobotHatV4MotionBackend(sdk_loader=lambda: FakeSdk)
        backend.drive_forward(0.3)
        backend.stop()


if __name__ == "__main__":
    unittest.main()
