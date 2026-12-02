"""Weak-link alarm sounds (owner order, 2026-12-02).

Three sounds: ``link_low`` (two short beeps: a new low-link episode),
``link_return`` (a falling three-tone call, twice: the weak-link return starts) and
``link_good`` (a rising two-tone call: the link is fine, Take back control offered).
The WAV files are generated once with the standard library into
``~/.config/blueboat_mcs/sounds/`` (no binary in the repository) and played with
QtMultimedia's ``QSoundEffect``, imported lazily and guarded: without QtMultimedia,
or when it fails, the system beep. Silent with ``link.sound`` false and on the
offscreen platform (the smoke test).
"""

from __future__ import annotations

import logging
import math
import struct
import wave
from pathlib import Path

from PySide6.QtWidgets import QApplication

from mcs.config.settings import DEFAULT_CONFIG_DIR

_LOG = logging.getLogger(__name__)

SOUND_DIR = DEFAULT_CONFIG_DIR / "sounds"
# (frequency Hz, seconds); 0 Hz = silence.
TONES = {
    "link_low": [(880, 0.16), (0, 0.08), (880, 0.16)],
    "link_return": [(988, 0.22), (784, 0.22), (659, 0.34), (0, 0.15),
                    (988, 0.22), (784, 0.22), (659, 0.34)],
    "link_good": [(659, 0.15), (880, 0.22)],
}
_RATE = 22050


def write_wav(path: Path, tones, rate: int = _RATE, volume: float = 0.6) -> Path:
    """A mono 16-bit WAV of ``tones``, with 5 ms ramps (no clicks)."""
    frames = bytearray()
    ramp = int(0.005 * rate)
    for freq, dur in tones:
        n = int(dur * rate)
        for i in range(n):
            if freq <= 0:
                v = 0.0
            else:
                env = min(1.0, i / ramp, (n - 1 - i) / ramp) if ramp else 1.0
                v = volume * env * math.sin(2 * math.pi * freq * i / rate)
            frames += struct.pack("<h", int(v * 32767))
    path.parent.mkdir(parents=True, exist_ok=True)
    with wave.open(str(path), "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(rate)
        w.writeframes(bytes(frames))
    return path


def sound_file(name: str, directory: Path = SOUND_DIR) -> Path:
    """The WAV of ``name``, written if missing."""
    path = directory / f"{name}.wav"
    if not path.is_file():
        write_wav(path, TONES[name])
    return path


class AlertSound:
    """Plays the two alarm sounds (best effort, never raises)."""

    def __init__(self, enabled: bool) -> None:
        self.enabled = bool(enabled)
        self._effects: dict = {}
        self._broken = False
        self.played: list[str] = []          # what was asked (the smoke test reads it)

    @staticmethod
    def _offscreen() -> bool:
        app = QApplication.instance()
        return app is None or app.platformName() == "offscreen"

    def prepare(self) -> None:
        """Load the sounds ahead of the first alarm (QSoundEffect loads asynchronously)."""
        if not self.enabled or self._offscreen():
            return
        for name in TONES:
            self._effect(name)

    def _effect(self, name: str):
        if self._broken:
            return None
        if name in self._effects:
            return self._effects[name]
        try:
            from PySide6.QtCore import QUrl
            from PySide6.QtMultimedia import QSoundEffect
            effect = QSoundEffect(QApplication.instance())
            effect.setSource(QUrl.fromLocalFile(str(sound_file(name))))
            effect.setVolume(1.0)
        except Exception as exc:  # noqa: BLE001 - no sound is never an error
            _LOG.warning("weak-link sounds unavailable (%s): system beep instead", exc)
            self._broken = True
            return None
        self._effects[name] = effect
        return effect

    def play(self, name: str) -> None:
        self.played.append(name)
        if not self.enabled or self._offscreen():
            return
        effect = self._effect(name)
        if effect is None:
            QApplication.beep()
            return
        try:
            effect.play()
        except Exception:  # noqa: BLE001 - best effort
            QApplication.beep()
