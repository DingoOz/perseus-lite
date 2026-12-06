"""Command acknowledgement audio playback with 4-second cooldown for Perseus Lite.

Plays either user-supplied WAV clips (e.g. OpenRA / Red Alert "Affirmative" /
"Acknowledged" .wav samples placed in ~/.cache/perseus_human_nav/sounds/) or
built-in synthesized multi-note confirmation chimes, chosen randomly per
acknowledged command. Enforces a strict cooldown (default 4.0 s) so repeated
hand signals never spam the speaker.
"""

from __future__ import annotations

import math
from pathlib import Path
import random
import re
import struct
import subprocess
import tempfile
import threading
import time
import wave

DEFAULT_SOUNDS_DIR = Path.home() / '.cache' / 'perseus_human_nav' / 'sounds'
DEFAULT_SAMPLE_RATE = 22050

# Built-in multi-note confirmation chimes: (frequency_hz, duration_sec, gap_sec)
ACK_CHIMES: tuple[tuple[str, tuple[tuple[float, float, float], ...]], ...] = (
    (
        'ack_ascending',
        (
            (587.33, 0.085, 0.025),  # D5
            (880.00, 0.085, 0.025),  # A5
            (1174.66, 0.130, 0.0),  # D6
        ),
    ),
    (
        'ack_double_chirp',
        (
            (783.99, 0.080, 0.035),  # G5
            (1046.50, 0.140, 0.0),  # C6
        ),
    ),
)

STOP_CHIME: tuple[tuple[float, float, float], ...] = (
    (523.25, 0.090, 0.030),  # C5
    (392.00, 0.150, 0.0),  # G4
)


def synthesize_chime_wav(
    notes: tuple[tuple[float, float, float], ...],
    output_path: Path,
    sample_rate: int = DEFAULT_SAMPLE_RATE,
    volume: float = 0.70,
) -> Path:
    """Write a loud, crisp multi-note WAV chime with soft attack/release."""
    amp = int(32767 * max(0.05, min(0.98, volume)))
    samples: list[int] = []
    fade_samples = max(1, int(sample_rate * 0.008))

    for freq_hz, dur_s, gap_s in notes:
        n_note = max(1, int(sample_rate * dur_s))
        for i in range(n_note):
            env = 1.0
            if i < fade_samples:
                env = i / float(fade_samples)
            elif i > n_note - fade_samples:
                env = max(0.0, (n_note - i) / float(fade_samples))
            t = i / float(sample_rate)
            # Rich harmonic mix projects much louder on small USB speakers.
            raw = (
                0.65 * math.sin(2.0 * math.pi * freq_hz * t)
                + 0.25 * math.sin(2.0 * math.pi * (2.0 * freq_hz) * t)
                + 0.10 * math.sin(2.0 * math.pi * (3.0 * freq_hz) * t)
            )
            val = math.tanh(1.6 * raw)
            samples.append(int(amp * env * val))
        n_gap = max(0, int(sample_rate * gap_s))
        if n_gap:
            samples.extend([0] * n_gap)

    output_path.parent.mkdir(parents=True, exist_ok=True)
    with wave.open(str(output_path), 'wb') as wf:
        wf.setnchannels(1)
        wf.setsampwidth(2)
        wf.setframerate(sample_rate)
        wf.writeframes(struct.pack('<' + 'h' * len(samples), *samples))
    return output_path


def resolve_alsa_device(configured: str = 'auto') -> str:
    """Resolve an ALSA playback device, preferring the USB speaker if present."""
    cleaned = configured.strip()
    if cleaned and cleaned.lower() != 'auto':
        return cleaned
    try:
        res = subprocess.run(
            ['aplay', '-l'],
            capture_output=True,
            text=True,
            timeout=2.0,
            check=False,
        )
        for line in res.stdout.splitlines():
            # e.g. "card 0: UACDemoV10 [UACDemoV1.0], device 0: USB Audio [USB Audio]"
            if 'usb' in line.lower() and 'card ' in line.lower():
                m = re.search(r'card\s+(\d+):.*device\s+(\d+):', line)
                if m:
                    return f'plughw:{m.group(1)},{m.group(2)}'
    except (OSError, subprocess.SubprocessError):
        pass
    return 'default'


class CommandAcknowledger:
    """Non-blocking command acknowledgement player with strict cooldown."""

    def __init__(
        self,
        enabled: bool = True,
        sounds_dir: str | Path = '',
        cooldown_sec: float = 4.0,
        alsa_device: str = 'auto',
        volume: float = 0.70,
        play_fn=None,
    ) -> None:
        self.enabled = bool(enabled)
        self.cooldown_sec = max(0.0, float(cooldown_sec))
        self.alsa_device = resolve_alsa_device(alsa_device)
        self._play_fn = play_fn
        self._lock = threading.Lock()
        self._last_played_at: float | None = None
        self._temp_dir: tempfile.TemporaryDirectory[str] | None = None

        self._custom_wavs: list[Path] = []
        self._ack_chimes: list[Path] = []
        self._stop_chime: Path | None = None

        sdir = (
            Path(sounds_dir).expanduser()
            if str(sounds_dir).strip()
            else DEFAULT_SOUNDS_DIR
        )
        if sdir.is_dir():
            self._custom_wavs = sorted(
                p for p in sdir.iterdir() if p.is_file() and p.suffix.lower() == '.wav'
            )

        self._temp_dir = tempfile.TemporaryDirectory(prefix='perseus_ack_audio_')
        troot = Path(self._temp_dir.name)
        for name, notes in ACK_CHIMES:
            self._ack_chimes.append(
                synthesize_chime_wav(notes, troot / f'{name}.wav', volume=volume)
            )
        self._stop_chime = synthesize_chime_wav(
            STOP_CHIME, troot / 'stop_chime.wav', volume=volume
        )

    @property
    def custom_sound_count(self) -> int:
        return len(self._custom_wavs)

    def _choose_wav(self, command: str) -> Path | None:
        if self._custom_wavs:
            return random.choice(self._custom_wavs)
        if command in {'HALT', 'FREEZE', 'GET DOWN'} and self._stop_chime is not None:
            return self._stop_chime
        if self._ack_chimes:
            return random.choice(self._ack_chimes)
        return None

    def _default_play(self, wav_path: Path) -> None:
        try:
            subprocess.Popen(
                ['aplay', '-q', '-D', self.alsa_device, str(wav_path)],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
        except OSError:
            pass

    def acknowledge(self, command: str, now: float | None = None) -> Path | None:
        """Play an acknowledgement sound if cooldown has elapsed; return played Path or None."""
        if not self.enabled or not command or command == 'NONE':
            return None

        ts = time.monotonic() if now is None else float(now)
        with self._lock:
            if (
                self._last_played_at is not None
                and (ts - self._last_played_at) < self.cooldown_sec
            ):
                return None
            wav = self._choose_wav(command)
            if wav is None:
                return None
            self._last_played_at = ts

        if self._play_fn is not None:
            self._play_fn(wav)
        else:
            self._default_play(wav)
        return wav

    def close(self) -> None:
        if self._temp_dir is not None:
            self._temp_dir.cleanup()
            self._temp_dir = None
