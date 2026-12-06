"""Unit tests for command acknowledgement audio playback and 4-second cooldown."""

from __future__ import annotations

from pathlib import Path

from perseus_human_nav.audio import CommandAcknowledger


def test_ack_enforces_four_second_cooldown():
    played: list[Path] = []
    ack = CommandAcknowledger(
        enabled=True,
        sounds_dir='/nonexistent/dir/for/test',
        cooldown_sec=4.0,
        alsa_device='default',
        play_fn=played.append,
    )
    try:
        # First command plays immediately
        p1 = ack.acknowledge('MOVE OUT', now=10.0)
        assert p1 is not None and p1.exists()
        assert len(played) == 1

        # Multiple different commands within 4 seconds are suppressed
        assert ack.acknowledge('FLANK LEFT', now=11.0) is None
        assert ack.acknowledge('HALT', now=13.9) is None
        assert len(played) == 1

        # After 4.0 seconds, next command plays again
        p2 = ack.acknowledge('HALT', now=14.0)
        assert p2 is not None and p2.name == 'stop_chime.wav'
        assert len(played) == 2

        # NONE never plays
        assert ack.acknowledge('NONE', now=20.0) is None
        assert len(played) == 2
    finally:
        ack.close()


def test_ack_uses_custom_wavs_when_present(tmp_path: Path):
    w1 = tmp_path / 'affirmative.wav'
    w2 = tmp_path / 'acknowledged.wav'
    w1.write_bytes(b'RIFF0000WAVE')
    w2.write_bytes(b'RIFF0000WAVE')

    played: list[Path] = []
    ack = CommandAcknowledger(
        enabled=True,
        sounds_dir=tmp_path,
        cooldown_sec=4.0,
        alsa_device='default',
        play_fn=played.append,
    )
    try:
        assert ack.custom_sound_count == 2
        p = ack.acknowledge('MOVE OUT', now=0.0)
        assert p in {w1, w2}
        assert played == [p]
    finally:
        ack.close()
