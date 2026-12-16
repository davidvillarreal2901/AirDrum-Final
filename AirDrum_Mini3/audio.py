#!/usr/bin/env python3
"""Reproductor UDP opcional para Linux y macOS; la Raspberry sigue haciendo la IA."""
import pathlib
import shutil
import socket
import subprocess
import sys
import tempfile

from mac_audio import NAMES, make


def playback(path, velocity):
    volume = velocity / 127
    if sys.platform == "darwin":
        return ["/usr/bin/afplay", "-v", str(volume), str(path)]
    if shutil.which("paplay"):
        return ["paplay", "--volume", str(round(65536 * volume)), str(path)]
    if shutil.which("aplay"):
        # ALSA no ofrece control de ganancia por voz mediante aplay.
        return ["aplay", "-q", str(path)]
    raise RuntimeError("Instala pulseaudio-utils (paplay) o alsa-utils (aplay).")


def main():
    # Comprueba el backend antes de abrir UDP.
    playback(pathlib.Path("sample.wav"), 127)
    with tempfile.TemporaryDirectory() as d, socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        paths = {note: pathlib.Path(d) / f"{name}.wav" for note, name in NAMES.items()}
        for note, path in paths.items():
            make(path, note)
        s.bind(("0.0.0.0", 5007))
        voices = []
        print("AirDrum audio: UDP 5007; esperando golpes de la Raspberry", flush=True)
        try:
            while True:
                data, peer = s.recvfrom(64)
                if (peer[0] != "10.42.0.1" or len(data) != 3 or data[0] != 0x99
                        or data[1] not in paths or not 1 <= data[2] <= 127):
                    continue
                voices = [voice for voice in voices if voice.poll() is None]
                if len(voices) >= 8:
                    voices.pop(0).terminate()
                voices.append(subprocess.Popen(playback(paths[data[1]], data[2])))
                print(NAMES[data[1]], data[2], flush=True)
        except KeyboardInterrupt:
            pass
        finally:
            for voice in voices:
                if voice.poll() is None:
                    voice.terminate()


if __name__ == "__main__":
    main()
