"""Convert a complete MICPCM serial-log capture to unprocessed stereo WAV."""
import argparse
import base64
import re
import wave
from pathlib import Path

ANSI_ESCAPE = re.compile(r"\x1b\[[0-?]*[ -/]*[@-~]")


def read_capture(path):
    metadata = None
    pcm = bytearray()
    with Path(path).open(encoding="utf-8", errors="replace") as source:
        for line in source:
            # ESP-IDF Monitor may retain ANSI color sequences in saved logs.
            line = ANSI_ESCAPE.sub("", line)
            marker = line.find("[MICPCM] ")
            if marker < 0:
                continue
            record = line[marker + len("[MICPCM] "):].strip()
            if record.startswith("ERROR"):
                raise ValueError(record)
            if record.startswith("BEGIN"):
                if metadata is not None:
                    raise ValueError("Capture restarted before END; save one complete capture")
                metadata = {k: int(v) for k, v in re.findall(r"(\w+)=(\d+)", record)}
                required = {"rate", "channels", "bits", "bytes", "elapsed_us"}
                if not required <= metadata.keys():
                    raise ValueError("Incomplete BEGIN metadata")
                if (metadata["channels"] != 2 or metadata["bits"] != 16
                        or metadata["rate"] <= 0
                        or metadata["bytes"] != metadata["rate"] * 4 * 5):
                    raise ValueError("Unexpected format; expected 5s stereo 16-bit PCM")
            elif record.startswith("DATA") and metadata is not None:
                match = re.fullmatch(r"DATA offset=(\d+) ([A-Za-z0-9+/=]+)", record)
                if not match or int(match[1]) != len(pcm):
                    raise ValueError("Missing, reordered or damaged DATA line")
                pcm.extend(base64.b64decode(match[2], validate=True))
                if len(pcm) > metadata["bytes"]:
                    raise ValueError("Capture exceeds expected byte count")
            elif record.startswith("END") and metadata is not None:
                match = re.fullmatch(r"END bytes=(\d+) fnv1a=([0-9a-fA-F]{8})", record)
                if not match or int(match[1]) != len(pcm) or len(pcm) != metadata["bytes"]:
                    raise ValueError("Incomplete capture")
                checksum = 2166136261
                for value in pcm:
                    checksum = ((checksum ^ value) * 16777619) & 0xffffffff
                if checksum != int(match[2], 16):
                    raise ValueError("Checksum mismatch")
                return metadata, pcm
    raise ValueError("No complete MICPCM BEGIN/DATA/END capture found")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=Path)
    parser.add_argument("wav", type=Path)
    args = parser.parse_args()
    if args.log.resolve() == args.wav.resolve():
        parser.error("Input log and output WAV must be different files")
    if args.wav.exists():
        parser.error("Output already exists; choose a new filename")
    try:
        metadata, pcm = read_capture(args.log)
    except (ValueError, OSError) as error:
        parser.error(str(error))
    with wave.open(str(args.wav), "wb") as output:
        output.setnchannels(2)
        output.setsampwidth(2)
        output.setframerate(metadata["rate"])
        output.writeframes(pcm)
    print(f"Saved {args.wav}: {metadata['rate']} Hz, stereo 16-bit, 5 seconds")
    print(f"Capture wall time: {metadata['elapsed_us'] / 1000000:.3f}s "
          "(large deviation from 5s may indicate input timing/loss; "
          "checksum verifies transport only)")


if __name__ == "__main__":
    main()
