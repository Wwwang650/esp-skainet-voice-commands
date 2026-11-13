
import re
import wave
import struct
from pathlib import Path

input_file = Path("audio_samples.txt")
output_file = Path("microphone_recording.wav")

# Read recording data
text = input_file.read_text(
    encoding="utf-16",
    errors="replace"
)

# Remove terminal formatting codes
text = re.sub(r"\x1b\[[0-9;]*[A-Za-z]", "", text)

# Locate recording markers
start_match = re.search(r"AUDIO_BEGIN", text)
end_match = re.search(r"AUDIO_END", text)

if not start_match or not end_match:
    raise ValueError("Recording markers not found")

audio_text = text[start_match.end():end_match.start()]

samples = []

for line in audio_text.splitlines():
    value = line.strip()

    if re.fullmatch(r"-?\d+", value):
        sample = int(value)

        if -32768 <= sample <= 32767:
            samples.append(sample)

print(f"Found {len(samples)} audio samples")

if not samples:
    raise ValueError("No audio samples found")

with wave.open(str(output_file), "wb") as wav:
    wav.setnchannels(1)
    wav.setsampwidth(2)
    wav.setframerate(16000)
    wav.writeframes(
        struct.pack(f"<{len(samples)}h", *samples)
    )

print(f"Saved: {output_file.resolve()}")
