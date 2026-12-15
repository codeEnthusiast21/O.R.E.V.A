import csv
import subprocess
from pathlib import Path

IMAGE_DIR = Path.home() / "OREVA_data/test_2min"
OUTPUT = Path.home() / "OREVA_data/OREVA_2min.mp4"
FPS = 30

# Read and sort frames using their sequence numbers
with open(IMAGE_DIR / "manifest.csv", newline="") as f:
    rows = list(csv.DictReader(f))

rows.sort(key=lambda r: int(r["sequence"]))

if not rows:
    raise RuntimeError("No frames found in manifest.csv")

# Create temporary FFmpeg input list
input_file = IMAGE_DIR / "ffmpeg_input.txt"

with open(input_file, "w") as f:
    for row in rows:
        image = IMAGE_DIR / row["filename"]

        if not image.exists():
            raise FileNotFoundError(image)

        f.write(f"file '{image}'\n")

print(f"Compiling {len(rows)} frames...")

command = [
    "ffmpeg",
    "-y",
    "-f", "concat",
    "-safe", "0",
    "-i", str(input_file),
    "-fps_mode", "cfr",
    "-r", str(FPS),
    "-c:v", "libx264",
    "-preset", "medium",
    "-crf", "18",
    "-pix_fmt", "yuv420p",
    str(OUTPUT)
]

subprocess.run(command, check=True)

print("\nVideo compilation complete!")
print("Output:", OUTPUT)

# Display video information
subprocess.run([
    "ffprobe",
    "-v", "error",
    "-show_entries", "format=duration,size",
    "-show_entries", "stream=width,height,r_frame_rate,nb_frames",
    "-of", "default=noprint_wrappers=1",
    str(OUTPUT)
])
