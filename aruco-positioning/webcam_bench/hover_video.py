"""Assemble a local video from timestamped camera samples after the radio closes."""
import json
from pathlib import Path
import subprocess


VIDEO_NAME = 'hover-video.mp4'
SAMPLE_INTERVAL_S = .1


def export_hover_video(camera_folder, *, takeoff_host_s=None, stop_host_s=None):
    folder = Path(camera_folder)
    timestamps = []
    with (folder / 'frames.jsonl').open() as stream:
        for line in stream:
            if not line.endswith('\n'):
                break  # A forcibly stopped camera may leave an incomplete final row.
            row = json.loads(line)
            name = f"samples/frame-{row['index']:08d}.jpg"
            if row.get('saved_frame') == name and (folder / name).is_file():
                timestamps.append((row['host_payload_received_s'], name))
    if not timestamps:
        raise ValueError('no saved camera frames to encode')

    manifest = folder / 'video_frames.ffconcat'
    with manifest.open('x') as inputs:
        inputs.write('ffconcat version 1.0\n')
        for i, (received, name) in enumerate(timestamps):
            inputs.write(f"file '{name}'\noption framerate 1000\n")
            if i + 1 < len(timestamps):
                inputs.write(f'duration {timestamps[i + 1][0] - received:.6f}\n')
    target = folder / VIDEO_NAME
    partial = target.with_suffix('.partial.mp4')
    try:
        subprocess.run(
            ['ffmpeg', '-nostdin', '-loglevel', 'error', '-n', '-safe', '0', '-protocol_whitelist', 'file',
             '-i', str(manifest), '-vf', 'scale=960:-2,format=yuv420p', '-fps_mode', 'vfr',
             '-c:v', 'libx264', '-preset', 'ultrafast', '-movflags', '+faststart', str(partial)],
            check=True, capture_output=True, text=True, timeout=120,
        )
        partial.rename(target)
    finally:
        partial.unlink(missing_ok=True)
    start_s = timestamps[0][0]
    return dict(path=f'camera/{VIDEO_NAME}', frames=len(timestamps), first_frame_host_s=start_s,
                last_frame_host_s=timestamps[-1][0],
                takeoff_offset_s=takeoff_host_s - start_s if takeoff_host_s is not None else None,
                stop_offset_s=stop_host_s - start_s if stop_host_s is not None else None)
