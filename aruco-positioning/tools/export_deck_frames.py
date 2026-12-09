#!/usr/bin/env python3
"""Export saved AI-Deck images from a session folder as annotated PNGs and a GIF. Offline only.

    /usr/bin/python3 -B tools/export_deck_frames.py data/aruco-hover-YYYYMMDD-HHMMSS-NNNNNN

Writes follower/deck_frames/<frame>.png and follower/deck_review.gif. Each picture is the
raw deck camera image with the model's square crop, its nine position columns and what it saw.
"""
import argparse
import json
from pathlib import Path
import sys

from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from webcam_bench.deck_preview import X_BINS, describe_view, _policy
from webcam_bench.deck_recorder import FRAMES_FILENAME, INDEX_FILENAME

FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'
SCALE = 2
PANEL_PX = 150
GREEN, MUTED, AMBER = '#74efbb', '#adc8d7', '#ffdf77'


def load_frames(follower):
    """Yield index entries with their images attached; skips any line whose bytes are missing."""
    data = (follower / FRAMES_FILENAME).read_bytes()
    for line in (follower / INDEX_FILENAME).read_text().splitlines():
        entry = json.loads(line)
        for name in ('raw', 'model_input'):
            spec = entry.get(name)
            if spec:
                size = spec['width'] * spec['height']
                chunk = data[spec['offset']:spec['offset'] + size]
                entry[name] = (Image.frombytes('L', (spec['width'], spec['height']), chunk)
                               if len(chunk) == size else None)
        yield entry


def decisions(session):
    """What the runner did with each result, from the follow trace rows, keyed by frame id."""
    found = {}
    path = session / 'launch_telemetry.jsonl'
    if not path.exists():
        return found
    for line in path.read_text().splitlines():
        row = json.loads(line)
        if row.get('kind') == 'follow_turn':
            side = 'left' if row['delta_deg'] > 0 else 'right'
            found[row['frame_id']] = (f'Turned {side} {abs(row["delta_deg"]):.0f}° (heading {row["heading_target_deg"]:+.0f}°)',
                                      GREEN)
    return found


def annotate(entry, takeoff_s, decision):
    policy = _policy()
    detection = policy.decode(entry['tensor'])
    view = dict(detection=detection, command=policy.command_for_detection(detection))
    lines = describe_view(view)
    raw = entry.get('raw')
    if raw is not None:
        picture = raw.resize((raw.width * SCALE, raw.height * SCALE), Image.Resampling.BILINEAR).convert('RGB')
        # The model sees the centred square of the raw frame, resized to 128x128.
        side = raw.height
        crop_left = (raw.width - side) // 2
        box = (crop_left * SCALE, 0, (crop_left + side) * SCALE, side * SCALE)
    else:
        model_input = entry.get('model_input')
        if model_input is None:
            picture = Image.new('RGB', (324 * SCALE, 244 * SCALE), '#07141d')
            box = None
        else:
            side = 244 * SCALE
            picture = model_input.resize((side, side), Image.Resampling.BILINEAR).convert('RGB')
            box = (0, 0, side, side)
    canvas = Image.new('RGB', (picture.width, picture.height + PANEL_PX), '#0b202f')
    canvas.paste(picture)
    draw = ImageDraw.Draw(canvas, 'RGBA')
    if box is not None:
        left, top, right, bottom = box
        column = (right - left) / X_BINS
        for index in range(1, X_BINS):
            x = left + round(index * column)
            draw.line((x, top, x, bottom), fill=(173, 200, 215, 90), width=1)
        if lines['seen']:
            x0 = left + round(detection['x_bin'] * column)
            x1 = left + round((detection['x_bin'] + 1) * column)
            draw.rectangle((x0, top, x1, bottom), fill=(116, 239, 187, 70), outline=GREEN, width=3)
        draw.rectangle(box, outline=(173, 200, 215, 200), width=2)
    font = ImageFont.truetype(FONT, 22)
    small = ImageFont.truetype(FONT, 15)
    y = picture.height + 8
    when = '' if takeoff_s is None else f'   t = {entry["received_s"] - takeoff_s:+.1f} s from takeoff'
    draw.text((10, y), f'Result #{entry["frame_id"]}{when}', font=small, fill=MUTED)
    draw.text((10, y + 22), lines['headline'], font=font, fill=GREEN if lines['seen'] else MUTED)
    draw.text((10, y + 52), lines['score'], font=small, fill=MUTED)
    details = '   '.join(part for part in (lines['where'], lines['size']) if part)
    draw.text((10, y + 72), details, font=small, fill='white')
    draw.text((10, y + 94), lines['proposal'], font=small, fill='white')
    if decision:
        draw.text((10, y + 116), decision[0], font=small, fill=decision[1])
    return canvas, lines


def takeoff_time(session):
    path = session / 'launch_telemetry.jsonl'
    if not path.exists():
        return None
    for line in path.read_text().splitlines():
        row = json.loads(line)
        if row.get('kind') == 'phase' and row.get('phase') == 'takeoff':
            return row['host_s']
    return None


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('session', type=Path)
    parser.add_argument('--no-gif', action='store_true')
    args = parser.parse_args(argv)
    follower = args.session / 'follower'
    if not (follower / INDEX_FILENAME).exists():
        sys.exit(f'No saved deck images in {follower}. Only runs made after this tool was added have them.')
    output = follower / 'deck_frames'
    output.mkdir(exist_ok=True)
    takeoff_s = takeoff_time(args.session)
    done = decisions(args.session)
    pictures, times = [], []
    for entry in load_frames(follower):
        canvas, lines = annotate(entry, takeoff_s, done.get(entry['frame_id']))
        canvas.save(output / f'{entry["frame_id"]:06d}.png')
        pictures.append(canvas)
        times.append(entry['received_s'])
        when = '' if takeoff_s is None else f'{entry["received_s"] - takeoff_s:+7.1f} s  '
        print(f'#{entry["frame_id"]:<4d} {when}{lines["headline"]:<12s} {lines["where"]}  {lines["proposal"]}')
    if not pictures:
        sys.exit('The index has no frames.')
    if not args.no_gif:
        gaps = [round(1000 * max(.2, min(3., b - a))) for a, b in zip(times, times[1:])] + [1500]
        pictures[0].save(follower / 'deck_review.gif', save_all=True, append_images=pictures[1:],
                         duration=gaps, loop=0)
    print(f'{len(pictures)} frames -> {output}' + ('' if args.no_gif else f' and {follower / "deck_review.gif"}'))


if __name__ == '__main__':
    main()
