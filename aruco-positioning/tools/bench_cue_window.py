"""Large local cue window; also renders an offline PNG preview. No hardware APIs."""
import argparse
import base64
import io
import json
import math
import os
from pathlib import Path
import sys
import textwrap
import time

from PIL import Image, ImageDraw, ImageFont

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from webcam_bench.deck_preview import (DECK_DECISION_FILENAME, DECK_PREVIEW_MAX_AGE_S, X_BINS, describe_view,
                                       load_deck_decision, load_deck_view)


COLORS = {'blue': '#093653', 'amber': '#493400', 'green': '#123d28',
          'purple': '#421b51', 'red': '#591d24'}
FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'
MAX_PREVIEW_AGE_S = .75


def render(state, width=1280, height=800, font_scale=None):
    canvas = Image.new('RGB', (width, height), COLORS.get(state.get('color'), COLORS['blue']))
    draw = ImageDraw.Draw(canvas)
    scale = min(width/1280, height/800) if font_scale is None else font_scale

    def text(y, value, size, chars=45, fill='white'):
        font = ImageFont.truetype(FONT, max(12, int(size*scale)))
        lines = textwrap.wrap(str(value), width=chars) or ['']
        while chars > 1 and any(font.getlength(line) > width * .9 for line in lines):
            chars -= 1
            lines = textwrap.wrap(str(value), width=chars) or ['']
        spacing = round(font.size * 1.25)
        for line in lines:
            draw.text((width/2, y), line, font=font, fill=fill, anchor='mt')
            y += spacing
        return y

    text(height*.04, state.get('stage', 'ARUCO ESTIMATOR BENCH').upper(), 30, 45)
    text(height*.15, state.get('action', 'WAIT'), 78, 23)
    if state.get('number'):
        text(height*.37, state['number'], 145, 10, '#ffdf77')
        instruction_y = height*.61
    elif state.get('progress') is not None:
        elapsed, target = state['progress']
        text(height*.34, f'{elapsed:.1f} / {target:g} s steady', 39, 23, '#bdeaff')
        left, right = round(width*.12), round(width*.88)
        top, bottom = round(height*.42), round(height*.443)
        draw.rectangle((left, top, right, bottom), fill='#172c3c')
        if elapsed > 0:
            fill_right = left + round((right - left) * min(elapsed / target, 1))
            draw.rectangle((left, top, fill_right, bottom), fill='#74efbb')
        instruction_y = height*.51
    else:
        instruction_y = height*.43
    text(instruction_y, state.get('instruction', ''), 31, 53)
    if state.get('detail'):
        text(height*.65, state['detail'], 37, 34, '#bdeaff')
    text(height*.86, state.get('feed', 'FEED OFF'), 25, 65, '#bdeaff')
    if state.get('stop_button'):
        text(height*.94, 'Esc / Q: stop     F11: fullscreen', 18, 75)
    else:
        text(height*.94, 'Esc / Q / close: stop feed     F11: fullscreen', 18, 75)
    return canvas


def load_snapshot(path):
    snapshot = json.loads(path.read_text())
    with Image.open(io.BytesIO(base64.b64decode(snapshot.pop('jpeg')))) as image:
        snapshot['image'] = image.convert('RGB')
    return snapshot


def preview_is_current(snapshot, state, now):
    return snapshot is not None and not state.get('finished') and 0 <= now - snapshot['received_s'] < MAX_PREVIEW_AGE_S


def marker_readout(snapshot, current):
    if not current:
        return 'Waiting for a current preview frame', 'Position unavailable', 'Orientation unavailable', ''
    position = snapshot['position_m']
    angles = snapshot['angles_deg']
    tilt = snapshot['tilt_deg']
    if position is not None:
        status = 'Tag located'
        xyz = '    '.join(f'{axis} {100 * value:+.1f} cm' for axis, value in zip('XYZ', position))
    else:
        reason = {
            'large_reprojection_error': 'square fit failed',
            'position_reacquiring': 'rebuilding track',
            'marker_too_small': 'tag too small',
            'host_residence_too_old_or_invalid': 'frame too old',
        }.get(snapshot.get('position_reason'), 'position unclear')
        status = f'Tag seen • {reason}' if snapshot['detected'] else 'Tag not found'
        xyz = 'Position unavailable'
    if angles is None:
        rotation = 'Orientation unclear' if position is not None else 'Orientation unavailable'
    else:
        parts = [f'{axis.title()} {angles[axis]:+.1f}°' if angles[axis] is not None else f'{axis.title()} unavailable'
                 for axis in ('yaw', 'pitch', 'roll')]
        rotation = '    '.join(parts)
    tilt_text = ''
    if tilt is not None:
        tilt_text = (f'Tilt from straight-on {tilt[0]:.1f}°' if round(tilt[0], 1) == round(tilt[1], 1)
                     else f'Possible tilt from straight-on {tilt[0]:.1f}–{tilt[1]:.1f}°')
    return status, xyz, rotation, tilt_text


def draw_tag_attitude(draw, attitudes, center, unit):
    """Draw the estimated tag from the side at an angle to make tilt visible."""
    outline = ((1, 1), (1, -1), (-1, -1), (-1, 1))
    stroke = max(1, round(unit / 23))

    def points(body, shape):
        for forward, left in shape:
            x, y, z = (axis[0] * forward + axis[1] * left for axis in body)
            yield center[0] + unit * (.88 * x - .48 * y), center[1] + unit * (.28 * x + .54 * y - .78 * z)

    body = attitudes[0]
    x, y = body[0][0], body[1][0]
    horizontal = math.hypot(x, y)
    x, y = (x / horizontal, y / horizontal) if horizontal > 1e-6 else (1., 0.)
    level = ((x, -y), (y, x), (0., 0.))
    tag = list(points(body, outline))
    draw.polygon(tag, fill='#174650')
    for candidate in attitudes[1:]:
        alternate = list(points(candidate, outline))
        draw.line(alternate + alternate[:1], fill='#ffdf77', width=stroke)
    draw.line(tag + tag[:1], fill='#74efbb', width=stroke)
    aligned = list(points(level, outline))
    for a, b in zip(aligned, aligned[1:] + aligned[:1]):
        for segment in (0., .25, .5, .75):
            start = tuple(p + (q - p) * segment for p, q in zip(a, b))
            end = tuple(p + (q - p) * (segment + .14) for p, q in zip(a, b))
            draw.line([start, end], fill='#adc8d7', width=stroke)
    draw.polygon(list(points(body, ((.8, 0), (.25, .29), (.25, -.29)))), fill='#74efbb')
    draw.line(list(points(body, ((.26, 0), (-.6, 0)))), fill='#74efbb', width=stroke)


def render_dashboard(state, snapshot, width, height, current):
    sidebar = round(width * .43)
    scale = min(width / 1280, height / 800)
    canvas = Image.new('RGB', (width, height), '#0b202f')
    canvas.paste(render(state, sidebar, height, font_scale=scale * .68))
    draw = ImageDraw.Draw(canvas)
    pad = round(24 * scale)
    left, right = sidebar + pad, width - pad
    muted = '#adc8d7'

    def text(x, y, value, size, color='white', anchor=None):
        font = ImageFont.truetype(FONT, max(11, round(size * scale)))
        draw.text((x, y), value, font=font, fill=color, anchor=anchor)

    text(left, pad, 'Phone camera', 28)
    if snapshot is not None and not current:
        text(right, pad + round(5 * scale), 'Last image', 20, '#ffdf77', 'ra')

    top = round(70 * scale)
    view_width = right - left
    view_height = min(round(view_width * 9 / 16), round(height * .51))
    draw.rectangle((left, top, right, top + view_height), fill='#07141d')
    if snapshot is None:
        text((left + right) // 2, top + view_height // 2, 'Waiting for camera', 24, muted, 'mm')
    else:
        frame = snapshot['image'].copy()
        frame.thumbnail((view_width, view_height), Image.Resampling.LANCZOS)
        frame_x = left + (view_width - frame.width) // 2
        frame_y = top + (view_height - frame.height) // 2
        canvas.paste(frame, (frame_x, frame_y))
        corners = [(frame_x + x * frame.width, frame_y + y * frame.height) for x, y in snapshot['corners']]
        if current and len(corners) == 4:
            color = '#74efbb' if snapshot['position_m'] is not None else '#ffdf77'
            draw.line(corners + corners[:1], fill=color, width=max(2, round(4 * scale)))

    status, xyz, rotation, tilt = marker_readout(snapshot, current)
    panel_top = top + view_height + round(17 * scale)
    text(left, panel_top, status, 23, '#74efbb' if current and snapshot['position_m'] else muted)
    text(left, panel_top + round(34 * scale), xyz, 20)
    text(left, panel_top + round(63 * scale), 'X right • Y down • Z above phone', 14, muted)
    text(left, panel_top + round(96 * scale), rotation, 18)
    angle_caption = 'Angles from the first clear view'
    if current and snapshot['orientation_tentative'] and snapshot['angles_deg'] is not None:
        angle_caption = 'Tentative angles from the first clear view'
    text(left, panel_top + round(122 * scale), angle_caption, 14, muted)
    text(left, panel_top + round(154 * scale), tilt, 15, muted)

    viewer_left = left + round(view_width * .61)
    viewer_mid = (viewer_left + right) / 2
    draw.rounded_rectangle((viewer_left, panel_top, right, panel_top + round(202 * scale)),
                           radius=round(9 * scale), fill='#102a3a')
    text(viewer_mid, panel_top + round(12 * scale), 'Tag orientation', 21, anchor='mt')
    attitudes = snapshot.get('attitudes') if current else None
    if attitudes:
        draw_tag_attitude(draw, attitudes, (viewer_mid, panel_top + 97 * scale), unit=50 * scale)
        text(viewer_mid, panel_top + round(156 * scale), 'Dashed line = level', 15, muted, 'mt')
        if len(attitudes) > 1:
            text(viewer_mid, panel_top + round(177 * scale), 'Amber = another angle', 14, '#ffdf77', 'mt')
        else:
            text(viewer_mid, panel_top + round(177 * scale), 'Arrow points to the tag top', 14, muted, 'mt')
    else:
        text(viewer_mid, panel_top + round(93 * scale), 'Waiting for a usable tag', 16, muted, 'mm')
    return canvas


DECK_COLUMN_PX = 440  # at 800 px window height
TONES = {'sent': '#74efbb', 'blocked': '#ffdf77', 'muted': '#adc8d7'}


def deck_is_current(view, state, now):
    return view is not None and not state.get('finished') and 0 <= now - view['received_s'] < DECK_PREVIEW_MAX_AGE_S


def render_deck_panel(view, decision, width, height, current):
    """What the AI Deck model saw in its own camera, and what the runner did with it."""
    scale = height / 800
    canvas = Image.new('RGB', (width, height), '#0b202f')
    draw = ImageDraw.Draw(canvas)
    pad = round(20 * scale)
    muted, green, amber = '#adc8d7', '#74efbb', '#ffdf77'

    def text(x, y, value, size, color='white', anchor=None):
        font = ImageFont.truetype(FONT, max(11, round(size * scale)))
        draw.text((x, y), value, font=font, fill=color, anchor=anchor)
        return y + round(font.size * 1.3)

    draw.line((0, 0, 0, height), fill='#1d3b4f', width=max(1, round(2 * scale)))
    text(pad, pad, 'AI deck camera', 28)
    if view is not None and not current:
        text(width - pad, pad + round(5 * scale), 'Last result', 20, amber, 'ra')
    side = width - 2 * pad
    top = round(70 * scale)
    draw.rectangle((pad, top, pad + side, top + side), fill='#07141d')
    if view is None:
        text(width // 2, top + side // 2, 'Waiting for the AI deck', 22, muted, 'mm')
        return canvas
    described = describe_view(view)
    detection = view['detection']
    if view.get('image') is not None:
        picture = view['image'].resize((side, side), Image.Resampling.BILINEAR).convert('RGB')
        canvas.paste(picture, (pad, top))
    else:
        text(width // 2, top + side // 2, 'No image with this result', 20, muted, 'mm')
    # The model reports which of nine image columns the person is in, left to right.
    overlay = Image.new('RGBA', (side, side), (0, 0, 0, 0))
    shade = ImageDraw.Draw(overlay)
    column = side / X_BINS
    chosen = detection['x_bin']
    left = round(chosen * column)
    right = round((chosen + 1) * column)
    if current and described['seen']:
        shade.rectangle((left, 0, right, side), fill=(116, 239, 187, 70))
    for index in range(1, X_BINS):
        x = round(index * column)
        shade.line((x, 0, x, side), fill=(173, 200, 215, 70), width=1)
    canvas.paste(overlay, (pad, top), overlay)
    if current and described['seen']:
        draw.rectangle((pad + left, top, pad + right, top + side), outline=green, width=max(2, round(3 * scale)))
    centre = pad + side / 2
    draw.polygon([(centre - 8 * scale, top + side + 2), (centre + 8 * scale, top + side + 2),
                  (centre, top + side - 10 * scale)], fill=muted)

    y = text(pad, top + side + round(8 * scale),
             f'Result #{view["frame_id"]}  •  shaded column = where the person is', 13, muted) + round(6 * scale)
    if not current:
        y = text(pad, y, 'No recent result from the deck', 24, amber)
    else:
        y = text(pad, y, described['headline'], 34, green if described['seen'] else muted)
    y = text(pad, y, described['score'], 16, muted)
    for line in (described['where'], described['size']):
        if line:
            y = text(pad, y, line, 19)
    y = text(pad, y + round(4 * scale), described['proposal'], 19, 'white')
    if decision is not None and decision.get('frame_id') == view['frame_id']:
        runner, tone = decision['text'], decision.get('tone', 'muted')
    else:
        runner, tone = 'Runner: follow acts only during the hold', 'muted'
    font = ImageFont.truetype(FONT, max(11, round(19 * scale)))
    y += round(4 * scale)
    for line in textwrap.wrap(runner, width=34):
        draw.text((pad, y), line, font=font, fill=TONES.get(tone, muted))
        y += round(font.size * 1.3)
    return canvas


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--state', required=True, type=Path)
    parser.add_argument('--stop', type=Path)
    parser.add_argument('--ready-file', type=Path)
    parser.add_argument('--parent', type=int)
    parser.add_argument('--camera-preview', type=Path)
    parser.add_argument('--deck-preview', type=Path)
    parser.add_argument('--no-topmost', action='store_true')
    parser.add_argument('--render-preview', type=Path)
    args = parser.parse_args()
    if args.render_preview:
        render(json.loads(args.state.read_text())).save(args.render_preview)
        return
    if not args.stop or not args.ready_file or not args.parent:
        parser.error('window requires --stop, --ready-file, --parent')
    import tkinter as tk
    from PIL import ImageTk
    root = tk.Tk()
    root.title('ArUco tracking dashboard')
    root.geometry('1720x800' if args.deck_preview else '1280x800')
    root.minsize(800, 600)
    if not args.no_topmost:
        root.attributes('-topmost', True)
    label = tk.Label(root, borderwidth=0)
    label.pack(fill='both', expand=True)
    current, previous, fullscreen = {}, None, [False]
    snapshot, snapshot_stamp = None, None
    deck_view, deck_stamp, deck_decision, decision_stamp = None, None, None, None

    def stop(unused=None):
        args.stop.touch()
        root.destroy()

    def request_stop(unused=None):
        if not current.get('stop_button') or current.get('finished'):
            stop()
            return
        args.stop.touch()
        stop_button.configure(text='Stopping…', state='disabled')

    stop_button = tk.Button(root, text='Emergency stop', command=request_stop, bg='#9b3039', fg='white', activebackground='#bd3a46',
                            activeforeground='white', padx=14, pady=6, font=('DejaVu Sans', 13, 'bold'))

    def toggle(unused=None):
        fullscreen[0] = not fullscreen[0]
        root.attributes('-fullscreen', fullscreen[0])

    root.protocol('WM_DELETE_WINDOW', stop)
    root.bind('<Escape>', request_stop); root.bind('<q>', request_stop); root.bind('<Q>', request_stop)
    root.bind('<F11>', toggle)

    def refresh():
        nonlocal current, previous, snapshot, snapshot_stamp, deck_view, deck_stamp, deck_decision, decision_stamp
        try:
            current = json.loads(args.state.read_text())
        except (OSError, ValueError):
            pass
        try:
            os.kill(args.parent, 0)
        except ProcessLookupError:
            if not current.get('finished'):
                current = dict(action='SESSION ENDED', instruction='Feed stopped. Return to the terminal.',
                               color='red', finished=True)
        width, height = max(800, root.winfo_width()), max(600, root.winfo_height())
        if args.camera_preview is not None:
            try:
                stamp = args.camera_preview.stat().st_mtime_ns
                if stamp != snapshot_stamp:
                    snapshot = load_snapshot(args.camera_preview)
                    snapshot_stamp = stamp
            except (OSError, ValueError):
                pass
        deck_live = False
        if args.deck_preview is not None:
            try:
                stamp = args.deck_preview.stat().st_mtime_ns
                if stamp != deck_stamp:
                    deck_view = load_deck_view(args.deck_preview)
                    deck_stamp = stamp
            except (OSError, ValueError, KeyError):
                pass
            decision_path = args.deck_preview.with_name(DECK_DECISION_FILENAME)
            try:
                stamp = decision_path.stat().st_mtime_ns
                if stamp != decision_stamp:
                    deck_decision = load_deck_decision(decision_path)
                    decision_stamp = stamp
            except OSError:
                pass
            deck_live = deck_is_current(deck_view, current, time.monotonic())
        live = preview_is_current(snapshot, current, time.monotonic())
        key = (json.dumps(current, sort_keys=True), width, height, snapshot_stamp, live,
               deck_stamp, decision_stamp, deck_live)
        if key != previous:
            deck_width = round(DECK_COLUMN_PX * height / 800) if args.deck_preview is not None else 0
            main_width = width - deck_width
            if args.camera_preview is not None:
                canvas = render_dashboard(current, snapshot, main_width, height, live)
            else:
                canvas = render(current, main_width, height)
            if deck_width:
                full = Image.new('RGB', (width, height))
                full.paste(canvas)
                full.paste(render_deck_panel(deck_view, deck_decision, deck_width, height, deck_live), (main_width, 0))
                canvas = full
            photo = ImageTk.PhotoImage(canvas)
            label.configure(image=photo); label.image = photo
            if current.get('stop_button'):
                if current.get('finished'):
                    stop_button.configure(text='Close', state='normal')
                stop_button.place(relx=.97, rely=.96, anchor='se')
            else:
                stop_button.place_forget()
            previous = key
        if not args.ready_file.exists():
            args.ready_file.touch()
        root.after(100, refresh)

    root.after(50, refresh)
    root.mainloop()


if __name__ == '__main__':
    main()
