"""Large local cue window; also renders an offline PNG preview. No hardware APIs."""
import argparse
import json
import os
from pathlib import Path
import textwrap

from PIL import Image, ImageDraw, ImageFont


COLORS = {'blue': '#093653', 'amber': '#493400', 'green': '#123d28',
          'purple': '#421b51', 'red': '#591d24'}
FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'


def render(state, width=1280, height=800):
    canvas = Image.new('RGB', (width, height), COLORS.get(state.get('color'), COLORS['blue']))
    draw = ImageDraw.Draw(canvas)
    scale = min(width/1280, height/800)

    def text(y, value, size, chars=45, fill='white'):
        font = ImageFont.truetype(FONT, max(12, int(size*scale)))
        lines = textwrap.wrap(str(value), width=chars) or ['']
        spacing = int(size*scale*1.25)
        for line in lines:
            draw.text((width/2, y), line, font=font, fill=fill, anchor='mt')
            y += spacing
        return y

    text(height*.04, state.get('stage', 'ARUCO ESTIMATOR BENCH').upper(), 30, 45)
    text(height*.15, state.get('action', 'WAIT'), 78, 23)
    if state.get('number'):
        text(height*.37, state['number'], 145, 10, '#ffdf77')
        instruction_y = height*.61
    else:
        instruction_y = height*.43
    text(instruction_y, state.get('instruction', ''), 31, 53)
    text(height*.86, state.get('feed', 'FEED OFF'), 25, 65, '#bdeaff')
    if state.get('stop_button'):
        text(height*.94, 'Esc / Q: stop     F11: fullscreen', 18, 75)
    else:
        text(height*.94, 'Esc / Q / close: stop feed     F11: fullscreen', 18, 75)
    return canvas


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--state', required=True, type=Path)
    parser.add_argument('--stop', type=Path)
    parser.add_argument('--ready-file', type=Path)
    parser.add_argument('--parent', type=int)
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
    root.title('ArUco bench - LARGE ACTION CUES - F11 fullscreen')
    root.geometry('1280x800')
    root.minsize(800, 600)
    root.attributes('-topmost', True)
    label = tk.Label(root, borderwidth=0)
    label.pack(fill='both', expand=True)
    current, previous, fullscreen = {}, None, [False]

    def stop(unused=None):
        args.stop.touch()
        root.destroy()

    def request_stop(unused=None):
        if not current.get('stop_button') or current.get('finished'):
            stop()
            return
        args.stop.touch()
        stop_button.configure(text='Stopping…', state='disabled')

    stop_button = tk.Button(root, text='Stop', command=request_stop, bg='#9b3039', fg='white', activebackground='#bd3a46',
                            activeforeground='white', padx=14, pady=6, font=('DejaVu Sans', 13, 'bold'))

    def toggle(unused=None):
        fullscreen[0] = not fullscreen[0]
        root.attributes('-fullscreen', fullscreen[0])

    root.protocol('WM_DELETE_WINDOW', stop)
    root.bind('<Escape>', request_stop); root.bind('<q>', request_stop); root.bind('<Q>', request_stop)
    root.bind('<F11>', toggle)

    def refresh():
        nonlocal current, previous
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
        key = (json.dumps(current, sort_keys=True), width, height)
        if key != previous:
            photo = ImageTk.PhotoImage(render(current, width, height))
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
