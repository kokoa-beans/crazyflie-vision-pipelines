"""AI-Deck snapshot files for the local bench window. No camera, radio or control APIs.

Two small files sit side by side, each replaced atomically:
  deck_preview.json   the follower reader thread: model input image and what the model saw
  deck_decision.json  the flight loop: what the runner did with that result
"""
import base64
import io
import json
from pathlib import Path
import sys

from PIL import Image


DECK_PREVIEW_FILENAME = 'deck_preview.json'
DECK_DECISION_FILENAME = 'deck_decision.json'
MODEL_INPUT_SIDE = 128
X_BINS = 9
# Results arrive about once per 1.2 s, so a view stays current a little longer than that.
DECK_PREVIEW_MAX_AGE_S = 2.5
SIZE_LABELS = ('far', 'medium distance', 'good distance', 'too close')


def _policy():
    tools = Path(__file__).resolve().parents[2] / 'aideck-person-following' / 'tools'
    sys.path.insert(0, str(tools))
    try:
        import follow_policy
    finally:
        sys.path.remove(str(tools))
    return follow_policy


def _replace(path, value):
    path = Path(path)
    pending = path.with_suffix('.tmp')
    pending.write_text(json.dumps(value, allow_nan=False))
    pending.replace(path)


def write_deck_view(path, frame_id, tensor, received_s, model_input=None):
    """Store one model result, with the 128x128 grayscale input it was computed from when available."""
    policy = _policy()
    detection = policy.decode(tensor)
    command = policy.command_for_detection(detection)
    image = None
    if model_input is not None:
        if len(model_input) != MODEL_INPUT_SIDE * MODEL_INPUT_SIDE:
            raise ValueError('model input must be 128x128 grayscale')
        buffer = io.BytesIO()
        Image.frombytes('L', (MODEL_INPUT_SIDE, MODEL_INPUT_SIDE), bytes(model_input)).save(buffer, format='PNG')
        image = base64.b64encode(buffer.getvalue()).decode('ascii')
    _replace(path, dict(frame_id=frame_id, received_s=received_s, png=image,
                        detection=detection, command=command))


def write_deck_decision(path, frame_id, text, tone='muted'):
    """What the flight loop did with one model result: tone is sent, blocked or muted."""
    _replace(path, dict(frame_id=frame_id, text=text, tone=tone))


def load_deck_view(path):
    view = json.loads(Path(path).read_text())
    if view.get('png'):
        with Image.open(io.BytesIO(base64.b64decode(view['png']))) as image:
            view['image'] = image.convert('L')
    else:
        view['image'] = None
    return view


def load_deck_decision(path):
    try:
        return json.loads(Path(path).read_text())
    except (OSError, ValueError):
        return None


def turn_words(yaw_deg_s):
    # Positive yaw is counter-clockwise seen from above: the nose swings left.
    if yaw_deg_s > 0:
        return f'turn left {abs(yaw_deg_s):.0f}°/s'
    if yaw_deg_s < 0:
        return f'turn right {abs(yaw_deg_s):.0f}°/s'
    return 'no turn'


def where_words(x_bin):
    centre = X_BINS // 2
    if x_bin == centre:
        return 'centre'
    side = 'left' if x_bin < centre else 'right'
    return f'far {side}' if abs(x_bin - centre) >= 3 else side if abs(x_bin - centre) == 2 else f'slightly {side}'


def describe_view(view):
    """Plain lines for the window: headline, where, how far, the model's own proposal."""
    detection, command = view['detection'], view['command']
    score = detection['visibility_logit']
    if not detection['visible']:
        return dict(headline='NO PERSON', seen=False, score=f'Person score {score:+d} (needs > 0)',
                    where='', size='', proposal='Model proposes: hold still')
    proposal = {
        'turn': f'Model proposes: {turn_words(command["yaw_deg_s"])}',
        'approach': 'Model proposes: move closer',
        'distance_hold': 'Model proposes: hold (person centred, good distance)',
        'back_away': 'Model proposes: back away',
    }.get(command['reason'], f'Model proposes: {command["reason"]}')
    return dict(headline='PERSON SEEN', seen=True, score=f'Person score {score:+d}',
                where=f'Where: {where_words(detection["x_bin"])} (column {detection["x_bin"] + 1} of {X_BINS})',
                size=f'Size: {SIZE_LABELS[detection["size_bucket"]]}', proposal=proposal)
