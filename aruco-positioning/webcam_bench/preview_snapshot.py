"""One replaceable camera and tag snapshot for the local bench window."""
import base64
import json
import math

import cv2
import numpy as np

from .pose import underside_body_in_camera


PREVIEW_FILENAME = 'live_preview.json'
PREVIEW_PERIOD_S = .2


def write_preview_snapshot(path, image, row):
    height, width = image.shape[:2]
    scale = min(1., 640 / width)
    preview = cv2.resize(image, (round(width * scale), round(height * scale)), interpolation=cv2.INTER_AREA)
    ok, jpg = cv2.imencode('.jpg', preview, [cv2.IMWRITE_JPEG_QUALITY, 80])
    if not ok:
        raise OSError('could not encode the bench camera preview')

    marker = row['marker'] or {}
    pose, quality = row['pose'], row['pose_quality']
    corners = [[x / width, y / height] for x, y in (marker.get('corners_px') or [])]
    tilts, attitudes = [], []
    candidates = pose.get('candidates', [])
    if quality['position_eligible'] and candidates:
        best_error = candidates[0]['reprojection_rms_px']
        for candidate in candidates:
            if candidate['reprojection_rms_px'] - best_error >= .25:
                break
            body = underside_body_in_camera(candidate['rotation_vector_rad'])
            attitudes.append(body.tolist())
            tilts.append(math.degrees(math.acos(np.clip(body[2, 2], -1., 1.))))
    selected = quality.get('orientation_candidate_index')
    if selected is not None and 0 < selected < len(attitudes):
        attitudes.insert(0, attitudes.pop(selected))

    snapshot = dict(jpeg=base64.b64encode(jpg.tobytes()).decode('ascii'),
                    received_s=row['host_payload_received_s'], corners=corners, detected=marker.get('detected', False),
                    position_m=quality['translation_m'] if quality['position_eligible'] else None,
                    position_reason=next(iter(quality.get('reasons', [])), None),
                    angles_deg=row['underside_angles_deg'] if quality['orientation_eligible'] else None,
                    orientation_tentative=quality['orientation_status'] == 'continuity_only',
                    tilt_deg=[min(tilts), max(tilts)] if tilts else None, attitudes=attitudes)
    pending = path.with_suffix('.tmp')
    pending.write_text(json.dumps(snapshot, allow_nan=False))
    pending.replace(path)
