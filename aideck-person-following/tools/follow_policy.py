"""Pure plain_follow decoding and proposed motion policy; no hardware access."""

def decode(tensor: list[int]) -> dict:
    if len(tensor) != 14:
        raise ValueError(f"expected 14 GAP8 outputs, got {len(tensor)}")
    x_bin = max(range(9), key=lambda index: tensor[index])
    size_bucket = max(range(4), key=lambda index: tensor[10 + index])
    return {
        "visible": tensor[9] > 0,
        "visibility_logit": tensor[9],
        "x_bin": x_bin,
        "x_value": (x_bin - 4) * (2.0 / 9.0),
        "size_bucket": size_bucket,
    }


def command_for_detection(detection: dict, forward_speed: float = 0.06) -> dict:
    """Body-frame forward velocity and yaw rate in Crazyflie units."""
    if not detection["visible"]:
        return {"forward_m_s": 0.0, "yaw_deg_s": 0.0, "reason": "target_absent"}
    x_bin = detection["x_bin"]
    if x_bin != 4:
        yaw = max(-30.0, min(30.0, -45.0 * detection["x_value"]))
        return {"forward_m_s": 0.0, "yaw_deg_s": yaw, "reason": "turn"}
    size = detection["size_bucket"]
    if size <= 1:
        return {"forward_m_s": forward_speed, "yaw_deg_s": 0.0, "reason": "approach"}
    if size == 2:
        return {"forward_m_s": 0.0, "yaw_deg_s": 0.0, "reason": "distance_hold"}
    return {"forward_m_s": -0.08, "yaw_deg_s": 0.0, "reason": "back_away"}


