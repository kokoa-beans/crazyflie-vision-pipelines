"""COCO image IDs and person boxes used by export and evaluation."""

from __future__ import annotations

import json
import re
from pathlib import Path
from typing import Any

import torch


def extract_image_id(image_path: Path) -> int:
    match = re.search(r"(\d{12})", image_path.stem)
    if match:
        return int(match.group(1))
    digits = re.sub(r"\D+", "", image_path.stem)
    if digits:
        return int(digits)
    raise ValueError(f"Could not extract COCO image id from {image_path.name}")


class AnnotationIndex:
    def __init__(self, path: Path, *, include_images: bool = False) -> None:
        payload = json.loads(path.read_text(encoding="utf-8"))
        person_cat_ids = {
            int(category["id"])
            for category in payload.get("categories", [])
            if category.get("name") == "person"
        }
        if not person_cat_ids:
            person_cat_ids = {int(category["id"]) for category in payload.get("categories", [])}

        if include_images:
            self.images = {int(item["id"]): item for item in payload.get("images", [])}
        self.person_annotations: dict[int, list[dict[str, Any]]] = {}
        for ann in payload.get("annotations", []):
            if int(ann.get("category_id", -1)) not in person_cat_ids:
                continue
            self.person_annotations.setdefault(int(ann["image_id"]), []).append(ann)

    def boxes_for_image(self, image_id: int) -> torch.Tensor:
        anns = self.person_annotations.get(int(image_id), [])
        boxes = []
        for ann in anns:
            x, y, w, h = ann["bbox"]
            if w <= 0 or h <= 0:
                continue
            boxes.append([x, y, x + w, y + h])
        if not boxes:
            return torch.zeros((0, 4), dtype=torch.float32)
        return torch.tensor(boxes, dtype=torch.float32)
