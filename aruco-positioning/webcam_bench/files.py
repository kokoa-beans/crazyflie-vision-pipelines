"""Protect original work and require fresh output directories."""
from pathlib import Path


def safe_new_directory(path):
    path = Path(path).resolve()
    project = Path(__file__).resolve().parents[1]
    for protected in (project / "evidence", project.parent / "pytorch_ssd"):
        if path == protected or protected in path.parents:
            raise ValueError(f"output is inside preserved source/evidence: {protected}")
    if path.exists():
        raise FileExistsError("choose a new output directory; existing captures are never overwritten")
    path.mkdir(parents=True)
    return path
