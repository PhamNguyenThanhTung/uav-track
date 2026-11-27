"""B6c: generate graded-color holdout scenes from the colored-scene textures.

Usage (from repo root): python3 -I plans/evidence/target-continuity/b6c/make_scenes.py

For each level, writes:
  simulation/models/b6c_<level>_people/{meshes,materials/textures}/person_{a,b,c}.*
  simulation/worlds/b6c_<level>_test.sdf  (copy of b6_holdout_test.sdf; only the model dir and world name change)
and prints/writes the shirt-region HS-histogram cosine (same bins and mask as
uav_perception.image_utils.torso_histogram) between every pair, to
plans/evidence/target-continuity/b6c/texture_similarity.json.

The shirt region is the set of texels where the original green and blue textures differ
(identical to the green-shirt hue mask). Recoloring keeps each texel's own saturation and
value (shading) and only replaces hue, or scales value for the "value" level.
"""
import json
from itertools import combinations
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(".")
SRC_MODEL = ROOT / "simulation/models/tracking_3_people_test"
SRC_WORLD = ROOT / "simulation/worlds/b6_holdout_test.sdf"
OUT_EVIDENCE = ROOT / "plans/evidence/target-continuity/b6c"

# OpenCV hue units (degrees / 2). torso_histogram uses 24 hue bins of 7.5 units; A (101) sits
# mid-bin [97.5, 105). A is always the middle color.
LEVELS = {
    "hue20": {"a": (101, 1.0), "b": (91, 1.0), "c": (111, 1.0)},
    "hue10": {"a": (101, 1.0), "b": (96, 1.0), "c": (106, 1.0)},
    "value": {"a": (101, 1.0), "b": (101, 0.5), "c": (101, 1.5)},
}


def shirt_mask() -> np.ndarray:
    green = cv2.imread(str(SRC_MODEL / "materials/textures/person_b.png"), cv2.IMREAD_UNCHANGED)
    blue = cv2.imread(str(SRC_MODEL / "materials/textures/person_c.png"), cv2.IMREAD_UNCHANGED)
    return np.abs(green[:, :, :3].astype(int) - blue[:, :, :3].astype(int)).sum(axis=2) > 30


def recolor(base_rgba: np.ndarray, mask: np.ndarray, hue: int, value_scale: float) -> np.ndarray:
    out = base_rgba.copy()
    hsv = cv2.cvtColor(base_rgba[:, :, :3], cv2.COLOR_BGR2HSV).astype(np.float32)
    hsv[mask, 0] = hue
    hsv[mask, 2] = np.clip(hsv[mask, 2] * value_scale, 0, 255)
    out[:, :, :3] = cv2.cvtColor(hsv.astype(np.uint8), cv2.COLOR_HSV2BGR)
    return out


def hs_hist(bgr: np.ndarray, mask: np.ndarray) -> np.ndarray:
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    m = (mask & (hsv[:, :, 1] > 40) & (hsv[:, :, 2] > 30)).astype(np.uint8)
    hist = cv2.calcHist([hsv], [0, 1], m, [24, 8], [0, 180, 0, 256]).ravel()
    hist = np.sqrt(hist / max(1.0, float(hist.sum())))
    return hist / max(1e-9, float(np.linalg.norm(hist)))


def main() -> None:
    mask = shirt_mask()
    # Green-shirt texture is the base: its non-shirt texels are identical in all three source textures.
    base = cv2.imread(str(SRC_MODEL / "materials/textures/person_b.png"), cv2.IMREAD_UNCHANGED)
    world_text = SRC_WORLD.read_text(encoding="utf-8")
    report = {"shirt_texels": int(mask.sum()), "levels": {}}
    for level, people in LEVELS.items():
        model_dir = ROOT / f"simulation/models/b6c_{level}_people"
        (model_dir / "materials/textures").mkdir(parents=True, exist_ok=True)
        (model_dir / "meshes").mkdir(parents=True, exist_ok=True)
        hists, shirt_hsv = {}, {}
        for person, (hue, vscale) in people.items():
            tex = recolor(base, mask, hue, vscale)
            cv2.imwrite(str(model_dir / f"materials/textures/person_{person}.png"), tex)
            mesh = (SRC_MODEL / f"meshes/person_{person}.dae").read_text(encoding="utf-8")
            (model_dir / f"meshes/person_{person}.dae").write_text(mesh, encoding="utf-8")
            hists[person] = hs_hist(tex[:, :, :3], mask)
            shirt_hsv[person] = [round(float(v), 1) for v in
                                 cv2.cvtColor(tex[:, :, :3], cv2.COLOR_BGR2HSV)[mask].mean(axis=0)]
        world = world_text.replace("b6_holdout_people", f"b6c_{level}_people").replace(
            '<world name="b6_holdout_test">', f'<world name="b6c_{level}_test">')
        assert f'<world name="b6c_{level}_test">' in world
        (ROOT / f"simulation/worlds/b6c_{level}_test.sdf").write_text(world, encoding="utf-8")
        report["levels"][level] = {
            "shirt_mean_hsv_opencv": shirt_hsv,
            "torso_hs_cosine": {f"{p}-{q}": round(float(hists[p] @ hists[q]), 4)
                                for p, q in combinations("abc", 2)},
        }
    OUT_EVIDENCE.mkdir(parents=True, exist_ok=True)
    (OUT_EVIDENCE / "texture_similarity.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2))


if __name__ == "__main__":
    main()
