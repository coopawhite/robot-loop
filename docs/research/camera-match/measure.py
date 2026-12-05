"""Measure actual and rendered camera images in the recorded 640 x 360 pixel frame."""

import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from robot_loop.adapters.fake.camera import project
from robot_loop.adapters.robot import calibration, cameras, vision

FIT = "c85967afa80a4a0aa416d3cc5adf0d8e"
HOLDOUT = "b0e9497dc29c4407ac6df995964f25f5"
# Pixel centres on unobstructed bare plate, away from the paper, robot, screws and rail.
STEEL = {
    "cam_a": [(278, 155), (313, 146), (353, 128)],
    "cam_b": [(403, 149), (419, 153), (393, 131)],
}


def image(path):
    frame = cv2.imread(str(path))
    if frame is None:
        raise ValueError(f"missing image {path}")
    return cv2.resize(frame, (640, 360), interpolation=cv2.INTER_AREA)


def corners(frame):
    return {i: c for i, c in vision.detect_markers(frame).items() if 0 <= i < 24}


def rms(residuals):
    if not residuals:
        return None
    points = np.concatenate(residuals, axis=0)
    return round(float(np.sqrt(np.mean(np.sum(points**2, axis=1)))), 3)


def sheet_outline(detected):
    transform = vision.pixels_to_sheet(detected)
    if transform is None:
        return None
    sheet = np.float64([[(0, 0), (420, 0), (420, 297), (0, 297)]])
    return cv2.perspectiveTransform(sheet, np.linalg.inv(transform))[0]


def colour(frame, centres):
    patches = [frame[y - 3 : y + 4, x - 3 : x + 4].reshape(-1, 3) for x, y in centres]
    return np.median(np.concatenate(patches), axis=0)[::-1].tolist()


def compare(real, rendered, cam, poses):
    ref = corners(real)
    sim = corners(rendered)
    common = sorted(ref.keys() & sim.keys())
    setup = cameras.load(f"calibration/cameras/{cam}.json")
    cal = calibration.load("calibration/robot.json")

    def px(xyz):
        return project(np.array(xyz), setup) / 3

    regions = {"steel": STEEL[cam]}
    for kind in ("yellow", "khaki"):
        centres = px(
            [
                (b["x"], b["y"], cal.plate_z + b["top"])
                for b in poses
                if b["colour"] == kind
            ]
        )
        regions[kind] = np.rint(centres).astype(int).tolist()
    paper_xy = [
        (cx + 19, cy)
        for cx, cy in [vision.marker_corners(i).mean(axis=0) for i in sorted(ref)]
    ]
    if paper_xy:
        regions["paper"] = (
            np.rint(px([(*cal.to_world(x, y), cal.plate_z) for x, y in paper_xy]))
            .astype(int)
            .tolist()
        )
    rgb = {}
    for key, centres in regions.items():
        a, b = colour(real, centres), colour(rendered, centres)
        rgb[key] = {
            "reference": a,
            "render": b,
            "mean_absolute_channel_error": round(
                float(np.mean(np.abs(np.subtract(a, b)))), 2
            ),
        }
    reference_outline, render_outline = sheet_outline(ref), sheet_outline(sim)
    outline_error = None
    if reference_outline is not None and render_outline is not None:
        outline_error = rms([render_outline - reference_outline])
    return {
        "sheet_outline_rmse_px": outline_error,
        "ref_ids": sorted(ref),
        "render_ids": sorted(sim),
        "common": common,
        "paired_corner_rmse_px": rms([sim[i] - ref[i] for i in common]),
        "reference_projection_rmse_px": rms(
            [
                px(
                    [
                        (*cal.to_world(x, y), cal.plate_z)
                        for x, y in vision.marker_corners(i)
                    ]
                )
                - ref[i]
                for i in ref
            ]
        ),
        "rgb": rgb,
    }


def main(refs, folder, comparison=None):
    poses = json.loads(Path(f"sim/appearance/{FIT}.json").read_text())
    results = {}
    for stage in ("baseline", "matched"):
        results[stage] = {}
        for cam in ("cam_a", "cam_b"):
            rendered = image(folder / f"{stage}-{cam}.jpg")
            result = compare(image(refs / FIT / f"{cam}-0.jpg"), rendered, cam, poses)
            if cam == "cam_b":
                held = corners(image(refs / HOLDOUT / f"{cam}-0.jpg"))
                found = corners(rendered)
                ids = sorted(held.keys() & found.keys())
                result["heldout_fixed_sheet"] = {
                    "episode": HOLDOUT,
                    "common_ids": ids,
                    "rmse_px": rms([found[i] - held[i] for i in ids]),
                }
            results[stage][cam] = result
    if comparison:
        rows = []
        for cam in ("cam_a", "cam_b"):
            frames = []
            for name, path in (
                ("Alloy reference", refs / FIT / f"{cam}-0.jpg"),
                ("Isaac baseline", folder / f"baseline-{cam}.jpg"),
                ("Isaac adjusted", folder / f"matched-{cam}.jpg"),
            ):
                frame = cv2.copyMakeBorder(
                    image(path), 32, 0, 0, 0, cv2.BORDER_CONSTANT, value=(25, 25, 25)
                )
                cv2.putText(
                    frame,
                    f"{cam} | {name}",
                    (10, 22),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.55,
                    (255, 255, 255),
                    1,
                    cv2.LINE_AA,
                )
                frames.append(frame)
            rows.append(np.hstack(frames))
        comparison.parent.mkdir(parents=True, exist_ok=True)
        if not cv2.imwrite(str(comparison), np.vstack(rows)):
            raise OSError(comparison)
    (folder / "metrics.json").write_text(json.dumps(results, indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("references", type=Path)
    parser.add_argument("render", type=Path)
    parser.add_argument("--comparison", type=Path)
    a = parser.parse_args()
    main(a.references, a.render, a.comparison)
