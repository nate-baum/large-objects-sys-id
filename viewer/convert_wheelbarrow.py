"""Convert the wheelbarrow Vicon CSV into browser-friendly JSON.

The selected interval matches wheelbarrow/build_data.m:
MATLAB indices 1009:22209 (1-based data rows), at 100 Hz.
"""
import argparse
import csv
import json
import math
import numpy as np
from pathlib import Path


def convert(source: Path, destination: Path, fps: int) -> None:
    with source.open(newline="", encoding="utf-8-sig") as handle:
        rows = list(csv.reader(handle))[5:]

    raw = []
    for row in rows:
        if len(row) < 71 or not row[0].strip():
            continue
        values = []
        for marker in range(23):
            base = 2 + marker * 3
            values.append([
                float(row[base + axis]) / 1000 if row[base + axis].strip() else None
                for axis in range(3)
            ])
        raw.append(values)

    start, count, source_rate = 1008, 21201, 100
    selected = np.asarray(raw[start:start + count], dtype=float)
    # This is the exact static-reference interval used after VICON slicing in build_data.m.
    static = selected[20950:21201]
    static_valid = np.all(np.isfinite(static), axis=(1, 2))
    static_reference = np.mean(static[static_valid], axis=0)
    aligned = np.full_like(selected, np.nan)
    alignment_valid = []
    for measured in selected:
        valid = np.all(np.isfinite(measured), axis=1)
        if np.count_nonzero(valid) < 3:
            alignment_valid.append(False)
            continue
        measured_valid = measured[valid]
        reference_valid = static_reference[valid]
        centroid_measured = measured_valid.mean(axis=0)
        centroid_reference = reference_valid.mean(axis=0)
        h = (reference_valid - centroid_reference).T @ (measured_valid - centroid_measured)
        u, _, vh = np.linalg.svd(h)
        v = vh.T
        rotation = v @ u.T
        if np.linalg.det(rotation) < 0:
            v[:, 2] *= -1
            rotation = v @ u.T
        translation = centroid_measured - rotation @ centroid_reference
        aligned_frame = (rotation @ static_reference.T).T + translation
        aligned[len(alignment_valid)] = aligned_frame
        alignment_valid.append(True)

    def json_frames(array):
        return [[[None if not np.isfinite(value) else float(value) for value in point] for point in frame] for frame in array]

    selected = selected.tolist()
    aligned = aligned.tolist()
    output_count = round((len(selected) - 1) * fps / source_rate) + 1
    frames = []
    aligned_frames = []
    body_frames = []
    alignment_status = []
    for index in range(output_count):
        source_index = min(round(index * source_rate / fps), len(selected) - 1)
        marker_frame = selected[source_index]
        aligned_frame = aligned[source_index]
        frames.append(marker_frame)
        aligned_frames.append(aligned_frame)
        alignment_status.append(alignment_valid[source_index])
        # Same marker construction as compute_body_frame_in_world in build_data.m.
        p1, p2 = aligned_frame[7], aligned_frame[10]     # WB_ID8, WB_ID11
        a1, a2 = aligned_frame[8], aligned_frame[5]      # WB_ID9, WB_ID6
        b1, b2 = aligned_frame[9], aligned_frame[12]     # WB_ID10, WB_ID13
        if all(p is not None and all(value is not None for value in p) for p in (p1, p2, a1, a2, b1, b2)):
            z = [p2[i] - p1[i] for i in range(3)]
            y = [((a2[i] - a1[i]) + (b2[i] - b1[i])) / 2 for i in range(3)]
            norm = lambda v: math.sqrt(sum(x * x for x in v))
            cross = lambda a, b: [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]]
            scale = norm(z); z = [x / scale for x in z]
            x = cross(y, z); scale = norm(x); x = [v / scale for v in x]
            y = cross(z, x)
            body_frames.append({"origin": [(p1[i] + p2[i]) / 2 for i in range(3)], "axes": [x, y, z]})
        else:
            body_frames.append(None)

    payload = {
        "source": "wheelbarrow/data/WB Trajectories.csv",
        "markers": [f"WB_ID{i}" for i in range(1, 24)],
        "units": "meters",
        "sourceRate": source_rate,
        "fps": fps,
        "duration": (len(selected) - 1) / source_rate,
        "frames": json_frames(np.asarray(frames)),
        "rawFrames": json_frames(np.asarray(frames)),
        "alignedFrames": json_frames(np.asarray(aligned_frames)),
        "staticReference": json_frames(np.asarray([static_reference]))[0],
        "alignmentValid": alignment_status,
        "bodyFrames": body_frames,
    }
    destination.parent.mkdir(parents=True, exist_ok=True)
    destination.write_text(json.dumps(payload, separators=(",", ":")), encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--fps", type=int, choices=(30, 60), default=60)
    parser.add_argument("--source", type=Path, default=Path("wheelbarrow/data/WB Trajectories.csv"))
    parser.add_argument("--output", type=Path, default=Path("viewer/data/wheelbarrow.json"))
    args = parser.parse_args()
    convert(args.source, args.output, args.fps)
