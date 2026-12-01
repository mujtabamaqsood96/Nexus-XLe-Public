"""File-only evaluation of PAUSE/AVOID; never opens hardware or changes RTL.

Run the fixed synthetic matrix and/or saved images that contain neither new
symbol. Images are resized to QVGA before decoding. Saved green overlays and
JPEG processing are preserved, so this is not raw-camera qualification.
"""
from __future__ import annotations

import argparse
from collections import Counter
from dataclasses import asdict
import hashlib
import json
from pathlib import Path
import sys

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from pipeline.pause_avoid_codes import INTERIOR, verify_codes
from pipeline.pause_avoid_decoder import DecoderConfig, decode_symbols


def sha256(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def render_tag(name, side_px=40, rotation=0, *, pattern=None):
    """Synthetic print proxy with white word cutouts, rendered then downsampled.

    Text placement/relative point size follow the existing 50 mm PDF design;
    raster font/rendering differs from the PDF and is recorded in the report.
    """
    high_side = 250
    cell = high_side // 5
    canvas = Image.new("L", (350, 350), 255)
    draw = ImageDraw.Draw(canvas)
    pattern = INTERIOR[name] if pattern is None else pattern
    for r in range(5):
        for c in range(5):
            black = r in (0, 4) or c in (0, 4) or pattern[r - 1][c - 1] == 0
            if black:
                draw.rectangle((50 + c * cell, 50 + r * cell,
                                50 + (c + 1) * cell - 1, 50 + (r + 1) * cell - 1), fill=0)
    font = ImageFont.load_default(size=21)
    draw.text((175, 275), name, fill=255, font=font, anchor="mm")
    canvas = canvas.rotate(rotation, resample=Image.Resampling.BICUBIC, expand=True, fillcolor=255)
    scale = side_px / high_side
    canvas = canvas.resize((round(canvas.width * scale), round(canvas.height * scale)), Image.Resampling.LANCZOS)
    frame = np.full((240, 320), 255, dtype=np.uint8)
    tag = np.asarray(canvas)
    y, x = (240 - tag.shape[0]) // 2, (320 - tag.shape[1]) // 2
    frame[y:y + tag.shape[0], x:x + tag.shape[1]] = tag
    return frame


def synthetic_cases():
    """Predeclared matrix; hard negatives must never identify either command."""
    cases = []
    for name in INTERIOR:
        for size in (24, 40, 60):
            for angle in (0, 90, 180, 270):
                cases.append((f"{name.lower()}_{size}px_r{angle}", render_tag(name, size, angle), name, "positive"))
        for angle in (15, 45):
            cases.append((f"{name.lower()}_40px_r{angle}", render_tag(name, 40, angle), name, "positive"))
        frame = render_tag(name, 40)
        cases.append((f"{name.lower()}_blur", cv2.GaussianBlur(frame, (3, 3), 0.6), name, "positive"))
        # Moderate trapezoidal projection of the whole image, no camera claim.
        src = np.float32([[0, 0], [319, 0], [319, 239], [0, 239]])
        dst = np.float32([[8, 5], [311, 14], [319, 233], [0, 239]])
        warped = cv2.warpPerspective(frame, cv2.getPerspectiveTransform(src, dst), (320, 240), borderValue=255)
        cases.append((f"{name.lower()}_perspective", warped, name, "positive"))
        cases.append((f"{name.lower()}_18px", render_tag(name, 18), None, "negative"))
        # An ambiguous white-cell occlusion must not be corrected to an ID.
        ambiguous = frame.copy()
        ambiguous[109:114, 149:154] = 125
        cases.append((f"{name.lower()}_ambiguous_cell", ambiguous, None, "negative"))
        low = np.uint8(100 + frame.astype(np.float32) * 0.20)
        cases.append((f"{name.lower()}_low_contrast", low, None, "negative"))
        clipped = np.full_like(frame, 255)
        clipped[:, :20] = frame[:, 160:180]
        cases.append((f"{name.lower()}_clipped", clipped, None, "negative"))
        no_quiet = frame.copy()
        no_quiet[95:145, 128:141] = 0
        cases.append((f"{name.lower()}_no_quiet", no_quiet, None, "negative"))
        for i in range(9):
            pattern = [list(row) for row in INTERIOR[name]]
            pattern[i // 3][i % 3] ^= 1
            cases.append((f"{name.lower()}_cell_flip_{i}", render_tag(name, 40, pattern=pattern), None, "negative"))
    blank = np.full((240, 320), 255, np.uint8)
    cases.append(("empty", blank, None, "negative"))
    circle = blank.copy()
    cv2.circle(circle, (160, 120), 28, 0, -1)
    cases.append(("old_circle", circle, None, "negative"))
    square = blank.copy()
    square[100:140, 140:180] = 0
    cases.append(("solid_square", square, None, "negative"))
    return cases


def annotate(frame, candidates, title):
    result = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR) if frame.ndim == 2 else frame.copy()
    for c in candidates:
        points = np.int32(c.corners)
        color = (0, 120, 0) if c.identity else (0, 100, 220)
        cv2.polylines(result, [points], True, color, 1)
        x, y = points.min(axis=0)
        cv2.putText(result, c.identity or c.reason, (int(x), max(14, int(y) - 4)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.35, color, 1)
    cv2.rectangle(result, (0, 0), (320, 20), (255, 255, 255), -1)
    cv2.putText(result, title[:48], (4, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.36, (0, 0, 0), 1)
    return result


def evaluate(output: Path, negative_dirs=(), use_synthetic=True, manifest=None):
    verify_codes()
    config = DecoderConfig()
    cases = synthetic_cases() if use_synthetic else []
    inputs = []
    for directory in negative_dirs:
        directory = Path(directory)
        if not directory.is_dir():
            raise ValueError(f"negative directory not found: {directory}")
        paths = sorted(p for p in directory.rglob("*") if p.suffix.lower() in (".jpg", ".jpeg", ".png"))
        if not paths:
            raise ValueError(f"no images in negative directory: {directory}")
        for path in paths:
            frame = cv2.imread(str(path), cv2.IMREAD_COLOR)
            if frame is None:
                raise ValueError(f"unreadable input image: {path}")
            qvga = cv2.resize(frame, (320, 240), interpolation=cv2.INTER_AREA)
            case_id = f"saved_{len(inputs):03d}_{path.parent.name}_{path.stem}"
            cases.append((case_id, qvga, None, "saved_negative"))
            inputs.append(dict(case_id=case_id, path=str(path.resolve()), sha256=sha256(path),
                               original_shape=list(frame.shape), transform="INTER_AREA resize to 320x240"))
    manifest_provenance = None
    if manifest is not None:
        manifest = Path(manifest).resolve()
        labels = json.loads(manifest.read_text(encoding="utf-8"))
        if not isinstance(labels, list) or not labels:
            raise ValueError("manifest must be a nonempty JSON list of {path, expected} objects")
        manifest_provenance = dict(path=str(manifest), sha256=sha256(manifest))
        for i, entry in enumerate(labels):
            if not isinstance(entry, dict) or "path" not in entry or "expected" not in entry:
                raise ValueError("each manifest image requires path and expected")
            if entry["expected"] not in (None, "PAUSE", "AVOID"):
                raise ValueError("expected must be PAUSE, AVOID or null")
            path = (manifest.parent / entry["path"]).resolve()
            frame = cv2.imread(str(path), cv2.IMREAD_COLOR)
            if frame is None:
                raise ValueError(f"unreadable labelled image: {path}")
            case_id = f"labelled_{i:03d}"
            cases.append((case_id, cv2.resize(frame, (320, 240), interpolation=cv2.INTER_AREA),
                          entry["expected"], "labelled_positive" if entry["expected"] else "labelled_negative"))
            inputs.append(dict(case_id=case_id, path=str(path), sha256=sha256(path),
                               original_shape=list(frame.shape), transform="INTER_AREA resize to 320x240"))
    if not cases:
        raise ValueError("no evaluation inputs")
    # Validate and snapshot inputs before reserving a new immutable output directory.
    output.mkdir(parents=True, exist_ok=False)
    source_paths = [Path(__file__), ROOT / "pipeline/pause_avoid_codes.py",
                    ROOT / "pipeline/pause_avoid_decoder.py"]
    protocol = dict(schema_version=1, scope="offline_reference_only", hardware_validated=False,
                    config=asdict(config), cases=[dict(case_id=c[0], expected=c[2], kind=c[3]) for c in cases],
                    saved_inputs=inputs, sources={str(p.relative_to(ROOT)): sha256(p) for p in source_paths},
                    labelled_manifest=manifest_provenance,
                    versions=dict(opencv=cv2.__version__, numpy=np.__version__, pillow=Image.__version__),
                    render_note="Synthetic word cutouts approximate the printed marker layout.",
                    synthetic_font="Pillow bundled default, 21 px",
                    thresholds_measured=False)
    (output / "protocol.json").write_text(json.dumps(protocol, indent=2), encoding="utf-8")
    (output / "annotated").mkdir()
    (output / "inputs").mkdir()
    records, gallery = [], []
    for case_id, frame, expected, kind in cases:
        candidates = decode_symbols(frame, config)
        decoded = [c.identity for c in candidates if c.identity]
        passed = decoded == [expected] if expected else not decoded
        annotated = annotate(frame, candidates, f"{'PASS' if passed else 'FAIL'} {case_id}")
        if not cv2.imwrite(str(output / "inputs" / f"{case_id}.png"), frame):
            raise OSError("could not write evaluation input")
        if not cv2.imwrite(str(output / "annotated" / f"{case_id}.png"), annotated):
            raise OSError("could not write annotated evaluation image")
        records.append(dict(case_id=case_id, expected=expected, kind=kind, decoded=decoded,
                            passed=passed, candidates=[asdict(c) for c in candidates]))
        if (kind == "positive" and ("24px_r0" in case_id or "40px_r45" in case_id or "perspective" in case_id)) or (
                kind == "saved_negative" and len(gallery) < 10):
            gallery.append(annotated)
    counts = {kind: dict(total=sum(r["kind"] == kind for r in records),
                         passed=sum(r["kind"] == kind and r["passed"] for r in records))
              for kind in sorted({r["kind"] for r in records})}
    summary = dict(schema_version=1, hardware_validated=False, thresholds_measured=False,
                   counts=counts, failed_cases=[r["case_id"] for r in records if not r["passed"]],
                   false_command_images=sum(r["expected"] is None and bool(r["decoded"]) for r in records),
                   wrong_id_images=sum(r["expected"] is not None and any(i != r["expected"] for i in r["decoded"]) for r in records),
                   rejection_counts=dict(Counter(c["reason"] for r in records for c in r["candidates"] if not c["identity"])))
    (output / "results.json").write_text(json.dumps(records, indent=2), encoding="utf-8")
    (output / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    if gallery:
        while len(gallery) % 2:
            gallery.append(np.full_like(gallery[0], 255))
        montage = np.concatenate([np.concatenate(gallery[i:i+2], axis=1) for i in range(0, len(gallery), 2)], axis=0)
        cv2.imwrite(str(output / "gallery.png"), montage)
    return summary


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output", type=Path, required=True, help="new directory; existing evidence is never overwritten")
    p.add_argument("--negative-dir", type=Path, action="append", default=[],
                   help="saved-image directory explicitly labelled as containing neither PAUSE nor AVOID")
    p.add_argument("--no-synthetic", action="store_true")
    p.add_argument("--manifest", type=Path, help="JSON list of saved images with path and expected: PAUSE, AVOID or null")
    args = p.parse_args()
    try:
        summary = evaluate(args.output, args.negative_dir, not args.no_synthetic, args.manifest)
    except (OSError, ValueError) as exc:
        p.error(str(exc))
    print(json.dumps(summary, indent=2))
    return 1 if summary["failed_cases"] else 0


if __name__ == "__main__":
    raise SystemExit(main())
