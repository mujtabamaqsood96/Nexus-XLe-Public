"""Recognition and temporal refusal tests; no hardware access."""
from dataclasses import replace

import numpy as np
import pytest

from pipeline.pause_avoid_codes import INTERIOR, distance, identify, rotations, verify_codes
from pipeline.pause_avoid_decoder import DecoderConfig, SymbolIdentityFilter, decode_symbols
from scripts.evaluate_pause_avoid_decoder import evaluate, render_tag, synthetic_cases


def detection(name="AVOID"):
    return next(c for c in decode_symbols(render_tag(name, 40)) if c.identity == name)


@pytest.mark.parametrize("name", INTERIOR)
@pytest.mark.parametrize("angle", (0, 15, 45, 90, 180, 270))
def test_word_cutouts_and_rotations(name, angle):
    decoded = [c.identity for c in decode_symbols(render_tag(name, 40, angle)) if c.identity]
    assert decoded == [name]


@pytest.mark.parametrize("case_id,frame,expected,kind", [c for c in synthetic_cases() if c[0].endswith("perspective")])
def test_perspective_rim_does_not_mistake_word_cutouts_for_occlusion(case_id, frame, expected, kind):
    assert [c.identity for c in decode_symbols(frame) if c.identity] == [expected]


def test_print_vocabulary_and_all_single_cell_corruptions():
    verify_codes()
    for name, pattern in INTERIOR.items():
        for rotated in rotations(pattern):
            assert identify(rotated) == name
            for i in range(9):
                mutated = [list(row) for row in rotated]
                mutated[i // 3][i % 3] ^= 1
                assert identify(tuple(tuple(row) for row in mutated)) is None
    assert distance(INTERIOR["PAUSE"], INTERIOR["AVOID"]) == 4


def test_projected_50mm_far_size_is_not_claimed_readable():
    assert not any(c.identity for c in decode_symbols(render_tag("AVOID", 18)))


def test_quiet_zone_and_ambiguous_cell_are_required():
    frame = render_tag("AVOID", 40)
    frame[95:145, 128:141] = 0
    assert not any(c.identity for c in decode_symbols(frame))
    frame = render_tag("AVOID", 40)
    frame[109:114, 149:154] = 125
    assert not any(c.identity for c in decode_symbols(frame))


def test_avoid_confirmation_removal_and_id_switch():
    f = SymbolIdentityFilter()
    a, p = detection(), detection("PAUSE")
    assert f.update([a], 0.0).identity is None
    assert f.update([a], 0.05).identity is None
    assert f.update([a], 0.10).identity == "AVOID"
    assert f.update([], 0.15).identity is None
    assert f.update([a], 0.20).reason == "acquiring"
    assert f.update([p, a], 0.25).identity == "PAUSE"
    assert f.update([a], 0.30).reason == "acquiring"


def test_stale_reacquisition_and_jump_cannot_reuse_confirmation():
    f, a = SymbolIdentityFilter(), detection()
    for t in (0.0, 0.05, 0.10):
        f.update([a], t)
    assert f.poll(0.36).reason == "stale"
    assert f.update([a], 0.40).identity is None
    assert f.update([replace(a, center=(10, 10))], 0.45).identity is None
    assert f.update([a], 0.50).identity is None
    assert f.update([a], 0.85).identity is None  # stale gap without poll


def test_multiple_avoid_has_no_unambiguous_position_and_pause_wins():
    f, a, p = SymbolIdentityFilter(), detection(), detection("PAUSE")
    b = replace(a, center=(20, 20))
    assert f.update([a, b], 0).reason == "multiple_avoid"
    assert f.update([a, b, p], 0.1).identity == "PAUSE"


def test_duplicates_backwards_and_nonfinite_timestamps_refused():
    f, a = SymbolIdentityFilter(), detection()
    f.update([a], 1.0)
    for t in (1.0, 0.9, float("nan"), float("inf")):
        with pytest.raises(ValueError):
            f.update([a], t)


def test_input_and_config_validation():
    with pytest.raises(ValueError):
        decode_symbols(np.zeros((10, 10), dtype=np.float32))
    with pytest.raises(ValueError):
        DecoderConfig(dark_threshold=200, white_threshold=160)


def test_partially_missing_border_cannot_issue_an_avoid_identity():
    frame = render_tag("AVOID", 60)
    # Remove a middle part of the top outer border, keeping the corners and
    # the interior code untouched. The border/contour must reject the tag.
    frame[90:95, 151:169] = 255
    assert not any(c.identity for c in decode_symbols(frame))


def test_manifest_evaluates_labelled_frames_and_preserves_evidence(tmp_path):
    import json
    import cv2

    path = tmp_path / "tag.png"
    cv2.imwrite(str(path), render_tag("PAUSE", 40))
    manifest = tmp_path / "labels.json"
    manifest.write_text(json.dumps([dict(path="tag.png", expected="PAUSE")]), encoding="utf-8")
    output = tmp_path / "evidence"
    result = evaluate(output, use_synthetic=False, manifest=manifest)
    assert result["counts"]["labelled_positive"] == dict(total=1, passed=1)
    assert not result["hardware_validated"]
    with pytest.raises(FileExistsError):
        evaluate(output, use_synthetic=False, manifest=manifest)
