import json
from pathlib import Path
import shutil

from scripts.evaluate_pause_avoid_decoder import evaluate, sha256


def test_saved_evaluation_uses_numbered_ids_and_hashes_without_source_paths(tmp_path):
    inputs = tmp_path / "private_capture_folder"
    inputs.mkdir()
    source = Path(__file__).resolve().parents[1] / "examples/markers/blank.png"
    image = inputs / "operator_recording.png"
    shutil.copyfile(source, image)
    manifest = tmp_path / "private_label_file.json"
    manifest.write_text(json.dumps([{"path": str(image), "expected": None}]), encoding="utf-8")
    output = tmp_path / "results"

    summary = evaluate(output, negative_dirs=[inputs], use_synthetic=False, manifest=manifest)

    assert not summary["failed_cases"]
    protocol_text = (output / "protocol.json").read_text(encoding="utf-8")
    protocol = json.loads(protocol_text)
    assert protocol["labelled_manifest"] == {"sha256": sha256(manifest)}
    assert [item["case_id"] for item in protocol["saved_inputs"]] == ["saved_000", "labelled_000"]
    assert all(item["sha256"] == sha256(image) for item in protocol["saved_inputs"])
    assert all("path" not in item for item in protocol["saved_inputs"])
    assert all(name not in protocol_text for name in (inputs.name, image.name, manifest.name))
    assert sorted(path.name for path in (output / "inputs").iterdir()) == ["labelled_000.png", "saved_000.png"]
