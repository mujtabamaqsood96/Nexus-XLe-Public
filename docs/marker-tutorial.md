# Decode PAUSE and AVOID markers

This tutorial uses four generated 320 × 240 grayscale images to show how the Python reference recognizes a sign and rejects a nearly matching pattern. Start with the [Python setup](quick-start.md#set-up-the-python-examples).

![The PAUSE and AVOID marker interiors with their dark borders and white margins](figures/pause-avoid-patterns.svg)

The reference finds dark quadrilateral candidates, rectifies their perspective, tests the border and surrounding white margin, and compares the nine interior cells with the allowed patterns. It checks all quarter-turn orientations. The printed word identifies the card for the operator. [Python decoder](../pipeline/pause_avoid_decoder.py) · [Marker patterns](../pipeline/pause_avoid_codes.py)

## Run the labelled example

```sh
python scripts/evaluate_pause_avoid_decoder.py --no-synthetic --manifest examples/markers/manifest.json --output build/marker-tutorial
```

| Input | Expected decision |
| --- | --- |
| [Upright PAUSE](../examples/markers/pause.png) | `PAUSE` |
| [AVOID rotated 90°](../examples/markers/avoid-rotated.png) | `AVOID` |
| [PAUSE with one interior cell flipped](../examples/markers/pause-cell-flip.png) | No command |
| [Blank frame](../examples/markers/blank.png) | No command |

Open `build/marker-tutorial/results.json` for the decoded labels and candidate rejection reasons. The one-cell change is rejected with `unknown_code`. The blank frame has no candidates. The matching files under `annotated/` show candidate outlines and decisions. `summary.json` should report two passing labelled positives and two passing labelled negatives.

## Evaluate your own images

Create a JSON array like the [example manifest](../examples/markers/manifest.json). Each `path` can be relative to the manifest. Set `expected` to `"PAUSE"`, `"AVOID"` or `null`. Use `null` for images that contain neither command. Start with one sign per image so the expected label is unambiguous. For a directory of negative images, use `--negative-dir` and omit `--manifest`.

The evaluator resizes inputs to 320 × 240. For each image it stores a numbered case ID, a content hash, the original dimensions and a resized image. Review any evaluation images before sharing generated reports. If an output directory already exists, pick a new `--output` path so both runs can be compared.

The Python reference uses OpenCV perspective rectification. The FPGA implementation uses a streaming tracker and bounded sampling. Use the [FPGA fixtures](../fpga/README.md) and [recognition results](results.md#crosslink-nx-live-camera) when evaluating the RTL or live detector.
