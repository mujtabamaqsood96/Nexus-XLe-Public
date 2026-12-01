"""Offline OpenCV prototype for the existing handheld PAUSE/AVOID prints.

No device, transport, servo or reflex writes. Thresholds are provisional.
Perspective rectification is a HOST reference, not a claim that streaming
RTL can reproduce it. Coordinates are pixels in the supplied image.
"""
from __future__ import annotations

from dataclasses import dataclass
import math

import cv2
import numpy as np

from pipeline.pause_avoid_codes import identify


@dataclass(frozen=True)
class DecoderConfig:
    dark_threshold: int = 88
    white_threshold: int = 160
    min_contrast: int = 80
    min_cell_px: float = 4.0
    min_edge_ratio: float = 0.55
    min_border_dark_fraction: float = 0.60
    min_rim_dark_fraction: float = 0.90
    min_quiet_white_fraction: float = 0.80
    max_side_px: float = 180.0
    adapt_to_paper: bool = False
    quiet_white_threshold: int | None = None

    def __post_init__(self):
        if not 0 <= self.dark_threshold < self.white_threshold <= 255:
            raise ValueError("invalid grayscale thresholds")
        if self.quiet_white_threshold is not None and not self.dark_threshold < self.quiet_white_threshold <= self.white_threshold:
            raise ValueError("invalid quiet-paper threshold")
        if not 0 < self.min_contrast <= 255 or self.min_cell_px <= 0:
            raise ValueError("contrast and resolution must be positive")
        if self.max_side_px < 5 * self.min_cell_px:
            raise ValueError("max_side_px is below the minimum tag size")
        for value in (self.min_edge_ratio, self.min_border_dark_fraction,
                      self.min_rim_dark_fraction, self.min_quiet_white_fraction):
            if not 0 < value <= 1:
                raise ValueError("fractions must be in (0, 1]")


# Explicit lab profile; retain the original default for prior evaluations.
# 19-pixel corner-to-corner side is a 20-pixel inclusive bounding box in RTL.
# Interior contrast, exact code, rim, and quiet-zone checks remain mandatory.
PRINTED_LAB_CONFIG = DecoderConfig(dark_threshold=80, white_threshold=112,
                                   min_cell_px=3.8, min_contrast=80,
                                   adapt_to_paper=True, quiet_white_threshold=96)


@dataclass(frozen=True)
class SymbolCandidate:
    identity: str | None
    reason: str
    corners: tuple[tuple[float, float], ...]
    center: tuple[float, float]
    min_cell_px: float
    contrast: float | None = None
    border_dark_fractions: tuple[float, ...] = ()
    rim_dark_fractions: tuple[float, ...] = ()
    quiet_white_fractions: tuple[float, ...] = ()
    cell_means: tuple[tuple[float, ...], ...] = ()


def _ordered_quad(points):
    # Cyclic angular ordering avoids duplicate corners from sum/difference
    # sorting at a 45-degree rotation. Any quarter-turn starting point works.
    points = np.asarray(points, dtype=np.float32).reshape(4, 2)
    center = points.mean(axis=0)
    angles = np.arctan2(points[:, 1] - center[1], points[:, 0] - center[0])
    points = points[np.argsort(angles)]
    return np.roll(points, -int(np.argmin(points[:, 0] + points[:, 1])), axis=0)


def decode_symbols(frame: np.ndarray, config: DecoderConfig = DecoderConfig()):
    """Return quadrilateral candidates, including why each was rejected."""
    if not isinstance(frame, np.ndarray) or frame.dtype != np.uint8 or frame.size == 0:
        raise ValueError("frame must be a nonempty uint8 grayscale or BGR image")
    if frame.ndim == 2:
        gray = frame
    elif frame.ndim == 3 and frame.shape[2] == 3:
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    else:
        raise ValueError("frame must be grayscale or three-channel BGR")
    mask = np.uint8(gray <= config.dark_threshold) * 255
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    results = []
    h, w = gray.shape
    # The tag occupies 20:120; the surround samples its printed quiet zone.
    destination = np.float32([[20, 20], [120, 20], [120, 120], [20, 120]])
    for contour in contours:
        if cv2.contourArea(contour) < 25:
            continue
        quad = cv2.approxPolyDP(contour, 0.025 * cv2.arcLength(contour, True), True)
        if len(quad) != 4 or not cv2.isContourConvex(quad):
            continue
        points = _ordered_quad(quad)
        sides = np.linalg.norm(points - np.roll(points, -1, axis=0), axis=1)
        cell_px = float(sides.min() / 5)
        info = dict(corners=tuple(tuple(float(v) for v in p) for p in points),
                    center=tuple(float(v) for v in points.mean(axis=0)), min_cell_px=cell_px)

        def reject(reason, **extra):
            results.append(SymbolCandidate(None, reason, **info, **extra))

        if cell_px < config.min_cell_px:
            reject("insufficient_resolution")
            continue
        if sides.max() > config.max_side_px or sides.min() / sides.max() < config.min_edge_ratio:
            reject("unsupported_geometry")
            continue
        if (points[:, 0].min() <= 0 or points[:, 1].min() <= 0 or
                points[:, 0].max() >= w - 1 or points[:, 1].max() >= h - 1):
            reject("clipped_border")
            continue
        transform = cv2.getPerspectiveTransform(points, destination)
        patch = cv2.warpPerspective(gray, transform, (140, 140),
                                    flags=cv2.INTER_LINEAR, borderValue=0)
        valid = cv2.warpPerspective(np.full_like(gray, 255), transform, (140, 140),
                                    flags=cv2.INTER_NEAREST, borderValue=0)
        quiet_regions = (np.s_[5:15, 20:120], np.s_[125:135, 20:120],
                         np.s_[20:120, 5:15], np.s_[20:120, 125:135])
        if any(np.any(valid[r] == 0) for r in quiet_regions):
            reject("clipped_quiet_zone")
            continue
        quiet_threshold = config.white_threshold if config.quiet_white_threshold is None else config.quiet_white_threshold
        quiet = tuple(float(np.mean(patch[r] >= quiet_threshold)) for r in quiet_regions)
        interior_white_threshold = config.white_threshold
        if config.adapt_to_paper and np.mean([np.mean(patch[r]) for r in quiet_regions]) >= 192:
            interior_white_threshold = max(160, config.white_threshold)
        if min(quiet) < config.min_quiet_white_fraction:
            reject("quiet_zone_missing", quiet_white_fractions=quiet)
            continue
        # Full edge bands tolerate the human-readable word cutouts, under
        # arbitrary rotation; a single central border sample would hit letters.
        edge_regions = (np.s_[23:37, 23:117], np.s_[103:117, 23:117],
                        np.s_[23:117, 23:37], np.s_[23:117, 103:117])
        border = tuple(float(np.mean(patch[r] <= config.dark_threshold)) for r in edge_regions)
        details = dict(border_dark_fractions=border, quiet_white_fractions=quiet)
        if min(border) < config.min_border_dark_fraction:
            reject("border_incomplete", **details)
            continue
        # The words are inset from the outer rim. Check each complete rim
        # separately so a large occluded edge cannot pass an averaged border.
        rim_regions = (np.s_[20:23, 26:114], np.s_[117:120, 26:114],
                       np.s_[26:114, 20:23], np.s_[26:114, 117:120])
        rim = tuple(float(np.mean(patch[r] <= config.dark_threshold)) for r in rim_regions)
        details["rim_dark_fractions"] = rim
        if min(rim) < config.min_rim_dark_fraction:
            reject("rim_incomplete", **details)
            continue
        means = tuple(tuple(float(np.mean(patch[20 + r * 20 + 7:20 + r * 20 + 13,
                                                  20 + c * 20 + 7:20 + c * 20 + 13]))
                            for c in range(1, 4)) for r in range(1, 4))
        contrast = float(max(v for row in means for v in row) - min(v for row in means for v in row))
        details.update(cell_means=means, contrast=contrast)
        if contrast < config.min_contrast:
            reject("low_contrast", **details)
            continue
        if any(config.dark_threshold < v < interior_white_threshold for row in means for v in row):
            reject("ambiguous_cell", **details)
            continue
        pattern = tuple(tuple(int(v >= interior_white_threshold) for v in row) for row in means)
        identity = identify(pattern)
        results.append(SymbolCandidate(identity, "decoded" if identity else "unknown_code", **info, **details))
    return sorted(results, key=lambda c: (c.center[1], c.center[0]))


@dataclass(frozen=True)
class SymbolDecision:
    identity: str | None
    reason: str
    center: tuple[float, float] | None = None


class SymbolIdentityFilter:
    """Identity-only reference: no motion or STOP-release authority.

    Fresh PAUSE has immediate priority, including during AVOID acquisition.
    AVOID needs consecutive spatially consistent frames. Unknown/removal
    withdraws it immediately. No frame update expires the observation.
    Actual grip exclusion and clear-to-resume dwell belong to the existing
    STOP state machine; never interpret identity=None as permission to move.
    """
    def __init__(self, confirm_frames=3, stale_after_s=0.25, max_jump_px=30.0):
        if confirm_frames < 1 or stale_after_s <= 0 or max_jump_px <= 0:
            raise ValueError("filter limits must be positive")
        self.confirm_frames = confirm_frames
        self.stale_after_s = stale_after_s
        self.max_jump_px = max_jump_px
        self._last_frame = None
        self._clock = None
        self._previous_center = None
        self._count = 0
        self._decision = SymbolDecision(None, "no_frames")

    def _check_time(self, now_s):
        if not math.isfinite(now_s) or (self._clock is not None and now_s < self._clock):
            raise ValueError("timestamps must be finite and monotonic")
        self._clock = now_s

    def update(self, candidates, now_s):
        self._check_time(now_s)
        if self._last_frame is not None and now_s <= self._last_frame:
            raise ValueError("each fresh frame needs a strictly newer timestamp")
        if self._last_frame is not None and now_s - self._last_frame > self.stale_after_s:
            self._count = 0
            self._previous_center = None
        self._last_frame = now_s
        accepted = [c for c in candidates if c.identity is not None and c.reason == "decoded"]
        pauses = [c for c in accepted if c.identity == "PAUSE"]
        avoids = [c for c in accepted if c.identity == "AVOID"]
        if pauses:
            self._count = 0
            self._previous_center = None
            self._decision = SymbolDecision("PAUSE", "pause_priority" if avoids else "pause_present", pauses[0].center)
        elif len(avoids) != 1:
            self._count = 0
            self._previous_center = None
            self._decision = SymbolDecision(None, "multiple_avoid" if avoids else "unknown_or_absent")
        else:
            center = avoids[0].center
            if self._previous_center is not None and math.dist(center, self._previous_center) <= self.max_jump_px:
                self._count += 1
            else:
                self._count = 1
            self._previous_center = center
            confirmed = self._count >= self.confirm_frames
            self._decision = SymbolDecision("AVOID" if confirmed else None,
                                            "confirmed" if confirmed else "acquiring", center)
        return self._decision

    def poll(self, now_s):
        self._check_time(now_s)
        if self._last_frame is None:
            return self._decision
        if now_s - self._last_frame > self.stale_after_s:
            self._count = 0
            self._previous_center = None
            self._decision = SymbolDecision(None, "stale")
        return self._decision
