"""The existing print-trial vocabulary; 1 = white, 0 = black.

The Python reference and RTL use these patterns for the printed markers.
"""

INTERIOR = {
    "PAUSE": ((1, 0, 1), (1, 0, 1), (0, 0, 0)),
    "AVOID": ((1, 0, 1), (0, 0, 0), (1, 0, 1)),
}


def rotate(pattern):
    return tuple(tuple(pattern[2 - c][r] for c in range(3)) for r in range(3))


def distance(a, b):
    return sum(a[r][c] != b[r][c] for r in range(3) for c in range(3))


def rotations(pattern):
    for _ in range(4):
        yield pattern
        pattern = rotate(pattern)


def verify_codes():
    for a in rotations(INTERIOR["PAUSE"]):
        for b in rotations(INTERIOR["AVOID"]):
            if distance(a, b) != 4:
                raise ValueError("PAUSE/AVOID print vocabulary changed")


def identify(pattern):
    """Exact interior match only. No correction of missing or ambiguous cells."""
    for name, template in INTERIOR.items():
        if pattern in tuple(rotations(template)):
            return name
    return None
