"""Print the project's copy and mirror joint targets for a sample MuJoCo pose."""

from pipeline.deterministic_follower_mapping import deterministic_follower_target


if __name__ == "__main__":
    master = [0.3, -0.2, 0.6, 0.1, 0.4, 0.2]
    for mode in ("copy", "mirror"):
        print(f"{mode:6} {deterministic_follower_target(master, mode)}")
