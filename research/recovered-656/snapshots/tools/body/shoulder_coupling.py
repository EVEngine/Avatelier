"""Reduced shoulder coupling experiment. Requires NumPy and SciPy. See docs/design/shoulder-coupling.md."""
import argparse
import numpy as np
from scipy.spatial.transform import Rotation


def observations(poses, right):
    """Project changes in chest-relative orientation onto the dominant motion axis."""
    if poses.ndim != 2 or poses.shape[1] not in (66, 156, 165) or len(poses) < 2:
        raise ValueError("expected root-first axis angles (T,66/156/165)")
    body = poses[:, :66].reshape(-1, 22, 3)
    if not np.isfinite(body).all():
        raise ValueError("nonfinite body pose")
    collar = Rotation.from_rotvec(body[:, 13 + int(right)])
    arm = collar * Rotation.from_rotvec(body[:, 16 + int(right)])
    def delta(rot):
        return (rot * rot[0].inv()).as_rotvec()
    v = delta(arm)
    if np.linalg.norm(v, axis=1).max() >= np.pi - .01:
        raise ValueError("split sequence before the rotation logarithm discontinuity")
    axis = np.linalg.svd(v, full_matrices=False)[2][0]
    if axis[np.argmax(abs(axis))] < 0:
        axis *= -1
    return np.column_stack((v @ axis, delta(collar) @ axis)), axis


def solve(ref, fps, contraction=0., restraint=1., arm_load=0.):
    """Solve one symmetric system per sample. Coordinates are angular equivalents in radians."""
    if fps <= 0 or not np.isfinite(fps) or restraint < 0:
        raise ValueError("invalid sample rate or restraint")
    # State: chest-relative arm, collar, blade, muscle shortening, fascial excursion.
    # Soft observations; AC compliance; shared musculotendon excursion;
    # muscle target; fascial shear relative to muscle and chest; external load.
    J = np.array([[1, 0, 0, 0, 0],
                  [0, 1, 0, 0, 0],
                  [0, -1, 1, 0, 0],
                  [1, 0, -1, -1, 0],
                  [0, 0, 0, 1, 0],
                  [0, 0, 0, -1, 1],
                  [0, 0, 0, 0, 1],
                  [1, 0, 0, 0, 0]], dtype=float)
    weights = np.array([12, 8, 5, 7, 2, 4, restraint, 1.])
    damping = fps * np.diag([.035, .02, .025, .012, .025])
    lhs = J.T @ (weights[:, None] * J) + damping
    prev = np.zeros(5)
    result = []
    for arm, collar in ref:
        target = np.array([arm, collar, 0, 0, contraction, 0, 0, arm_load])
        prev = np.linalg.solve(lhs, J.T @ (weights * target) + damping @ prev)
        result.append(prev)
    return np.array(result)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("npz")
    parser.add_argument("--side", choices=["left", "right"], default="right")
    parser.add_argument("--fps", type=float)
    parser.add_argument("--csv")
    args = parser.parse_args()
    with np.load(args.npz, allow_pickle=False) as data:
        ref, axis = observations(data["poses"], args.side == "right")
        fps = args.fps if args.fps is not None else float(data["mocap_framerate"])
    base = solve(ref, fps)
    print(args.side, len(ref), fps, "axis", axis)
    print("projected span deg", np.degrees(np.ptp(ref, axis=0)))
    print("tracking RMS deg", np.degrees(np.mean((base[:, :2]-ref)**2, axis=0)**.5))
    for name, params in [("contraction", dict(contraction=.1)), ("restraint", dict(restraint=8)),
                         ("arm load", dict(arm_load=.1))]:
        change = solve(ref, fps, **params) - base
        print(name, "max absolute change deg-equivalent", np.degrees(abs(change).max(axis=0)))
    if args.csv:
        np.savetxt(args.csv, np.column_stack((np.arange(len(ref))/fps, np.degrees(ref), np.degrees(base))),
                   delimiter=",", comments="", header="seconds,arm_ref,collar_ref,arm,collar,blade,muscle_eq,fascia_eq")


if __name__ == "__main__":
    main()
