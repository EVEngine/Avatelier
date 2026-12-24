

def offline_track(poses, fps):
    """Share lag between approach and recovery on offline overspeed turns."""
    forward = track(poses, fps)
    poses = np.asarray(poses, dtype=float)
    if len(poses) < 2:
        return forward
    limit = 24. / fps
    fast = errors_deg(poses[:-1], poses[1:]).max(0) > np.rad2deg(limit)
    if not fast.any():
        return forward
    reverse = track(poses[::-1, fast], fps)[::-1]
    a = Rotation.from_rotvec(forward[:,fast].reshape(-1,3))
    b = Rotation.from_rotvec(reverse.reshape(-1,3))
    delta = (a.inv()*b).as_rotvec().reshape(reverse.shape)
    mid = (a*Rotation.from_rotvec(.5*delta.reshape(-1,3))).as_rotvec().reshape(reverse.shape)
    # Geodesic midpoints on SO(3) can exceed the endpoint speed bound.
    # Project offending steps back onto the reachable arc.
    for i in range(1, len(mid)):
        prev = Rotation.from_rotvec(mid[i-1])
        step = (prev.inv()*Rotation.from_rotvec(mid[i])).as_rotvec()
        scale = limit/np.maximum(limit, np.linalg.norm(step, axis=1, keepdims=True))
        mid[i] = (prev*Rotation.from_rotvec(step*scale)).as_rotvec()
    # Avoid averaging across ambiguous half turns. Compare entire trajectories
    # per joint so the chosen direction cannot switch from frame to frame.
    old = errors_deg(poses[:,fast], forward[:,fast])
    new = errors_deg(poses[:,fast], mid)
    use = ((np.linalg.norm(delta, axis=2).max(0) < np.pi/2)
           & (np.mean(new**2, axis=0) < np.mean(old**2, axis=0)))
    forward[:,np.flatnonzero(fast)[use]] = mid[:,use]
    return forward
