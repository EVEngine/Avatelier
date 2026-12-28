

def _axillary_glide(parts, frames, index, volumes):
    """Slide the coracobrachialis belly over the humeral latissimus insertion."""
    lookup = {name: (v, t) for name, v, t, _ in parts}
    chest = frames['upper_chest'][index, :3, :3]

    def ramp(x):
        t = np.clip(x, 0., 1.)
        return t*t*(3-2*t)

    for side, sign in (('.R', 1), ('.L', -1)):
        name = 'coracobrachialis' + side
        if name not in lookup:
            continue
        v, faces = lookup[name]
        # Use the rigid insertion edge, independent of soft sheet bulging.
        top, bottom = (lookup['latissimus_'+band+side][0].reshape(2, -1, 9, 3)
                       for band in ('thoracic', 'costal'))
        axis = (bottom[:, -1, -1]-top[:, -1, 0]).mean(axis=0)
        span = np.linalg.norm(axis)
        if span < 1e-8:
            continue
        _, up, forward = (axis @ chest)/span
        # The anterior fold closes with overhead reach. Ease off before
        # the proximal belly encroaches on the clavicular pectoralis.
        gain = ramp((forward-.10)/.63)*ramp((.20-up)/.55)
        if gain <= 0:
            continue
        arm = frames['shoulder'+side][index, :3, :3]
        shift = span*gain*(sign*.105*arm[:, 0] + .125*arm[:, 2])
        # Keep both caps fixed and taper through the distal tendon.
        # Recover volume about the new centres.
        rings = v[1:-1].reshape(-1, 24, 3)
        centres = rings.mean(axis=1)
        chord = v[-1]-v[0]
        t = np.clip((centres-v[0]) @ chord / max(chord @ chord, 1e-12), 0., 1.)
        rings += (6.75*t*t*(1-t))[:, None, None]*shift
        v[:] = _restore(v, faces, 0, volumes[name])
