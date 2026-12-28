"""Isolated recovered functions from experiments 162 and 163."""
import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.spatial.transform import Rotation

def turn_weight(pelvis, fps):
    """Blend fast turns in by sustained world vertical angular speed."""
    yaw = (pelvis[1:]*pelvis[:-1].inv()).as_rotvec()[:, 1]*fps
    rate = np.abs(gaussian_filter1d(yaw, .045*fps, mode='nearest'))
    mix = np.clip((np.interp(np.arange(len(pelvis)), np.arange(len(rate))+.5, rate)-3.)/4., 0., 1.)
    return mix**2*(3.-2.*mix)


def smooth_turn(pose, trans, fps):
    """Suppress short leg tracking spikes during fast changes of heading."""
    mix = turn_weight(Rotation.from_rotvec(pose[:, 0]), fps)
    if not mix.any():
        return pose, trans
    # Average offsets in each sample's tangent frame. This preserves a
    # uniform spin across the principal rotation vector's half-turn cut.
    indices = [0, 1, 2, 4, 5, 7, 8, 10, 11]
    local = pose[:, indices]
    base = Rotation.from_rotvec(local.reshape(-1, 3))
    delta = np.zeros_like(local)
    translation = np.zeros_like(trans)
    sigma = .016*fps
    for d in range(1, int(np.ceil(3*sigma))+1):
        if 2*d >= len(pose):
            break
        a = Rotation.from_rotvec(local[:-d].reshape(-1, 3))
        b = Rotation.from_rotvec(local[d:].reshape(-1, 3))
        step = (b*a.inv()).as_rotvec().reshape(len(pose)-d, len(indices), 3)
        weight = np.exp(-.5*(d/sigma)**2)
        delta[d:-d] += weight*(step[d:]-step[:-d])
        translation[d:-d] += weight*(trans[:-2*d]+trans[2*d:]-2*trans[d:-d])
    norm = 1+2*np.exp(-.5*(np.arange(1, np.ceil(3*sigma)+1)/sigma)**2).sum()
    shift = Rotation.from_rotvec((delta*mix[:, None, None]/norm).reshape(-1, 3))
    result = pose.copy()
    result[:, indices] = (shift*base).as_rotvec().reshape(local.shape)
    return result, trans+mix[:, None]*translation/norm


def flight_path(centre, height, fps):
    """Fit a free-flight centre of mass only around clear ballistic peaks."""
    from scipy.signal import find_peaks

    weight = np.zeros(len(centre))
    target = centre.copy()
    radius = max(3, round(.17*fps))
    clearance = height.min(axis=1)
    for peak in find_peaks(centre[:, 1], distance=2*radius)[0]:
        if clearance[peak] < .04 or min(peak, len(weight)-1-peak) < .12*fps:
            continue
        window = slice(max(0, peak-radius), peak+radius+1)
        times = (np.arange(len(weight))[window]-peak)/fps
        y = centre[window, 1]
        # Reject elevated feet caused by retargeting or a raised stance.
        fit = np.polyfit(times, y, 2)
        if (not -13. <= 2*fit[0] <= -6.5 or
                np.std(y-np.polyval(fit, times)) > .009 or
                np.median(clearance[window]) < .04):
            continue
        # After removing gravity, the centre must travel at constant
        # velocity. Extend the arc only until it meets grounded support.
        span = slice(max(0, peak-3*radius), peak+3*radius+1)
        dt = (np.arange(len(weight))[span]-peak)/fps
        gravity = np.array([0., -4.905, 0.])
        velocity, origin = np.polyfit(times, centre[window]-times[:, None]**2*gravity, 1)
        arc = origin+dt[:, None]*velocity+dt[:, None]**2*gravity
        gap = arc[:, 1]-centre[span, 1]+clearance[span]
        # Smooth the transition through the last few centimetres rather
        # than forcing a sudden change in leg pose on contact.
        phase = np.clip(gaussian_filter1d(gap, .025*fps)/.055, 0., 1.)
        phase *= phase*(3.-2.*phase)
        stronger = phase > weight[span]
        target[span][stronger] = arc[stronger]
        weight[span][stronger] = phase[stronger]
    return weight, target


