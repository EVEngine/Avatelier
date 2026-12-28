"""Run the C++ frontal shoulder experiment with AMASS or a synthetic raise."""
import argparse
import io
from pathlib import Path
import subprocess
import numpy as np
from scipy.spatial.transform import Rotation


def reference(path):
    if not path:
        time = np.arange(601) / 120
        lift = np.sin(np.pi*time/5)**2
        return time, np.deg2rad(np.column_stack((100*lift, 10*lift)))
    with np.load(path, allow_pickle=False) as data:
        poses = data['poses']
        fps = float(data['mocap_framerate'])
    if poses.ndim != 2 or poses.shape[1] not in (66, 156, 165) or len(poses)<2 or not 25 <= fps <= 1000:
        raise ValueError('expected root-first body axis angles at 25–1000 Hz')
    pose = poses[:, :66].reshape(-1, 22, 3)
    collar = Rotation.from_rotvec(pose[:, 14])
    arm = collar * Rotation.from_rotvec(pose[:, 17])

    def elevation(rotation):
        # Right-side T-pose axis projected in chest coordinates, zero pointing down.
        x, y, _ = rotation.apply([-1., 0, 0]).T
        if (np.hypot(x, y) < .1).any():
            raise ValueError('frontal projection ill-conditioned')
        return np.unwrap(np.arctan2(-x, -y))

    c = elevation(collar)
    return np.arange(len(pose))/fps, np.column_stack((elevation(arm), c-c[0]))


def replay(exe, time, ref, kg=0, scale=1, activation=0, substeps=1, spatial=False):
    dt = (time[1]-time[0])/substeps
    # Pre-roll to remove the initial jump from rest. Interpolate the same forcing at finer steps.
    t = np.arange(-round(3/dt), (len(time)-1)*substeps+1)*dt
    arm, collar = [np.interp(t, time, col) for col in ref.T]
    inputs = np.column_stack(np.broadcast_arrays(dt, arm, collar, kg, scale, activation, 0., 0., 0.))
    if frontal_share is not None:
        if not active:
            raise ValueError('plane input requires active spatial tracking')
        inputs = np.column_stack((inputs, np.interp(t, time, frontal_share)))
    stream = io.StringIO()
    np.savetxt(stream, inputs)
    if frontal_share is not None:
        mode = '--spatial-plane'
    out = subprocess.run([str(exe.resolve()), '--spatial' if spatial else '--stream'], input=stream.getvalue(),
                         text=True, capture_output=True, check=True).stdout
    values = np.loadtxt(io.StringIO(out), skiprows=1, delimiter=',')
    return values[t >= 0][::substeps], out.splitlines()[0]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--spatial', action='store_true')
    parser.add_argument('--npz', type=Path)
    parser.add_argument('--exe', type=Path, default=Path('build/core/avatelier_shoulder_system'))
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    time, ref = reference(args.npz)
    base, names = replay(args.exe, time, ref, spatial=args.spatial)
    print('reference span (deg)', np.ptp(np.degrees(ref), axis=0))
    print('arm tracking RMS (deg)', np.sqrt(np.mean((base[:, 3]-np.degrees(ref[:, 0]))**2)))
    series = [time[:, None], np.degrees(ref), base]
    header = ['time_s,arm_ref_deg,collar_ref_deg', names]
    for label, params in [('load', dict(kg=2)), ('drive', dict(activation=.35)),
                          ('stiff', dict(scale=4)), ('fine', dict(substeps=2))]:
        values, _ = replay(args.exe, time, ref, spatial=args.spatial, **params)
        print(label, 'max absolute changes', np.round(np.max(abs(values-base), axis=0), 4))
        series.append(values)
        header.append(','.join(label+'_'+n for n in names.split(',')))
    np.savetxt(args.output, np.hstack(series), delimiter=',', header=','.join(header), comments='', fmt='%.8g')


if __name__ == '__main__':
    main()
