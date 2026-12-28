"""Export consecutive right shoulder surfaces using AMASS or a synthetic raise."""
import argparse
from pathlib import Path
import subprocess

from shoulder_replay import reference


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--npz', type=Path)
    parser.add_argument('--start', type=int, default=113)
    parser.add_argument('--count', type=int, default=12)
    parser.add_argument('--exe', type=Path, default=Path('build/core/avatelier_shoulder_volume'))
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--active', action='store_true', help='enable active tracking during warmup and replay')
    args = parser.parse_args()
    t, ref = reference(args.npz)
    stop = args.start + args.count
    if args.start < 0 or args.count < 1 or stop > len(t):
        parser.error('requested frames outside reference')
    dt = t[1] - t[0]
    args.output.mkdir(parents=True, exist_ok=True)
    rows = []
    for i in range(-round(3 / dt), stop):
        arm, collar = ref[max(0, i)]
        rows.append(f'{dt} {arm} {collar} {int(i >= args.start)}\n')
    with (args.output / 'frames.csv').open('w') as output:
        subprocess.run([str(args.exe.resolve()), '--stream-active' if args.active else '--stream', str(args.output)],
                       text=True, input=''.join(rows), stdout=output, check=True)


if __name__ == '__main__':
    main()
