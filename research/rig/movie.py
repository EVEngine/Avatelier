"""Render the six-second recovered exercise from front and rear."""
from pathlib import Path
import subprocess
import tempfile
from PIL import Image, ImageDraw, ImageFont

from compare import raster, render
from contact import resolve
from kinematics import bind, exercise, skeleton


def main():
    exe = 'build/core/avatelier_motion'
    j, parts, credits = bind(subprocess.check_output([exe, '--bind-bones'], text=True))
    pose, fps, trans = exercise(j)
    frames, _ = skeleton(j, pose, trans)
    parts, frames = resolve(j, parts, frames)
    folder = Path(__file__).parent
    font = ImageFont.truetype('DejaVuSans.ttf', 20)
    cmd = ['ffmpeg', '-loglevel', 'error', '-y', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
           '-s', '1280x800', '-r', str(fps//2), '-i', '-', '-an', '-c:v', 'libx264',
           '-crf', '16', '-pix_fmt', 'yuv420p', '-metadata', 'comment='+credits,
           '-movflags', '+faststart', str(folder/'exercise.mp4')]
    with tempfile.TemporaryDirectory() as tmp, subprocess.Popen(cmd, stdin=subprocess.PIPE) as proc:
        draw = raster(tmp)
        for i in range(0, len(pose)-1, 2):
            board = Image.new('RGB', (1280, 800), '#131c28')
            for rear in (False, True):
                tile = render(draw, parts, frames, i, [0, 1.03, 0], (1280, 1480), 675, rear)
                board.paste(tile, (640*rear, 50))
            pen = ImageDraw.Draw(board)
            pen.text((25, 20), 'ANTERIOR     /     Synthetic motion', font=font, fill='#ccddec')
            pen.text((665, 20), f'POSTERIOR     /     {i/fps:.2f} s', font=font, fill='#ccddec')
            proc.stdin.write(board.tobytes())
    if proc.returncode:
        raise SystemExit(proc.returncode)


if __name__ == '__main__':
    main()
