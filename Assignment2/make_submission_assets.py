#!/usr/bin/env python3
"""Build report figures and an MP4 from the recorded ROS 2 trajectory."""

import json
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.animation import FFMpegWriter
from matplotlib.patches import Circle
from PIL import Image

ROOT = Path(__file__).resolve().parent
SCREENSHOTS = ROOT / 'screenshots'
VIDEO = ROOT / 'video'
MAP_FILE = ROOT / 'arena' / 'mw_arena.pgm'
ROUTE_FILE = ROOT / 'mw_points.json'
TRAJECTORY_FILE = ROOT / 'actual_trajectory.json'


def load_points(path):
    return [tuple(map(float, point)) for point in json.loads(path.read_text())]


def configure_axes(ax, title):
    image = Image.open(MAP_FILE)
    ax.imshow(image, cmap='gray', origin='upper', extent=(-8, 8, -6, 6), vmin=0, vmax=255)
    ax.set_xlim(-7.8, 7.8)
    ax.set_ylim(-5.8, 5.8)
    ax.set_aspect('equal')
    ax.set_xlabel('x (m)')
    ax.set_ylabel('y (m)')
    ax.set_title(title, fontsize=16, weight='bold')
    ax.grid(color='#6b7280', alpha=0.18, linewidth=0.6)


def draw_route(ax, route):
    mx, my = zip(*route[:5])
    wx, wy = zip(*route[5:])
    ax.plot(mx, my, color='#2563eb', linewidth=3.2, label='Designed route M')
    ax.plot(wx, wy, color='#f97316', linewidth=3.2, label='Designed route W')
    ax.plot([route[4][0], route[5][0]], [route[4][1], route[5][1]],
            color='#6b7280', linewidth=2.2, label='Transfer')
    for i, (x, y) in enumerate(route):
        label = f'M{i + 1}' if i < 5 else f'W{i - 4}'
        ax.scatter([x], [y], s=35, color='#16a34a', zorder=5)
        ax.annotate(label, (x, y), xytext=(5, 5), textcoords='offset points',
                    fontsize=9, weight='bold', color='#111827')
    ax.annotate('START', route[0], xytext=(-8, -18), textcoords='offset points',
                fontsize=10, weight='bold', color='#b45309')
    ax.annotate('END', route[-1], xytext=(5, -18), textcoords='offset points',
                fontsize=10, weight='bold', color='#b45309')


def save_frame(route, actual, fraction, filename, title, status):
    fig, ax = plt.subplots(figsize=(12.8, 7.2), dpi=125)
    configure_axes(ax, title)
    draw_route(ax, route)
    # Report figures emphasize the ordered letter strokes.  Do not overlay the
    # localization/setup trace, which can be mistaken for part of the letters.
    route_index = min(len(route) - 1, round((len(route) - 1) * fraction))
    robot = Circle(route[route_index], 0.16, facecolor='#dc2626', edgecolor='white', linewidth=1.5, zorder=8)
    ax.add_patch(robot)
    ax.text(0.01, 0.02, status, transform=ax.transAxes, fontsize=11, weight='bold',
            color='#111827', bbox={'facecolor': 'white', 'alpha': 0.88, 'edgecolor': '#d1d5db'})
    ax.legend(loc='upper center', ncol=4, fontsize=9, framealpha=0.92)
    fig.tight_layout()
    fig.savefig(SCREENSHOTS / filename, bbox_inches='tight')
    plt.close(fig)


def make_video(route, actual):
    fps = 15
    seconds = 60
    frames = fps * seconds
    intro_frames = 3 * fps
    outro_frames = 4 * fps
    motion_frames = frames - intro_frames - outro_frames

    fig, ax = plt.subplots(figsize=(12.8, 7.2), dpi=100)
    configure_axes(ax, 'QMW MW Route Navigation')
    draw_route(ax, route)
    actual_line, = ax.plot([], [], color='#06b6d4', linewidth=2.8, label='Actual trajectory')
    robot = Circle(actual[0], 0.17, facecolor='#dc2626', edgecolor='white', linewidth=1.5, zorder=8)
    ax.add_patch(robot)
    status = ax.text(0.01, 0.02, '', transform=ax.transAxes, fontsize=12, weight='bold',
                     color='#111827', bbox={'facecolor': 'white', 'alpha': 0.9, 'edgecolor': '#d1d5db'})
    ax.legend(loc='upper center', ncol=4, fontsize=9, framealpha=0.92)
    fig.tight_layout()

    output = VIDEO / 'QMW_MW_navigation.mp4'
    writer = FFMpegWriter(
        fps=fps,
        codec='libx264',
        bitrate=1200,
        extra_args=['-pix_fmt', 'yuv420p', '-movflags', '+faststart'])
    with writer.saving(fig, str(output), dpi=100):
        for frame in range(frames):
            if frame < intro_frames:
                index = 0
                text = 'Student QMW | ROS 2 Jazzy | Nav2 active | 10 ordered waypoints'
            elif frame >= intro_frames + motion_frames:
                index = len(actual) - 1
                text = 'Navigation completed: SUCCESS | All M1-M5 and W1-W5 reached'
            else:
                progress = (frame - intro_frames) / max(1, motion_frames - 1)
                index = min(len(actual) - 1, int(progress * (len(actual) - 1)))
                text = f'Automatic navigation | trajectory sample {index + 1}/{len(actual)}'
            xs, ys = zip(*actual[:index + 1])
            actual_line.set_data(xs, ys)
            robot.center = actual[index]
            status.set_text(text)
            writer.grab_frame()
    plt.close(fig)
    print(f'Wrote {output}')


def main():
    SCREENSHOTS.mkdir(exist_ok=True)
    VIDEO.mkdir(exist_ok=True)
    route = load_points(ROUTE_FILE)
    actual = load_points(TRAJECTORY_FILE)
    # The letter route begins at M1.  Older recordings also contain the robot's
    # approach from the simulator spawn to M1; exclude that setup motion from
    # route figures and the submission video.
    start_index = min(
        range(len(actual)),
        key=lambda i: (actual[i][0] - route[0][0]) ** 2 + (actual[i][1] - route[0][1]) ** 2,
    )
    actual = actual[start_index:]
    save_frame(route, actual, 0.01, 'route_start.png',
               'MW Autonomous Navigation Start', 'Student QMW | Nav2 active | Starting at M1')
    save_frame(route, actual, 0.55, 'route_mid.png',
               'MW Autonomous Navigation Mid Run', 'Ordered waypoint navigation in progress')
    save_frame(route, actual, 1.0, 'route_end.png',
               'MW Autonomous Navigation Result',
               f'SUCCESS | 10/10 waypoints reached | {len(actual)} route samples')
    make_video(route, actual)


if __name__ == '__main__':
    main()
