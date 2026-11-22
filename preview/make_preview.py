"""Learning check + VGA preview for the robot RL chip.

Usage:  python make_preview.py
Writes: learning.txt, frame_*.png and robot_learning.gif next to this script.
"""
import os
import random
import sys

import numpy as np
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "test"))
from robot_model import RobotCore, pixel, render  # noqa: E402


def to_image(frame, scale=1):
    img = Image.fromarray((frame * 85).astype(np.uint8), "RGB")
    if scale != 1:
        img = img.resize((640 // scale, 480 // scale), Image.NEAREST)
    return img


def check_renderers():
    """The fast renderer must match the pixel-exact one (which mirrors the Verilog)."""
    core = RobotCore()
    rnd = random.Random(1)
    for trial in range(6):
        core.cfg = rnd.randrange(64)
        core.V = [rnd.randrange(32) for _ in range(16)]
        core.robot = rnd.randrange(16)
        core.last_len = rnd.randrange(64)
        core.explored = rnd.randrange(2)
        fast = render(core)
        for _ in range(4000):
            h, v = rnd.randrange(640), rnd.randrange(480)
            assert tuple(fast[v, h]) == pixel(core, h, v), (trial, h, v)
    return "renderers match"


def learning_curve(cfg, decisions=3000):
    core = RobotCore()
    core.trigger(cfg)
    lengths = []
    for _ in range(decisions):
        r = core.trigger(cfg)
        if r["reached"] or r["timeout"]:
            lengths.append(core.last_len)
    return lengths


def main():
    lines = [check_renderers()]
    for cfg, name in ((0x0F, "mapa 0, meta 15"), (0x1F, "mapa 1, meta 15"), (0x2F, "mapa 2, meta 15"), (0x3C, "mapa 3, meta 12")):
        L = learning_curve(cfg)
        first, last = L[:10], L[-10:]
        lines.append(f"{name}: {len(L)} episodios | primeros 10: {first} | ultimos 10: {last} | "
                     f"promedio primeros {sum(first)/len(first):.1f} -> ultimos {sum(last)/len(last):.1f}")
    with open(os.path.join(HERE, "learning.txt"), "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")
    print("\n".join(lines))

    # Animated preview: zigzag map, goal at cell 12, one picture per decision at the start,
    # then sparser, like the "every frame" speed mode.
    cfg = 0x3C
    core = RobotCore()
    core.trigger(cfg)
    frames = [to_image(render(core), 2)]
    for i in range(1, 900):
        core.trigger(cfg)
        if i < 160 or i % 6 == 0:
            frames.append(to_image(render(core), 2))
    frames[0].save(os.path.join(HERE, "robot_learning.gif"), save_all=True, append_images=frames[1:],
                   duration=90, loop=0, optimize=True)
    to_image(render(core)).save(os.path.join(HERE, "frame_final.png"))

    core2 = RobotCore()
    core2.trigger(cfg)
    for _ in range(25):
        core2.trigger(cfg)
    to_image(render(core2)).save(os.path.join(HERE, "frame_start.png"))
    print("frames:", len(frames))


if __name__ == "__main__":
    main()
