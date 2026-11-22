# SPDX-License-Identifier: Apache-2.0
"""Bit-exact reference model of tt_um_luisangelfierro_robot_rl.

The chip contains a 4x4 grid world, a robot and a learning core. Every time the
step trigger fires, the core does one of two things:

* if the configuration (goal cell + map) changed, or right after reset, it
  forgets everything it learned and places the robot on a random free cell;
* otherwise it takes one decision: it looks one step ahead in the four
  directions, updates the value of the current cell with the best of them
  (Real-Time Dynamic Programming / value-based reinforcement learning) and
  moves, exploring a random direction 1 time in 8.

The same model also renders the VGA picture, so the preview images match the
hardware pixel for pixel.
"""

# Obstacle maps (bit i = cell i is a wall). Cell index = row * 4 + col.
MAPS = (
    0x0000,  # 0: empty field
    0x0660,  # 1: 2x2 block in the middle (cells 5, 6, 9, 10)
    0x0700,  # 2: wall with a door on the right (cells 8, 9, 10)
    0xE070,  # 3: zigzag / snake (cells 4, 5, 6, 13, 14, 15)
)
LFSR_SEED = 0xACE1
GOAL_REWARD = 31
MAX_STEPS = 63

N, S, E, W = 0, 1, 2, 3
ACTION_NAMES = ("N", "S", "E", "W")


def lfsr_next(x):
    """16-bit Fibonacci LFSR, polynomial x^16 + x^15 + x^13 + x^4 + 1."""
    fb = ((x >> 15) ^ (x >> 14) ^ (x >> 12) ^ (x >> 3)) & 1
    return ((x << 1) | fb) & 0xFFFF


def gamma(v):
    """Discount factor 7/8 implemented with a shift: v - v/8."""
    return v - (v >> 3)


def walls_for(cfg):
    goal = cfg & 15
    return MAPS[(cfg >> 4) & 3] & ~(1 << goal) & 0xFFFF


def next_cell(s, a, walls):
    row, col = s >> 2, s & 3
    if a == N:
        ok, t = row != 0, (s - 4) & 15
    elif a == S:
        ok, t = row != 3, (s + 4) & 15
    elif a == E:
        ok, t = col != 3, (s + 1) & 15
    else:
        ok, t = col != 0, (s - 1) & 15
    return t if ok and not (walls >> t) & 1 else s


class RobotCore:
    def __init__(self):
        self.V = [0] * 16
        self.robot = 0
        self.cfg = 0
        self.need_respawn = True
        self.steps = 0
        self.last_len = 0
        self.lfsr = LFSR_SEED
        self.last_act = 0
        self.step_tgl = 0
        self.goal_tgl = 0
        self.explored = 0

    @property
    def goal(self):
        return self.cfg & 15

    @property
    def walls(self):
        return walls_for(self.cfg)

    def _respawn(self):
        walls, goal = self.walls, self.goal
        c, k = self.lfsr & 15, 0
        while (((walls >> c) & 1) or c == goal) and k < 15:
            c = (c + 1) & 15
            k += 1
        self.robot = c
        self.steps = 0
        self.lfsr = lfsr_next(self.lfsr)

    def trigger(self, ui_cfg):
        """One step trigger. Returns a dict for a decision, or None for a respawn."""
        ui_cfg &= 0x3F
        if self.need_respawn or ui_cfg != self.cfg:
            if ui_cfg != self.cfg:
                self.V = [0] * 16
                self.cfg = ui_cfg
            self.need_respawn = False
            self._respawn()
            return None

        walls, goal, s, lf = self.walls, self.goal, self.robot, self.lfsr
        nxt = [next_cell(s, a, walls) for a in range(4)]
        qs = [GOAL_REWARD if sp == goal else gamma(self.V[sp]) for sp in nxt]
        best_q, best_a = qs[0], 0
        for a in (1, 2, 3):
            if qs[a] > best_q or (qs[a] == best_q and (lf >> a) & 1):
                best_q, best_a = qs[a], a
        explore = ((lf >> 4) & 7) == 0
        act = (lf >> 7) & 3 if explore else best_a

        self.V[s] = best_q
        s_next = nxt[act]
        self.lfsr = lfsr_next(lf)
        self.last_act = act
        self.step_tgl ^= 1
        self.explored = int(explore)
        steps_new = self.steps + 1
        reached = s_next == goal
        timeout = (not reached) and steps_new == MAX_STEPS
        self.robot = s_next
        if reached:
            self.last_len = steps_new
            self.goal_tgl ^= 1
            self._respawn()
        elif timeout:
            self.last_len = MAX_STEPS
            self._respawn()
        else:
            self.steps = steps_new
        return {"act": act, "explore": int(explore), "reached": reached, "timeout": timeout,
                "goal_tgl": self.goal_tgl, "step_tgl": self.step_tgl, "robot": self.robot}


# ----------------------------------------------------------------------------
# VGA renderer (640x480, RGB 2-2-2), identical to the Verilog renderer.
# ----------------------------------------------------------------------------
BOARD_X0, BOARD_Y0, CELL = 128, 24, 96
COL_X = (128, 224, 320, 416)
ROW_Y = (24, 120, 216, 312)


def heat_color(v):
    if v == 0:
        return (0, 0, 1)
    if v < 8:
        return (0, 1, 1)
    if v < 16:
        return (0, 1, 2)
    if v < 24:
        return (0, 2, 3)
    return (1, 3, 3)


def pixel(core, h, v):
    """RGB (2 bits per channel) of pixel (h, v) for the current core state."""
    if h >= 640 or v >= 480:
        return (0, 0, 0)
    if 128 <= h < 512 and 24 <= v < 408:
        col = 0 if h < 224 else 1 if h < 320 else 2 if h < 416 else 3
        row = 0 if v < 120 else 1 if v < 216 else 2 if v < 312 else 3
        lx, ly = h - COL_X[col], v - ROW_Y[row]
        cell = row * 4 + col
        if lx < 2 or ly < 2 or h >= 510 or v >= 406:
            return (1, 1, 1)
        if cell == core.robot and 30 <= lx < 66 and 30 <= ly < 66:
            return (3, 0, 3) if core.explored else (3, 3, 3)
        if cell == core.goal:
            inner = 28 <= lx < 68 and 28 <= ly < 68
            if 16 <= lx < 80 and 16 <= ly < 80 and not inner:
                return (3, 3, 0)
            return (0, 3, 0)
        if (core.walls >> cell) & 1:
            return (2, 1, 0)
        return heat_color(core.V[cell])
    if 424 <= v < 448 and 64 <= h < 568:
        return (3, 1, 0) if (h - 64) < (core.last_len << 3) else (1, 1, 1)
    return (0, 0, 0)


def render(core):
    """Whole frame as a numpy array (480, 640, 3) of 2-bit values (fast, vectorised)."""
    import numpy as np

    hh, vv = np.meshgrid(np.arange(640), np.arange(480))
    img = np.zeros((480, 640, 3), dtype=np.uint8)
    board = (hh >= 128) & (hh < 512) & (vv >= 24) & (vv < 408)
    col = np.select([hh < 224, hh < 320, hh < 416], [0, 1, 2], 3)
    row = np.select([vv < 120, vv < 216, vv < 312], [0, 1, 2], 3)
    lx = hh - np.array(COL_X)[col]
    ly = vv - np.array(ROW_Y)[row]
    cell = row * 4 + col

    vals = np.array(core.V)[cell]
    heat = np.select([vals == 0, vals < 8, vals < 16, vals < 24], [0, 1, 2, 3], 4)
    palette = np.array([heat_color(x) for x in (0, 1, 8, 16, 24)], dtype=np.uint8)
    layer = palette[heat]
    wallbits = np.array([(core.walls >> c) & 1 for c in range(16)], dtype=bool)[cell]
    layer[wallbits] = (2, 1, 0)
    is_goal = cell == core.goal
    inner = (lx >= 28) & (lx < 68) & (ly >= 28) & (ly < 68)
    ring = is_goal & (lx >= 16) & (lx < 80) & (ly >= 16) & (ly < 80) & ~inner
    layer[is_goal] = (0, 3, 0)
    layer[ring] = (3, 3, 0)
    rob = (cell == core.robot) & (lx >= 30) & (lx < 66) & (ly >= 30) & (ly < 66)
    layer[rob] = (3, 0, 3) if core.explored else (3, 3, 3)
    grid = (lx < 2) | (ly < 2) | (hh >= 510) | (vv >= 406)
    layer[grid] = (1, 1, 1)
    img[board] = layer[board]

    bar = (vv >= 424) & (vv < 448) & (hh >= 64) & (hh < 568)
    filled = bar & ((hh - 64) < (core.last_len << 3))
    img[bar] = (1, 1, 1)
    img[filled] = (3, 1, 0)
    return img
