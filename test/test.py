# SPDX-FileCopyrightText: © 2026 LuisAngelFierro
# SPDX-License-Identifier: Apache-2.0
"""Tests for the robot that learns to navigate.

* VGA: horizontal and vertical sync timing of 640x480 @ 60 Hz.
* Learning: every decision of the chip (direction, exploration, goal reached)
  must match the bit-exact Python model in robot_model.py, step by step.
* Configuration change: a new goal makes the chip forget and start over,
  exactly like the model.

All checks use only the chip pins, so they also run on the gate-level netlist.
"""
import os
import random
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from robot_model import RobotCore, ACTION_NAMES, next_cell, pixel, walls_for  # noqa: E402

GATE_LEVEL = os.environ.get("GATES") == "yes"
H_TOTAL, V_TOTAL = 800, 525


def u(sig):
    return sig.value.to_unsigned()


async def start(dut, ui):
    clock = Clock(dut.clk, 40, unit="ns")  # ~25 MHz VGA pixel clock
    cocotb.start_soon(clock.start())
    dut.ena.value = 1
    dut.ui_in.value = ui
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1


def cfg_byte(goal, mapa, speed):
    return (speed << 6) | (mapa << 4) | goal


def decode(uio):
    onehot = uio & 0xF
    assert onehot in (1, 2, 4, 8), f"direction output is not one-hot: {onehot:04b}"
    return {"act": (1, 2, 4, 8).index(onehot), "step_tgl": (uio >> 4) & 1,
            "goal_tgl": (uio >> 5) & 1, "explore": (uio >> 6) & 1}


async def collect_decisions(dut, count, poll=100, max_cycles=None):
    """Watch the step toggle and return the chip decisions in order."""
    seen = []
    prev = (u(dut.uio_out) >> 4) & 1
    waited = 0
    max_cycles = max_cycles or (count + 20) * H_TOTAL * 2
    while len(seen) < count and waited < max_cycles:
        await ClockCycles(dut.clk, poll)
        waited += poll
        out = u(dut.uio_out)
        if ((out >> 4) & 1) != prev:
            prev = (out >> 4) & 1
            seen.append(decode(out))
    assert len(seen) == count, f"only {len(seen)} decisions seen"
    return seen


def compare(dut, chip, model_records, label):
    for i, (c, m) in enumerate(zip(chip, model_records)):
        exp = (m["act"], m["explore"], m["goal_tgl"], m["step_tgl"])
        got = (c["act"], c["explore"], c["goal_tgl"], c["step_tgl"])
        assert got == exp, (f"{label}: decision {i} differs. chip={got} model={exp} "
                            f"(act {ACTION_NAMES[c['act']]} vs {ACTION_NAMES[m['act']]})")
    dut._log.info(f"{label}: {len(chip)} decisions match the model")


@cocotb.test()
async def test_vga_sync(dut):
    """640x480 @ 60 Hz: hsync every 800 clocks, 96 low; vsync every 525 lines, 2 low."""
    await start(dut, cfg_byte(15, 0, 1))

    # Horizontal: sample every clock for a few lines
    samples = []
    for _ in range(3 * H_TOTAL + 10):
        await ClockCycles(dut.clk, 1)
        samples.append((u(dut.uo_out) >> 7) & 1)
    falls = [i for i in range(1, len(samples)) if samples[i - 1] == 1 and samples[i] == 0]
    rises = [i for i in range(1, len(samples)) if samples[i - 1] == 0 and samples[i] == 1]
    assert len(falls) >= 2, "no hsync pulses"
    assert falls[1] - falls[0] == H_TOTAL, f"hsync period {falls[1] - falls[0]}"
    width = next(r for r in rises if r > falls[0]) - falls[0]
    assert width == 96, f"hsync low width {width}"

    if GATE_LEVEL:
        return  # a full frame is slow on the gate-level netlist; RTL covers vsync

    # Vertical: one sample per line, aligned 100 clocks after an hsync fall
    await ClockCycles(dut.clk, 100)
    lines = []
    for _ in range(2 * V_TOTAL + 10):
        lines.append((u(dut.uo_out) >> 3) & 1)
        await ClockCycles(dut.clk, H_TOTAL)
    vfalls = [i for i in range(1, len(lines)) if lines[i - 1] == 1 and lines[i] == 0]
    assert len(vfalls) >= 2, "no vsync pulses"
    assert vfalls[1] - vfalls[0] == V_TOTAL, f"vsync period {vfalls[1] - vfalls[0]} lines"
    low = 0
    while lines[vfalls[0] + low] == 0:
        low += 1
    assert low == 2, f"vsync low for {low} lines"


@cocotb.test()
async def test_learning_matches_model(dut):
    """Empty map, goal in the bottom-right corner, turbo speed (1 step per line)."""
    cfg = cfg_byte(15, 0, 3)
    await start(dut, cfg)
    model = RobotCore()
    assert model.trigger(cfg) is None  # first trigger places the robot
    count = 120 if GATE_LEVEL else 400
    expected = [model.trigger(cfg) for _ in range(count)]
    chip = await collect_decisions(dut, count)
    compare(dut, chip, expected, "map 0")
    reached = sum(1 for m in expected if m["reached"])
    dut._log.info(f"goal reached {reached} times in {count} steps")


@cocotb.test()
async def test_zigzag_and_new_goal(dut):
    """Zigzag map; then a new goal: the chip forgets and learns again like the model."""
    cfg = cfg_byte(12, 3, 3)
    await start(dut, cfg)
    model = RobotCore()
    model.trigger(cfg)
    n1 = 60 if GATE_LEVEL else 200
    expected = [model.trigger(cfg) for _ in range(n1)]
    chip = await collect_decisions(dut, n1)
    compare(dut, chip, expected, "zigzag goal 12")

    # Change the goal right after a decision: the next trigger must clear and respawn.
    cfg2 = cfg_byte(3, 3, 3)
    dut.ui_in.value = cfg2
    assert model.trigger(cfg2) is None
    n2 = 60 if GATE_LEVEL else 200
    expected2 = [model.trigger(cfg2) for _ in range(n2)]
    chip2 = await collect_decisions(dut, n2)
    compare(dut, chip2, expected2, "zigzag goal 3")


@cocotb.test(skip=GATE_LEVEL)
async def test_vga_picture(dut):
    """The colours on the VGA pins must match the model's picture (RTL only: uses hpos/vpos)."""
    cfg = cfg_byte(12, 3, 3)
    await start(dut, cfg)
    model = RobotCore()
    model.trigger(cfg)
    n = 150
    expected = [model.trigger(cfg) for _ in range(n)]
    chip = await collect_decisions(dut, n)
    compare(dut, chip, expected, "before picture")

    slow = cfg_byte(12, 3, 0)  # same goal and map, slowest speed: at most one step every 8 frames
    dut.ui_in.value = slow
    prev_tgl = chip[-1]["step_tgl"]
    top = dut.user_project

    async def goto(th, tv):
        # The output register shows the pixel of the previous clock, so stop at h = th + 1.
        cur = u(top.vga.vpos) * H_TOTAL + u(top.vga.hpos)
        delta = (tv * H_TOTAL + th + 1 - cur) % (H_TOTAL * V_TOTAL)
        if delta:
            await ClockCycles(dut.clk, delta)

    await goto(0, 90)
    out = u(dut.uio_out)
    if ((out >> 4) & 1) != prev_tgl:  # a slow step happened while waiting: replay it
        compare(dut, [decode(out)], [model.trigger(slow)], "slow step")

    checked = 0
    for vv in range(90, 406, 7):
        for hh in range(184, 456, 5):
            await goto(hh, vv)
            o = u(dut.uo_out)
            rgb = ((((o >> 0) & 1) << 1) | ((o >> 4) & 1),
                   (((o >> 1) & 1) << 1) | ((o >> 5) & 1),
                   (((o >> 2) & 1) << 1) | ((o >> 6) & 1))
            exp = pixel(model, hh, vv)
            assert rgb == exp, f"pixel ({hh}, {vv}): chip {rgb} model {exp}"
            checked += 1
    dut._log.info(f"{checked} pixels match the model picture")


def shortest_path_avg(cfg):
    """Average shortest distance to the goal from the free cells (breadth-first search)."""
    goal, walls = cfg & 15, walls_for(cfg)
    dist, queue = {goal: 0}, [goal]
    while queue:
        c = queue.pop(0)
        for a in range(4):
            n = next_cell(c, a, walls)
            if n != c and n not in dist:
                dist[n] = dist[c] + 1
                queue.append(n)
    free = [c for c in range(16) if not (walls >> c) & 1 and c != goal]
    return sum(dist[c] for c in free) / len(free)


def random_walk_avg(cfg, episodes=400):
    """Baseline without learning: random moves from a random free cell, same 63-step limit."""
    rnd = random.Random(1)
    goal, walls = cfg & 15, walls_for(cfg)
    free = [c for c in range(16) if not (walls >> c) & 1 and c != goal]
    total = 0
    for _ in range(episodes):
        s, n = rnd.choice(free), 0
        while s != goal and n < 63:
            s, n = next_cell(s, rnd.randrange(4), walls), n + 1
        total += n
    return total / episodes


@cocotb.test()
async def test_model_learns(dut):
    """The algorithm itself: after learning, episodes are close to the shortest path
    and much shorter than a random walk."""
    for cfg in (cfg_byte(15, 0, 3), cfg_byte(15, 1, 3), cfg_byte(15, 2, 3), cfg_byte(12, 3, 3)):
        model = RobotCore()
        model.trigger(cfg)
        lengths = []
        for _ in range(3000):
            r = model.trigger(cfg)
            if r["reached"] or r["timeout"]:
                lengths.append(model.last_len)
        learned = sum(lengths[-50:]) / 50
        best, rand = shortest_path_avg(cfg & 0x3F), random_walk_avg(cfg & 0x3F)
        dut._log.info(f"cfg {cfg:#04x}: learned {learned:.1f} steps, shortest path {best:.1f}, random walk {rand:.1f}")
        assert learned <= 2 * best + 1, f"far from the shortest path for cfg {cfg:#04x}"
        assert 3 * learned < rand, f"not better than a random walk for cfg {cfg:#04x}"
