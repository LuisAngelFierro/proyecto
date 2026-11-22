<!---

This file is used to generate your project datasheet. Please fill in the information below and delete any unused
sections.

You can also include images in this folder and reference them in the markdown. Each image must be less than
512 kb in size, and the combined size of all images must be less than 1 MB.
-->

## How it works

A small robot lives in a 4x4 grid with walls and a goal. It knows nothing at the start: it explores, bumps into
walls, and slowly learns how valuable each cell is for reaching the goal. The chip shows the robot's "mind" live on a
VGA monitor.

![VGA output after learning](robot_vga.png)

**Learning (value-based reinforcement learning).** The chip keeps a table with one 4-bit value per cell. On every
step it looks one move ahead in the four directions (north, south, east, west):

- moving into the goal is worth 15 (the reward);
- moving into any other cell is worth 7/8 of that cell's value (discount factor, computed as `v - v/8`);
- hitting a wall or the border keeps the robot in place.

The value of the current cell becomes the best of the four (a Bellman backup, as in Real-Time Dynamic Programming),
and the robot moves in that best direction. The four directions are checked in a random order, so ties are broken
at random and an untrained robot does not drift to one side. One time in eight it takes a random direction instead (exploration,
drawn from a 12-bit LFSR). When it reaches the goal, or after 63 steps, a new episode starts from a random free
cell. Values spread out from the goal and the episodes get shorter: in simulation, after learning the average episode is
3.4 steps on the empty map (shortest path 3.2), about 10 times shorter than a random walk.

**Picture (640x480 @ 60 Hz).**

- each cell is coloured by its learned value: dark blue (unknown) up to light cyan (close to the goal);
- walls are brown, the goal is green with a yellow ring;
- the robot is white, or magenta when its last move was a random exploration move;
- the orange bar at the bottom is the length of the last episode, so you can watch it shrink as the robot learns.

The learning core and the picture share one read port of the value table. Steps always start at the beginning of
the horizontal blanking interval, so the core never competes with the pixels.

**Maps** (`ui[5:4]`): 0 empty, 1 block in the middle, 2 wall with a door on the right, 3 zigzag. Changing the goal or
the map makes the robot forget what it learned and start again.

**Speed** (`ui[7:6]`): 0 = one step every 8 frames (7.5 steps per second, easy to follow), 1 = one step per frame,
2 = one step every 8 lines, 3 = one step per line (about 31,000 steps per second, learns almost instantly).

The design is verified step by step against a bit-exact Python model (`test/robot_model.py`): every move of the chip
must be the same as the model's.

### Resumen en español

Un robot aprende por refuerzo a llegar a una meta en un mapa de 4x4 con obstáculos. El chip guarda el valor aprendido
de cada casilla, decide hacia dónde moverse, explora al azar una de cada ocho veces y muestra en un monitor VGA el
mapa de lo aprendido, el robot, la meta y una barra con el largo del último intento, que se acorta conforme aprende.

## How to test

1. Connect a TinyVGA PMOD to the output PMOD and a VGA monitor. Set the clock to 25.175 MHz.
2. Choose the goal cell with `ui[3:0]` (0 = top left, 15 = bottom right), the map with `ui[5:4]` and the speed with
   `ui[7:6]`. Start with speed 0 to watch each move.
3. Reset the design. The robot appears on a random free cell and starts exploring. Watch the cells light up from the
   goal outwards and the orange bar get shorter.
4. Change the goal or the map at any time: the robot forgets and learns the new task.
5. Optional: read the moves from `uio[3:0]` (one-hot N, S, E, W) and the toggles on `uio[4]` (every step) and `uio[5]`
   (every time the goal is reached), for example with the RP2350 on the demo board, to log the learning curve or drive
   a physical robot.

## External hardware

- TinyVGA PMOD on the output PMOD (`uo`), and a VGA monitor (or a VGA to HDMI adapter).
- Optional: anything that reads `uio[6:0]`, such as the demo board RP2350, an LED bar or a small robot.
