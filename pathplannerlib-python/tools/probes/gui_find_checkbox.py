"""Prints the screen y, in points, of the auto editor's Reset Odometry checkbox, from a capture of
the column at x 800 pt from y 280 pt to 800 pt, or nothing. A ticked box is filled; an unticked one
is a border, whose top and bottom lines are 28 px to 36 px apart in the capture, where a drag
handle's bars, of the same colour, are nearer. An auto whose editor lists more commands than fit
above y 800 pt has its box below the capture; it was not met."""

import sys

from PIL import Image

FILL = (188, 195, 250)
BORDER = (199, 197, 207)


def near(c: tuple[int, int, int], t: tuple[int, int, int]) -> bool:
    return all(abs(a - b) < 12 for a, b in zip(c, t))


im = Image.open(sys.argv[1]).convert("RGB")
x = im.size[0] // 2
col = [im.getpixel((x, y)) for y in range(im.size[1])]
fill = [y for y, c in enumerate(col) if near(c, FILL)]
if fill:
    print(280 + (fill[0] + 18) / 2)  # noqa: T201
else:
    border = [y for y, c in enumerate(col) if near(c, BORDER)]
    for y in border:
        if any(28 <= b - y <= 36 for b in border):
            print(280 + (y + 16) / 2)  # noqa: T201
            break
