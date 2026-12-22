"""27UC 场外视觉背景。尺寸、座位与灯架布置是仿真假设，单位 m。"""

from math import sin
from random import Random


def _stage(box):
    # 面朝 -Y 的主屏，左右翼的色带分段形成斜边。
    box('black', (0, 12.05, 5.6), (30, .45, 11.2))
    box('dark', (0, 11.67, 5.93), (11.8, .38, 6.9))
    box('screen', (0, 11.445, 5.93), (11.12, .08, 6.25))
    box('dark', (0, 11.35, 5.86), (10.78, .08, 5.25))
    box('steel', (0, 11.27, 5.9), (9.44, .06, 4.08))
    box('black', (0, 11.2, 5.9), (9.35, .05, 4.0))
    box('white', (0, 11.1, 5.9), (.04, .05, 3.92))
    for side, colour in ((-1, 'red'), (1, 'blue')):
        box(colour, (side * 3.02, 11.25, 8.76), (4.72, .08, .32))
        box(colour, (side * 4.51, 11.12, 5.9), (.24, .06, 1.24))
        for j in range(6):
            x = side * (.88 + j * .78)
            box('gray', (x, 11.22, 3.48), (.62, .08, .37))
            box(colour, (x, 11.15, 3.57), (.54, .05, .09))
            box(colour, (x * .83, 11.09, 5.9 + 1.31 * sin(j * 2.3 + side)), (.18, .07, .16))
        for j in range(3):
            box('gray', (side * (1.4 + j * .93), 11.13, 5.9), (.6, .05, .51))
            box(colour, (side * (6.5 + j * .46), 11.3, 6.17), (.14, .17, 4.85 - j * .68))
        for direction in (-1, 1):
            for j in range(22):
                x = side * (7.95 + .24 * j)
                z = 6 + direction * (.22 + .155 * j)
                box(colour, (x, 11.39, z), (.25, .12, .35))
                box('gray', (x, 11.43, z + direction * .52), (.25, .06, .13))
            box(colour, (side * 9.9, 11.49, 6 + direction * 4.28), (7.1, .08, .11))
        for j in range(10):
            box(colour, (side * (8.9 + .5 * j), 11.5, 6), (.25, .12, .32 + .38 * j))
        for j in range(7):
            box('steel', (side * (1 + 2 * j), 10.68, 1.1), (1.95, 1.25, 2.2))
            box(colour, (side * (1 + 2 * j), 10.01, 1.85), (1.95, .05, .09))


def _booths(box):
    for side, colour in ((-1, 'red'), (1, 'blue')):
        box('dark', (side * 17.39, 0, 1.79), (4.55, 14.9, 3.6))
        box('black', (side * 15, 0, 1.91), (.21, 14.75, 2.01))
        box(colour, (side * 14.87, 0, 3.35), (.17, 14.7, .15))
        for j in range(9):
            y = (j - 4) * 1.58
            box('steel', (side * 14.81, y - .74, 1.9), (.16, .1, 2.86))
            box('gray', (side * 14.77, y, 1.04), (.44, 1.44, .09))
            box('shirt', (side * 14.88, y, 1.55), (.16, .54, .74))
            box('skin', (side * 14.86, y, 2.02), (.2, .21, .25))
            box('black', (side * 14.83, y, 2.15), (.22, .25, .1))
            box('steel', (side * 14.63, y, 1.45), (.1, .71, .48))
            box(colour, (side * 14.56, y, 1.28), (.02, .38, .03))
        for j in range(6):
            box('steel', (side * 18.15, 0, 4 + j * .74), (1.3, 15, .34))
            for k in range(16):
                box('gray', (side * 17.64, -6.75 + .9 * k, 4.39 + j * .74), (.42, .58, .44))


def _grandstand(box, rng):
    for row in range(10):
        y = -11.3 - row * .87
        z = .53 + row * .48
        box('dark', (0, y, z / 2), (35.6, .89, z))
        for x in (-16, -8, 0, 8, 16):
            box('gray', (x, y + .2, z + .08), (1.22, .46, .16))
            box('amber', (x, y + .44, z + .09), (.39, .02, .045))
        for bank in (-12, -4, 4, 12):
            for col in range(11):
                x = bank + .59 * (col - 5) + .08 * (row % 2)
                box('steel', (x, y - .26, z + .49), (.51, .16, .84))
                if rng.random() < .14:
                    continue
                x += rng.uniform(-.07, .07)
                yaw = rng.uniform(-.28, .28) - x * .027
                head = z + rng.uniform(1.02, 1.26)
                shirt = rng.choice(('shirt', 'shirt', 'dark', 'gray', 'white', 'black'))
                box(shirt, (x, y, (head + z + .23) / 2), (.43, .27, head - z - .55), yaw)
                box('skin', (x, y + .02, head), (.2, .2, .25), yaw)
                box('black', (x, y + .007, head + .11), (.22, .22, .11), yaw)
                box('dark', (x, y + .2, z + .31), (.38, .33, .52), yaw)
                if rng.random() < .12:
                    box('screen', (x + .12, y + .26, head - .18), (.15, .034, .078), yaw)


def _judges(box):
    for i in range(13):
        x = (i - 6) * 1.65
        box('dark', (x, -9.14, .52), (1.64, .84, 1.04))
        box('gray', (x, -9.14, 1.05), (1.64, .95, .07))
        box('shirt', (x, -9.77, 1.21), (.51, .29, .64))
        box('skin', (x, -9.74, 1.66), (.22, .22, .27))
        box('black', (x, -9.75, 1.79), (.23, .23, .1))
        box('steel', (x, -9.09, 1.22), (.08, .1, .3))
        box('black', (x, -9.09, 1.52), (.76, .12, .47))
        box('cyan' if i % 3 else 'amber', (x, -9.02, 1.42), (.32, .04, .04))
        box('black', (x, -8.64, .55), (1.56, .12, .63))
        box('screen', (x, -8.56, .55), (1.44, .05, .51))
        for j in range(4):
            box('dark', (x - .45 + j * .3, -8.52, .53), (.2, .02, .27 - .03 * j))


def _rig(box):
    for side in (-1, 1):
        y = side * 8.45
        for z in (10.1, 10.6):
            for dy in (-.21, .21):
                box('steel', (0, y + dy, z), (32.8, .08, .08))
        for j in range(-16, 17):
            box('steel', (j, y, 10.35), (.06, .43, .55))
        for x in (-16.35, 16.35):
            box('steel', (x, y, 5.2), (.35, .4, 10.4))
        for x in range(-12, 13, 4):
            box('black', (x, y, 9.92), (1.51, .56, .43))
            for dx in (-.51, 0, .51):
                box('led', (x + dx, y, 9.68), (.39, .4, .08))
                box('led', (x + dx, y - side * .29, 9.87), (.37, .03, .15))


def buildExterior(addBox, seed):
    """按材质输出盒子。随机种子只改变观众，围挡和光源由场景生成器设置。"""
    for side in (-1, 1):
        addBox('black', (side * 20.5, -2.5, 7), (.35, 36, 14.6))
        addBox('black', (0, side * 17.5 - 2.5, 7), (41, .3, 14.6))
        addBox('dark', (side * 17.7, 0, -.08), (6.6, 15.8, .16))
        for i in range(-4, 5):
            addBox('dark', (side * 20.22, 3.7 * i - 2, 6), (.34, .32, 12))
    addBox('dark', (0, -13.93, -.08), (41, 12, .16))
    addBox('dark', (0, 11.4, -.08), (41, 7, .16))
    _stage(addBox)
    _booths(addBox)
    _grandstand(addBox, Random(seed))
    _judges(addBox)
    _rig(addBox)
