"""27UC 地胶。印花与磨损公式来自 uc27场地印花材质.zip 的 pvc.py 和 surface.wgsl。"""

import cv2 as cv
import numpy as np

PPM = 128
W, H = 32 * PPM, 16 * PPM
PRINT_SEED = 2027
WEAR_SEED = 2027
# 线性反照率、磨损版粗糙度偏移
FINISH = {"dark": (.078, .175), "pale": (.21, .065)}


def bakeSheet(wearSeed):
    rng = np.random.default_rng(2703)

    def noise(spacing, stretch=1):
        """spacing 是特征尺度，单位 m。"""
        grid = rng.standard_normal((max(2, round(16/spacing)),
                                    max(2, round(32/spacing/stretch))), dtype='f4')
        return cv.resize(grid, (W, H), interpolation=cv.INTER_CUBIC)

    # 卷材底色、细颗粒和清洁痕迹。
    haze = noise(.37)
    tooth = noise(.016)
    grain = rng.standard_normal((H, W), dtype='f4')
    micro = .030*tooth + .033*grain + .014*noise(.012, 5)
    tint = 1 + .046*noise(1.3) + .033*haze + .033*noise(.095) + micro
    rough = .67 + .028*haze + .032*tooth + .032*grain + .022*noise(.11)

    # 按 2 m 卷宽铺设，纵向接头错开。
    seams = np.zeros((H, W), 'f4')
    edges = [0, *range(PPM, H, 2*PPM), H]
    for z, y1 in zip(edges, edges[1:]):
        x0 = 0
        joint = int(rng.uniform(5, 13)*PPM)
        while x0 < W:
            x1 = min(W, joint)
            tint[z:y1, x0:x1] += rng.normal(0, .025)
            rough[z:y1, x0:x1] += rng.normal(0, .022)
            if x0:
                seams[z:y1, x0] = rng.uniform(.18, .34)
                if x0+1 < W:
                    tint[z:y1, x0+1] += .24*seams[z:y1, x0]
            x0 = x1
            joint += int(rng.uniform(8, 15)*PPM)
        if z:
            seams[z] = rng.uniform(.20, .38)
            tint[z+1] += .24*seams[z]
    # 拼缝两侧留亮边。
    tint -= seams*np.clip(1+grain*.18, .25, 1.5)
    rough += .34*seams

    # 弧形胎印，部分成对。
    rng = np.random.default_rng(wearSeed)
    marks = np.zeros((H, W), 'f4')
    scratches = np.zeros_like(marks)
    for _ in range(380):
        centre = rng.uniform([0, 0], [W, H])
        a = rng.uniform(0, np.pi) if rng.random() < .55 else rng.normal(0, .30)
        tangent = np.array([np.cos(a), np.sin(a)])
        normal = np.array([-tangent[1], tangent[0]])
        span = rng.uniform(.11, 1.45)
        turn = rng.uniform(-.9, .9)
        width = rng.uniform(.022, .064)
        side = rng.uniform(.32, .54) if rng.random() < .32 else None
        for offset in ([0, side] if side else [0]):
            t = np.linspace(-.5, .5, 17)
            track = centre + PPM*((span*t[:, None])*tangent +
                                 (turn*span*t[:, None]**2+offset)*normal)
            track = np.rint(track).astype('i4')
            strength = rng.uniform(.13, .48)
            for i, (p, q) in enumerate(zip(track, track[1:])):
                contact = np.sin(np.pi*(i+.5)/16) * rng.uniform(.65, 1)
                cv.line(marks, p, q, strength*contact, max(1, round(PPM*width*contact)))

    # 成组的平行擦痕。
    scuffs = np.zeros_like(marks)
    for _ in range(420):
        p = rng.uniform([0, 0], [W, H])
        a = rng.uniform(0, np.pi)
        d = np.array([np.cos(a), np.sin(a)])
        normal = np.array([-d[1], d[0]])
        span = PPM*rng.uniform(.05, .42)
        value = rng.uniform(.20, .50)*rng.choice([-1., -1., 1.])
        for _ in range(rng.integers(2, 8)):
            q = p + rng.normal(0, .16)*span*d + rng.normal(0, 3)*normal
            r = q + rng.uniform(.25, 1.)*span*d + rng.normal(0, 1)*normal
            cv.line(scuffs, q.astype('i4'), r.astype('i4'), value*rng.uniform(.45, 1),
                    int(rng.integers(1, 4)))
    scuffs *= np.clip(.78+grain*.42+tooth*.32, 0, 1.35)

    # 细划痕。
    for _ in range(1400):
        p = rng.uniform([0, 0], [W, H])
        a = rng.uniform(0, np.pi)
        d = np.array([np.cos(a), np.sin(a)])
        value = rng.choice([-.17, .20])
        for _ in range(rng.integers(1, 5)):
            q = p + rng.normal(0, 2, 2)
            r = q + rng.uniform(.015, .23)*PPM*d
            cv.line(scratches, q.astype('i4'), r.astype('i4'), value*rng.uniform(.25, 1))
    rub = cv.GaussianBlur(marks, (0, 0), .76)*np.clip(.90+tooth*.27+grain*.25, 0, 1.5)
    dust = np.maximum(noise(.075) + .64*haze + .35*tooth - 1.4, 0)
    tint += .072*dust - rub + scuffs + scratches
    rough += .033*dust - .58*rub + .38*scuffs + .2*scratches
    # 磨亮的表面只改变粗糙度。
    polish = np.tanh(.83*noise(.64, 1.6) + .38*haze + .19*noise(.09, 3.5))
    rough += .095*polish + .04*np.clip(dust, 0, 1) - .23*rub
    # 胶带横跨拼缝。
    tape = np.zeros_like(tint)
    for z in edges[1:-1]:
        for x in rng.integers(3*PPM, W-3*PPM, size=5):
            box = cv.boxPoints(((float(x), float(z)), (rng.uniform(4, 8), rng.uniform(13, 38)),
                                rng.uniform(-18, 18)))
            cv.fillConvexPoly(tape, np.rint(box).astype('i4'), 1.)
    tape = cv.GaussianBlur(tape, (5, 5), .67)
    tint += tape*(.085 + seams*.7)
    rough += tape*(.49 - rough)
    # 高度单位 m。
    height = (.00065*noise(.14, 2.3) + .00025*noise(.041, 1.7)
              + .00010*tooth - .0028*seams + .00034*tape - .00032*rub)
    return np.clip(tint, .40, 1.56), np.clip(rough, .36, .94), height


def printTiles():
    """先在 4 × 2 m 单元上环绕采样和滤波，再平铺到整张地胶。"""
    rng = np.random.default_rng(PRINT_SEED)
    h, w = 2*PPM, 4*PPM
    v, u = np.mgrid[:h, :w].astype('f4')

    def tile(spacing):
        grid = rng.standard_normal((round(2/spacing), round(4/spacing)), dtype='f4')
        return cv.remap(grid, u*(grid.shape[1]/w), v*(grid.shape[0]/h),
                        cv.INTER_CUBIC, borderMode=cv.BORDER_WRAP)

    # 深色迷彩和浅色斜纹。
    large = tile(.33) + .45*tile(.15) + .16*tile(.06) + .055*tile(.025)
    patch = tile(.19) + .31*tile(.074) + .12*tile(.03)
    dark = 1 + .14*np.tanh(large*10) + .088*np.tanh((patch-.15)*9)
    dark += .05*tile(.10)
    flecks = tile(.070) + .43*tile(.028)
    weave = np.cos(2*np.pi*(u+v)/8)*np.cos(2*np.pi*(u-v)/8)
    pale = 1 + .09*np.tanh(flecks*4) + .052*tile(.20) + .045*weave

    def smooth(stencil):
        padded = np.pad(stencil, 3, mode="wrap")
        return cv.GaussianBlur(padded, (5, 5), .75)[3:-3, 3:-3]

    return {"dark": smooth(dark), "pale": smooth(pale)}


def writeMap(path, values):
    pixels = np.rint(255 * values).astype(np.uint8)
    if not cv.imwrite(str(path), pixels, [cv.IMWRITE_PNG_COMPRESSION, 1]):
        raise OSError(f"Cannot write {path}")


def writeFloorMaps(directory, wearSeed=WEAR_SEED):
    tint, rough, height = bakeSheet(wearSeed)
    for kind, tile in printTiles().items():
        base, finish = FINISH[kind]
        pattern = np.tile(tile, (H // tile.shape[0], W // tile.shape[1]))
        linear = base * pattern * tint
        # 这两种地胶的最小线性值均高于 sRGB 的分段点 0.0031308。
        srgb = 1.055 * linear ** (1 / 2.4) - .055
        writeMap(directory / f"{kind}-albedo.png", cv.cvtColor(srgb, cv.COLOR_GRAY2BGR))
        writeMap(directory / f"{kind}-roughness.png", np.clip(rough - finish, .325, .85))

    # 图片向下为世界 -Y，OBJ 的 V 向上。OpenCV 按 BGR 写入切线空间法线。
    dy, dx = np.gradient(height, 1 / PPM)
    normal = np.stack((np.ones_like(dx), dy.clip(-.1, .1), -dx.clip(-.1, .1)), axis=-1)
    normal /= np.linalg.norm(normal, axis=-1, keepdims=True)
    writeMap(directory / "pvc-normal.png", .5 + .5 * normal)


if __name__ == "__main__":
    import argparse
    from pathlib import Path

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    args = parser.parse_args()
    args.directory.mkdir(parents=True, exist_ok=True)
    writeFloorMaps(args.directory)
