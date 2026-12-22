"""从 27UC 场地 SDF 的 STL 提取世界系棱线和标线边界，不读贴图。

输出 NPZ 的 a、b 是线段两端的 XYZ（m）。kind 为 0（结构）或 1（标线边界），
visual 对应 visual_NNN。width 估计对边间距（m），结构取 0。views 是通过几何
筛选的视点数，未启用 --visibility 时为 -1。views 不代表图像匹配数。
"""
import argparse
import hashlib
import json
import xml.etree.ElementTree as et
from pathlib import Path

import numpy as np

MODELS = Path(__file__).resolve().parents[2] / "src/boom_birds_sim/assets/rmuc2027/models"
PAINT = {1, 5, 28, 42, 43, 45}
BODY = {0, 3, 4, 12, 17, 18, 24, 35, 37, 38}
STL = np.dtype([("normal", "<3f4"), ("tri", "<f4", (3, 3)), ("attr", "<u2")])


def loadMeshes(sdf, root):
    models = et.parse(sdf).findall(".//model[@name='rmuc2027_terrain']")
    if len(models) != 1 or models[0].findtext("static") not in ("1", "true"):
        raise ValueError("expected one static rmuc2027_terrain")
    model = models[0]
    if model.find("pose") is not None or model.find("link/pose") is not None:
        raise ValueError("expected terrain mesh coordinates in world frame")
    found = set()
    for vis in model.findall("link/visual"):
        name = vis.get("name", "")
        if not name.startswith("visual_"):
            continue
        index = int(name[7:])
        if index not in PAINT | BODY:
            continue
        if vis.find("pose") is not None or vis.find(".//scale") is not None:
            raise ValueError(f"{name}: pose or scale unsupported")
        uri = vis.findtext("geometry/mesh/uri")
        path = root / uri[8:] if uri.startswith("model://") else Path(uri.removeprefix("file://"))
        if path.name != f"{name}.stl" or index in found:
            raise ValueError(f"{name}: unexpected or duplicate mesh {path}")
        found.add(index)
        count, = np.fromfile(path, dtype="<u4", count=1, offset=80)
        if path.stat().st_size != 84 + int(count) * STL.itemsize:
            raise ValueError(f"{path}: invalid binary STL")
        tris = np.fromfile(path, dtype=STL, offset=84)["tri"]
        if not np.isfinite(tris).all():
            raise ValueError(f"{path}: nonfinite vertices")
        yield index, path, tris
    if found != PAINT | BODY:
        raise ValueError(f"missing visuals {sorted((PAINT | BODY) - found)}")


def markingMask(t, normals):
    """地面沿 ±Y 下降 1.5°，中央台和两侧六角平台的面高为 399、149 mm。"""
    x, y, z = t.transpose(2, 0, 1)
    level = z + np.abs(y) * np.tan(np.deg2rad(1.5))
    ground = np.zeros(len(t), dtype=bool)
    for height in (0., .2, .3):
        ground |= np.max(np.abs(level - height), axis=1) <= .006
    center = (np.abs(x).max(1) < 2.) & (np.abs(z - .399).max(1) <= .003)
    hexPad = ((np.abs(np.abs(x) - 7.43).max(1) < 1.06) & (np.abs(y).max(1) < 1.06)
              & (np.abs(z - .149).max(1) <= .003))
    return (normals[:, 2] > .98) & (ground | center | hexPad)


def meshEdges(t, paint, minLength):
    """同材质双面夹角小于 18° 视为拼接缝。端点按 0.1 mm 量化，仅用于配对。"""
    n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    size = np.linalg.norm(n, axis=1)
    n /= np.maximum(size[:, None], 1e-12)
    valid = size > 1e-9
    if paint:
        valid &= markingMask(t, n)
    ids = np.flatnonzero(valid)
    pieces = []
    for k in range(3):
        a, b = t[ids, k], t[ids, (k + 1) % 3]
        length = np.linalg.norm(b - a, axis=1)
        keep = length >= minLength
        p, q, f = a[keep], b[keep], ids[keep]
        # 用 3D 坐标字典序固定线段方向。
        different = p != q
        firstAxis = np.argmax(different, axis=1)
        rows = np.arange(len(p))
        flip = p[rows, firstAxis] > q[rows, firstAxis]
        p[flip], q[flip] = q[flip], p[flip]
        pieces.append(np.c_[p, q, n[f], size[f] / length[keep]])
    edges = np.vstack(pieces)
    if not len(edges):
        return edges[:, :6]
    keys = np.rint(edges[:, :6] * 10000).astype("i4")
    order = np.lexsort(keys.T[::-1])
    groups = np.flatnonzero(np.r_[True, np.any(np.diff(keys[order], axis=0), axis=1)])
    run = np.diff(np.r_[groups, len(order)])
    first = edges[order[groups]]
    paired = run == 2
    cos = np.ones(len(first))
    cos[paired] = np.abs((first[paired, 6:9] * edges[order[groups[paired]+1], 6:9]).sum(1))
    use = (run == 1) | (paired & (cos < np.cos(np.deg2rad(18))))
    width = np.maximum.reduceat(edges[order, 9], groups)
    if not paint:
        use &= width >= .012
    return first[use, :6]


def shapeSupport(edges, mesh, strictStep=False):
    """用周向 8 个视点和三组线内采样检查遮挡、PVC 边界和斜距差，不使用飞行路线。"""
    a, b = edges[:, :3], edges[:, 3:6]
    ports = np.arange(8) * np.pi / 4
    rays = np.c_[np.cos(ports), np.sin(ports), np.zeros(len(ports))]
    center = (a + b) / 2.
    views = center[:, None, :] + 2.6 * rays[None]
    views[:, :, 2] = np.maximum(1.5, center[:, 2:3] + .6)
    allowed = (np.abs(views[:, :, 0]) <= 13.95) & (np.abs(views[:, :, 1]) <= 7.47)
    index, eye = np.nonzero(allowed)
    loc = views[index, eye]
    counts = np.zeros((len(edges), len(ports)), dtype=np.int8)
    for alpha in (.2, .5, .8):
        target = a[index]*(1-alpha) + b[index]*alpha
        delta = target - loc
        length = np.linalg.norm(delta, axis=1)
        dist, _ = mesh.trace(loc, delta / length[:, None])
        visible = dist > length - .01
        ids = index[visible]
        normal = np.cross(delta[visible], b[ids] - a[ids])
        normal /= np.maximum(np.linalg.norm(normal, axis=1, keepdims=True), 1e-9)

        def probe(offset):
            rays = delta[visible] + offset * normal
            rays /= np.linalg.norm(rays, axis=1, keepdims=True)
            return mesh.trace(loc[visible], rays)

        r1, p1 = probe(-.028)
        r2, p2 = probe(.028)
        near = np.minimum(r1, r2)
        far = np.maximum(r1, r2)
        jump = near + .065 < far
        if strictStep:
            # 斜视平面也有斜距差。按两侧 14/28 mm 探针分别外推，剔除同一平面。
            a1, _ = probe(-.014)
            a2, _ = probe(.014)
            cap = length[visible] + .5
            left = 2*np.minimum(a1, cap) - np.minimum(r1, cap)
            right = 2*np.minimum(a2, cap) - np.minimum(r2, cap)
            jump &= np.abs(left - right) > .04
        evidence = (near <= length[visible] + .06) & (jump | (p1 != p2))
        counts[ids, eye[visible]] += evidence
    return (counts >= 2).sum(1)


def distinctIndices(edges, support):
    """按可见性、长度排序，压低 STL 重合面产生的重复约束。"""
    length = np.linalg.norm(edges[:, 3:6] - edges[:, :3], axis=1)
    unit = (edges[:, 3:6] - edges[:, :3]) / length[:, None]
    mid = (edges[:, 3:6] + edges[:, :3]) * .5
    paint = edges[:, 7] > 0
    used = np.zeros(len(edges), bool)
    winners = []
    for j in np.lexsort((-length, -support)):
        if used[j]:
            continue
        winners.append(j)
        delta = mid - mid[j]
        along = delta @ unit[j]
        normal = delta - along[:, None] * unit[j]
        overlap = (length[j] + length) * .5 - np.abs(along)
        tol = .008 if paint[j] else .035
        used |= ((np.abs(unit @ unit[j]) > .9997) & (paint == paint[j]) &
                 (np.linalg.norm(normal, axis=1) < tol) &
                 (overlap > .80*np.minimum(length, length[j])) & (length <= 1.1*length[j]))
    return np.array(winners, dtype=int)


def stripWidths(edges):
    """估计另一条平行边界的法向间距。遮挡、断线或找不到对边时保留 0。"""
    span = edges[:, 3:] - edges[:, :3]
    length = np.linalg.norm(span, axis=1)
    unit = span / length[:, None]
    mid = (edges[:, 3:] + edges[:, :3]) * .5
    across = np.c_[-unit[:, 1], unit[:, 0], np.zeros(len(unit))]
    across /= np.maximum(np.linalg.norm(across, axis=1, keepdims=True), 1e-12)
    widths = np.zeros(len(edges))
    for j in range(len(edges)):
        delta = mid - mid[j]
        dist = np.abs(delta @ across[j])
        overlap = np.abs(delta @ unit[j]) + np.minimum(length, length[j]) * .65
        matched = ((dist >= .015) & (dist <= .095) & (np.abs(delta[:, 2]) < .012)
                   & (np.abs(unit @ unit[j]) > .9995) & (overlap < (length + length[j]) * .5))
        if matched.any():
            widths[j] = dist[matched].min()
    return widths


def structuralIndices(edges):
    a, b = edges[:, :3], edges[:, 3:]
    mid = (a + b) / 2.
    # 固定构件。剔除中央旋转机构、两端基地上部和前哨装置。
    x, y, z = mid.T
    rotating = ((np.hypot(x, y) < 1.36) & (z > .44))
    bases = ((np.hypot(np.abs(x)-11.7, y) < .9) & (z > .30))
    outposts = ((np.hypot(np.abs(x)-3.12, np.abs(y)-3.9) < .55) & (z > .45))
    subsurface = z < -.001 - np.abs(y)*np.tan(np.deg2rad(1.5)) - .025
    return np.flatnonzero(~(rotating | bases | outposts | subsurface))


def extract(sdf, root=MODELS, mesh=None, strictStep=False):
    records = []
    digest = {str(sdf): hashlib.sha256(sdf.read_bytes()).hexdigest()}
    for index, path, tris in loadMeshes(sdf, root):
        digest[str(path)] = hashlib.sha256(path.read_bytes()).hexdigest()
        paint = index in PAINT
        raw = meshEdges(tris, paint, .18 if paint else .33)
        widths = stripWidths(raw) if paint else np.zeros(len(raw))
        chosen = np.flatnonzero(widths > 0) if paint else structuralIndices(raw)
        records.append(np.c_[raw[chosen], np.full(len(chosen), index), widths[chosen]])
    rows = np.vstack(records)
    support = np.full(len(rows), -1, dtype=int) if mesh is None else shapeSupport(rows, mesh, strictStep)
    valid = (rows[:, 7] > 0) | (support != 0)
    rows, support = rows[valid], support[valid]
    chosen = distinctIndices(rows, support)
    rows = rows[chosen]
    return dict(views=support[chosen], a=rows[:, :3], b=rows[:, 3:6], kind=(rows[:, 7] > 0).astype("u1"),
                visual=rows[:, 6].astype("u1"), width=rows[:, 7]), digest


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sdf", type=Path, required=True)
    parser.add_argument("--models", type=Path, default=MODELS)
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--visibility", action="store_true",
                        help="使用 PYTHONPATH 中的本批 raymap 过滤完全遮挡或缺少斜距差和 PVC 边界的棱线")
    parser.add_argument("--strict-step", action="store_true",
                        help="配合 --visibility 使用，排除斜视平面的线性斜距变化")
    args = parser.parse_args()
    if args.strict_step and not args.visibility:
        parser.error("--strict-step requires --visibility")
    mesh = None
    if args.visibility:
        import raymap
        if raymap.SDF.resolve() != args.sdf.resolve():
            raise ValueError("raymap must use the same terrain SDF")
        mesh = raymap.Mesh()
    arrays, hashes = extract(args.sdf, args.models, mesh, args.strict_step)
    with args.out.open("xb") as stream:
        np.savez(stream, **arrays)
    counts = np.bincount(arrays["kind"], minlength=2)
    print(json.dumps(dict(structure=int(counts[0]), markings=int(counts[1]), sha256=hashes),
                     ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
