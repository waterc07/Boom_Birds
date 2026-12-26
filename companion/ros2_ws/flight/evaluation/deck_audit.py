"""低空巡航的飞后复核。仅在 175 g 独立评分进程内修正停机板的水平范围。"""
import threading
from unittest.mock import patch
import xml.etree.ElementTree as ET

import numpy as np


_LOCK = threading.Lock()


def _boards(world, geometry):
    """从本架 physics.sdf 读取各板盒体，不能把其余三块当成场外空地。"""
    boards = []
    for model in ET.parse(world).findall('world/model'):
        if not model.get('name','').startswith('aircraft_landing_deck'):
            continue
        link, = model.findall('link')
        collision, = link.findall('collision')
        origin, axes = geometry.frame(model)
        for node in (link,collision):
            delta, turn = geometry.frame(node)
            origin = origin+axes@delta
            axes = axes@turn
        half = geometry.vector(collision.findtext('geometry/box/size'),3)*.5
        if not (np.all(half>0.) and np.allclose(axes[:,2],[0.,0.,1.])):
            raise ValueError('invalid landing deck geometry')
        boards.append((origin,axes,half))
    if not boards:
        raise ValueError('missing landing deck')
    return boards


def _footGap(positions, bottom, boards, radius):
    # 沿用原 CAD 的近板区域。只有整个机体球包络与每块板的水平投影
    # 均至少相隔 1 cm，才以实际水平净空下界排除接触；边缘维持原足底、越界和穿透判据。
    low = np.flatnonzero(bottom<.01)
    if not len(low):
        return bottom
    outside = np.ones(len(low),dtype=bool)
    clearance = np.full(len(low),np.inf)
    for origin,axes,half in boards:
        local = (positions[low]-origin) @ axes[:,:2]
        edge = np.maximum(np.abs(local)-half[:2],0.)
        outside &= np.any(edge>radius+.01,axis=1)
        clearance = np.minimum(clearance,np.linalg.norm(edge,axis=1)-radius)
    result = bottom.copy()
    result[low[outside]] = clearance[outside]
    return result


def _gradeDeck(grade, path, out, plan):
    with _LOCK:
        arena = grade.cad.Clearance.arena()
        if all(p['h']>=.20 for p in plan['points']):
            return grade.grade(path,out,arena,1)

        # 旧包的 audit_gz 和 cadReport 共用 check_aircraft 构造的机体。
        # 只替换这次调用的构造器，P01 脚缘、静态地形和 PX4 证据均按原路径复核。
        import geometry175
        boards = _boards(path/'physics.sdf',geometry175)

        raw = None

        class FiniteDeckAircraft(grade.audit_gz.Aircraft):
            def limits(self, positions, orientations):
                nonlocal raw
                hull, bottom, rim = super().limits(positions,orientations)
                # check_motion 的第一组完整 pose 另保留实际垂直高差，
                # 避免远离中心的水平净空被旧评分算作最大飞行高度。
                if raw is None and len(bottom)>1:
                    raw = bottom
                if any(abs(origin[2]+half[2]-self.top)>1.e-6 for origin,_,half in boards):
                    raise ValueError('landing deck top mismatch')
                return hull,_footGap(positions,bottom,boards,self.auditRadius),rim

        with patch.object(grade.audit_gz,'Aircraft',FiniteDeckAircraft):
            row = grade.grade(path,out,arena,1)
        if raw is not None and 'peak_height_m' in row:
            stamps = np.loadtxt(path/'pose.csv',delimiter=',',skiprows=1,usecols=0)
            stop = row.get('disarm_s')
            active = (stamps>=row['arm_s']) & (stamps<=(stamps[-1] if stop is None else stop))
            row['peak_height_m'] = round(float(raw[active].max()),8)
        return row


def gradeDeck(grade, path, out, plan):
    row = _gradeDeck(grade, path, out, plan)
    if 'team' in plan:
        from perception.rmuc2027_plates import checkTeam
        row['team'] = plan['team']
        try:
            checkTeam(ET.parse(path/'physics.sdf').find('world'),plan['team'])
            row['team_spawn_ok'] = 1
        except (OSError, ET.ParseError, ValueError) as exc:
            row['team_spawn_ok'] = 0
            row['grade_error'] = ' | '.join(filter(None,[row.get('grade_error'),str(exc)]))
    return row
