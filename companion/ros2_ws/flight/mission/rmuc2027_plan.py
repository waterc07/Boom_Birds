"""校验 27UC 航线。高度以 P01 静置时的机体原点为零。"""
from copy import copy
from functools import lru_cache
from types import SimpleNamespace
import importlib.util
import json
import math
from pathlib import Path
import threading
import time

from maps.rmuc2027_clearance import HOME, MIN_AGL, MIN_HEIGHT, homeFor, _groundGap, _obstruction
from maps.rmuc2027_terrain import CHECK, terrain, _plates, _redPlates

from config.runtime import resource


RAYMAP = resource('landmark') / 'ray/raymap.py'
DYNAMICS = resource('175g') / 'dynamics.json'
LOCK = threading.Lock()
MAX_SPEED = 3.375


def crossingFor(variant,team='blue'):
    boxes = movers().crossingPreset(variant)
    if team=='red':
        for box in boxes:
            box.update(x=-box['x'],y=-box['y'],axis=box['axis']-180.)
    return boxes


def number(value, low, high, name):
    if type(value) not in (int, float) or not low <= value <= high:
        raise ValueError(f'{name}须在 {low} 到 {high} 之间')
    return float(value)


def movers():
    # 仅仿真布障与评分使用，读取离线任务包不加载仿真。
    from simulation.worlds import rmuc2027_movers
    return rmuc2027_movers


def terrainFor(plan):
    field = terrain()
    if plan.get('team')=='red':
        field = copy(field)
        field.cache = {}
        field.plates = _redPlates()
    return field


def _position(p):
    return p['x'], p['y'], p['h']


def check_lines(points,team='blue'):
    with LOCK:
        plan = {'team':team}
        field = terrainFor(plan)
        start = (*homeFor(plan)[:2], points[0]['h'])
        field.cache.clear()
        for index, wp in enumerate(points, 1):
            end = _position(wp)
            p = _obstruction(field, start, end)
            if p is not None:
                raise ValueError(f'第 {index} 段靠近场地结构（X {p[0]:.2f}，Y {p[1]:.2f}）。需离地至少 20 cm 并避开结构，请绕开或抬高。')
            start = end


def _checkRoute(result):
    home = homeFor(result)
    points = result['points']
    if result.get('moving') and not result.get('manual'):
        points = [*points,dict(x=home[0],y=home[1],h=points[0]['h'])]
    if result.get('team')=='red':
        check_lines(points,'red')
    else:
        check_lines(points)


def validate_plan(plan):
    result = _normalize(plan)
    _checkRoute(result)
    return result


SURVEY_HOLD = 5.1  # 实时倍率下留 100 ms，墙钟仍独立要求至少 5 s。


def survey_plan(kind, team='blue'):
    """固定观测点连续停留 5.1 s，图像识别不参与飞行控制。"""
    if kind=='outpost':
        name='红方前哨站 · 非接触观测'
        via = dict(x=-.70,y=2.65,h=.32,speed=1.6,hold=0.)
        stop = dict(x=-2.46,y=-3.10,h=-.26,speed=1.6,hold=SURVEY_HOLD,yaw=-127.)
    elif kind=='base':
        name='红方基地 · 非接触观测'
        via = dict(x=-.70,y=2.65,h=.32,speed=1.6,hold=0.)
        stop = dict(x=-10.56,y=-.15,h=-.45,speed=2.3,hold=SURVEY_HOLD,yaw=170.)
    else:
        raise ValueError('未知的观测场景')
    if team == 'red':
        name = name.replace('红方','蓝方')
        for p in (via,stop):
            p.update(x=-p['x'],y=-p['y'])
        stop['yaw'] = stop['yaw'] % 360.-180.
    return dict(name=name,points=[via,stop],fault=0,gap=2.2)


def normalizedWaypoint(p, i, prev, minimum, maxHold):
    if not isinstance(p, dict) or set(p)-{'yaw'} != {'x','y','h','speed','hold'}:
        raise ValueError(f'航点 {i} 参数不完整')

    def read(key, lo, hi):
        return number(p[key], lo, hi, f'航点 {i} 的 {key} ')

    wp = dict(x=read('x',-13.9,13.9), y=read('y',-7.4,7.4),
              h=read('h',MIN_AGL if i==1 else minimum,.85),
              speed=read('speed',.5,MAX_SPEED), hold=read('hold',0,maxHold))
    if math.dist(prev,(wp['x'],wp['y'])) < .25:
        raise ValueError(f'第 {i} 段太短，水平间距至少 0.25 m')
    if p.get('yaw') is not None:
        wp['yaw'] = (read('yaw', -360., 360.)+180.) % 360.-180.
    return wp


def _normalize(plan, *, max_hold=5.):
    if type(plan) is not dict:
        raise ValueError('任务必须为对象')
    team = plan.get('team','blue')
    if team not in ('blue','red'):
        raise ValueError('己方阵营仅支持 blue 或 red')
    if type(plan.get('radar_board', False)) is not bool:
        raise ValueError('己方雷达双板辅助定位必须为布尔值')
    attack = plan.get('attack', False)
    if type(attack) is not bool:
        raise ValueError('装甲板攻击模式必须为布尔值')
    if attack and 'observe' not in plan:
        raise ValueError('装甲板攻击需先选择对方观测目标')
    options = {k:plan[k] for k in ('team','radar_board') if k in plan}
    if 'radar_board' in options:
        options['radar_board'] = True
        plan = dict(plan,radar_board=True)
    if 'observe' in plan:
        kind = plan['observe']
        side = 'red' if team=='blue' else 'blue'
        if attack and plan.get('editable'):
            raise ValueError('装甲板攻击使用固定观测航线，不能编辑航点或障碍')
        fixed = _normalize(survey_plan(kind,team), max_hold=SURVEY_HOLD)
        fixed.update(options)
        if set(plan)-options.keys()-{'attack'}=={'observe'}:
            result = dict(fixed,observe=kind,observe_side=side)
            if attack: result['attack'] = True
            return result
        if plan.get('observe_side')!=side:
            raise ValueError('观测目标与当前阵营不匹配，请重新选择对方的观测任务')
        submitted = {k:v for k,v in plan.items() if k not in ('observe','observe_side','editable')}
        submitted.pop('attack', None)
        checked = _normalize(submitted, max_hold=SURVEY_HOLD)
        if 'editable' not in plan:
            if checked!=fixed or submitted!=fixed:
                raise ValueError('请先选择编辑航线及障碍，再修改观测任务')
            result = dict(fixed,observe=kind,observe_side=side)
            if attack: result['attack'] = True
            return result
        if plan['editable'] is not True or checked['fault'] or checked['gap']!=fixed['gap']:
            raise ValueError('自定观测任务沿用观测返航故障设置')
        if len(checked['points'])<2 or checked['points'][-1]!=fixed['points'][-1]:
            raise ValueError('保留至少一个途经点，观测末点的位置、朝向、速度和停留时间固定')
        if any(p['hold']>5. for p in checked['points'][:-1]):
            raise ValueError('途经点停留不能超过 5 秒')
        return dict(checked,observe=kind,observe_side=side,editable=True)
    if set(plan)-options.keys()-{'obstacle','moving','crossing','manual','tmf_size'} != {'name','points','fault','gap'}:
        raise ValueError('需要任务名称、航点和故障设置')
    name = plan['name']
    if not isinstance(name, str) or not 1 <= len(name.strip()) <= 32 or not name.isprintable():
        raise ValueError('任务名需要 1 至 32 个可见字符')
    raw = plan['points']
    if not isinstance(raw, list) or not 1 <= len(raw) <= 12:
        raise ValueError('请在地图上标出 1 至 12 个航点')
    fault = plan['fault']
    if type(fault) is not int or not 0 <= fault <= len(raw):
        raise ValueError('故障段必须在当前航线内')
    gap = number(plan['gap'], .25, 6, '断流时长')
    home = homeFor(plan)
    prev = home[:2]
    points = []
    for i, p in enumerate(raw, 1):
        wp = normalizedWaypoint(p, i, prev, MIN_HEIGHT, max_hold)
        xy = wp['x'], wp['y']
        if fault == i and (math.dist(prev,xy) < 2.5 or wp['speed'] < .85):
            raise ValueError(f'故障段 {i} 需要运动中注入，请设置至少 2.5 m 和 0.85 m/s，或关闭注入')
        prev = xy
        points.append(wp)
    result = dict(name=name.strip(),points=points,fault=fault,gap=gap)
    result.update(options)
    if 'tmf_size' in plan:
        size = plan['tmf_size']
        if type(size) is not int or size not in (16,32):
            raise ValueError('TMF8829 分区边长仅支持 16 或 32')
        result['tmf_size'] = size
    if type(plan.get('obstacle', False)) is not bool:
        raise ValueError('首段模拟障碍必须是开关')
    manual = plan.get('manual', False)
    if type(manual) is not bool or manual and not ('moving' in plan and 'crossing' in plan):
        raise ValueError('手动布障需要箱体坐标和场景编号')
    if manual:
        result['manual'] = True
    if 'moving' in plan:
        variant = plan['moving']
        if type(variant) is not int or variant not in (1,2,3) or plan.get('obstacle'):
            raise ValueError('移动场景仅支持 1–3，不能同时启用首段固定障碍')
        if team=='red' and 'crossing' not in plan:
            raise ValueError('旧版单箱只支持蓝方，请使用三箱或手动布障')
        sign = -1 if team=='red' else 1
        if not manual and (len(points) != 2 or fault not in ((1,2) if 'crossing' in plan else (2,)) or any(
                (p['x'],p['y'],p['h'],p['hold'],p.get('yaw')) != (sign*x,sign*4.,.58,0.,None)
                for p,x in zip(points,(-1.4,1.6)))):
            raise ValueError('移动场景需东线双点，三箱可选绕行中或第 2 段断流')
        result['moving'] = variant
    if 'crossing' in plan:
        specs = plan['crossing']
        if 'moving' not in result or type(specs) is not list or not (1 if manual else 3)<=len(specs)<=3:
            raise ValueError('东线预设需 3 个箱体，手动航线可放 1–3 个')
        bounds = dict(x=(-13.9,13.9),y=(-7.4,7.4),axis=(-360.,360.),amp=(0.,1.5),
                      period=(2.,12.),phase=(0.,180.),sx=(.12,1.),sy=(.12,1.),sz=(.20,1.50))
        result['crossing'] = []
        for i,p in enumerate(specs,1):
            limits = dict(bounds,z=(.1,4.)) if manual and type(p) is dict and 'z' in p else bounds
            if type(p) is not dict or p.keys()!=limits.keys():
                raise ValueError(f'箱 {i} 参数不完整')
            clean = {k:number(p[k],*span,f'箱 {i} 的 {k} ') for k,span in limits.items()}
            if manual:
                clean.setdefault('z', 2.422)
            if clean['phase'] not in (0.,180.):
                raise ValueError(f'箱 {i} 的初相位须为 0° 或 180°')
            result['crossing'].append(clean)
        movers().checkSweep(result['crossing'],[home[:2]]+[(p['x'],p['y']) for p in points])
    if plan.get('obstacle'):
        if fault == 1:
            raise ValueError('首段固定障碍与首段断流互斥，请改用手动布障或改选断流段')
        result['obstacle'] = True
        center, size = sim_boxes(result)[0]
        for x,y in [home[:2],*[(p['x'],p['y']) for p in points]]:
            # 中点障碍不可覆盖机库或航点的机体包络，按箱面距离检查。
            if math.hypot(max(abs(center[0]-x)-size[0]/2,0.),
                          max(abs(center[1]-y)-size[1]/2,0.)) <= .11:
                raise ValueError('首段中点障碍与起降点或航点重叠，请移动航点或改用手动布障')
    return result


def sim_boxes(plan):
    if not plan.get('obstacle'):
        return []
    p = plan['points'][0]
    home = homeFor(plan)
    center = ((home[0]+p['x'])/2, (home[1]+p['y'])/2, home[2]+p['h'])
    return [(center, (.38, .38, .90))]


def _dock_clear(field, start, end):
    import numpy as np
    # P01 自身距支架很近，不对接地点加大包络。提前 12 cm 检查侧向误差空间。
    ratio = .12 / math.dist(start[:2], end[:2])
    p = np.array(end) + ratio*(np.array(start)-end)
    p[2] += HOME[2]
    return field.margin(p, .02, False) >= .04


def _approaches(end,home):
    # 库前 1.25 m 优先沿 P01 的 135° 朝向进入。侧方有障碍时再试相邻方向。
    for angle in (135., 115., 145., 95., 75.):
        r = math.radians(angle if home==HOME else angle-180.)
        yield (home[0]+1.25*math.cos(r), home[1]+1.25*math.sin(r), end[2])


def _offsets(a, b, first, last, pair):
    length = math.dist(a[:2], b[:2])
    x, y = (b[0]-a[0])/length, (b[1]-a[1])/length
    left = math.dist(a[:2], first[:2])
    right = math.dist(a[:2], last[:2])
    if pair:
        # 长障碍绕至同一侧，在首尾命中位置的外侧各放一个点。
        centers = (max(0., left-.80), min(length, right+.80))
    else:
        pad = min(length/2., 1.25)
        centers = (min(length-pad, max(pad, (left+right)/2.)),)
    for width in (.45, .85, 1.30, 2., 3.2):
        for side in (width, -width):
            yield tuple((a[0]+x*d-y*side, a[1]+y*d+x*side, a[2]+(b[2]-a[2])*d/length)
                        for d in centers)


def _detour(field, a, b, hit, dock, room, deadline, home=HOME):
    """只在当前航段增补一至两个点，先完整校验单点候选。"""
    def clear(path):
        if any(abs(x) > 13.9 or abs(y) > 7.4 for x, y, _ in path):
            return False
        legs = list(zip((a, *path), (*path, b)))
        if any(math.dist(u[:2], v[:2]) < 1.20 for u, v in legs):
            return False
        if dock and not _dock_clear(field, path[-1], b):
            return False
        # 优先排除末段不安全的候选。
        return all(_obstruction(field, u, v, deadline) is None for u, v in reversed(legs))

    if dock:
        for p in _approaches(b,home):
            if clear((p,)):
                return (p,)
    else:
        last = _obstruction(field, b, a, deadline)
        for path in _offsets(a, b, hit, last if last is not None else hit, False):
            if clear(path):
                return path
    if room < 2:
        return None
    if dock:
        for p in _approaches(b,home):
            if math.dist(a[:2], p[:2]) < .25:
                continue
            first = _obstruction(field, a, p, deadline)
            if first is None:
                continue
            last = _obstruction(field, p, a, deadline)
            for q, in _offsets(a, p, first, last if last is not None else first, False):
                if clear((q, p)):
                    return q, p
    else:
        for path in _offsets(a, b, hit, last if last is not None else hit, True):
            if clear(path):
                return path
    return None


def resolve_plan(plan):
    """返回规范化任务与新增航点的最终序号。故障段不拆分，原航点不移动。"""
    import numpy as np
    result = _normalize(plan)
    if 'observe' in result and not result.get('editable'):
        _checkRoute(result)
        return result, []
    original = result['points']
    resolved, inserted = [], []
    home = homeFor(result)
    a = (*home[:2], original[0]['h'])
    remaining = 1.5
    with LOCK:
        field = terrainFor(result)
        field.cache.clear()
        if result.get('moving') and not result.get('manual') and _obstruction(field, _position(original[-1]), a) is not None:
            raise ValueError('东线直接回库段净空不足')
        for i, wp in enumerate(original, 1):
            b = _position(wp)
            if not field.margin(np.array([*b[:2], HOME[2]+b[2]]), 0., False) > 0:
                raise ValueError(f'航点 {i} 本身靠近场地结构，请移动该点')
            if hasattr(field,'nearby'):
                gap = _groundGap(field,np.array([*b[:2], HOME[2]+b[2]]))
                if gap<.20-1.e-8:
                    minimum = math.ceil((b[2]+.20-gap)*100)/100
                    raise ValueError(f'航点 {i} 离地仅 {gap*100:.1f} cm，相对高度至少 {minimum:.2f} m 或移动航点')
            dock = i == len(original) and math.dist(b[:2], home[:2]) <= .01
            hit = _obstruction(field, a, b)
            if hit is not None or (dock and not _dock_clear(field, a, b)):
                if i == 1 and result.get('obstacle'):
                    raise ValueError('首段已被场地结构挡住，请调整首段后再模拟障碍')
                if i == plan['fault']:
                    raise ValueError(f'故障段 {i} 需要绕行，不能自动拆分。请调整航点或关闭注入')
                room = 12-len(original)-len(inserted)
                if not room:
                    raise ValueError(f'第 {i} 段绕行后会超过 12 个航点')
                started = time.monotonic()
                extra = _detour(field, a, b, hit, dock, room, started+remaining, home)
                remaining -= time.monotonic()-started
                if not extra:
                    raise ValueError(f'第 {i} 段在 12 个航点内未找到安全绕行路径，请手动调整')
                for x, y, h in extra:
                    resolved.append(dict(x=x, y=y, h=h, speed=wp['speed'], hold=0.))
                    inserted.append(len(resolved))
                if i < plan['fault']:
                    result['fault'] += len(extra)
            resolved.append(wp)
            a = b
    if inserted and result.get('manual'):
        movers().checkSweep(result['crossing'],[home[:2]]+[(p['x'],p['y']) for p in resolved])
    result['points'] = resolved
    return result, inserted


@lru_cache(maxsize=1)
def range_model():
    def load(name, path):
        spec = importlib.util.spec_from_file_location(name, path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module

    lever = json.loads(DYNAMICS.read_text())['sensors_flu_m']['range']
    plates = _plates()
    return load('station_rays', RAYMAP).Mesh(), plates, lever


def range_samples(point,team='blue'):
    """按水平姿态投影测距头。首行为目标点，随后为水平各轴偏移 ±4 cm 的八组样本。"""
    import numpy as np
    mesh, plates, (x, y, z) = range_model()
    if team=='red':
        plates = _redPlates()
    yaw = math.radians(point['yaw'] if point.get('yaw') is not None else (-45. if team=='red' else 135.))
    c, s = math.cos(yaw), math.sin(yaw)
    origin = [point['x']+c*x-s*y, point['y']+s*x+c*y, HOME[2]+point['h']+z]
    # Downward.ground 在世界坐标系沿 X、Y 各取 ±6 cm 的邻点。
    offsets = np.array([[0.,0.,0.],[.06,0.,0.],[-.06,0.,0.],[0.,.06,0.],[0.,-.06,0.]])
    jitter = np.array([[i,j,0.] for i in (0.,-.04,.04) for j in (0.,-.04,.04)])
    origins = (origin+offsets[None,:,:]+jitter[:,None,:]).reshape(-1,3)
    depths, _ = mesh.trace(origins, np.broadcast_to([0.,0.,-1.], origins.shape))
    # raymap 不含四块补装的停机板，板缝仍取下层表面。
    local = (origins-plates.ORIGIN) @ plates.BASIS
    hit = plates.covers(local) & (local[:,2] > 0.)
    return np.minimum(depths, np.where(hit, local[:,2], np.inf)).reshape(-1,5)


def terrain_warnings(mission):
    """高度辅助可能中断时提示操作者，不改变轨迹净空校验或任务内容。"""
    import numpy as np
    warnings = []
    home = homeFor(mission)
    previous = home[:2]
    with LOCK:
        for i, p in enumerate(mission['points'], 1):
            if i == len(mission['points']) and math.dist((p['x'], p['y']), home[:2]) <= .01:
                continue  # 在 P01 结束时直接进入标签对准和降落。
            if p.get('yaw') is None:
                yaw = math.degrees(math.atan2(p['y']-previous[1], p['x']-previous[0]))
                p = dict(p, yaw=yaw)
            previous = p['x'], p['y']
            try:
                d = range_samples(p,'red') if mission.get('team')=='red' else range_samples(p)
            except (ImportError, OSError, AssertionError, ValueError, KeyError, RuntimeError):
                warnings.append('测距模型不可用，未完成航点下方的地形检查。')
                break
            finite = np.isfinite(d).all(axis=1)
            span = np.ptp(np.where(finite[:,None], d, 0.), axis=1)
            valid = finite & (d[:,0] >= .02) & (d[:,0] <= 6.)
            bad = ~valid | (span > .06)
            if not valid[0]:
                detail = '测距头或周边射线没有有效地面回波'
            elif bad[0]:
                detail = f'下方五条射线高差 {span[0]*100:.1f} cm，超过 6 cm'
            elif bad.any():
                detail = f'水平偏移 ±4 cm 时，8 组采样中有 {int(bad.sum())} 组无法定高'
            else:
                continue
            warnings.append(f'航点 {i}（X {p["x"]:.2f}，Y {p["y"]:.2f}）{detail}。建议移至平坦处。')
    return warnings
