"""本机 27UC 仿真台。回放既有航次，复飞固定计划或校验通过的航点任务。"""
import argparse
import csv
import datetime
import fcntl
import hmac
from functools import lru_cache
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
import os
import sys
import stat
from pathlib import Path
import re
import secrets
import shutil
import socket
import subprocess
import threading
from urllib.parse import unquote, urlsplit

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from mission.rmuc2027_route import SCHEMA, UC_FIELDS, guidanceMode
if __package__:
    from . import flat_jobs,flat_plan
else:
    import flat_jobs,flat_plan

if __package__:
    from . import mission_plan
else:
    import mission_plan


DEFAULT = Path.home() / 'workspace/Boom_Birds-local/bb_data/rmuc2027-vision-v1-20261220-01'
PUBLIC = Path(__file__).resolve().parent / 'public'
WAYPOINT_SCRIPT = Path(__file__).resolve().with_name('fly_plan.sh')
PLANS = {f'{prefix}{n}': (group, scores)
         for prefix, group, scores in [('F', 'high', 'high_scores'), ('E', 'release', 'base_scores')]
         for n in range(1, 7)}
LIVE = re.compile(r'live-[0-9]{8}-[0-9]{6}-([EF][1-6]|WP)-[a-f0-9]{8}')
IMAGE = re.compile(r'(?:(front|down|tracks|tags|plates)_([0-9]{4,7})\.jpg|(flow|vectors|tof)_([0-9]{4,7})\.png)')
TYPES = {'.html': 'text/html; charset=utf-8', '.css': 'text/css', '.js': 'text/javascript',
         '.mjs': 'text/javascript', '.json': 'application/json', '.bin': 'application/octet-stream',
         '.jpg': 'image/jpeg', '.jpeg': 'image/jpeg', '.webp': 'image/webp', '.png': 'image/png',
         '.svg': 'image/svg+xml', '.ico': 'image/x-icon', '.glb': 'model/gltf-binary',
         '.sdf': 'application/octet-stream', '.woff2': 'font/woff2'}
TEXT = {'id', 'stage', 'lk_reason', 'tag_ids', 'visible_ids', 'target_ids', 'team', 'observation_side', 'observation_mode', 'observation_scene', 'observation_note', 'ulog_sha256', 'pose_sha256'}


def normalize_mission(value):
    return mission_plan.validate_plan(value)


def offline_route(obj):
    flat_plan.fields(obj,['mission','terrain'])
    terrain = obj['terrain']
    requirements = ['须复核实测起飞点、机体标定和航线净空。']
    if terrain == 'flat':
        route = flat_plan.preview(obj['mission'])['mission']
        requirements.append('空地坐标系，航点高度相对地面。训练板和雷达位置须与实测一致。')
    elif terrain == '27uc':
        plan = normalize_mission(obj['mission'])
        route = {k:plan[k] for k in UC_FIELDS if k in plan}
        route.setdefault('team','blue')
        route.setdefault('tmf_size',32)
        requirements.append('27UC 坐标系，航点高度相对 P01。')
        if plan.get('fault') or plan.get('moving') or plan.get('obstacle'):
            requirements.append('已排除仿真故障注入和模拟障碍物。')
        if plan.get('radar_board'):
            requirements.append('启用雷达双板前须提供实测安装位姿。')
        requirements.extend(mission_plan.terrain_warnings(plan))
    else:
        raise ValueError('未知场地')
    result = dict(schema=SCHEMA,terrain=terrain,mission=route,requirements=requirements)
    if terrain=='27uc':
        result['guidance'] = guidanceMode(plan)
    return result


def scalar(key, value):
    if key in ('movers', 'ego_path'):
        return json.loads(value) if value else []
    if key in TEXT:
        return value
    if not value:
        return None
    try:
        x = float(value)
    except ValueError:
        return value
    return (int(x) if x.is_integer() else x) if math.isfinite(x) else None


def regular(path):
    return path.is_file() and path.resolve() == path


def read_text(path):
    return path.read_text(encoding='utf-8', errors='replace') if regular(path) else ''


@lru_cache(maxsize=8192)
def track_sample(path):
    # 遥测的 vio_tracks 属于异步返回帧，图上计数只读该图的同名检测记录。
    meta = json.loads(read_text(path))
    count = meta['count']
    if type(count) is not int or count < 0:
        raise ValueError('invalid track count')
    return count, meta.get('t')


def overlay_labels(path, overlays=None):
    result = {}
    for line in read_text(path).splitlines():
        try:
            item = json.loads(line)
            frame = item['frame']
            labels = [o['kind'] for o in item['detections']]
            if type(frame) is int and frame>0 and all(k in ('outpost','base') for k in labels):
                result[frame] = labels
                if overlays is not None:
                    overlays[frame] = item
        except (KeyError, ValueError, TypeError, AttributeError):
            continue  # 录制中可能只写了半行。
    return result


def plate_boxes(record, track_t):
    # 同帧号的异步识别结果还须与 VIO 使用同一次曝光。旧记录缺时间戳时只显示原叠图。
    stamp = record.get('stamp')
    if not all(type(t) in (float,int) and math.isfinite(t) for t in (stamp,track_t)):
        return None
    if abs(stamp-track_t)>1.e-6:
        return None
    boxes = []
    for obj in record['detections']:
        box = obj.get('box')
        if (not isinstance(box,list) or len(box)!=4 or
                not all(type(x) in (float,int) and math.isfinite(x) for x in box)):
            return None
        x,y,w,h = box
        if not (0<=x<x+w<=640 and 0<=y<y+h<=480):
            return None
        side = obj.get('side')
        boxes.append([*box,side if side in ('red','blue') else None])
    return boxes


@lru_cache(maxsize=2048)
def deck_overlay(folder, frame):
    # 仅缓存写入完成的同帧结果。None 可能是写入中的 JSON，下一次轮询重试。
    if __package__:
        from .down_view import deck_flow
    else:
        from down_view import deck_flow
    result = deck_flow(folder,frame)
    if result is None:
        raise ValueError('no registered flow')
    return result


def read_rows(path, offset=0):
    # CSV 每行一个样本。仿真正在写入时，未换行的尾记录留给下一次请求。
    lines = read_text(path).splitlines(keepends=True)
    if lines and not lines[-1].endswith('\n'):
        lines.pop()
    if not lines:
        return 0, []
    if offset > len(lines)-1:
        offset = 0
    records = csv.DictReader([lines[0], *lines[1+offset:]])
    return offset, [{k: scalar(k, v) for k, v in row.items() if k and k != 'run_path'}
                    for row in records if None not in row and None not in row.values()]


def score(path, source):
    return next((r for r in read_rows(path)[1] if r.get('id') == source), {})


def events(folder, flight_log):
    try:
        result = json.loads(read_text(folder/'events.json'))
        if isinstance(result, list):
            return result
    except ValueError:
        pass
    changes = []
    for line in flight_log.splitlines():
        match = re.fullmatch(r'(\d+\.\d+)\s+([a-z_]+)\s*([a-z_0-9]*)', line)
        if match:
            changes.append([float(match[1]), match[2], match[3]])
    return changes


class Station:
    def __init__(self, batch, public=PUBLIC):
        self.batch = batch.resolve(strict=True)
        self.public = public.absolute()
        if self.public.resolve() != self.public:
            raise ValueError('public must be local')
        self.jobs = self.batch/'station-api'
        self.jobs.mkdir(exist_ok=True)
        if self.jobs.resolve() != self.jobs:
            raise ValueError('station-api must be local')
        self.token = secrets.token_hex(24)
        self.lock = threading.RLock()

    def active(self):
        # bash 继承锁，网页服务重启时仍能查到正在执行的航次。
        path = self.jobs/'active'
        if not regular(path):
            return None
        with self.lock, path.open() as f:
            try:
                fcntl.flock(f, fcntl.LOCK_SH | fcntl.LOCK_NB)
            except BlockingIOError:
                name = f.read().strip()
                return name if LIVE.fullmatch(name) else None
        return None

    def item(self, name):
        if name in PLANS:
            group, _ = PLANS[name]
            return name, self.batch/group
        m = LIVE.fullmatch(name)
        if not m or not regular(self.jobs/(name+'.log')):
            raise FileNotFoundError
        return m[1], self.batch/('rerun-web-'+name)

    def info(self, name, active):
        source, group = self.item(name)
        folder = group/source
        live = name != source
        report = group/'score' if live else self.batch/PLANS[source][1]
        if source == 'WP' and regular(group/'verified-score/summary.csv'):
            report = group/'verified-score'
        summary = score(report/'summary.csv', source)
        log = read_text(group/(source+'.log'))
        changes = events(folder, log)
        end = changes[-1][1] if changes else None
        if active == name:
            state = ('scoring' if end in ('complete', 'abort') else
                     'running' if regular(folder/'track.csv') and (end or regular(folder/'inputs.csv')) else 'starting')
        elif live and (not summary or read_text(self.jobs/(name+'.exit')).strip() not in ('', '0')):
            state = 'failed'
        elif end == 'abort' or summary.get('grade_error'):
            state = 'failed'
        elif end == 'complete' or summary:
            state = 'complete'
        else:
            state = 'failed'
        item = dict(id=name, source=source, state=state, summary=summary, mission=None,
                    return_requested=source == 'WP' and regular(folder/'return.request'))
        if source == 'WP':
            # 历史回放沿用飞行时保存的规范化航点，不拿新规则重新裁剪。
            try:
                plan = json.loads(read_text(self.jobs/(name+'.json')))
                speed = max(p['speed'] for p in plan['points'])
                item.update(mission=plan, speed=speed, gap=plan['gap'] if plan['fault'] else 0,
                            trigger=None)
            except (KeyError, TypeError, ValueError):
                item.update(state='failed', speed=None, gap=None, trigger=None)
        return item, changes

    def runs(self):
        active = self.active()
        plans = {}
        for group in ('high', 'release'):
            plans.update({r['id']: r for r in read_rows(self.batch/group/'plan.csv')[1]})
        past = sorted((p.stem for p in self.jobs.glob('live-*.log')
                       if LIVE.fullmatch(p.stem) and regular(p)), reverse=True)
        entries = []
        for name in [*PLANS, *past]:
            item, _ = self.info(name, active)
            if item['source'] != 'WP':
                p = plans.get(item['source'], {})
                item.update({k: p.get(k) for k in ('speed', 'gap', 'trigger')})
            entries.append(item)
        return dict(runs=entries, active=active, token=self.token)

    def run(self, name, after):
        source, group = self.item(name)
        folder = group/source
        item, changes = self.info(name, self.active())
        offset, rows = read_rows(folder/'track.csv', after)
        images = {'front': [], 'flow': [], 'down': []}
        if folder.is_dir() and folder.resolve() == folder:
            labels, overlays, track_times = {}, {}, {}
            if source=='WP' and (regular(group/'screen.mode') or regular(folder/'plates.jsonl')):
                labels = overlay_labels(folder/'plates.jsonl', overlays)
                images['plates'] = []
            for path in folder.iterdir():
                m = IMAGE.fullmatch(path.name)
                if m and not path.is_symlink() and path.is_file() and path.stat().st_size:
                    image = [int(m[2] or m[4]), f'/api/image/{name}/{path.name}']
                    if m[1] == 'plates':
                        if image[0] not in labels:
                            continue
                        image.append(labels[image[0]])
                    if m[1] == 'tracks':
                        try:
                            count, track_times[image[0]] = track_sample(path.with_suffix('.json'))
                            image.append(count)
                        except (ValueError, KeyError, TypeError, OSError):
                            image.append(None)
                    images.setdefault(m[1] or m[3], []).append(image)
            for photo in images.get('plates',()):
                boxes = plate_boxes(overlays[photo[0]], track_times.get(photo[0]))
                if boxes is not None:
                    photo.append(boxes)
            vectors = {v[0] for v in images.get('vectors',())}
            for photo in images.get('tags',()):
                if photo[0] in vectors:
                    try:
                        photo.append(deck_overlay(folder, photo[0]))
                    except (ValueError, TypeError, KeyError, OSError, ImportError):
                        pass
        for values in images.values():
            values.sort()
        log = [f'{t:.3f} {event} {detail}'.strip() for t, event, detail in changes[-10:]]
        state = item['state']
        message = dict(starting='正在检查仿真依赖并启动 Gazebo 和 PX4',
                       running='正在运行实时闭环', scoring='正在复核 ULog 和机体净空',
                       complete='航次结束', failed='航次失败，请检查本地仿真日志')[state]
        if state == 'failed' and name != source:
            output = read_text(self.jobs/(name+'.log'))
            if '.locks/px4-gazebo-' in output:
                message = 'PX4 实例已被占用'
            elif 'checksum' in output or 'FAILED' in output:
                message = '仿真依赖校验失败'
        if not log:
            log.append('核对场景与程序校验值')
            if source == 'WP' and item['mission']:
                log.append(f"已载入 {len(item['mission']['points'])} 个航点")
            elif regular(group/'plan.csv'):
                log.append('已载入东线航次 ' + source)
            if regular(folder/'physics.sdf'):
                log.append('已载入四机位与 175 g 机体')
            boot = read_text(folder/'px4.log')
            if boot:
                log.append('PX4 SITL 已启动')
            if 'Startup script returned successfully' in boot:
                log.append('PX4 已完成初始化')
            if 'Armed by external command' in boot:
                log.append('PX4 已解锁')
        if source=='WP' and regular(folder/'field.json'):
            try:
                item['field'] = json.loads(read_text(folder/'field.json'))
            except ValueError:
                pass
        return dict(**item, offset=offset, next=offset+len(rows), rows=rows,
                    images=images, events=changes, message=message, log=log)

    def request_return(self, name):
        # 相同航次的重复提交不能刷新请求时间。航次名和输出目录只从本机活动锁派生。
        with self.lock:
            active = self.active()
            if not active or name != active:
                return False
            source, group = self.item(active)
            if source != 'WP':
                return False
            folder = group/source
            item, _ = self.info(active, active)
            if item['return_requested']:
                return True
            if item['state'] != 'running' or folder.resolve() != folder or self.active() != active:
                return False
            request = folder/'return.request'
            try:
                request.touch(exist_ok=False)
            except FileExistsError:
                return regular(request)
            return True

    def start(self, source, mission=None):
        if mission is None:
            if not isinstance(source, str) or source not in PLANS:
                raise ValueError
            script = self.batch/'reproduce.sh'
        else:
            source, script = 'WP', WAYPOINT_SCRIPT
        if not regular(script):
            raise FileNotFoundError

        def local_lock(path, flags):
            return os.open(path, flags | os.O_NOFOLLOW, 0o600)

        with self.lock, open(self.jobs/'active', 'a+', opener=local_lock) as lock:
            attr = os.fstat(lock.fileno())
            if not stat.S_ISREG(attr.st_mode) or attr.st_nlink != 1:
                raise ValueError
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            stamp = datetime.datetime.now().strftime('%Y%m%d-%H%M%S')
            name = f'live-{stamp}-{source}-{secrets.token_hex(4)}'
            group = 'rerun-web-'+name
            if mission is not None:
                plan_path = self.jobs/(name+'.json')
                payload = json.dumps(mission, ensure_ascii=False, allow_nan=False, indent=2)
                with plan_path.open('x', encoding='utf-8') as f:
                    f.write(payload+'\n')
                args = ['/bin/bash', str(script), str(self.batch), group, str(plan_path)]
            else:
                args = ['/bin/bash', str(script), PLANS[source][0], group, source]
            with (self.jobs/(name+'.log')).open('xb') as out:
                lock.truncate(0)
                lock.write(name)
                lock.flush()
                proc = subprocess.Popen(args, cwd=self.batch, stdin=subprocess.DEVNULL, stdout=out,
                                        stderr=subprocess.STDOUT, start_new_session=True,
                                        pass_fds=(lock.fileno(),))
            threading.Thread(target=self.finish, args=(name, proc), daemon=True).start()
            return dict(id=name)

    def finish(self, name, proc):
        result = proc.wait()
        with (self.jobs/(name+'.exit')).open('x') as f:
            f.write(str(result))


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):
        pass

    def headers_for(self, status, kind, size):
        self.send_response(status)
        self.send_header('Content-Type', kind)
        self.send_header('Content-Length', str(size))
        cache = 'no-store' if kind.startswith('application/json') else 'no-cache'
        if self.path.startswith('/api/image/') and kind.startswith('image/'):
            cache = 'private, max-age=86400, immutable'
        self.send_header('Cache-Control', cache)
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.send_header('Cross-Origin-Resource-Policy', 'same-origin')
        self.send_header('X-Frame-Options', 'DENY')
        self.end_headers()

    def reply(self, status, obj):
        content = json.dumps(obj, ensure_ascii=False, allow_nan=False, separators=(',', ':')).encode()
        self.headers_for(status, 'application/json; charset=utf-8', len(content))
        if self.command != 'HEAD':
            self.wfile.write(content)

    def file(self, path):
        kind = TYPES.get(path.suffix.lower())
        if not kind or not regular(path):
            raise FileNotFoundError
        with path.open('rb') as f:
            self.headers_for(200, kind, os.fstat(f.fileno()).st_size)
            if self.command != 'HEAD':
                shutil.copyfileobj(f, self.wfile)

    def dispatch(self):
        api = self.server.api
        host = self.headers.get('Host')
        origin = self.headers.get('Origin')
        port = self.server.server_port
        if host not in (f'127.0.0.1:{port}', f'localhost:{port}') or (
                origin is not None and origin != 'http://'+host):
            return self.reply(403, {'error': '仅允许本站请求'})
        route = urlsplit(self.path)
        path = unquote(route.path)
        if route.scheme or route.netloc or not path.startswith('/') or '\x00' in path or '\\' in path:
            raise ValueError
        if any(part.startswith('.') for part in path.split('/')):
            raise FileNotFoundError
        if self.command == 'POST':
            if path not in ('/api/offline','/api/flat','/api/flat/start','/api/flat/return','/api/start', '/api/validate', '/api/return') or route.query:
                raise FileNotFoundError
            token = self.headers.get('X-BB-Token', '')
            if not origin or not token.isascii() or not hmac.compare_digest(token, api.token):
                return self.reply(403, {'error': '请从本站刷新后重试'})
            if self.headers.get_content_type() != 'application/json':
                return self.reply(415, {'error': '需要 JSON'})
            length = int(self.headers.get('Content-Length', '0'))
            if length > 16 * 1024:
                self.reply(413, {'error': '请求不能超过 16 KiB'})
                # HTTP/1.0 直接关闭带未读数据的套接字会以 RST 覆盖响应。
                self.close_connection = True
                try:
                    self.connection.shutdown(socket.SHUT_WR)
                    self.connection.settimeout(.1)
                    self.rfile.read(min(length, 64 * 1024))
                except OSError:
                    pass
                return
            if length <= 0 or self.headers.get('Transfer-Encoding'):
                raise ValueError
            obj = json.loads(self.rfile.read(length))
            if not isinstance(obj, dict):
                raise ValueError
            if path == '/api/offline':
                try:
                    return self.reply(200,offline_route(obj))
                except ValueError as exc:
                    return self.reply(400,{'error':str(exc)})
            if path.startswith('/api/flat'):
                try:
                    if path=='/api/flat':
                        return self.reply(200,flat_plan.generate(api.batch,obj))
                    flat_plan.fields(obj,['id'])
                    if path=='/api/flat/start':
                        return self.reply(202,flat_jobs.start(api,obj['id']))
                    root=flat_jobs.directory(api,obj['id'])
                    if not (root/'flight.log').exists() or (root/'exit').exists():
                        raise ValueError('没有活动的空地任务')
                    (root/'return.request').touch()
                    return self.reply(202,obj)
                except ValueError as e:
                    return self.reply(400,{'error':str(e)})
            if path == '/api/return':
                if set(obj) != {'id'} or not isinstance(obj['id'], str):
                    raise ValueError
                if not api.request_return(obj['id']):
                    return self.reply(409, {'error': '只能让当前运行中的航点任务回库'})
                return self.reply(202, {'id': obj['id'], 'return_requested': True})
            if path == '/api/start' and set(obj) == {'id'}:
                return self.reply(202, api.start(obj['id']))
            if set(obj) != {'mission'} or not isinstance(obj['mission'], dict):
                return self.reply(400, {'error': '需要完整的航点任务'})
            try:
                if path == '/api/validate':
                    mission, inserted = mission_plan.resolve_plan(obj['mission'])
                    warnings = mission_plan.terrain_warnings(mission)
                    return self.reply(200, {'mission': mission, 'warnings': warnings, 'inserted': inserted})
                mission = normalize_mission(obj['mission'])
            except ValueError as exc:
                return self.reply(400, {'error': str(exc)})
            return self.reply(202, api.start('WP', mission))
        flat=re.fullmatch(r'/api/flat/([0-9a-f]{24})/(world\.sdf|live|front\.jpg)',path)
        if flat:
            root=flat_jobs.directory(api,flat[1])
            if flat[2]=='live':
                return self.reply(200,flat_jobs.live(root))
            return self.file(root/flat[2])
        if path == '/speed.html':
            return self.file(api.batch.parent/'rmuc2027-heading-20261220-01'/'replay.html')
        if path == '/api/runs':
            return self.reply(200, api.runs())
        m = re.fullmatch(r'/api/run/([^/]+)', path)
        if m:
            if route.query and not re.fullmatch(r'after=[0-9]{1,9}', route.query):
                raise ValueError
            return self.reply(200, api.run(m[1], int(route.query[6:] or 0)))
        m = re.fullmatch(r'/api/image/([^/]+)/([^/]+)', path)
        if m and IMAGE.fullmatch(m[2]):
            source, group = api.item(m[1])
            return self.file(group/source/m[2])
        if path.startswith('/api/'):
            raise FileNotFoundError
        base = api.batch/'station-assets' if path.startswith('/assets/') else api.public
        rel = path[8:] if path.startswith('/assets/') else path[1:]
        if rel.startswith('/'):
            raise FileNotFoundError
        return self.file(base/(rel or 'index.html'))

    def handle_request(self):
        try:
            self.dispatch()
        except (BrokenPipeError, ConnectionResetError):
            pass
        except BlockingIOError:
            self.reply(409, {'error': '已有仿真正在运行'})
        except (FileNotFoundError, NotADirectoryError):
            self.reply(404, {'error': '航次或文件不存在'})
        except (ValueError, RecursionError, OverflowError):
            self.reply(400, {'error': '请求参数错误'})
        except OSError:
            self.reply(500, {'error': '本机文件或进程不可用'})

    do_GET = do_HEAD = do_POST = handle_request


def create_server(batch, port, public=PUBLIC):
    httpd = ThreadingHTTPServer(('127.0.0.1', port), Handler)
    httpd.api = Station(batch, public)
    return httpd


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--batch', type=Path, default=DEFAULT)
    parser.add_argument('--port', type=int, default=8765)
    args = parser.parse_args()
    with create_server(args.batch, args.port) as server:
        print(f'http://127.0.0.1:{server.server_port}/', flush=True)
        server.serve_forever()
