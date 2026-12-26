"""本机 27UC 仿真台。回放既有航次，复飞固定计划或校验通过的航点任务。"""
import argparse
import hmac
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import re
import shutil
import socket
import sys
from urllib.parse import unquote, urlsplit


sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from config.runtime import resource
from mission.rmuc2027_route import routePackage
from mission import rmuc2027_plan as mission_plan
from rmuc2027_station import flat_jobs, flat_plan
from rmuc2027_station.jobs import PUBLIC, WAYPOINT_SCRIPT, IMAGE, LIVE, PLANS, Station
from rmuc2027_station.records import (
    TEXT, scalar, regular, read_text, track_sample, overlay_labels, plate_boxes,
    deck_overlay, read_rows, score, events,
)


DEFAULT = resource('vision')
TYPES = {'.html': 'text/html; charset=utf-8', '.css': 'text/css', '.js': 'text/javascript',
         '.mjs': 'text/javascript', '.json': 'application/json', '.bin': 'application/octet-stream',
         '.jpg': 'image/jpeg', '.jpeg': 'image/jpeg', '.webp': 'image/webp', '.png': 'image/png',
         '.svg': 'image/svg+xml', '.ico': 'image/x-icon', '.glb': 'model/gltf-binary',
         '.sdf': 'application/octet-stream', '.woff2': 'font/woff2'}


def normalize_mission(value):
    return dict(mission_plan.validate_plan(value),radar_board=True)


def offline_route(obj):
    flat_plan.fields(obj,['mission','terrain'])
    terrain = obj['terrain']
    requirements = ['须复核实测起飞点、机体标定和航线净空。']
    if terrain == 'flat':
        plan = flat_plan.preview(obj['mission'])['mission']
        requirements.append('空地坐标系，航点高度相对地面。训练板和雷达位置须与实测一致。')
    elif terrain == '27uc':
        plan = normalize_mission(obj['mission'])
        if plan.get('attack'):
            raise ValueError('撞击任务仅限仿真，不能导出为机载航线')
        requirements.append('27UC 坐标系，航点高度相对 P01。')
        if plan.get('fault') or plan.get('moving') or plan.get('obstacle'):
            requirements.append('已排除仿真故障注入和模拟障碍物。')
        if plan.get('radar_board'):
            requirements.append('己方雷达双板必需，须提供实测安装位姿。')
        requirements.extend(mission_plan.terrain_warnings(plan))
    else:
        raise ValueError('未知场地')
    result = routePackage(terrain, plan)
    result['requirements'] = requirements
    return result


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
                    mission['radar_board'] = True
                    warnings = mission_plan.terrain_warnings(mission)
                    return self.reply(200, {'mission': mission, 'warnings': warnings, 'inserted': inserted})
                mission = normalize_mission(obj['mission'])
            except ValueError as exc:
                return self.reply(400, {'error': str(exc)})
            return self.reply(202, api.start('WP', mission, waypointScript=WAYPOINT_SCRIPT))
        flat=re.fullmatch(r'/api/flat/([0-9a-f]{24})/(world\.sdf|live|front\.jpg)',path)
        if flat:
            root=flat_jobs.directory(api,flat[1])
            if flat[2]=='live':
                return self.reply(200,flat_jobs.live(root))
            return self.file(root/flat[2])
        if path == '/speed.html':
            return self.file(resource('heading', dataRoot=api.batch.parent)/'replay.html')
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
