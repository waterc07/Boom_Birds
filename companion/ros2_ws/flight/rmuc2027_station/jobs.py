"""本机航次目录、文件锁与仿真子进程。"""
import datetime
import fcntl
import json
import os
import stat
from pathlib import Path
import re
import secrets
import subprocess
import threading


from rmuc2027_station.records import (
    deck_overlay, events, overlay_labels, plate_boxes, read_rows, read_text,
    regular, score, track_sample,
)


PUBLIC = Path(__file__).resolve().parent / 'public'
WAYPOINT_SCRIPT = Path(__file__).resolve().with_name('fly_plan.sh')
PLANS = {f'{prefix}{n}': (group, scores)
         for prefix, group, scores in [('F', 'high', 'high_scores'), ('E', 'release', 'base_scores')]
         for n in range(1, 7)}
LIVE = re.compile(r'live-[0-9]{8}-[0-9]{6}-([EF][1-6]|WP)-[a-f0-9]{8}')
IMAGE = re.compile(r'(?:(front|down|tracks|tags|plates)_([0-9]{4,7})\.jpg|(flow|vectors|tof)_([0-9]{4,7})\.png)')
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

    def start(self, source, mission=None, *, waypointScript=WAYPOINT_SCRIPT):
        if mission is None:
            if not isinstance(source, str) or source not in PLANS:
                raise ValueError
            script = self.batch/'reproduce.sh'
        else:
            source, script = 'WP', waypointScript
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
