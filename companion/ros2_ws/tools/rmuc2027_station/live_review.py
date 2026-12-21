"""仅用于 27UC 固定观测任务的上位机画面。没有返给控制器的接口。"""
from concurrent.futures import ThreadPoolExecutor
from hashlib import sha256
import json
import time

import cv2

from .panel_view import detect


def annotate(image, objects):
    output = image.copy()
    for obj in objects:
        x,y,w,h = obj['box']
        # 框线留在小板外缘，原图仍可单独查看。
        color = (80,225,253) if obj['kind']=='base' else (154,250,50)
        cv2.rectangle(output,(x-1,y-1),(x+w,y+h),color,1)
        label = 'BASE' if obj['kind']=='base' else 'OUTPOST'
        if obj.get('side') in ('blue','red'):
            label = obj['side'].upper()+' '+label
        top = y-9 if y>24 else y+h+19
        size = cv2.getTextSize(label,cv2.FONT_HERSHEY_SIMPLEX,.46,1)[0][0]
        left = max(0,min(x-2,output.shape[1]-size-10))
        cv2.rectangle(output,(left,top-14),(left+size+9,top+4),(26,30,30),-1)
        cv2.putText(output,label,(left+4,top),cv2.FONT_HERSHEY_SIMPLEX,.46,color,1,cv2.LINE_AA)
    return output


class ScreenReview:
    """与左目回放同频。上一帧仍在处理就丢帧，不在 VIO 线程排队。"""
    def __init__(self, folder):
        self.folder = folder
        mission = folder/'mission.json'
        self.side = 'red'
        if mission.is_file():
            plan = json.loads(mission.read_text())
            self.side = plan.get('observe_side')
            if (plan.get('team','blue'),self.side) not in (('red','blue'),('blue','red')):
                raise ValueError('unexpected inspection side')
        self.pending = None
        self.dropped = 0
        self.errors = 0

    def __enter__(self):
        self.stream = (self.folder/'plates.jsonl').open('x',buffering=1)
        self.worker = ThreadPoolExecutor(max_workers=1,thread_name_prefix='station-photo')
        return self

    def submit(self, path, stamp, bgr):
        if self.pending and not self.pending.done():
            self.dropped += 1
            return
        self.pending = self.worker.submit(self._review,path,float(stamp),bgr,time.monotonic_ns())

    def _review(self, path, stamp, bgr, submitted):
        try:
            frame = int(path.stem.split('_')[-1])
            if bgr.shape!=(480,640,3):
                raise ValueError('unexpected left image')
            before = time.monotonic_ns()
            objects = detect(bgr,self.side)
            after = time.monotonic_ns()
            ready, encoded = cv2.imencode('.jpg',annotate(bgr,objects))
            if not ready:
                raise OSError('overlay encode')
            dest = self.folder/f'plates_{frame:04d}.jpg'
            tmp = dest.with_suffix('.partial')
            tmp.write_bytes(encoded)
            tmp.replace(dest)
            info = dict(frame=frame,stamp=stamp,detections=objects,submit_ns=submitted,
                        inference_ms=round((after-before)/1e6,3),photo=sha256(path.read_bytes()).hexdigest(),
                        overlay=sha256(encoded).hexdigest(),ready_ns=time.monotonic_ns())
            self.stream.write(json.dumps(info,separators=(',',':'),allow_nan=False)+'\n')
        except Exception as exc:
            self.errors += 1
            if self.errors==1:
                print('station review',type(exc).__name__,str(exc)[:140],flush=True)

    def __exit__(self,*args):
        self.worker.shutdown(wait=True)
        self.stream.close()
        (self.folder/'plates.json').write_text(json.dumps(dict(dropped=self.dropped,errors=self.errors)))

