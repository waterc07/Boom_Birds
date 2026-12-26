"""空地观测和雷达校正。位置、速度和姿态来自曝光时的导航估计。"""
import math
from collections import deque

from navigation.rmuc2027_navigation import atExposure

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from maps.rmuc2027_flat import world
from perception.rmuc2027_radar import RadarAid, detect
from perception.rmuc2027_radar_board import Board


def detectFrame(rgb,pose,team,target,record):
    if rgb.shape != (480,640,3) or rgb.dtype != np.uint8:
        raise ValueError('expected 640x480 RGB8')
    bgr=cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR)
    obs=detect(cv2.cvtColor(rgb,cv2.COLOR_RGB2GRAY),*pose[4:])
    if obs:
        for uv in obs.pixels:
            cv2.circle(bgr,tuple(np.rint(uv).astype(int)),5,(255,75,255),1)
    found=False
    if target:
        # 训练板两侧为同色竖条。两类板尺寸接近，类别由场景指定。
        c=0 if team=='blue' else 2
        a=rgb[:,:,c].astype('i2')
        mask=((a>42)&(a>rgb[:,:,1]*1.6)&(a>rgb[:,:,2-c]*1.6)).astype('u1')
        boxes=[cv2.boundingRect(cnt) for cnt in cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)[0]]
        bars=sorted((x,y,w,h) for x,y,w,h in boxes if h>6 and h>2*w)
        for x,y,w,h in bars:
            for u,v,s,k in bars:
                if .65*h<u-x<1.8*h and abs(y-v)<.28*h and abs(h-k)<.3*h:
                    cv2.rectangle(bgr,(x-3,y-5),(u+s+3,v+k+5),(70,235,180),2)
                    found=True
    if record:
        record(bgr, obs, found)
    return obs, found


class FlatVision:
    def __init__(self, plan, lever, pool, *, surveyedBoard=None, log=None, record=None,
                 simulation=False):
        self.lever = np.asarray(lever, float)
        if self.lever.shape != (3,) or not np.isfinite(self.lever).all():
            raise ValueError('invalid front lever')
        self.pool, self.record = pool, record
        self.team, self.target = plan['team'], plan['target']
        board = plan['radar']
        if not board:
            raise ValueError('missing flat radar survey')
        yaw = math.radians(board['yaw'])
        normal = np.array([math.cos(yaw), math.sin(yaw), 0.])
        if simulation:
            surveyedBoard = Board(self.team, np.array(world(board)), np.cross([0,0,1],normal),
                                  normal, 0., 'simulation')
        elif (surveyedBoard is None or surveyedBoard.team != self.team
              or not np.allclose(surveyedBoard.center, world(board), atol=.001, rtol=0.)
              or not np.allclose(surveyedBoard.normal, normal, atol=.001)):
            raise ValueError('flat radar pose differs from installation survey')
        self.radar = RadarAid(surveyedBoard, self.lever, log, simulation=simulation)
        self.pending = self.lastVisit = None
        self.history = deque(maxlen=128)
        self.stamp = -1.
        self.visible = self.seen = False
        self.longest = self.duration = self.nextImage = 0.

    def update(self, t, flight, attitude, front):
        nav = flight.nav
        if self.pending is not None and self.pending.done():
            obs, self.visible = self.pending.result()
            self.pending = None
            self.seen = obs is not None
            self.radar.fuse(t, self.capture, obs, nav, flight.stage)
            stamp = self.capture[0]
            if flight.stage == 'observe' and self.visible and self.stable and t-stamp < .25:
                if self.lastVisit is None or stamp-self.lastVisit > .35:
                    self.duration = 0.
                else:
                    self.duration += stamp-self.lastVisit
                self.longest = max(self.longest, self.duration)
                self.lastVisit = stamp
            else:
                self.lastVisit = None
                self.duration = 0.
        pose = np.r_[nav.pos, Rotation.from_matrix(attitude).as_euler('ZYX')]
        self.history.append((t, pose, nav.vel.copy(), nav.shift.copy(), -100.))
        if self.pending is None and t >= self.nextImage and front is not None:
            stamp, rgb = front
            if self.history[0][0] <= stamp <= t and self.stamp < stamp and t-stamp < .14:
                self.stamp = stamp
                self.capture = atExposure(self.history, stamp)
                _, pose, velocity, _, _ = self.capture
                rot = Rotation.from_euler('ZYX',pose[3:]).as_matrix()
                self.stable = (self.target is not None and np.linalg.norm(velocity) < .15 and
                               math.dist(pose[:3]+rot@self.lever, world(self.target)) <= 1.)
                self.pending = self.pool.submit(detectFrame, rgb.copy(), pose, self.team,
                                                self.target, self.record)
                self.nextImage = t+.08
        if t-self.stamp > .35:
            self.visible = self.seen = False
        return self.longest
