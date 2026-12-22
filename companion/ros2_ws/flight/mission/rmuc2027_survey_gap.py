"""固定观测任务的 Gazebo 断流试验。相机、地图、下视与测高始终工作。"""
import math
import numpy as np


class SurveyGap:
    def __init__(self, duration, record):
        self.duration = float(duration)
        if not .25 <= self.duration <= 3.:
            raise ValueError('BB_SURVEY_GAP_S must be in [0.25,3.0]')
        self.record = record
        self.begin = self.reset = self.first = self.ready = self.relocked = None

    @property
    def blocked(self):
        return self.begin is not None and self.reset is None

    def start(self, t, nav):
        self.begin = t
        self.previous = nav.epoch
        locked = nav.locked
        nav.reset()
        nav.locked = locked
        self.record(t,'survey_gap_begin',[self.duration,self.previous])

    def reseed(self, t, capture, nav, vz):
        stamp,_,velocity = capture[:3]
        if (not self.blocked or stamp < self.begin+self.duration or not 0 <= t-stamp <= .16
                or t-nav.lastFlow > .08 or t-nav.lastAlt > .08
                or vz is None or not math.isfinite(vz) or abs(vz) > .16
                or not np.isfinite(velocity).all() or np.linalg.norm(velocity[:2]) > .22):
            return None
        self.reset = t
        nav.epoch += 1
        self.record(t,'survey_gap_reset',[nav.epoch,stamp])
        return np.r_[velocity[:2],vz]

    def check(self, t, nav, state):
        if self.reset is None or self.relocked is not None:
            return
        if not state or state['epoch']!=nav.epoch or not state['fresh']:
            return
        if self.first is None:
            self.first = t
            self.record(t,'survey_gap_first',state['t'])
        if not (nav.vioReady and nav.streak>=3 and self.reset<nav.lastCoupled<=t
                and t-nav.lastCoupled<=.25):
            return
        if self.ready is None:
            self.ready = t
            self.record(t,'survey_gap_ready',[nav.epoch,nav.streak,nav.lastCoupled])
        anchor = max(nav.lastFix,nav.lastTag)
        if (nav.locked and self.begin<anchor<=t and t-anchor<.35
                and t-nav.lastFlow<.12 and t-nav.lastAlt<.12):
            self.relocked = t
            self.record(t,'survey_gap_relocked',['tag' if nav.lastTag>=nav.lastFix else 'map',anchor])
