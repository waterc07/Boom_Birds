"""Gazebo 试验端：扰动伴随机 IMU，并模拟振动期间前视图像不可用。"""
from dataclasses import replace

import numpy as np


class Vibration:
    def __init__(self, writer):
        self.writer = writer
        writer.writerow(('stamp','ax_original','ax_input','dropped_frames'))
        self.start = None
        self.logged = -np.inf

    def apply(self, data, stage, front):
        if self.start is None and stage == 'out':
            self.start = data.stamp + 2.8
        if self.start is None or not self.start <= data.stamp < self.start + .42:
            return data
        imu = np.array(data.imu[-200:], dtype=float, copy=True)
        mask = (imu[:,0] >= self.start) & (imu[:,0] <= data.stamp)
        wave = 24*np.sin(2*np.pi*60*(imu[mask,0]-self.start))
        original = imu[mask,4].copy()
        imu[mask,4] += wave
        with front.lock:
            count = len(front.queue)
            front.queue.clear()
        for row, before in zip(imu[mask], original):
            if row[0] > self.logged:
                self.writer.writerow((row[0],before,row[4],count))
                count = 0
                self.logged = row[0]
        return replace(data, imu=imu)
