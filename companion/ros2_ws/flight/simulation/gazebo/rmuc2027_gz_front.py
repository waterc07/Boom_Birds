"""Gazebo 左目 RGB。在控制循环内只取不晚于当前 IMU 的新图。"""
import csv
import json
import os
from pathlib import Path

import numpy as np


from navigation.rmuc2027_navigation import FrontInput, atExposure


class FrontStream(FrontInput):
    def __init__(self, node, stack, folder):
        from gz.msgs10.image_pb2 import Image
        super().__init__()
        self.folder = folder
        self.log = csv.writer(stack.enter_context((folder/'rgb.csv').open('x')))
        self.log.writerow(['frame','stamp','control','age','snapshot'])
        if not node.subscribe(Image,'/aircraft_175g/left/image',self.receive):
            raise RuntimeError('Gazebo left RGB subscription')
        stack.callback(self.close)
        plan = folder/'mission.json'
        if plan.is_file() and json.loads(plan.read_text()).get('observe') in ('outpost','base'):
            from evaluation.live_review import ScreenReview
            self.review = stack.enter_context(ScreenReview(folder))

    def receive(self, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nsec*1.e-9
        # protobuf 的 bytes 属性每取一次都会复制整帧。
        pixels = msg.data
        if msg.width!=640 or msg.height!=480 or msg.step!=1920 or len(pixels)!=640*480*3:
            self.invalid += 1
            return
        with self.lock:
            self.queue.append((stamp, pixels))
            self.count += 1

    def close(self):
        (self.folder/'rgb.json').write_text(json.dumps(dict(received=self.count,
           used=self.used,invalid=self.invalid,source='gazebo/left',width=640,height=480)))


def prepare(world, scene, out):
    from simulation.gazebo_render import configurePacing
    from simulation.worlds.rmuc2027_scene_upgrade import upgrade
    details = upgrade(world,scene,out)
    from simulation.worlds.rmuc2027_venue import addFenceCollisions
    venue = world.find("model[@name='rmuc2027_venue']")
    if venue is None:
        from xml.etree import ElementTree as ET
        from simulation.sensors.rmuc2027_front_render import SDF
        venue = ET.parse(SDF).find("world/model[@name='rmuc2027_venue']")
        if venue is None:
            raise ValueError('missing rmuc2027_venue')
        world.append(venue)
        details['venue'] = str(SDF)
    addFenceCollisions(venue)
    # 新场地替换后机体仍沿用飞行台的安装外参和电机。
    model = world.find("model[@name='aircraft_175g']")
    left = model.find("./link/sensor[@name='left']")
    # 贴近库顶起飞，20 Hz 在相邻帧间保留较大的垂直视差。
    plan = json.loads((out/'mission.json').read_text())
    snapshot = out/'radar_board.json'
    if snapshot.is_file() or 'BB_RADAR_BOARD' in os.environ:
        from perception.rmuc2027_radar_board import loadBoard
        from simulation.worlds.rmuc2027_radar_scene import addRadar
        config = snapshot if snapshot.is_file() else Path(os.environ['BB_RADAR_BOARD'])
        if not config.is_absolute():
            raise ValueError('BB_RADAR_BOARD requires an absolute path')
        board = loadBoard(config,plan.get('team','blue'))
        venue = world.find("model[@name='rmuc2027_venue']")
        details['radar'] = addRadar(venue,board,out)
        details['radar']['config'] = str(config)
    rate = 20 if min(p['h'] for p in plan['points'])<.40 else 30
    left.find('update_rate').text = str(rate)
    details['front_hz'] = rate
    camera = left.find('camera')
    camera.find('image/format').text='R8G8B8'
    plugin = world.find("plugin[@name='gz::sim::systems::Sensors']")
    plugin.find('render_engine').text = 'ogre'
    configurePacing(world)
    (out/'scene.json').write_text(json.dumps(details,ensure_ascii=False,indent=2))
    return model
