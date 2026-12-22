"""雷达防护板的打印、渲染、识别共用尺寸。场内正视，水平向右、竖直向上，单位 m。"""
from dataclasses import dataclass
import json
import math
from pathlib import Path

import numpy as np

PANELS = np.array([-1., 1.])
SIZE = (1.120, .320)
CORNER = .012
RADIUS = .090
DOTS = np.array([[-1.400,.05], [-1.135,-.05], [-.865,.05], [-.600,.05],
                 [.600,-.05], [.935,.05], [1.400,-.05]])
UP = np.array([0.,0.,1.])
DESIGN = 'BB-R7-1120-v1'


@dataclass(frozen=True)
class Board:
    team: str
    center: np.ndarray
    right: np.ndarray
    normal: np.ndarray
    deckZ: float
    source: str

    def world(self, points=DOTS):
        return self.center+points[:,:1]*self.right+points[:,1:]*UP


def loadBoard(path, team, *, requireSurvey=False):
    """配置给出平台面中心和板面印刷中心。红蓝侧独立标定，不能把另一侧坐标当成测量值。"""
    cfg = json.loads(Path(path).read_text(encoding='utf-8'))
    if team not in ('blue','red') or cfg.get('design') != DESIGN or team not in cfg:
        raise ValueError('radar board design or team mismatch')
    row = cfg[team]
    source = row['source']
    if source not in ('simulation','surveyed') or (requireSurvey and source!='surveyed'):
        raise ValueError('survey the installed radar panels first')
    center = np.asarray(row['face_center_m'],float)
    deck = np.asarray(row['platform_center_m'],float)
    yaw = math.radians(row['inward_deg'])
    if (center.shape!=(3,) or deck.shape!=(3,) or not np.isfinite([center,deck]).all()
            or not math.isfinite(yaw)):
        raise ValueError('invalid radar survey')
    normal = np.array([math.cos(yaw),math.sin(yaw),0.])
    right = np.cross(UP,normal)
    offset = center-deck
    if ((1 if team=='blue' else -1)*center[0]<14 or normal@(-center)<12
            or abs(offset@right)+max(abs(PANELS))+SIZE[0]/2>1.70
            or abs(offset@normal)+.003>.58
            or offset[2]+SIZE[1]/2>1.50 or offset[2]-SIZE[1]/2<=1.10):
        raise ValueError('wrong side, orientation, platform footprint or panel height')
    return Board(team,center,right,normal,float(deck[2]),source)
