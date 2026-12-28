"""按曝光时刻融合图像与地图，保留失锁重试所需的历史观测。"""
from collections import deque
import numpy as np
from scipy.spatial.transform import Rotation
from perception import rmuc2027_downward as downward
from control.rmuc2027_flight_core import BRIDGING
from navigation.rmuc2027_recovery import Navigator, limit
from navigation.rmuc2027_relock import relock
from navigation.rmuc2027_track import validFix, relockEvidence, wrap, radiansPose, competingYaw


def slope(history, t):
    # 只取过去的定高观测。地形边缘或测距跳变时推迟初始化。
    points = np.array([(a-t, b) for a, b in history if 0 <= t-a <= .45])
    if len(points)<8 or points[-1,0]-points[0,0]<.30 or points[-1,0]<-.06:
        return None
    x,y = points.T
    x = x-x.mean()
    v = x @ (y-y.mean()) / (x @ x)
    if np.sqrt(np.mean((y-y.mean()-v*x)**2)) >= .02:
        return None
    return float(v)


class TimedNavigator(Navigator):
    def __init__(self, terrain, edges, *, anchor=None):
        super().__init__(terrain, edges, anchor=anchor)
        self.shift = np.zeros(4)
        self.altitudes = deque(maxlen=48)
        self.epoch = 0
        self.diff = None

    def applyDelta(self, delta):
        super().applyDelta(delta)
        self.shift += delta

    def snapshot(self, t, attitude):
        return t, self.pose(attitude), self.vel.copy(), self.shift.copy(), self.lastTag

    def accept(self, t, capture, state):
        # 用采集时刻的状态检验增量。对齐期间的地图修正只加一次。
        stamp, pose, vel, shift, tag = capture
        if t-stamp>.16 or state['epoch']!=self.epoch or stamp!=state['t']:
            return False
        change = self.shift-shift
        p, v, yaw, lastTag = self.pos, self.vel, self.yaw, self.lastTag
        origin = pose[:3]+change[:3]
        self.pos, self.vel = origin.copy(), vel.copy()
        self.yaw, self.lastTag = wrap(pose[3]+change[3]), tag
        if state['fresh'] and self.prev is not None and stamp>self.prev[0]:
            inc = radiansPose(state)[:3]-self.prev[1][:3]
            rot = Rotation.from_euler('z',self.ref[3]-self.local[3])
            self.diff = float(np.linalg.norm(rot.apply(inc)/(stamp-self.prev[0])-vel))
        self.processVio(stamp,state)
        self.pos, self.vel = p+(self.pos-origin), v+(self.vel-vel)
        self.yaw, self.lastTag = yaw, lastTag
        return True


def search(edges, gray, prior):
    if hasattr(edges, 'forImage'):
        edges = edges.forImage(gray)
    result = relock(edges,gray,prior)
    if result['ok'] and competingYaw(edges,gray,result['pose']):
        result.update(ok=False, reason='ambiguous')
    return result


def retryVelocity(t, nav, mission):
    # 每次注入最多两次补救。已看到 Tag、缺少独立约束或仍有可信更新时不重启。
    # 横穿任务末点减速时还有平移视差，等转头再启动会错过这段基线。
    early = (mission.stage=='out' and getattr(mission,'overlap',False)
             and mission.index==len(mission.points)-1 and mission.restored is not None
             and mission.rtlAt is None and not mission.turning and nav.locked
             and mission.egoRef is None and mission.bypass is None and not mission.tofBrake
             and np.linalg.norm(mission.goal-nav.pos[:2])<.50
             and .20<=np.linalg.norm(nav.vel[:2])<=1.)
    if ((not early and mission.stage not in ('probe','home','back_entry')) or mission.resetAt is None
            or not mission.crossChecked or nav.epoch>=3 or t-nav.lastTag<.50
            or t-mission.resetAt<1.65 or t-nav.lastCoupled<.65
            or t-nav.lastFlow>.08 or t-nav.lastAlt>.08 or t-nav.lastFix>.21):
        return None
    if mission.stage=='probe' and (t-mission.since>8.5 or mission.confirm<3):
        return None
    vz = slope(nav.altitudes,t)
    if vz is None or abs(vz)>.20 or np.linalg.norm(nav.vel)>1.4:
        return None
    velocity = nav.vel.copy()
    velocity[2] = vz
    return velocity


def retrySeed(t, nav, mission, attitude, velocity):
    locked = nav.locked
    nav.reset()
    nav.locked = locked
    nav.epoch += 1
    mission.resetAt = t
    mission.status.append([t,'retry_epoch',str(nav.epoch)])
    if mission.stage=='probe':
        # 首次启动的基线已用尽，沿原探测段反向移动，不向地图写入 VIO 位姿。
        mission.goal = mission.probe.copy()
        mission.confirm = 0
    return Rotation.from_euler('z',nav.yawOffset).as_matrix() @ attitude, velocity


def rangeGeometry(airframe, obs, attitude):
    """用估计姿态将斜距换算到光流镜头、质心和机脚，各自以水平地面为参考。"""
    distance = obs['distance']
    up = attitude[2]
    if airframe.name == '340g' or not np.isfinite(distance):
        return distance * up[2], distance
    lever = airframe.sensors['range']
    height = distance*up[2] - up@lever
    if obs['velocity_flu'] is not None:
        flow_depth = (height + up@airframe.sensors['flow']) / up[2] if up[2]>.65 else np.nan
        if .08 < flow_depth < 8.:
            obs['velocity_flu'] = downward.measureVelocity(obs['flow'], obs['gyro'], flow_depth, airframe.sensors['flow'])
        else:
            obs['velocity_flu'], obs['quality'] = None, 0
    # Mission 的 55 mm 接地判据是旧测距镜头到停机板的距离，按相同的 SIH 触地平面净空换算。
    return height, height + airframe.foot_z - airframe.clearance + 0.0023983





def seedAfterLoss(t, mission, nav, attitude):
    if (mission.stage not in ('settle','probe') or t-nav.lastFlow>.08
            or t-nav.lastAlt>.08 or np.linalg.norm(nav.vel)>.22):
        return None
    vz = slope(nav.altitudes,t)
    if vz is None or abs(vz)>.16:
        return None
    mission.resetAt = t
    mission.status.append([t,'new_epoch',''])
    nav.epoch += 1
    velocity = nav.vel.copy()
    velocity[2] = vz
    return Rotation.from_euler('z',nav.yawOffset).as_matrix() @ attitude, velocity


class MovingMap:
    def __init__(self, pool, edges, events):
        self.pool, self.edges, self.events = pool,edges,events
        self.job = None
        self.firstYaw = None
        self.matched = False
        self.begin = -10.
        self.narrowNext = False
        self.shockPair = None
        self.recheckFault = None

    movingCandidate = False
    firstCorrection = None
    consistentViews = False

    deckPrior = None
    deckStamp = -100.

    def legFix(self, gray, prior, wide):
        from navigation.rmuc2027_deck_anchor import estimateDeck
        fix = self.edges.register(gray,prior,wide,rangeAided=True)
        return fix,estimateDeck(gray,prior)

    @staticmethod
    def edgeDelta(fix, sinceExposure, flowAided):
        mixed = min(fix.markings,fix.structure)>=45 and fix.residual<.80
        delta = fix.update-sinceExposure
        delta[3] = wrap(delta[3])
        delta *= .46 if mixed else .21
        delta[:2] = limit(delta[:2],.025 if mixed else .014)
        if flowAided:
            # 转弯时相邻帧可能反复配到同一条错误边缘。仅衰减平移，保留航向校正。
            weight = np.clip((fix.residual-.60)/.12,0.,1.)
            delta[:2] *= 1.-.92*weight
        return delta

    def deckDelta(self, stamp, match, shift, current):
        # 在同一个里程计坐标系比较连续两帧，不重复加上已提交的位移。
        if match is None or not np.isfinite(match[0]).all() or not .67<=match[1]<=1.:
            self.deckPrior = None
            return None
        candidate = shift[:2]+match[0]
        previous = self.deckPrior
        self.deckPrior = stamp,candidate
        if previous is None or not 0<stamp-previous[0]<=.34:
            return None
        if np.linalg.norm(candidate-previous[1])>.075:
            return None
        residual = (.72*candidate+.28*previous[1])-current[:2]
        if np.linalg.norm(residual)>.39:
            return None
        self.deckStamp = stamp
        if np.linalg.norm(residual)<.04:
            return None
        return np.r_[limit(.68*residual,.072),0.,0.]

    def shockCorrection(self, stamp, fix, shift):
        # 两帧独立曝光估得同一小偏移时，先做有限修正。该帧不计入重启确认。
        previous, self.shockPair = self.shockPair, None
        if (not validFix(fix) or fix.residual >= .65 or fix.sigma >= .03
                or min(fix.markings,fix.structure) < 45 or np.linalg.norm(fix.update[:3]) >= .09
                or abs(fix.update[3]) >= .018):
            return False
        candidate = fix.update + shift
        self.shockPair = stamp, candidate
        if not previous or not 0 < stamp-previous[0] <= .16:
            return False
        diff = candidate-previous[1]
        return np.linalg.norm(diff[:3]) < .025 and abs(wrap(diff[3])) < .004

    def confirmationDelta(self, update, sinceExposure):
        # 局部配准的先验来自曝光时刻。扣掉等待图像和计算期间已生效的地图修正。
        residual = update-sinceExposure
        residual[3] = wrap(residual[3])
        # 两次全局搜索一致时，同一视角连续五帧合用一次局部修正的权重。
        return residual*(.12 if self.consistentViews else .60)

    def scanDirection(self, mission, prior, *, colors=None):
        # 仅用制动目标与地图估算水平视场内两类边缘的数量。遮挡和实际匹配仍由检索验证。
        from perception.rmuc2027_edge_fit import project
        pose = np.array([*mission.hold, prior[2], mission.scanYaw, 0., 0.])
        support = []
        for sign in (1., -1.):
            pose[3] = mission.scanYaw + sign*abs(mission.sweep)
            uv, _, _, z, length = project(self.edges.world, self.edges.direction, pose)
            inside = ((z > .45) & (z < 14.9) & (length > 12) &
                      ((uv > 3) & (uv < [636, 476])).all(axis=1))
            marks = np.count_nonzero(self.edges.kind[self.edges.ids[inside]])
            total = min(marks, int(inside.sum())-marks)
            if colors is not None:
                # 盲解需用红蓝标线排除中心对称解。没有足够彩色标线的视角降权。
                colored = np.count_nonzero(inside & ((colors==1) | (colors==2)))
                total = min(total, 12*colored)
            support.append(total)
        if getattr(mission,'customBoxes',False) and max(support)<400:
            # 靠近边界时 45° 的第二视角可能仍只有墙。向场内扫，留足独立标线。
            mission.extraSweep = 2.45
        return -1. if support[1] > support[0] else 1.

    def send(self, t, capture, gray, mission, nav):
        stamp,prior,_,shift,_ = capture
        if self.job or not 0<=t-stamp<=.16:
            return
        check = mission.stage in BRIDGING
        active = mission.stage in ('takeoff','entry','out','back_entry','home','attack')
        if active and mission.fault is not None and mission.restored is None:
            return
        if not check and not active:
            return
        second = (check and self.matched
                  and not mission.crossChecked and abs(wrap(prior[3]-self.firstYaw))>=.44)
        if (second and getattr(mission,'customBoxes',False) and mission.extraSweep>1.8
                and abs(wrap(prior[3]-mission.scanYaw-mission.sweep))>.32):
            return
        if check and mission.scanRetry is not None:
            # 静态搜索可在转向途中曝光，局部配准仍要等转到目标方向。
            movingScan = (getattr(mission,'waitForMap',False) and not mission.crossChecked
                          and not getattr(mission,'shockActive',False))
            if abs(wrap(prior[3]-mission.scanYaw-mission.sweep))>(.24 if movingScan else .10):
                return
        full = check and (not self.matched or second)
        if check and getattr(mission,'shockActive',False) and mission.firstFrame is None:
            if (mission.retreating or mission.stage != 'settle' or abs(wrap(prior[3]-mission.scanYaw)) > .15
                    or np.linalg.norm(nav.vel) > .18):
                return
        if check and (stamp<mission.scanAt or t-nav.lastAlt>.12 or t-nav.lastFlow>.12):
            return
        wide = (check or mission.stage=='attack'
                or (mission.stage=='home' and t-nav.lastFix>.70
                    and t-nav.lastTag>.25 and np.linalg.norm(nav.vel[:2])<.8))
        # 宽配准超时后只缩小下一帧搜索半径。两次独立盲解必须与相对运动一致。
        if (self.narrowNext and check and not full and getattr(mission,'coldStart',False)
                and mission.crossChecked and self.consistentViews):
            wide = False
        self.narrowNext = False
        if not check and stamp-self.begin<.16:
            return
        self.begin = stamp
        if full:
            if mission.firstFrame is None:
                mission.firstFrame = stamp
                if hasattr(mission, 'plan'):
                    mission.scanSign = self.scanDirection(mission, prior)
                    mission.status.append([t,'scan_deg',round(float(np.degrees(mission.sweep)), 1)])
                mission.status.append([t,'search_sent',str(stamp)])
            future = self.pool.submit(search,self.edges,gray,prior)
        else:
            if (not check and getattr(mission,'customBoxes',False)
                    and mission.stage in ('out','back_entry','home') and nav.locked
                    and t-nav.lastAlt<.12 and t-nav.lastFlow<.12 and t-nav.lastTag>.20):
                future = self.pool.submit(self.legFix,gray,prior,wide)
            else:
                future = self.pool.submit(self.edges.register,gray,prior,wide,rangeAided=t-nav.lastAlt<.12)
        if check and not full and getattr(mission,'waitForMap',False):
            mission.pendingFix = stamp
        self.job = future,capture,full,second,wide,check

    def poll(self, t, mission, nav):
        if self.job is None or not self.job[0].done():
            return
        future,capture,full,second,wide,check = self.job
        self.job = None
        stamp,prior,_,shift,_ = capture
        age = t-stamp
        localCheck = check and not full and getattr(mission,'waitForMap',False)
        if localCheck:
            mission.pendingFix = None
        result = future.result()
        if (not 0<=age<=(1.85 if full else .24)
                or (check and mission.stage not in BRIDGING)
                or mission.stage in ('align','descend','touch','cut','complete','abort')
                or (mission.fault is not None and stamp<=mission.fault)
                or (check and (t-nav.lastFlow>.16 or t-nav.lastAlt>.16))):
            self.narrowNext = bool(check and wide and not full and age>.24
                                   and getattr(mission,'coldStart',False))
            if localCheck:
                mission.confirm = 0
            self.events.append(dict(t=t,stamp=stamp,stage='late',reason='expired'))
            return
        before = nav.pos[:2].copy()
        # 机库上方已有下视定位。前视只校正航向，避免移动保持点后又被 Tag 拉回。
        tagAnchor = (check and getattr(mission,'waitForMap',False) and not getattr(mission,'shockActive',False)
                     and 0<=t-nav.lastTag<.12 and capture[4] is not None and 0<=stamp-capture[4]<.12)
        if full:
            self.events.append(dict(t=t,stamp=stamp,stage='search',reason=result['reason'],
                               second=second, support=int(result['support']),residual=result['residual']))
            mission.confirm = 0
            if not result['ok'] and result['reason']=='ambiguous':
                # 检索返回时机体可能已转过一个视角。每次断流最多用当前朝向补查一次。
                target = mission.scanYaw + mission.sweep
                if (second and mission.stage == 'settle' and getattr(mission, 'waitForMap', False)
                        and not getattr(mission, 'shockActive', False) and self.recheckFault != mission.fault
                        and abs(wrap(nav.yaw-prior[3])) >= .24
                        and abs(wrap(nav.yaw-self.firstYaw)) >= .44
                        and abs(wrap(nav.yaw-target)) <= .24):
                    self.recheckFault = mission.fault
                    mission.status.append([t, 'scan_recheck', str(stamp)])
                elif second or abs(wrap(prior[3]-target))<.16:
                    mission.retryScan(t)
            if result['ok']:
                # 将采集帧的残差叠加到当前推算位置，不覆盖刹车期间的位移。
                delta = result['pose'][:4]-prior[:4]-(nav.shift-shift)
                delta[3] = wrap(delta[3])
                if t-nav.lastAlt<.12:
                    delta[2] = 0.
                # 刹车时的首解只确定视角。第二次全局检索仍从光流推算的位置出发。
                if not self.matched:
                    self.movingCandidate = (hasattr(mission,'plan') or getattr(mission,'moving',False)
                                            or mission.stop is None or stamp<mission.stop)
                    self.events[-1]['proposal_only'] = self.movingCandidate
                self.events[-1]['innovation'] = delta.tolist()
                if second and self.movingCandidate and np.linalg.norm(delta[:2]) > .18:
                    self.events[-1]['reason'] = 'flow_disagreement'
                    if getattr(mission,'waitForMap',False):
                        mission.retryScan(t)
                    return
                if not self.matched and self.movingCandidate:
                    self.firstCorrection = delta.copy()
                verifyPrior = False
                if second and self.firstCorrection is not None:
                    difference = delta-self.firstCorrection
                    self.consistentViews = bool(np.linalg.norm(difference[:2])<.06 and abs(wrap(difference[3]))<.02)
                    self.events[-1]['consistent_views'] = self.consistentViews
                    if getattr(mission,'waitForMap',False) and not self.consistentViews:
                        # 制动帧可能误匹配。次解贴近光流推算时保留原位姿，等局部连续配准。
                        if np.linalg.norm(delta[:2])<.075 and abs(delta[3])<.02:
                            # reason 保留检索器对独立视角的判定，位姿是否写入单独记录。
                            self.events[-1].update(proposal_only=True, verification='flow_prior')
                            verifyPrior = True
                        else:
                            self.events[-1]['reason'] = 'view_disagreement'
                            mission.retryScan(t)
                            return
                if (second or not self.movingCandidate) and not verifyPrior:
                    if tagAnchor:
                        delta[:3] = 0.
                    nav.applyDelta(delta)
                if not self.matched:
                    self.firstYaw = wrap(result['pose'][3])
                    mission.status.append([t,'first_view',str(stamp)])
                    # 首个解若出现在转弯中段，继续转动以保留第二个独立视角。
                    turn = mission.scanSign*wrap(self.firstYaw-mission.scanYaw)
                    if getattr(mission,'waitForMap',False) and abs(mission.sweep)>np.pi:
                        turn %= 2*np.pi
                    cap = 2*np.pi if getattr(mission,'waitForMap',False) else 2.23
                    mission.extraSweep = max(mission.extraSweep, min(cap,turn+.63))
                self.matched = True
                if second:
                    mission.crossChecked=True
                    if getattr(mission, 'shockActive', False) or getattr(mission,'waitForMap',False):
                        if not verifyPrior:
                            nav.verifiedPoseAt = t
                        from navigation.rmuc2027_cold_flight import rankViews
                        mission.activeHeading = mission.scanYaw+mission.sweep
                        mission.refineAt = mission.viewSince = t
                        mission.viewJob = self.pool.submit(rankViews,self.edges,nav.pos.copy(),mission.activeHeading)
                    mission.status.append([t,'second_view',str(stamp)])
        else:
            anchored = isinstance(result,tuple)
            fix,board = result if anchored else (result,None)
            nav.fix = fix
            valid = validFix(fix)
            correction = None
            resumed = (mission.stage in ('out','back_entry') and getattr(mission,'waitForMap',False)
                       and nav.locked and nav.recoveredVio)
            if resumed:
                # 重锁后转弯时，连续弱配准的同向偏差会积累到下一航点。
                valid = valid and relockEvidence(fix)
            if anchored and nav.locked and t-nav.lastAlt<.12 and t-nav.lastFlow<.12 and t-nav.lastTag>.20:
                correction = self.deckDelta(stamp,board,shift,nav.shift)
            if anchored and (t-nav.lastTag<=.20 or (stamp-self.deckStamp<.30 and correction is None)):
                valid = False
            # 靠近机库时，拒绝只有单类边缘支持的修正。
            if check and mission.crossChecked and getattr(mission,'customBoxes',False):
                valid = (valid and min(fix.markings,fix.structure)>=45 and fix.residual<.78
                         and np.linalg.norm(fix.update[:2])<.09 and abs(fix.update[3])<.012)
            if (check and not mission.crossChecked) or mission.stage=='home':
                valid = valid and relockEvidence(fix)
            if check and self.movingCandidate and not mission.crossChecked:
                valid = False
            confirming = check and mission.crossChecked and self.movingCandidate
            if (confirming and getattr(mission,'activeHeading',None) is not None
                    and (mission.stage=='settle' or getattr(mission,'waitForMap',False))):
                # 几何退化时不能反复把同一视角的偏差积分进光流坐标。
                valid = (valid and stamp>=mission.scanAt
                         and abs(wrap(prior[3]-mission.scanYaw-mission.sweep))<.09)
                paired = (valid and (mission.mapReadyAt is None or getattr(mission,'waitForMap',False))
                          and self.shockCorrection(stamp,fix,shift))
                if (paired and getattr(mission,'waitForMap',False)
                        and not getattr(mission,'coldStart',False) and mission.mapReadyAt is None):
                    mission.pairedScan = mission.scanAt
                valid = valid and (relockEvidence(fix) or paired)
            if correction is not None:
                valid = True
                delta = correction
            elif valid:
                if confirming:
                    delta = self.confirmationDelta(fix.update,nav.shift-shift)
                elif anchored or resumed:
                    flowAided = nav.locked and t-nav.lastFlow<.12 and t-nav.lastAlt<.12
                    delta = self.edgeDelta(fix,nav.shift-shift,flowAided)
                else:
                    delta = fix.update*(.60 if wide else .46)
            if valid:
                if t-nav.lastAlt<.12:
                    delta[2] = 0.
                if tagAnchor:
                    delta[:3] = 0.
                nav.applyDelta(delta)
                nav.lastFix = stamp
                nav.goodFix += 1
            if check:
                ok = self.matched and valid and relockEvidence(fix)
                mission.confirm = mission.confirm+1 if ok else 0
                if mission.crossChecked and mission.confirm==3 and mission.mapReadyAt is None:
                    mission.mapReadyAt = t
                    mission.status.append([t,'map_ready',''])
            self.events.append(dict(t=t,stamp=stamp,stage=mission.stage,reason=fix.reason,
                              valid=bool(valid),n=int(fix.count),marks=int(fix.markings),
                              source='front_deck' if correction is not None else 'edges',
                              deck_score=None if board is None else float(board[1]),
                              deck_xy=None if board is None else board[0].tolist(),
                              rms=float(fix.residual),sigma=float(fix.sigma),
                              applied=delta.tolist() if valid else None,
                              delta=None if fix.update is None else fix.update.tolist()))
        if check:
            mission.goal += nav.pos[:2]-before
