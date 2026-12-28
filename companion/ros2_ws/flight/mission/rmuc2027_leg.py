"""航段切换、航向和轨迹参考。"""
import math
import numpy as np
from mission.rmuc2027_guidance import AttitudeMission as GazeboMission
from navigation.rmuc2027_track import wrap


STATIC_TURN = (1.85,5.2)


class LegGuidance(GazeboMission):
    def leg(self, t, index):
        self.inside = None
        self.course = None
        self.turning = True
        self.holdAngle = False
        if index < 0:
            # 拦截点到 P01 段沿用原有 Tag 对准、近地控制和自动上锁。
            self.started = t
            self.dockDetour = self.dockTurnReady = False
            self.dockTurnUntil = None
            if self.restored is None:
                self.restored, self.headingAtSwitch = t, 0.
            self.goal = self.home.copy()
            if self.dockHeight is not None and not self.finalLeg and self.rtlAt is None:
                self.cruise = self.dockHeight
                self.record(t,'dock_height',round(self.cruise-self.base_z,3))
            if self.surveyDirect and self.rtlAt is None:
                self.finalLeg = True
            self.targetZ = self.cruise
            self.change(t, 'home')
            return
        self.index = index
        self.dockSpeed = None
        point = self.points[index]
        self.goal = self.xy[index].copy()
        self.targetZ = self.base_z + point["h"]
        if self.returning:
            self.speed = min(2.3 if 'observe' in self.plan else 1.52, self.points[index+1]["speed"])
            if self.surveyThrough and self.rtlAt is None and index==0:
                self.targetZ = self.dockHeight
            self.origin = self.xy[index+1]
        else:
            self.speed = point["speed"]
            self.origin = self.xy[index-1] if index else self.home
        self.segment = self.goal-self.origin
        self.length = np.linalg.norm(self.segment)
        self.leg_limit = 18. + 2.*self.length/self.speed + point["hold"]
        super().change(t, 'back_entry' if self.returning else 'out', str(index+1))

    def slewYaw(self, t, target):
        dt = min(.12, max(0., t-self.lastTurn))
        self.lastTurn = t
        error = wrap(target-self.commandYaw)
        rate, accel = (3.15,11.5) if self.moving else STATIC_TURN
        if self.coldRoute:
            rate,accel = (2.35,8.) if self.fault is None else (3.05,10.5)
        if 'observe' in self.plan and self.stage in ('out','back_entry') and not self.holdAngle:
            rate, accel = 2.45, 8.
        if self.stage=='home' and self.holdAngle:
            # 机库上方转向时，近处目标在相邻前视帧内移动最快。
            if 'observe' in self.plan:
                rate = 1.25
            elif self.coldRoute:
                rate,accel = 2.02,7.5
            elif self.crossing:
                rate, accel = (1.72, 6.0) if self.customBoxes else (2.02, 7.5)
        desired = np.clip((7.0 if self.moving or self.coldRoute else 4.5)*error, -rate, rate)
        self.turnRate += np.clip(desired-self.turnRate, -accel*dt, accel*dt)
        step = dt*self.turnRate
        if abs(step) >= abs(error) and step*error >= 0.:
            step, self.turnRate = error, 0.
        self.commandYaw += step
        return self.commandYaw

    def canProbeDeparture(self, t, nav):
        # 指定朝向的停点可能把前视视差耗尽。仅在原航段起点附近沿已对准的航向取视差。
        # 双视角重定位后的折返也可能缺视差。仅在地图仍锁定、更新新鲜时沿用 0.32 m/s 探测。
        confirmed = (getattr(self,'coldStart',False) and (self.overlap or self.coldRoute) and self.restored is not None
                     and self.crossChecked and nav.locked and t-nav.lastFix<.24 and t-nav.lastAlt<.12)
        # 首次离台或折返时仅靠转动缺少视差，仍需刚更新的地图或库顶标签。
        starting = (self.coldRoute and self.fault is None and t-nav.lastAlt<.12
                    and (t-nav.lastFix<.24 or t-nav.lastTag<.12))
        return ((starting or ((self.customBoxes or confirmed) and self.index>0))
                and self.stage=='out' and self.speed>1.8
                and self.rtlAt is None and (self.fault is None or self.restored is not None)
                and not self.turning and not self.holdAngle and self.course is not None
                and abs(wrap(self.course-nav.yaw))<.16 and self.egoRef is None
                and self.bypass is None and not self.tofBrake and nav.locked
                and .30<t-self.since<3. and t-nav.lastVio>.125
                and (t-nav.lastCoupled<3.5 or (starting and t-nav.lastTag<.12))
                and (t-nav.lastFix<.38 or (starting and t-nav.lastTag<.12)) and t-nav.lastAlt<.15 and t-nav.lastFlow<.12
                and np.linalg.norm(nav.pos[:2]-self.origin)<.48 and np.linalg.norm(nav.vel[:2])<.45)

    def trimProbe(self, t, nav):
        # 复核完成后在原扫描角容差内小幅对正，避免从探测过渡到航段时二次制动。
        target = 0.
        if (self.overlap and self.stage=='probe' and self.crossChecked and self.mapReadyAt is not None
                and self.resetAt is not None and not self.backtrack and self.scanRetry is None
                and self.rtlAt is None and not self.tofBrake and self.egoRef is self.bypass is None
                and t-nav.lastFlow<.12 and t-nav.lastAlt<.12 and t-nav.lastFix<.32):
            delta = self.goal-nav.pos[:2]
            error = wrap(math.atan2(delta[1],delta[0])-self.scanYaw-self.sweep)
            if self.confirm>=3 and t-nav.lastFix<.24 and np.linalg.norm(delta)>.12 and .29<abs(error)<.45:
                target = math.copysign(.06,error)
            else:
                target = self.probeTrim
        step = .18*min(.06,max(0.,t-self.lastTurn))
        self.probeTrim += float(np.clip(target-self.probeTrim,-step,step))

    def canContinueProbe(self, t, nav):
        # 完成双视角复核后沿原探测方向续飞。转向偏差超过普通航段阈值仍须刹停。
        if not (getattr(self,'coldStart',False) and self.overlap and self.stage=='out'
                and self.turning and not self.backtrack and self.index+1==self.inject
                and self.restored is not None and 0 <= t-self.restored < .85
                and self.course is not None and abs(wrap(nav.yaw-self.course))<.35
                and self.rtlAt is None and not self.tofBrake and self.bypass is None
                and self.egoRef is None and nav.locked and t-nav.lastFlow<.12 and t-nav.lastAlt<.15
                and t-max(nav.lastCoupled,nav.lastFix)<.32):
            return False
        delta = self.goal-nav.pos[:2]
        d = np.linalg.norm(delta)
        return d>.40 and nav.vel[:2]@delta>.10*d

    def bridgeAllowed(self, t, nav):
        # 转向场边后前视视差很小。只允许刚复核的位置支撑短程光流推进。
        return ((self.customBoxes or (self.coldRoute and self.crossChecked and t-nav.lastFix<.24))
                and self.stage=='out' and self.fault is not None
                and self.restored is not None and self.index+1==self.inject
                and 0 <= t-self.restored < 6. and nav.locked and self.rtlAt is None
                and self.egoRef is None and self.bypass is None and not self.tofBrake
                and np.linalg.norm(self.goal-nav.pos[:2])<2.25
                and np.linalg.norm(nav.vel[:2])<.8
                and t-nav.lastFlow<.12 and t-nav.lastAlt<.15
                and t-max(nav.lastFix,nav.lastCoupled)<4.5)

    def control(self, t, nav, *, up):
        self.shortBridge = self.bridgeAllowed(t, nav) and t-nav.lastVio>.125
        if self.lastYaw and t > self.lastYaw[0]:
            rate = wrap(nav.yaw-self.lastYaw[1])/(t-self.lastYaw[0])
            self.yawRate += .55*(rate-self.yawRate)
        self.lastYaw = t, nav.yaw
        self.yawFeed = None
        if self.stage == 'stabilize':
            return self.controller.track(t, nav, None, np.r_[nav.pos[:2], self.targetZ],
                                         self.scanYaw, None, 'stabilize', self.dockZ,
                                         mission=self, cap=0., up=up)
        if self.stage == 'attack':
            return self.attackControl(t, nav, up=up)
        if self.crossing and self.egoRef is not None:
            # 加速度由估计桨盘法向和阻力计算，按速度方向变化率给 PX4 前馈。
            v = nav.vel[:2]
            a = 9.81*up[:2]-1.2*v
            speed = np.linalg.norm(v)
            if speed>.23:
                rate = (v[0]*a[1]-v[1]*a[0]) / max(.18, v@v)
                aim = v+.06*a
                if aim@v>0:
                    self.egoAim = aim
                    self.yawFeed = float(np.clip(rate,-2.15,2.15))
            else:
                if np.linalg.norm(self.egoAim)>.10:
                    self.yawFeed = 0.
        elif self.egoRef is not None and np.linalg.norm(nav.vel[:2]) > .35:
            # 曲线换轨瞬间以估计速度为主，补偿约 0.3 s 的转向响应。
            projected = nav.vel[:2]+.30*(9.81*up[:2]-1.2*nav.vel[:2])
            if projected@self.egoAim>0.:
                self.egoAim = .66*projected+.34*self.egoAim
        self.guidance(nav)
        self.arrivalYaw = self.dockCapture = False
        if self.customBoxes and self.stage=='home' and self.finalLeg:
            # 绕行样条仍可能有终速。P01 下视锁定后交回位置环，测距制动仍优先。
            d = np.linalg.norm(self.home-nav.pos[:2])
            self.dockCapture = d<.43 and t-nav.lastTag<.12 and t-nav.lastAlt<.14
            if self.dockCapture:
                self.dockSpeed = .42
        if self.customBoxes and self.stage=='out' and self.rtlAt is None and not self.returning:
            d = np.linalg.norm(self.goal-nav.pos[:2])
            dock = self.index+1==len(self.points) and np.linalg.norm(self.goal-self.home)<.01
            self.dockCapture = dock and d<.43 and t-nav.lastTag<.12 and t-nav.lastAlt<.14
            self.arrivalYaw = (self.points[self.index].get('yaw') is not None
                               and self.egoRef is None and self.bypass is None and not self.tofBrake
                               and d<.2 and np.linalg.norm(nav.vel[:2])<.29)
            if self.dockCapture and self.points[self.index].get('yaw') is None and d<.17 and (
                    np.linalg.norm(nav.vel[:2])<.23 and not self.tofBrake and self.bypass is None):
                self.arrivalYaw = True
                self.yawFeed = None
        self.departProbe = self.canProbeDeparture(t,nav)
        self.continueProbe = self.canContinueProbe(t,nav)
        if self.stage=='probe' and getattr(self,'coldStart',False):
            self.trimProbe(t,nav)
        # 返航转向末段保持小幅平移，保留单目视差。受相同的测距和速度上限约束。
        self.returnCreep = (self.crossing and self.stage=='home' and self.finalLeg and self.turning
                            and self.rtlAt is None and not self.tofBrake and self.course is not None
                            and np.linalg.norm(nav.pos[:2]-self.home)>1.35
                            and abs(wrap(nav.yaw-self.course))<1.25)
        if self.surveyGap and self.surveyGap.blocked:
            # 断流时在观察高度制动，避免折返爬升撞上静止初始化的垂速门槛。
            target = self.targetZ
            try:
                self.targetZ = self.base_z+self.points[-1]['h']
                return super().control(t, nav, up=up)
            finally:
                self.targetZ = target
        return super().control(t, nav, up=up)

    def guidance(self, nav):
        # 平移阶段只读导航估计。新段先原地转向，停稳后才能执行指定的到点朝向。
        if self.stage not in ('out', 'back_entry', 'home'):
            return
        target = self.approach if self.stage == 'home' and not self.finalLeg else self.goal
        delta = (target if self.bypass is None else self.bypass)-nav.pos[:2]
        d = np.linalg.norm(delta)
        speed = np.linalg.norm(nav.vel[:2])
        if self.rtlAt is not None and not self.returning:
            return
        if self.fault is not None and self.restored is None and not self.flowBypass:
            return
        if self.egoRef is not None:
            self.turning = False
            if np.linalg.norm(self.egoAim) > .13:
                self.course = math.atan2(self.egoAim[1],self.egoAim[0])
            return
        if (self.moving or self.coldRoute or self.directReturn) and self.stage == 'home' and self.finalLeg:
            self.dockSpeed = min(1.85, .39+1.58*max(0.,d-.66))
        if self.surveyDirect and self.rtlAt is None and self.stage == 'home' and self.finalLeg:
            self.dockSpeed = min(1.3, .46+1.08*max(0.,d-.48))
        if self.stage == 'home' and self.finalLeg and self.bypass is None and (
                (d <= .10 and speed <= .16) or ((self.moving or self.coldRoute or self.surveyThrough) and d < .23 and speed < .38)):
            self.holdAngle = True
        if self.holdAngle:
            self.turning = False
            return
        if d > .20 or self.course is None:
            if d > .10:
                self.course = math.atan2(delta[1],delta[0])
            else:
                self.course = nav.yaw
        if self.turning:
            angle, cmd, rate = (.19,.10,.90) if self.moving or self.coldRoute else (.075,.055,.22)
            if 'observe' in self.plan:
                angle, cmd, rate = .13,.08,.48
            self.turning = (d>.10 and (abs(wrap(nav.yaw-self.course)) > angle
                                      or abs(wrap(self.commandYaw-self.course)) > cmd
                                      or abs(self.yawRate) > rate))
        elif d > .4 and abs(wrap(nav.yaw-self.course)) > .35:
            self.turning = True

    def reference(self, t):
        if self.stage in ('out','back_entry'):
            target, cap = self.goal, self.speed
            if self.dockSpeed is not None:
                cap = min(cap, self.dockSpeed)
            if self.restored is not None:
                cap = min(cap, .36+1.10*(t-self.restored))
        else:
            target,cap,heading = super().reference(t)
            if self.stage in ('brake','settle','probe'):
                if self.stage == 'brake':
                    heading = self.scanYaw
                elif self.stage=='probe' and getattr(self,'coldStart',False):
                    heading += self.probeTrim
                elif self.coldRoute and getattr(self,'activeHeading',None) is not None:
                    heading -= np.clip(.13*self.yawRate,-.23,.23)
                if self.shockActive and self.stage == 'settle' and self.activeHeading is None:
                    # 退离台阶前保持原航向，避免大偏航率下斜距反复换面。
                    dt = np.clip(t-self.lastTurn,0.,.06)
                    turn = 0. if self.retreating else np.clip(wrap(heading-self.commandYaw),-dt,dt)
                    heading = self.commandYaw + turn
                self.commandYaw = heading
                self.turnRate, self.lastTurn = 0., t
                if (self.moving or getattr(self,'coldStart',False) or getattr(self,'waitForMap',False)) and self.stage=='probe':
                    # 探测阶段仍需保持双视角基线。侧向取视差时限制横移速度。
                    return target, min(cap,.285 if self.crossing else .34), heading
                if self.shockActive and self.stage == 'settle' and self.firstFrame is None:
                    return target, min(cap,.32), heading
                return target, min(cap,.16), heading
            if self.stage in ('align','descend'):
                return target,cap,self.slewYaw(t,self.homeYaw)
            if self.stage != 'home':
                return target,cap,heading
        if (self.moving or self.coldRoute or self.surveyDirect or self.directReturn) and self.stage=='home' and self.finalLeg and self.dockSpeed is not None:
            cap = self.dockSpeed
        heading = self.commandYaw if self.course is None else self.course
        if self.arrivalYaw:
            yaw = self.points[self.index].get('yaw')
            heading = self.homeYaw if yaw is None else math.radians(yaw)
        if self.holdAngle:
            heading = self.homeYaw if self.stage=='home' else math.radians(self.points[self.index]['yaw'])
            cap = min(cap,.18)
            if np.linalg.norm(self.goal-self.home) <= .01 and not self.aligned:
                target = self.home+self.turnOffset
        if self.surveyGap and self.surveyGap.blocked:
            # 断流时只允许转向，以当前光流速度制动，测距仍闭环。
            cap = 0.
        if self.turning or (self.rtlAt is not None and not self.returning):
            cap = 0.
            if self.returnCreep:
                nearCourse = self.course is not None and abs(wrap(self.course-self.commandYaw)) < .32
                cap = .28 if nearCourse and not self.customBoxes else .20
            elif getattr(self,'continueProbe',False):
                cap = min(self.speed,.36)
        if self.returnScan is not None:
            cap = 0.
        if self.bypass is not None:
            target = self.bypass
        if self.speedGuard is not None:
            cap = min(cap, self.speedGuard)
        if self.yawFeed is not None:
            self.commandYaw = heading
            self.lastTurn, self.turnRate = t, self.yawFeed
            return target, cap, heading
        damp = (.055 if self.crossing else .14) if self.moving or self.coldRoute else .19
        command = self.slewYaw(t,heading) - np.clip(damp*self.yawRate, -.30, .30)
        return target, cap, command
