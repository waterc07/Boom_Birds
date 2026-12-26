"""进近点、回库净空和返航航段选择。"""
import math
import numpy as np
from mission.rmuc2027_plan import MIN_AGL


class ReturnPath:
    def planApproach(self, field):
        from mission.rmuc2027_plan import HOME, _obstruction
        # 场地净空接口使用地图的相对高度基准，导航高度以当前机位为准。
        base = self.base_z-HOME[2]
        h = self.points[0]['h']
        start = (*self.xy[0], base+h)
        end = (*self.home, base+h)
        self.returnField = field
        if field is not None:
            last = (*self.xy[-1], base+self.points[-1]['h'])
            self.directReturn = _obstruction(field,last,end) is None


        def bearing(deg):
            yaw = self.homeYaw+math.radians(deg)
            return np.array([math.cos(yaw), math.sin(yaw)])

        if field is not None:
            # 仅在板边余量较小时沿机头前方选净空更大的一侧转向。
            margin = field.margin(np.r_[self.home,self.cruise],0.,False)
            if margin < .09:
                for angle in (0.,-45.,45.):
                    offset = .05*bearing(angle)
                    xy = self.home+offset
                    room = field.margin(np.r_[xy,self.cruise],0.,False)
                    if room > margin and _obstruction(field,end,(*xy,end[2])) is None:
                        self.turnOffset, margin = offset, room
        if math.dist(start, end) >= 1.8:
            for angle in (0.,-20.,10.,-40.,-60.):
                via = (*(self.home+1.25*bearing(angle)),end[2])
                if (_obstruction(field, start, via) is None and
                        _obstruction(field, via, end) is None):
                    self.approach = np.array(via[:2])
                    break
        if h < .40 and math.dist(start, end) > .55:
            # 低空返航在台阶边缘看不全标签。只抬高已核验的 W1 到 P01 进近段。
            high = base+.46
            top = (*start[:2], high)
            mid = (*self.approach, high)
            dock = (*self.home, high)
            if all(_obstruction(field,a,b) is None for a,b in (
                    (start,top),(top,mid),(mid,dock),(start,mid),(dock,end))):
                self.dockHeight = self.base_z+.46
                self.surveyDirect = ('observe' in self.plan and all(_obstruction(field,a,dock) is None
                                                                   for a in (start,top)))
                if self.surveyDirect and len(self.xy)==2:
                    # 检查从低位爬升到 W1 上方的整个走廊，以及 W1 前 40 cm 切向回库的两条边。
                    p = self.xy[1]
                    q = self.xy[0]+.4*(p-self.xy[0])/max(np.linalg.norm(p-self.xy[0]),.4)
                    self.surveyThrough = all(_obstruction(field,u,v) is None for u,v in (
                        ((*p,base+self.points[1]['h']),top),((*q,high),dock),((*p,high),top)))

    def scanReturn(self, pos):
        # 高度独立收敛。检查整条升降带，覆盖网格间隙和扫描期间 2 cm 的漂移。
        from mission.rmuc2027_plan import HOME, MIN_AGL, _groundGap
        bottom,top = min(pos[2]-.02,self.cruise),max(pos[2]+.02,self.cruise)
        if bottom < HOME[2]+MIN_AGL-1.e-8:
            # 低于机库通道时保留原先核过的爬升和进近段。
            yield False
            return
        length = np.linalg.norm(pos[:2]-self.home)
        nx = max(1,math.ceil(length/.035))
        nz = max(1,math.ceil((top-bottom)/.03))
        levels = np.linspace(bottom,top,nz+1)
        guard = .5*math.hypot(length/nx,(top-bottom)/nz)
        # 水平走廊终点固定在 P01，起点误差沿航段线性缩小。
        for i,point in enumerate(np.linspace(pos,(*self.home,self.cruise),nx+1)):
            drift = .02*(1.-max(0,i-.5)/nx)
            for z in levels:
                point[2] = z
                margin = self.returnField.margin(point,guard+drift,False)
                if not margin>0. or (z==bottom and margin<.09 and hasattr(self.returnField,'nearby')
                        and _groundGap(self.returnField,point)<MIN_AGL+.02):
                    yield False
                    return
                yield None
        yield True

    def startReturn(self, t, index, nav=None):
        if self.returnField is not None and nav is not None and not self.finalLeg:
            clear = self.clearReturn(t,nav)
            if clear is None and self.stage=='out':
                return
            self.returnScan = None
            self.directReturn = bool(clear)
            if self.directReturn:
                self.homeTimeout = max(self.homeTimeout,9.+np.linalg.norm(nav.pos[:2]-self.home)/.9)
                self.finalLeg, index = True, -1
                self.record(t,'rtl_direct')
            else:
                self.record(t,'rtl_fallback')
        elif self.directReturn and self.rtlAt is None:
            self.finalLeg, index = True, -1
        if self.rtlAt is not None and self.rtlBrake is None:
            self.record(t, 'rtl_start')
        self.returning = True
        if self.returnField is None and self.crossing and self.rtlAt is not None and index<0:
            # 起飞段若提前返回，进近点可能仍在移动障碍一侧。
            self.finalLeg = True
        self.record(t, 'wp_return')
        self.leg(t, index)
