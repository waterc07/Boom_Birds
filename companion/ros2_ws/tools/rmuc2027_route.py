"""地面站导出和机载离线入口的任务包。只描述任务，不含设备地址或解锁指令。"""
SCHEMA = 'boom-birds.route.v1'
UC_FIELDS = ('name','points','team','tmf_size','radar_board','observe','observe_side','editable')
MODES = ('waypoints','moving','crossing','manual')


def guidanceMode(plan):
    if plan.get('manual'):
        return 'manual'
    if plan.get('crossing'):
        return 'crossing'
    return 'moving' if plan.get('moving') else 'waypoints'


def readRoute(package):
    if not isinstance(package,dict) or package.get('schema')!=SCHEMA:
        raise ValueError('unknown route schema')
    terrain = package.get('terrain')
    mission = package.get('mission')
    if not isinstance(mission,dict) or set(package)-{'terrain','mission','requirements','schema','guidance'}:
        raise ValueError('invalid route package')
    if terrain=='flat':
        from rmuc2027_station.flat_plan import validate
        if 'guidance' in package:
            raise ValueError('unexpected UC guidance')
        return terrain,validate(mission)
    if terrain!='27uc' or set(mission)-set(UC_FIELDS):
        raise ValueError('invalid UC route')
    mode = package.get('guidance','waypoints')
    if mode not in MODES or mission.get('team') not in ('blue','red') or mission.get('tmf_size') not in (16,32):
        raise ValueError('invalid UC guidance')
    return terrain,dict(mission,guidance=mode)
