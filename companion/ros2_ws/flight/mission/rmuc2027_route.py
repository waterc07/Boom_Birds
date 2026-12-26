"""地面站导出和机载离线入口的任务包。只描述任务，不含设备地址或解锁指令。"""
SCHEMA = 'boom-birds.route.v1'
UC_FIELDS = ('name','points','team','tmf_size','radar_board','observe','observe_side','attack','editable')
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
        from mission.rmuc2027_flat_plan import validate
        if 'guidance' in package:
            raise ValueError('unexpected UC guidance')
        return terrain,validate(mission)
    if terrain!='27uc' or set(mission)-set(UC_FIELDS):
        raise ValueError('invalid UC route')
    if (type(mission.get('tmf_size')) is not int or type(mission.get('radar_board',False)) is not bool
            or type(mission.get('attack',False)) is not bool):
        raise ValueError('invalid UC options')
    mode = package.get('guidance','waypoints')
    if mode not in MODES or mission.get('team') not in ('blue','red') or mission.get('tmf_size') not in (16,32):
        raise ValueError('invalid UC guidance')
    return terrain,dict(mission,guidance=mode,radar_board=True)


def routePackage(terrain, plan):
    """plan 先经过场地校验。只导出任务参数和导引方式。"""
    if terrain == 'flat':
        return dict(schema=SCHEMA, terrain=terrain, mission=plan)
    if terrain != '27uc':
        raise ValueError('unknown terrain')
    route = {key: plan[key] for key in UC_FIELDS if key in plan}
    route['radar_board'] = True
    route.setdefault('team', 'blue')
    route.setdefault('tmf_size', 32)
    return dict(schema=SCHEMA, terrain=terrain, mission=route, guidance=guidanceMode(plan))


def waypointOptions(plan, *, experiment=None):
    """两端从同一导引方式还原状态机参数。试验参数只能由仿真进程单独提供。"""
    mode = plan.get('guidance', 'waypoints')
    if mode not in MODES:
        raise ValueError('invalid UC guidance')
    if type(plan.get('attack', False)) is not bool or (plan.get('attack') and experiment is None):
        raise ValueError('attack requires the simulator')
    if 'observe' in plan:
        side = 'red' if plan.get('team', 'blue') == 'blue' else 'blue'
        if plan['observe'] not in ('base', 'outpost') or plan.get('observe_side', side) != side:
            raise ValueError('invalid observation site')
    route = {key: plan[key] for key in UC_FIELDS if key in plan}
    route.update(moving=mode != 'waypoints', crossing=mode in ('crossing', 'manual'),
                 manual=mode == 'manual', fault=0, gap=0.)
    if experiment is not None:
        route.update(fault=experiment['fault'], gap=experiment['gap'])
    return route
