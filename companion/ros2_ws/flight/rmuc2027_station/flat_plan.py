"""空地网页预演。仅生成仿真任务时写入场景。"""
import json
import secrets
import sys
from pathlib import Path

if not __package__:
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from mission.rmuc2027_flat_plan import fields, number, point, validate, preview, world, local


def generate(batch,request):
    fields(request,['mission'],['returnAt'])
    result=preview(request['mission'],request.get('returnAt'))
    from simulation.worlds.flat_world import buildWorld
    key=secrets.token_hex(12)
    out=batch/'flat-runs'/key
    out.mkdir(parents=True)
    buildWorld(result['mission'],out)
    (out/'plan.json').write_text(json.dumps(request,ensure_ascii=False,indent=2))
    return dict(result,id=key)
