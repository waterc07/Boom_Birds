from types import SimpleNamespace

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from perception.rmuc2027_edge_fit import EdgeMap, project
from mission.rmuc2027_flight_samples import flight, ROUTES, HOME
from navigation.rmuc2027_track import (canRelock, fromLocal, plausible, poseDelta,
                            relockEvidence, wrap)
from evaluation.rmuc2027_track_score import stat


@pytest.mark.parametrize('route', list(ROUTES))
def test_flight_still_and_return(route):
    t, poses, imu = flight(ROUTES[route], 14)
    assert t[0] == 0 and np.allclose(poses[0, :4], HOME)
    assert np.allclose(poses[0], poses[-1])
    assert np.allclose(imu[:1200].mean(axis=0), [0,0,0,0,0,9.8], atol=.002)
    assert np.linalg.norm(np.diff(poses[:,:3], axis=0), axis=1).max()*300 < 3
    assert abs(poses[:, 4:]).max() < 22


def test_projection_jacobian():
    pose = np.array([-2., 3., 1., .6, .03, -.05])
    points = np.array([[2., 5., 0.], [3., 3., .5]])
    direction = np.array([[0., 1., 0.], [0., 0., 1.]])
    uv, normal, jac, depth, _ = project(points, direction, pose)
    assert min(depth) > 1
    for j in range(4):
        uv2 = project(points, direction, pose + np.eye(6)[j]*1e-6)[0]
        deriv = ((uv2-uv)*normal).sum(axis=1)/1e-6
        assert np.allclose(deriv, jac[:,j], atol=.002)


def test_epoch_change_and_yaw_wrap():
    local = np.array([.3, 7., 1., np.deg2rad(-178.), .03, -.02])
    ref = np.array([3., 2., 2.3, np.deg2rad(177.)])
    assert np.allclose(fromLocal(local, poseDelta(local, ref))[:4], ref)
    assert abs(wrap(ref[3]-local[3]) - np.deg2rad(-5)) < 1e-10


def test_pose_jump():
    p = np.zeros(6)
    assert not plausible(p, p, 0)
    assert not plausible(p, p, .5)
    assert not plausible(p, p+1., .067)
    assert plausible(p, p, .067)


def test_reject_drift_and_loss_in_motion():
    p = np.zeros(6)
    assert canRelock((1.,p),(.8,p),5.,.3)
    assert not canRelock((1.,p),(.8,p),9.,.3)
    assert not canRelock((1.,p),(.8,p),5.,1.)
    assert not canRelock((1.,p),(.8,p+.3),5.,.3)


def test_relock_requires_both_types_and_low_residual():
    f = SimpleNamespace(ok=True, count=120, lines=15, sigma=.01, residual=.5,
                        update=np.zeros(4), markings=60, structure=60)
    assert relockEvidence(f)
    f.residual = .89
    assert not relockEvidence(f)
    f.residual, f.markings = .5, 0
    assert not relockEvidence(f)


def test_blank_image_has_no_fix(tmp_path):
    pts = np.column_stack((np.full(12, 5.), np.linspace(-2,2,12), np.zeros(12)))
    np.savez(tmp_path/'map.npz', a=pts, b=pts+[0.,0.,1.], kind=np.zeros(12))
    mesh = SimpleNamespace(trace=lambda o,d: (np.full(len(o), np.inf), None))
    edgeMap = EdgeMap(tmp_path/'map.npz', mesh)
    assert not edgeMap.register(np.zeros((480,640),np.uint8),np.zeros(6)).ok


def test_no_output_is_not_success():
    arr = np.zeros((20,15))
    assert stat(arr)['coverage'] == 0
    assert stat(arr)['xy95'] is None
    assert stat(arr)['gap'] == 20/15
    arr[5:,9] = 1
    arr[6:,14] = 1
    data = stat(arr)
    assert data['coverage'] == .75 and data['bad'] == 1 and data['good'] == 14

def test_alternate_yaw_veto():
    from navigation.rmuc2027_track import competingYaw

    class Rival:
        def register(self, gray, hypothesis, wide):
            return SimpleNamespace(ok=True, count=180, lines=18, sigma=.01, residual=.5,
                                   update=np.zeros(4), markings=90, structure=90)

    class Consistent:
        def register(self, gray, hypothesis, wide):
            return SimpleNamespace(ok=True, count=180, lines=18, sigma=.01, residual=.5,
                                   update=-hypothesis[:4].copy(), markings=90, structure=90)

    assert competingYaw(Rival(), None, np.zeros(6))
    assert not competingYaw(Consistent(), None, np.zeros(6))


def test_vio_continuity_cutoff(tmp_path):
    from navigation import rmuc2027_track as nav

    (tmp_path/'0').mkdir()
    (tmp_path/'frames.csv').write_text('t,file\n1,a\n1.1,b\n1.2,c\n1.3,d\n2,e\n')
    head = 't,x,y,z,qx,qy,qz,qw,yaw,epoch,initialized\n'
    def row(t):
        return f'{t},0,0,0,0,0,0,1,0,0,1\n'
    (tmp_path/'0/states.csv').write_text(head+row(.2))
    (tmp_path/'poses.csv').write_text(head+row(1)+row(1.1)+row(1.3)+row(2))
    nav.replay(tmp_path, tmp_path, tmp_path/'out', None, np.zeros(4))
    rows = nav.readRows(tmp_path/'out/track.csv')
    assert [int(r['valid']) for r in rows] == [1,1,0,1,0]
    assert np.isnan(float(rows[2]['x']))
    assert rows[-1]['state'] == 'no_reliable_prior'

