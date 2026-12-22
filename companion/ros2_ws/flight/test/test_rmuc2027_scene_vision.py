"""静态地图、动态机构及前视场外模型。使用临时 SDF 和本机 g++。"""
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from simulation import rmuc2027_front_render as front
from perception import rmuc2027_scene_vision as scene


@pytest.fixture(scope='module')
def libraries(tmp_path_factory):
    folder = tmp_path_factory.mktemp('scene-vision')
    libs = []
    for name in ('rmuc2027_raymap', 'rmuc2027_fast_front'):
        lib = folder/(name+'.so')
        src = Path(__file__).resolve().parents[1]/'native'/(name+'.cpp')
        subprocess.run(['g++', '-O2', '-fPIC', '-pthread', '-shared', '-std=c++17',
                        str(src), '-o', str(lib)], check=True)
        libs.append(lib)
    return libs


def panel(tmp_path, x, name):
    path = tmp_path/(name+'.stl')
    faces = np.zeros(2, dtype=front.STL)
    pts = np.array([[x,y,z] for y,z in [(-1,-1),(1,-1),(1,1),(-1,1)]])
    faces['tri'] = pts[[[0,1,2],[2,3,0]]]
    path.write_bytes(bytes(80)+len(faces).to_bytes(4, 'little')+faces.tobytes())
    return (f'<visual name="{name}"><geometry><mesh><uri>{path.as_uri()}</uri></mesh></geometry>'
            '<material><diffuse>.9 .1 .1 1</diffuse></material></visual>')


@pytest.fixture
def world(tmp_path, monkeypatch):
    pvc = tmp_path/'pvc.obj'
    pvc.write_text('v 4 -2 -2\nv 4 2 -2\nv 4 2 2\nv 4 -2 2\nf 1 2 3\nf 1 3 4\n')
    terrain = ('<model name="rmuc2027_terrain"><static>true</static><link>'
               f'<visual name="pvc_dark"><geometry><mesh><uri>{pvc}</uri></mesh></geometry>'
               '</visual></link></model>')
    model = ('<model name="rmuc_energy"><pose>9 0 0 0 0 0</pose><link name="moving">'
             + panel(tmp_path,0,'rotor') + '</link></model>')
    venue = ('<model name="rmuc2027_venue"><static>true</static><link>'
             +panel(tmp_path,-2,'back')+'</link></model>')
    (tmp_path/'world.sdf').write_text('<sdf><world>'+model+terrain+'</world></sdf>')
    legacy = tmp_path/'old.sdf'
    legacy.write_text('<sdf><world>'+venue+'</world></sdf>')
    monkeypatch.setattr(scene, 'SDF', legacy)
    return tmp_path


def test_venue_kept_and_rgb_movers_available(world, libraries):
    mesh, cam = scene.loadScene(*libraries, world)
    assert (mesh.count, mesh.pvcCount, cam.count) == (2,2,4)
    backward = cam.render(-front.LEVER, np.diag([-1.,-1.,1.]))
    r,g,_ = backward[243,325]
    assert r>g
    cam.setMovers([[1.,0.,0.]],[[.4,.4,.4]])
    image = cam.render(-front.LEVER,np.eye(3))
    assert image[243,325,0] > image[243,325,1]


def test_only_sensor_sees_dynamic_part(world, libraries):
    mesh, cam = scene.loadScene(libraries[0], None, world)
    assert cam is None
    roots = np.broadcast_to([0.,0.,0.],(2,3))
    rays = np.array([[1.,0.,0.],[1.,.2,0.]])
    assert mesh.trace(roots,rays)[1].all()
    pos = np.array([2.,0.,0.])
    mesh.setPoses({'rmuc_energy':(pos,[0.,0.,0.,1.])})
    pos[0] = 6.
    dist, pvc = mesh.trace(roots,rays)
    np.testing.assert_allclose(dist,2.)
    assert not pvc.any()
    assert mesh.static.trace(roots,rays)[1].all()
    mesh.setPoses({'rmuc_energy':(pos,np.eye(3))})
    assert mesh.trace(roots,rays)[1].all()
    mesh.setPoses({})
    assert mesh.trace(roots,rays)[1].all()
    with pytest.raises(ValueError):
        mesh.setPoses({'rmuc_energy':(pos,-np.eye(3))})


def test_rotated_packet_culling_matches_unculled(world, libraries):
    mesh,_ = scene.loadScene(libraries[0],None,world)
    rotor = mesh.parts['rmuc_energy']
    rng = np.random.default_rng(123)
    for i in range(60):
        p = rng.uniform([.5,-2.,-2.],[6.,2.,2.])
        rot = Rotation.random(random_state=rng).as_matrix()
        mesh.setPoses({'rmuc_energy':(p,rot)})
        o = rng.normal(0.,.01,(45,3)) if i%2 else np.zeros((45,3))
        rays = p-o+rng.normal(0.,.2,(45,3))
        rays[::3,2] = 0.
        rays /= np.linalg.norm(rays,axis=1)[:,None]
        old,pvc = mesh.static.trace(o,rays)
        local,_ = rotor.trace((o-p)@rot,rays@rot)
        actual,mask = mesh.trace(o,rays)
        np.testing.assert_allclose(actual,np.minimum(old,local),atol=1.e-9)
        np.testing.assert_equal(mask,pvc & (old<=local))
