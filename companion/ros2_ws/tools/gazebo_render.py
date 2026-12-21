"""WSLg 下的 Gazebo 8 机载传感器渲染选项。"""

from pathlib import Path
import subprocess
from xml.etree.ElementTree import SubElement

D3D_CORE = Path("/usr/lib/wsl/lib/libd3d12core.so")
BOOST_THREAD = Path("/usr/lib/x86_64-linux-gnu/libboost_thread.so.1.83.0")
OGRE_PLUGIN = Path("/usr/lib/x86_64-linux-gnu/gz-rendering-8/engine-plugins/libgz-rendering-ogre.so")
GRID = 5


def nvidiaAvailable(env):
    if not env.get("DISPLAY") or not all(p.exists() for p in (
            Path("/dev/dxg"), D3D_CORE, BOOST_THREAD, OGRE_PLUGIN)):
        return False
    try:
        result = subprocess.run(["/usr/lib/wsl/lib/nvidia-smi", "-L"], capture_output=True,
                                text=True, timeout=4)
    except (OSError, subprocess.TimeoutExpired):
        return False
    return result.returncode == 0 and "NVIDIA" in result.stdout


def selectRenderer(args, env):
    defaultScene = args.scene == "rmuc2027" and args.airframe == "175g"
    if args.renderer == "wsl-nvidia":
        if not defaultScene:
            raise ValueError("wsl-nvidia requires --airframe 175g --scene rmuc2027")
        if not nvidiaAvailable(env):
            raise ValueError("wsl-nvidia requires WSLg, NVIDIA, D3D12, Boost.Thread 1.83 and Gazebo 8 Ogre")
        return "wsl-nvidia"
    # 独立导出保留单束传感器。旧工具直接读取 SDF，不会启动中心射线转发。
    software = env.get("LIBGL_ALWAYS_SOFTWARE", "").lower() in ("1", "yes", "true", "on")
    if (args.renderer == "auto" and defaultScene and not args.generate_only and not software
            and env.get("GALLIUM_DRIVER", "d3d12") == "d3d12" and nvidiaAvailable(env)):
        return "wsl-nvidia"
    return "ogre2"


def gazeboEnv(env, renderer):
    child = env.copy()
    if renderer == "wsl-nvidia":
        child.pop("LIBGL_ALWAYS_SOFTWARE", None)
        child.update(GALLIUM_DRIVER="d3d12", MESA_D3D12_DEFAULT_ADAPTER_NAME="NVIDIA",
                     QT_QPA_PLATFORM="xcb")
    if (child.get("GALLIUM_DRIVER", "d3d12") == "d3d12" and child.get("DISPLAY")
            and not child.get("LIBGL_ALWAYS_SOFTWARE") and D3D_CORE.exists() and BOOST_THREAD.exists()):
        # 渲染插件先卸载，线程清理回调仍会进入这两个库。只在 Gazebo 子进程保留引用。
        libs = [str(D3D_CORE), str(BOOST_THREAD), child.get("LD_PRELOAD", "")]
        child["LD_PRELOAD"] = ":".join(filter(None, libs))
    return child


def configureSensors(model):
    # Ogre 对 1×1 GPU lidar 始终返回近裁剪面。用小视场奇数网格保留光轴上的采样。
    sensor = model.find("./link/sensor[@name='down_range']")
    topic = sensor.find("topic")
    topic.text = topic.text.removesuffix("_raw") + "_grid"
    for axis in ("horizontal", "vertical"):
        scan = sensor.find(f"lidar/scan/{axis}")
        scan.find("samples").text = str(GRID)
        scan.find("min_angle").text = "-0.003"
        scan.find("max_angle").text = "0.003"
    image = model.find("./link/sensor[@name='flow_camera']/camera/image")
    if image.find("anti_aliasing") is None:
        SubElement(image, "anti_aliasing").text = "0"


def centerRay(scan):
    if scan.count != GRID or scan.vertical_count != GRID or len(scan.ranges) != GRID * GRID:
        raise ValueError("unexpected downward range grid")
    center = GRID * GRID // 2
    scan.ranges[:] = [scan.ranges[center]]
    scan.intensities[:] = list(scan.intensities[center:center+1])
    scan.count = scan.vertical_count = 1
    scan.angle_min = scan.angle_max = scan.angle_step = 0.
    scan.vertical_angle_min = scan.vertical_angle_max = scan.vertical_angle_step = 0.


def configurePacing(world):
    # 1.5 是补回短时延迟的速度上限。RealtimePacer 逐步对齐 1×，不改物理步长。
    drive = world.find("./model/plugin[@name='boom_birds::FieldDrive']")
    if drive is None:
        raise ValueError("WSLg real-time mode requires the dynamic RMUC2027 field")
    world.find("physics/real_time_factor").text = "1.5"
    SubElement(world, "plugin", name="boom_birds::RealtimePacer", filename=drive.get("filename"))
