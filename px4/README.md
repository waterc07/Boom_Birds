# PX4 开发与固件索引

源码位于 WSL Ubuntu-24.04：`/home/waterc/workspace/PX4-Autopilot`。

在 WSL 终端进入源码：

```bash
cd /home/waterc/workspace/PX4-Autopilot
git status --short
git describe --always --tags
```

2026-09-15 的 `manifests/` 来源清单与 `firmware/` 历史构建产物仅在原 WSL 工作区保留，不再纳入 GitHub 新提交；它们均不是本次新构建。旧清单中记录了两个 target 的 `git_identity`、board 信息和 SHA256，但不能据此决定实际烧录目标。实板 revision、当前烧录版本及硬件结果仍须单独核验；主仓库不管理上游整份源码或构建缓存。

## FC-001 实板验收清单

以下是待执行方案，不自动授权刷写或硬件动作；项目现状见 [STATUS](../docs/STATUS.md)。清单中的仓库相对路径均从主工程根解析。

任务编号：FC-001（P0 优先级）  
状态：IN PROGRESS；已有实机运行与基础飞行记录，FC-001 证据尚未闭合  
范围：确认已购入 MicoAir743v2-AIO-45A 的 PX4 target、刷写和安全上电路径；不接桨、不开始 Offboard、不改 PX4 控制算法。

### 为什么先做这个

已有两个历史固件构建产物；近期完整机已完成基础飞行，日志含 board/固件标识，见 [STATUS](../docs/STATUS.md#当前路线与验收缺口)。实板 revision、刷写流程与接口映射仍须对应核实，不能仅凭已飞行关闭清单。FC-001 先确认 board target、引脚和接口，再做 DShot、UART、MTF-02P、日志和 Companion 验收。

### 输入

必须至少获得以下之一，最好全部获得：

1. 已确认的采购型号 MicoAir743v2-AIO-45A 和厂商用户手册；
2. 到货 PCB 正反面清晰照片和丝印版本；
3. 厂商 pin map、固件说明和 PX4 target 资料；
4. 45A AIO 的 ESC 固件/版本说明；
5. 实板、数据线、限流电源或开发电池、烟雾阻断器。

### 执行清单

1. 在 `hardware/pinout/` 保存原始资料及来源、获取日期和硬件版本。
2. 在 PX4 源码/官方资料中确认准确 board target；不得仅按 MCU 型号猜测。
3. 建立引脚表：USB、供电、4 路电机、接收机、至少两个可用 UART、I2C、调试口、电压/电流采样。
4. 明确 4-in-1 ESC 固件、DShot600 支持、双向 DShot/eRPM 能力和电机输出映射。
5. 无桨、限流上电，完成固件刷写、重启和 USB/串口连接。
6. 记录 PX4 版本、board target、bootloader、默认参数差异和首次启动日志。
7. 校验 IMU、气压计、电压/电流采样、microSD/日志和四路 actuator test；执行器测试期间不得安装桨叶。
8. 将原始证据保存到注明日期的本机证据目录，由 STATUS 链接；验收结果变化时更新 BOM/需求，基线变化时追加决策。

### 完成条件

- 准确硬件 revision 与 PX4 board target 有可追溯证据；
- 固件可重复刷写和启动，传感器健康状态明确；
- 四路电机输出、UART、I2C、电源采样和日志接口均有明确映射；
- DShot600 在无桨条件下完成四路输出验证；
- 未确认能力仍明确标为 TBD，不以“能刷机”替代运行验证；
- `FC-001` 有足够证据更新为 PASS，或以具体失败证据更新为 FAIL。

### 安全边界

- 全过程拆除桨叶，首次上电使用限流/烟雾阻断措施。
- 在 UART 映射、5 V 供电能力和公共地确认前，不连接 MTF-02P 或 Companion。
- 刷写成功只证明固件链路可用，不证明传感器、DShot、日志或飞行状态正常。

### 规则核对补充

比赛合规还需核对 RULE-011～019；优先复核全包围保护罩（机体不得外露）和柔性桨材料，并在无桨条件验证紧急停桨遥控链路。人工飞行仅属开发验证，比赛要求全自动；返库后回传、10 s悬停及沿用30 s架次限制见 [规则基线](../docs/RULE_BASELINE.md)。规则核对不改变硬件实测状态。
