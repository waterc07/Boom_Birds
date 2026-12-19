# WSL 本机 VIO 标定

Git 只跟踪本说明。`current-vio/` 和 `previous-20261018/` 保存在本机，新检出的工作区不含这两个目录。

`current-vio/` 是 2026-10-22 选中的转正配置。用 `source hardware/calibration/vio/current-vio/calibration.env` 加载双目 `stereo/estimator_config.yaml` 与同批 `stereo.npz`。单目对照改用同目录 `calibration.mono.env`。验证范围见 [STATUS](../../../docs/STATUS.md#当前配置与标定)。原测量报告和选择记录保留采集时的路径。

`previous-20261018/` 保存原方向候选的不同文件。要复原旧目录，先复制当前配置中下列同内容文件，再覆盖此目录的差异文件。

- `assumptions.json`
- `calibration.env`（从 `current-vio/calibration.mono.env` 复制）
- `capture-camchain-imucam.yaml`
- `capture-imu.yaml`
- `capture-report-imucam.pdf`
- `capture-results-imucam.txt`
- `estimator_config.yaml`
- `kalibr_imu_chain.yaml`
- `mono-budget/assumptions.json`
- `mono-budget/estimator_config.yaml`
- `mono-budget/kalibr_imu_chain.yaml`
- `solver.json`
