# 開發前唯讀檢查

| 項目 | 確認結果 |
| --- | --- |
| 新專案 | `/home/n/so101_eye_to_hand_icp`，與 `path-planning`、`eye-to-hand`、`ur5e_camera_ws` 同層 |
| Isaac Sim | `/home/neaf6000pro/isaacsim`，VERSION 為 `6.1.0-rc.26+release.49347.2d230af4.gl`，內附 Python 3.12.13 |
| 既有啟動方式 | `path-planning/run_isaac.sh` 與 `eye-to-hand/run_isaac.sh` 透過 `python.sh --no-ros-env` 啟動並去除外部 Python、Conda 與動態函式庫路徑。前者用 `--portable-root` 隔離 Kit 狀態 |
| SO-101 | `/home/n/path-planning/isaac_sim/assets/so101`，從工作樹複製 URDF、13 個 STL 與 Apache-2.0 授權。本次檢查時來源 HEAD 為 `13c41489bcb4c4c492cb4e386d1012357c1aca99` |
| 系統 Python | 3.10.12，NumPy 1.21.5、SciPy 1.8.0、PyYAML 5.4.1、Tkinter 可匯入 |
| 其他環境 | `clothseg` 使用 Python 3.10.21、NumPy 2.2.6、SciPy 1.15.3、OpenCV 5.0.0.93、Torch 2.14.1。 `lrbo-predator-gpu` 使用 Python 3.10.14、NumPy 1.23.5、SciPy 1.10.1、PyYAML 6.0.2、Open3D 0.18.0、OpenCV headless 4.11.0.86、Torch 2.7.1+cu128。Isaac Kit 套件快取內有 NumPy 2.3.1 |
| GPU 與 CUDA | 本次工作階段沒有 `/dev/nvidia*`，`nvidia-smi` 無法連到驅動，因此未確認 GPU、渲染和 CUDA 可用性 |
| 依賴與隔離 | 目前離線流程使用系統 Python，場景檢視使用 Isaac 內附 Python。兩者分開執行，避免原生套件與 ABI 衝突。ICP 使用 SciPy 與 NumPy，無需 ROS2、Open3D 或 OpenCV |
