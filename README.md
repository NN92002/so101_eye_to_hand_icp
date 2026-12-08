# SO-101 Targetless Eye-to-Hand Calibration

使用 SO-101 的 URDF 正向運動學與連桿網格建立參考點雲，再以多姿態、點對點 trimmed ICP 估計固定外部相機到機械臂基座的剛體轉換。離線流程可在 CPU 執行。Isaac Sim 提供獨立的 SO-101 場景檢視入口。

## 啟動

在專案根目錄執行。

```bash
./setup_env.sh
./run_calibration.sh --generate
./run_calibration.sh
./run_evaluation.sh
./run_gui.sh
```

預設使用系統 Python。若缺少離線套件，可執行 `./setup_env.sh --venv` 將依賴安裝至專案內的 `.venv`。若主機已有其他相容 Python，可在單次指令前設定 `SO101_PYTHON=/絕對路徑/bin/python`。結果 GUI 需 Tkinter 和圖形顯示環境。

```bash
./run_simulation.sh --export-only
./run_simulation.sh
# 若搬到另一台主機，指定 Isaac Sim 安裝目錄
ISAAC_PATH=/path/to/isaacsim ./run_simulation.sh --headless
```

`--export-only` 會用 CPU 將 URDF 的零關節角幾何加到 `scenes/calibration.usda` 場景，輸出至 `.local/so101.usda`。完整啟動需可用的 Isaac Sim GPU 執行環境，視窗模式另需圖形顯示環境。Isaac 使用自身的 Python，Kit portable root 設於 `.local/kit`。場景目前用於靜態幾何檢視，包含一台固定的 D435 相機。

## 固定相機來源

沿用 `path-planning/run_isaac.sh so101` 的 SO-101 獨立場景。原場景 D435 的世界位置為 `[0.45, 0.65, 0.85]` m，瞄準 `[0.45, 0.08, 0.03]` m。以原場景預設地形種子 `749128472` 計得 SO-101 基座世界位置 `[0.96, -0.17, 0.028227003823]` m，基座 yaw 為 180°。將原相機位置與瞄準點轉到 SO-101 基座座標後寫入 `configs/default.yaml`，同時沿用 640×480 與原場景的近似 D435 內參。USD 與合成資料都讀取這一份相機設定。

## 資料與座標

- `configs/default.yaml` 設定資料種子、姿態分割、初始外參及 ICP 參數。三支離線指令都接受 `--config` 和 `--dataset`。標定和評估接受 `--result`，評估另接受 `--report`。
- NPZ 的 `camera_points_m` 與 `model_points_base_m` 均為 `(姿態數, 點數, 3)`。同一姿態在兩組陣列必須有相同的索引，各自的點數和順序可不同。所有位置使用公尺。合成資料另存 `joint_names`、`joint_positions_rad` 與 `T_base_camera_truth`。
- `T_base_camera` 是作用於齊次列向量的 4×4 矩陣，滿足 `p_base = T_base_camera @ p_camera`。相機點雲使用光學座標，+X 向右、+Y 向下、+Z 向前。合成初值的旋轉偏移使用基座固定軸 XYZ 角度，關節位置使用弧度。
- 合成觀測直接取樣 SO-101 網格表面，再加入高斯雜訊與離群點。此資料包含完整表面，尚無視錐、遮擋、背景分割或深度感測模型。ICP 需要近似初始外參及已同步的機械臂參考點雲。
- 評估使用訓練姿態之外的保留姿態，回報最近鄰距離中位數、閾值內比例和 RMSE。資料含真值時，另計外參平移與旋轉誤差。資料雜湊與訓練分割會寫入標定結果，以確認評估使用相同輸入。

## 專案內容

| 路徑 | 內容 |
| --- | --- |
| `src/` | URDF 正向運動學、合成資料、ICP、評估與 Isaac 啟動 |
| `assets/so101/` | URDF、STL 網格與來源授權 |
| `scenes/` | USD 場景模板 |
| `gui/` | 標定與評估結果檢視 |
| `datasets/`、`results/`、`logs/` | 生成的資料集、JSON 結果及執行日誌 |
| `ENVIRONMENT.md` | 開發前查得的版本、來源與環境限制 |

預設合成測試採 8 個訓練姿態與 4 個保留姿態。這次執行的保留姿態最近鄰中位數由 39.45 mm 降至 3.69 mm，合成真值誤差為 0.501 mm 與 0.0296°。Isaac 隨附的 OpenUSD 已成功解析場景。仍需在具備 GPU 與顯示環境的工作階段驗證 Isaac 視窗和結果 GUI。Isaac 深度影像採集與實機驗證尚待後續需求。
