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

`--export-only` 會用 CPU 將 URDF 的零關節角幾何加到 `scenes/calibration.usda` 場景，輸出至 `.local/so101.usda`。完整啟動需可用的 Isaac Sim GPU 執行環境，視窗模式另需圖形顯示環境。Isaac 使用自身的 Python，Kit portable root 設於 `.local/kit`。

## 鍵盤控制 SO-101 末端 XYZ

執行 `./run_simulation.sh`，點一下 Isaac Sim 的視窗後即可用鍵盤移動場景中的 SO-101。視窗內的 **SO-101 Keyboard Control** 面板顯示 `gripper_frame_link` 原點在手臂基座座標系中的 XYZ，單位是 mm。場景以斜視相機開啟，也可從視窗的相機選單切換至原本的 `FixedCamera`。

| 按鍵 | 動作 |
| --- | --- |
| W / S | +X / −X |
| A / D | +Y / −Y |
| R / F | +Z / −Z |

每次預設移動 2 mm，例如 `./run_simulation.sh --step-mm 1` 可改為 1 mm。逆向運動學只求末端位置，末端朝向可能隨移動改變。若一步內無法在 URDF 關節範圍與單步 3° 上限內達到目標，該步會被拒絕。模擬直接用運動學更新連桿姿態，沒有碰撞、重力或馬達動力學。關閉視窗即可結束。

### 終端機模式

`./run_keyboard_xyz.sh` 可在互動式終端機試用離線運動學，使用相同的移動按鍵，按 Q 或 Esc 退出。

實機使用已安裝 LeRobot（含 Feetech 支援）和專案 Python 依賴的環境。將範例中的序列埠與 ID 換成實際值，ID 須對應已保存的 SO-101 follower 校正檔。如有自訂校正路徑，可加入 `--calibration-dir`。

```bash
SO101_PYTHON=/path/to/lerobot-env/bin/python ./run_keyboard_xyz.sh \
  --port /dev/ttyACM0 --robot-id my_so101 --step-mm 1
```

實機座標由讀回的關節角計算，使用 LeRobot 的角度模式，實機的關節零點和方向應與專案 URDF 一致。程式沒有碰撞或桌面高度檢查，請在清空的工作區以小步幅操作。退出時 LeRobot 會卸除馬達扭力，請先讓手臂停在有支撐的位置。

## 固定相機來源

沿用 `path-planning/run_isaac.sh so101` 的 SO-101 獨立場景。原場景 D435 的世界位置為 `[0.45, 0.65, 0.85]` m，瞄準 `[0.45, 0.08, 0.03]` m。以原場景預設地形種子 `749128472` 計得 SO-101 基座世界位置 `[0.96, -0.17, 0.028227003823]` m，基座 yaw 為 180°。目前將相機移到原場景桌面中心正上方，世界位置為 `[0.45, 0.0, 0.85]` m，光軸垂直朝下，距名義桌面 0.82 m。相機位姿以 SO-101 基座座標存於 `configs/default.yaml`，影像上方對應基座 +Y。沿用 640×480 與原場景的近似 D435 內參。USD 與合成資料共用此設定。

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

預設合成測試採 8 個訓練姿態與 4 個保留姿態。這次執行的保留姿態最近鄰中位數由 15.05 mm 降至 3.68 mm，合成真值誤差為 0.262 mm 與 0.0249°。Isaac 隨附的 OpenUSD 已成功解析場景。仍需在具備 GPU 與顯示環境的工作階段驗證 Isaac 視窗和結果 GUI。Isaac 深度影像採集與實機驗證尚待後續需求。

## 每次標定的相機視角

ICP 使用 8 幀做標定，另以 4 幀做保留評估。每次執行會將第 1 個訓練姿態的相機點雲投影為一張 PNG。俯視 ChArUco 流程由提供的 PDF 渲染一張合成影像做標定，結果中的 `calibration_frames` 為 1。ChArUco 結果的 `train_frames` 沿用共用點雲評估的分割索引。

PNG 存在結果 JSON 旁邊，檔名每次獨立。成功結果透過 `camera_preview` 指向對應圖。ChArUco 偵測失敗仍會保留原始相機預覽。

```bash
./run_calibration.sh --dataset datasets/overhead_cropped.npz --result results/overhead_calibration.json
./run_calibration.sh --charuco --render-scale 2 --result results/overhead_charuco_calibration_1280x960.json
```

ChArUco 入口需 Poppler 的 `pdftoppm` 及含 `cv2.aruco` 的 OpenCV。本機沿用已安裝的 OpenCV 4.5.4。若需在專案自己的虛擬環境補裝，可使用 `requirements-charuco.txt`。未指定 `--render-scale` 時會使用設定的原始解析度。

## ChArUco 固定在 SO-101 末端

`./run_calibration.sh --hand-eye` 執行合成驗證。相機固定於桌面上方，校正板隨 `gripper_frame_link` 移動。使用同步的末端位姿與影像角點，聯合估計 `T_base_camera`（相機至基座）及 `T_tool_board`（校正板至末端）。預設使用 8 個姿態標定，再以 4 個姿態評估。每次執行會保留首個姿態的相機視角。

合成流程使用 URDF 正向運動學和帶雜訊的角點投影，PDF 用來渲染相機預覽。實機可將已同步的量測轉成 NPZ，並提供同一次量測的首張圖：

```bash
./run_calibration.sh --hand-eye --observations datasets/measured_hand_eye.npz \
  --camera-image datasets/first_training_frame.png --result results/measured_hand_eye.json
```

量測 NPZ 應包含 `T_base_tool`（每幀 URDF 末端至基座的 4×4 矩陣，平移用公尺）、`corner_pixels`（每幀去畸變後的 9×2 座標），以及與去畸變影像相符的 `K`（3×3 內參）。板座標原點為印刷方格區的左下角，+X 向右、+Y 向上。角點順序由下到上逐列、每列由左至右，以 25 mm 間距排列。需要至少一個保留姿態，訓練姿態需要涵蓋不同方向的末端旋轉。
