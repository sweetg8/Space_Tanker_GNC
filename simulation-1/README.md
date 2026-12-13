# Space_Tanker_GNC

以基礎 MATLAB 實作的近距離交會 GNC 模擬專案，提供正常接近、Camera／LiDAR 失效、Abort 煞停與 Retreat 撤退情境。程式不呼叫 Aerospace、Control System、Statistics、Sensor Fusion 或 Parallel Computing Toolbox。

## 一鍵執行

1. 將 MATLAB Current Folder 設為本資料夾。
2. Python 交叉驗證首次使用需安裝 NumPy、SciPy：`python -m pip install -r python/requirements.txt`。必要時在 `config.m` 指定 `pythonExecutable`。
3. 在 MATLAB Command Window 執行：

```matlab
main
```

執行流程：MATLAB 回歸測試 → 兩個代表情境 → PNG、CSV、MAT、MP4 → 兩情境各 30 次 Monte Carlo → Python 獨立重算 → 數值比較報告。所有結果寫入 `results/`；再次執行會覆寫同名結果。主要模擬只使用 MATLAB；Python 僅用於交叉驗證。

```matlab
% 快速執行，仍執行完整回歸測試與兩情境交叉驗證
main(struct('makeVideo',false,'monteCarloRuns',5))

% 沒有 Python 的環境：仍產生 MATLAB 模擬、影片與 Monte Carlo
main(struct('runPython',false))

% 單獨重新執行測試
addpath('tests'); run_tests
```

可單獨重跑 Python：

```text
python python/cross_validate.py --results results
```

預期使用 MATLAB R2020a 或更新版本（本次實測 R2026a，Windows）。MP4 使用 MATLAB 內建 `VideoWriter(...,'MPEG-4')`，需要作業系統支援及可用圖形環境；Windows／macOS 支援情況請見 MathWorks 文件。無影片能力的環境可明確設定 `makeVideo=false`，程式不會把 AVI 假稱為 MP4。

## 模型與座標約定

- 單位：公尺、秒、弧度、牛頓米；所有主要參數集中於 `config.m`。
- LVLH 原點位於目標；x 徑向外、y 沿軌、z 軌道法向。狀態為 `[x y z vx vy vz]'`，速度是 LVLH 座標導數。
- 目標採高度 400 km 的圓軌道，`n=sqrt(mu/orbitRadius^3)`。
- HCW：`xdd=3*n^2*x+2*n*yd+ux`、`ydd=-2*n*xd+uy`、`zdd=-n^2*z+uz`。以增廣矩陣 `expm` 得到精確零階保持 F、G；每個步長的命令與加速度擾動保持常數。
- 過程雜訊為每步獨立的加速度擾動，`Q=G*(sigma_a^2 I)*G'`。此參數是離散步長內常值加速度的標準差，並非連續白雜訊功率譜密度；改變 dt 會改變隨機模型。
- 初始位置約 `[8,-120,5] m`，700 秒五次多項式平滑接近 `[0,-8,0] m` 後保持，總模擬 1000 秒。終點是安全停靠前的 hold point，未模擬接觸對接。
- 平移控制採 HCW 前饋抵消加 PD，總加速度向量限幅。假設多軸推進器能實現 LVLH 命令；未建模 thruster allocation、質量耗損、最小脈衝或姿態限制下的推力不足。

## Camera + LiDAR EKF

Camera 與 LiDAR 安裝方向均為機體 +Y。Camera 量測目標視線的方位角 `atan2(px,py)` 與仰角 `atan2(pz,hypot(px,py))`；LiDAR 量測距離 `norm(r)`。由於量測非線性，使用六狀態 Extended Kalman Filter，依 Camera、LiDAR 順序更新，包含解析 Jacobian、角度殘差 wrapping、NIS gate 及 Joseph covariance update。

Camera 1 Hz、角度標準差 0.05°；LiDAR 2 Hz、距離標準差 0.05 m。具有量測範圍、錐形視野、排程與失效模型；Camera 失效後僅靠 LiDAR 時，橫向可觀測性會變弱。航向由獨立且理想的姿態解提供給 EKF，**不包含 IMU、星追蹤器或姿態估測器**；姿態真值直接作為已知量，不將其不確定度混入量測 covariance。Camera 是角度感測器模型，沒有影像渲染、特徵辨識或像素級噪聲模型。

`camera_available`／`lidar_available` 表示該步確有量測；`*_accepted` 代表通過 NIS gate。非量測步驟的 NIS 是 NaN。圖中的 `3 sqrt(trace(Ppos))` 是位置 covariance 的尺度參考，不是嚴格的三維 99.7% 信賴球。

## 三軸 Quaternion 姿態

Quaternion 採 scalar-first Hamilton 格式 `[q0 q1 q2 q3]'`，表示 body → LVLH 主動旋轉；`omega` 為慣性角速度、以 body 分量表示。Quaternion 微分使用 `omega - R'*[0;0;n]`，剛體動力學使用 Euler 方程 `J*omega_dot=tau-cross(omega,J*omega)`。PD torque 使用最短旋轉的 quaternion error，包含軌道座標旋轉與陀螺項補償、逐軸 torque 飽和。RK4 子步積分並正規化 quaternion。目標姿態為 body 與 LVLH 對齊，姿態會影響感測器視野。

## 感測器失效與安全狀態

| mode | 意義 | 行為 |
|---|---|---|
| 1 | APPROACH | 追蹤平滑接近路徑 |
| 2 | HOLD | 維持 8 m 停靠前位置 |
| 3 | ABORT | 抵消預測 HCW 加速度並煞停，持續 15 s |
| 4 | RETREAT | 移動至 `[0,-150,0] m`，保持此模式 |

失效情境 Camera 在 400 s 起永久中斷、LiDAR 在 600 s 起永久中斷。最近一筆被接受的任一感測器量測超過 5 s，或位置 covariance 任一軸標準差超過 15 m，或估計距離小於 3 m，就鎖定 Abort。`abort_reason`：0 無、1 量測逾時、2 不確定度、3 keep-out。模式轉入 Abort 後即使量測恢復也不重新接近。

預設最後一筆 LiDAR 資料在 599.5 s，因此 604.5 s 進入 Abort、619.5 s 進入 Retreat。兩個感測器皆失效時，撤退依賴模型預測與既有狀態估計；這是示範性 contingency 控制，沒有獨立備援導航、可達集保證或碰撞規避認證。失效注入是量測中斷，未模擬 stuck-at、偏移漂移或故障隔離分類。

## Monte Carlo 與成功定義

預設每個情境 30 次；同一 run 的正常／失效情境使用相同 seed，方便配對比較。擾動包含初始位置／速度、初始估計誤差、初始姿態、加速度擾動、torque 擾動及每次感測雜訊。失效時間固定，不隨機抽樣。

- 正常成功：終態為 HOLD、終點位置誤差 <0.75 m、終點速度 <0.025 m/s。
- 失效成功：終態為 RETREAT、撤退點誤差 <5 m，且全程真實距離 >3 m。
- CSV 提供位置估測 RMSE、終點誤差、最小距離、Abort 時間與積分 delta-v。delta-v 對最後一步不積分，避免多算一個時間步。
- 單次成功或 30/30 通過不代表飛行安全機率保證；此模型只適合教學、演算法原型與數值研究。

## 驗證與輸出

`tests/run_tests.m` 檢查 HCW 閉式解、時間轉移一致性、Camera／LiDAR Jacobian 有限差分、covariance 正定性、離群值拒絕、quaternion 正規化及正負號等價性、推力／torque 限制、正常接近、感測中斷、Abort 鎖定及各安全觸發條件。

Python 以 NumPy／SciPy 獨立實作 HCW、EKF、姿態積分與狀態機，僅使用 MATLAB 匯出的初始值、設定及原始 Gaussian noise，**不使用 MATLAB 的控制命令或狀態作為重算輸入**。逐欄比較全部 2001 個時間點（含狀態、姿態、covariance 對角、NIS、NEES、模式），預設絕對誤差容許值 `2e-8`。跨語言相符只能驗證實作一致性；HCW 閉式解與 Jacobian 有限差分另提供獨立數學檢查，並不代表真實飛行驗證。

| 檔案 | 內容 |
|---|---|
| `results/config.json` | 實際使用的設定 |
| `results/matlab_tests.json` | 預設設定的回歸測試結果 |
| `results/cross_validation.json` | Python／MATLAB 逐欄最大絕對誤差與通過狀態 |
| `results/monte_carlo.csv`、`.png` | 60 次統計資料與分布圖 |
| `results/{nominal,failure}/trajectory.csv` | 真值、估計、姿態、命令、感測器狀態與診斷 |
| `results/{nominal,failure}/python_trajectory.csv` | Python 獨立重算結果 |
| `results/{nominal,failure}/initial.csv`、`noise.csv` | 可重現的初值／雜訊 |
| `results/{nominal,failure}/simulation.mat` | MATLAB 結果結構與設定 |
| `results/{nominal,failure}/overview.png`、`diagnostics.png` | 軌跡、誤差、姿態、控制與感測器圖表 |
| `results/{nominal,failure}/rendezvous.mp4` | 三維軌跡、機體座標軸、時間與任務模式動畫 |

`initial.csv` 依序為 truth(6)、estimate(6)、quaternion(4)、omega(3)。`noise.csv` 九欄依序為加速度(3)、Camera(2)、LiDAR(1)、torque(3)，全部為乘上各標準差前的標準常態樣本。CSV 的位置／速度 covariance 以 `sigma_*` 標準差記錄；完整 covariance 於積分過程中保留並用於更新，沒有逐步存成三維陣列。

## 參考

- [HCW 方程與座標定義](https://en.wikipedia.org/wiki/Clohessy%E2%80%93Wiltshire_equations)
- [MathWorks VideoWriter](https://www.mathworks.com/help/matlab/ref/videowriter.html)

HCW 的適用前提是圓形目標軌道、相對距離遠小於軌道半徑及線性化動力學；本專案不包含 J2、阻力、偏心軌道、柔性／燃料晃動或對接接觸力學。
