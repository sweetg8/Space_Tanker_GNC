# Space_Tanker_GNC — GNSS / Star Tracker / IMU

使用基礎 MATLAB 的五感測器近距離交會模擬：Camera、LiDAR、GNSS、星象儀與 IMU。保留 HCW 相對軌道、Quaternion 三軸控制、Monte Carlo、Abort／Retreat、自動 PNG／CSV／MP4 與 Python 數值交叉驗證。

## 一鍵執行

將 MATLAB Current Folder 設為此資料夾，執行：

```matlab
main
```

Python 首次使用需安裝 `python -m pip install -r python/requirements.txt`。必要時於 `config.m` 指定 `pythonExecutable`。本機已安裝套件。MATLAB 程式不呼叫 Aerospace、Control System、Statistics 或 Sensor Fusion Toolbox。

```matlab
% 快速執行：仍驗證完整的預設回歸測試
main(struct('makeVideo',false,'monteCarloRuns',5))
% 只執行 MATLAB；不聲稱已完成本次跨語言驗證
main(struct('runPython',false))
% 單獨測試
addpath('tests'); run_tests
```

```text
python python/cross_validate.py --results results
```

主要結果存於 `results/`，再次執行覆寫同名結果。MATLAB 回歸測試固定使用預設設定；模擬與 Python 則使用實際 overrides。預期 MATLAB R2020a 以上，本次使用 R2026a / Windows。MP4 需要支援 MPEG-4 的 MATLAB 圖形／作業系統環境；無法產生時可明確設定 `makeVideo=false`。

## 新增感測器

| 感測器 | 預設取樣 | 量測及雜訊標準差 | 在導航中的作用 |
|---|---|---|---|
| Camera | 1 Hz | 機體 +Y 視線方位角／仰角，0.05°/軸 | 相對方向 |
| LiDAR | 2 Hz | 距離，0.05 m | 相對距離 |
| GNSS | 1 Hz | LVLH 相對位置 0.25 m/軸、相對速度 0.01 m/s/軸 | 外部位置／速度修正及撤退備援 |
| 星象儀 | 1 Hz | Quaternion 姿態解，旋轉向量雜訊 10 arcsec/軸 | 絕對姿態基準、陀螺儀零偏校正 |
| IMU | 10 Hz | 三軸 gyro 0.002°/s、accelerometer 0.0002 m/s²，均為每次樣本標準差 | 姿態及平移傳播 |

上述數值是可調的示範設計參數，不是特定飛行硬體的規格或性能保證。

GNSS 是**合作式相對 GNSS 已解算的位置／速度產品模型**：假設目標也有導航解，並透過已知參考軌道／資料鏈取得同步的相對狀態。單一 GNSS 接收器不能直接量測另一艘飛行器的相對位置。本專案未模擬星座、偽距、載波相位、DOP、整周模糊度、訊號遮蔽幾何或時鐘誤差。

星象儀產生帶雜訊的 Quaternion 姿態解，假設目標軌道姿態框架已知，可將慣性姿態轉成 body → LVLH；不產生星空影像，也沒有星點辨識、日光／地球遮蔽幾何模型。遮蔽以可設定的 outage 時段表示。

IMU 包含陀螺儀和加速度計的獨立白雜訊、初始零偏及零偏隨機漫步。預設 gyro bias sigma = 0.002°/s，accel bias sigma = 1e-4 m/s²。`gyroBiasWalk`、`accelBiasWalk` 為每 sqrt(s) 的隨機漫步係數。IMU 跟隨 `dt=0.1 s` 取樣；這是示範用 10 Hz，不假稱為高頻飛行級 IMU。

加速度計量測的是機體座標的**非重力比力**；HCW 的重力梯度、Coriolis 項由動力學加入，不能再次當作 accelerometer 讀值。模型假設目標無未知非重力加速度，否則需另建目標運動估測。

## 耦合 15 狀態誤差 EKF

名義狀態為位置、速度、Quaternion、gyro bias、accelerometer bias。誤差 covariance 為 15×15，順序：

```text
[dr(3), dv(3), dtheta_body(3), dbg(3), dba(3)]
```

- `nav_predict.m`：IMU 扣除估測零偏後傳播；位置使用 HCW 精確零階保持 F、G，姿態使用左側 LVLH 旋轉與右側 body 旋轉的 Quaternion 組合。
- `nav_update.m`：星象儀、GNSS、Camera、LiDAR 順序更新；包含 NIS gate、Joseph covariance update、右乘 Quaternion error injection 與一階 reset Jacobian。
- Camera Jacobian 同時對位置與姿態線性化，保留兩者及 IMU 零偏的交叉 covariance。
- 陀螺儀誤差傳播的 attitude block 使用有限旋轉矩陣，gyro bias coupling 採 `-dt I` 一階近似；以 `gyroHoldSigma=0.05°/s` 保守表示取樣保持的額外傳播不確定度，避免初期姿態快速變化時過度拒絕星象儀。此值與 gyro 硬體白雜訊分開；這不是連續高階 IMU preintegration。
- 導航、姿態控制與推力分配均使用**估測姿態與去零偏 gyro**；真值僅用於物理動力學、產生感測器資料及計算評分。
- 推力命令轉到 body 時使用估測姿態，再由實際姿態轉回 LVLH，因此姿態估測誤差會影響實際推力方向。

`+gnc/update.m` 保留原六狀態 EKF 作基礎回歸測試；主模擬已改用 `nav_update.m` 的 15 狀態濾波器。

## 座標、動力學與控制

SI 單位。LVLH x 徑向外、y 沿軌、z 軌道法向。Quaternion 採 scalar-first Hamilton，表示 body → LVLH 主動旋轉。`omega` 為慣性角速度，以 body 分量表示；Quaternion 微分使用 `omega - R' * [0;0;n]`。

目標為 400 km 圓軌道，`n=sqrt(mu/orbitRadius^3)`：

```text
xdd = 3*n^2*x + 2*n*yd + ux
ydd = -2*n*xd + uy
zdd = -n^2*z + uz
```

HCW 由增廣矩陣 `expm` 精確離散化。每步實際 LVLH 加速度保持常數；body 比力於該步起點取樣，因此這是離散取樣保持的感測／致動模型。平移採前饋＋PD，總命令加速度限幅 0.025 m/s²。剛體姿態使用 Euler 方程、Quaternion PD、逐軸 torque 限幅與 RK4。

初始位置約 `[8,-120,5] m`；700 s 平滑接近 `[0,-8,0] m`，之後 HOLD 至 1000 s。8 m 是停靠前保持點，不是物理對接。假設多軸推進器可實現 body 加速度命令；未模擬燃料、質量變化、最小脈衝或推進器故障。

## 正常與失效情境

`nominal`：所有感測器依排程可用，正常接近與保持。

`failure` 的預設事件：

| 時間 | 事件 |
|---|---|
| 400 s | Camera 永久中斷 |
| 450–550 s | 星象儀短暫中斷，gyro 傳播；550 s 恢復 |
| 600 s | LiDAR 永久中斷 |
| 604.5 s | 近距離 optical timeout，轉入 ABORT |
| 619.5 s | 完成 15 s 煞停階段，進入 RETREAT |
| 800 s | GNSS 中斷，平移轉為 IMU 推算；星象儀仍修正姿態 |
| 1000 s | 評估相對 `[0,-150,0] m` 的撤退結果 |

IMU 預設不失效，但可設定 `imuFailTime`；另外的回歸測試會注入 IMU 故障。`gnssEnabled`、`starEnabled`、`imuEnabled` 可關閉對應感測器。所有失效時間／星象儀 outage 只作用於 `failure`；開關對兩種情境皆有效。`Inf` 表示不失效（JSON 匯出為 null，Python 會還原）。

| abort_reason | 判定 |
|---|---|
| 0 | 無 |
| 1 | Camera／LiDAR／GNSS 都沒有被接受的資料超過 5 s |
| 2 | 任一位置標準差 >15 m |
| 3 | 估測距離 <3 m |
| 4 | 距目標 <30 m，且 Camera／LiDAR 都逾時 5 s，即使 GNSS 正常也中止接近 |
| 5 | IMU 中斷達 1 s |
| 6 | 任一姿態誤差標準差 >2° |

最後有效 LiDAR 量測在 599.5 s，所以 optical timeout 在 604.5 s。模式 1=APPROACH、2=HOLD、3=ABORT、4=RETREAT，進入 ABORT 後鎖定，不自動恢復接近。多項條件同時觸發時依上表順序記錄首個原因。

IMU 中斷時使用最後 gyro 樣本與命令加速度作降級預測，增加 covariance，並由逾時條件觸發 Abort。這是有限能力的模擬 fallback，不保證 IMU 全失效後仍能安全完成撤退。星象儀短暫失效不立即中止；是否中止取決於其餘感測器與姿態不確定度。

```matlab
% 範例：失效情境中保留 GNSS，仍維持近距離 optical 安全要求
main(struct('gnssFailTime',Inf))
% 範例：模擬星象儀更長的失效區間
main(struct('starOutage',[300 650]))
```

## Monte Carlo 與驗證

每情境 30 次，正常／失效配對使用相同 seed。擾動包含初始平移、估計誤差、真實與估測姿態、IMU 初始零偏及隨機漫步、五類感測器雜訊及致動擾動。失效時間固定，不隨機抽樣。

正常成功：HOLD、距保持點 <0.75 m、速度 <0.025 m/s。失效成功：RETREAT、距撤退點 <5 m、全程真實距離 >3 m。CSV 同時記錄平移與姿態估測 RMSE、終點誤差、最小距離、Abort 時間和 Δv。Δv 積分不包含最後一筆未執行命令。

兩種情境另外都要求全程姿態估測 RMSE <0.05°（`attitudeRMSETolerance`），避免只因平移抵達終點就把姿態估測不良的案例算成成功。測試保留 seed 1025，防止初期星象儀過度拒絕問題再次出現。

MATLAB 測試包含 HCW 閉式解、感測器位置／姿態 Jacobian 有限差分、covariance、離群值 gate、Quaternion 正負號等價、姿態收斂、推力限制、GNSS 備援、星象儀中斷與恢復、IMU 比力／零偏符號、IMU 故障及六類 Abort 觸發。

Python 獨立重算全部動力學、控制器、15 狀態濾波與感測器故障；只讀取原始標準常態雜訊與初值，不把 MATLAB 控制／狀態軌跡當作輸入。逐欄比較兩情境各 10001 筆資料，包含量測、bias、估測姿態、covariance 對角、NIS、模式。預設絕對誤差容許值 2e-8。NaN 缺測位置亦須一致；所有值皆缺測的欄位不造成假失敗。

跨語言一致只能驗證實作一致，不能代替真實感測器校正或飛行驗證。相較前版，dt、噪聲與樣本數已改變，不應把新舊 RMSE 差異全部歸因於加入 GNSS。

## 輸出與資料定義

| 路徑 | 內容 |
|---|---|
| `results/config.json` | 實際設定 |
| `results/matlab_tests.json` | 預設設定回歸測試 |
| `results/cross_validation.json` | 逐欄跨語言誤差 |
| `results/monte_carlo.csv`、`.png` | 60 次誤差分析，含 attitude_RMSE_deg |
| `results/{nominal,failure}/trajectory.csv` | 全部真值、估計、命令、量測及診斷 |
| `results/{nominal,failure}/sensor_fusion.png` | 新感測器、姿態估測、gyro／accel bias 誤差 |
| `results/{nominal,failure}/overview.png`、`diagnostics.png` | 任務、平移、姿態控制及原感測器圖表 |
| `results/{nominal,failure}/rendezvous.mp4` | 三維軌跡與模式動畫 |
| `results/{nominal,failure}/simulation.mat` | 結果結構及參數 |
| `results/{nominal,failure}/initial.csv`、`noise.csv` | 精確 replay 輸入 |
| `results/{nominal,failure}/python_trajectory.csv` | Python 重算結果 |

新增 CSV 欄位：`qhat*` 為估測 body→LVLH Quaternion；`bg_*` 單位 rad/s；`ba_*` 單位 m/s²；`sigma_att_*` 為小角度誤差標準差 rad；`gnss_*`、`star_q*`、`gyro_*`、`accel_*` 為原始量測。`*_available` 表示當步有樣本，`*_accepted` 表示通過 gate，缺測讀值及 NIS 為 NaN。正常感測器在非取樣時刻 available=0，不表示故障。

`initial.csv` 29 列：真實平移(6)、估測平移(6)、真實 q(4)、真實慣性角速度(3)、初始估測 q(4)、真實 gyro bias(3)、真實 accel bias(3)。bias 初始估計為零，P 由設定構造。

`noise.csv` 30 欄標準常態數：實際加速度擾動(1:3)、Camera(4:5)、LiDAR(6)、torque(7:9)、GNSS(10:15)、星象儀(16:18)、gyro(19:21)、accelerometer(22:24)、gyro bias walk(25:27)、accel bias walk(28:30)。除 bias walk 乘 sqrt(dt) 外，其餘乘每樣本標準差。

圖中的 3 sqrt(trace(P)) 僅是 covariance 尺度參考，不是嚴格三維信賴球。軌跡總覽為方便觀察採獨立軸比例；動畫採相同比例。

## 參考與適用範圍

- [NASA Navigation Filter Best Practices：乘法誤差姿態濾波](https://soma.larc.nasa.gov/lws/pdf_files/14%20NASA_TP-2018-219822%2C%20Navigation%20Filter%20Best%20Practices.pdf)
- [NASA Introduction to Space Shuttle Rendezvous：Relative GPS](https://ntrs.nasa.gov/api/citations/20240003182/downloads/Introduction%20To%20Space%20Shuttle%20Rendezvous.pdf)
- [HCW 方程與座標定義](https://en.wikipedia.org/wiki/Clohessy%E2%80%93Wiltshire_equations)
- [MathWorks VideoWriter](https://www.mathworks.com/help/matlab/ref/videowriter.html)

HCW 假設圓形目標軌道與小相對距離；不包含 J2、阻力、偏心軌道、燃料晃動或接觸對接。本專案為演算法原型／教學模擬，沒有碰撞規避可達集或飛行安全認證。
