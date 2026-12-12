# Space_Tanker_GNC — Final Approach / Capture Ready

基礎 MATLAB 的五感測器近距離交會模擬，現在涵蓋從 8 m HOLD 經 ALIGNMENT、FINAL APPROACH、CAPTURE CHECK 到 CAPTURE READY。終點為捕獲前 0.20 m 對接埠間距，不模擬接觸、機械捕獲或鎖定。

## 一鍵執行

將 MATLAB Current Folder 設為此資料夾：

```matlab
main
```

Python 首次安裝：`python -m pip install -r python/requirements.txt`。必要時在 `config.m` 指定 `pythonExecutable`。本機依賴已安裝；MATLAB 不需要 Aerospace、Control System、Statistics 或 Sensor Fusion Toolbox。

```matlab
main(struct('makeVideo',false,'monteCarloRuns',5))  % 快速模擬
main(struct('runPython',false))                   % 僅 MATLAB
addpath('tests'); run_tests                       % 回歸測試
```

```text
python python/cross_validate.py --results results
```

`main` 執行預設設定的回歸測試，再依實際設定執行三個代表情境、各 30 次 Monte Carlo、圖表／影片／CSV 輸出與 Python replay。結果在 `results/`，同名檔案會被覆寫。測試環境 MATLAB R2026a / Windows；程式預期適用 R2020a 以上。MP4 需要可用圖形環境及 MPEG-4 支援。

## 與期中報告一致的設定

| 項目 | 本版設定 | 模型範圍 |
|---|---|---|
| 軌道高度 | 500 km | `orbitAltitude`；地球半徑 6378.137 km |
| 軌道類型 | Circular SSO reference | 以一階 J2 節點進動解算傾角，約 97.4°；局部相對動態仍用 HCW |
| 濕重 | 350 kg | 短時間模擬固定質量，用於推力換算與限幅 |
| 任務 ΔV | 250 m/s | 分開記錄其他階段預留、本段使用量、剩餘量、保留量 |

SSO 傾角由 `dotOmega = -1.5 J2 n (Re/a)^2 cos(i)` 與平均太陽年進動率匹配。此版沒有積分 J2、驗證長期太陽同步或地方太陽時；RAAN=0° 與 epoch=2026-12-12T00:00:00Z 為暫定參考。`main` 在 overrides 後重算半徑、平均角速度與傾角。

## 暫定幾何、硬體及安全假設

全部主要假設均在 `config.m` 註明：

- LVLH 原點是目標質心，x 徑向外、y 沿軌、z 軌道法向。目標保持固定 LVLH 姿態、不自旋。
- 目標對接埠相對目標質心 `[0,-1,0] m`，外法向 -Y；服務星對接埠相對機體質心 `[0,+1,0] m`，外法向 +Y。
- 服務星與目標機體座標對齊時，對接埠法向相反且 roll 對準。相對姿態目標為 identity Quaternion。
- 原 8 m HOLD 仍指**質心距離**，因此 HOLD 時埠間距約 6 m。Capture Ready 目標埠間距 0.20 m，對應服務星質心約 `[0,-2.2,0] m`。
- 光學感測器簡化置於服務星質心，量測目標對接埠上的已知 fiducial；未建模機體遮蔽。Camera/LiDAR 暫定最低可用距離 0.1 m，屬待硬體確認假設。
- 理想連續可調多軸推力，最大合推力 8.75 N，350 kg 下對應 0.025 m/s²；假設無延遲、無最小脈衝限制。推力方向仍會受姿態估測誤差影響。
- 慣量 `diag([120,100,80]) kg m²`、逐軸最大 torque 0.8 N m 為初步假設。沒有詳細推進器配置／分配矩陣。
- 姿態力矩採理想反作用輪式致動器抽象，不計入推進 ΔV；未建模輪系動量飽和、卸載或電力消耗。
- 暫定乾重 310 kg、比衝 220 s 僅作 sizing metadata，**不驅動質量耗損或燃料模型**。
- 3 m keep-out 只允許 FINAL／CHECK／READY 在授權走廊內進入；走廊橫向半徑 0.15 m、姿態誤差 ≤3°、埠間距至少 0.10 m。另設質心距離 2.05 m 的硬性保護，不代表已驗證真實外形碰撞。

## 任務流程與捕獲門檻

```text
APPROACH → HOLD (8 m) → ALIGNMENT → FINAL APPROACH
                                      ↓
                                CAPTURE CHECK
                       PASS for 5 s → CAPTURE READY
                       timeout 30 s → ABORT → RETREAT
```

模式數字保留舊版 ABORT／RETREAT 編號：

| ID | 模式 | 轉移條件／動作 |
|---|---|---|
| 1 | APPROACH | 五次多項式接近 8 m HOLD，700 s 結束 |
| 2 | HOLD | 估測位置距保持點 ≤0.15 m、速度 ≤0.01 m/s，連續穩定 30 s |
| 5 | ALIGNMENT | 姿態 ≤0.5°、埠橫向誤差 ≤3 cm、側向速度與角速度達門檻，連續 20 s |
| 6 | FINAL APPROACH | 400 s 五次多項式，從 6 m 埠間距降到 0.20 m；參考最大閉合速度約 0.0272 m/s |
| 7 | CAPTURE CHECK | 五項門檻及軸向間距連續符合 5 s；30 s 內未符合則 Abort |
| 8 | CAPTURE READY | 維持 0.20 m 預接觸位置；失去 envelope 即撤銷 Ready，重新 Check |
| 3 | ABORT | 抵消預測 HCW 項並煞停 15 s；鎖定不重新接近 |
| 4 | RETREAT | 撤至 `[0,-150,0] m` 質心位置 |

ALIGNMENT 超過 120 s 未通過時回 HOLD 重試，最多兩次；超過次數則 Abort。最後接近走廊或速度嚴重超限直接 Abort。Capture Check 不合格不會宣告已捕獲。

| 驗證項目 | 門檻 | 定義 |
|---|---|---|
| 橫向位置誤差 | ≤0.05 m | 對接埠相對位置的 x/z 向量大小 |
| 相對姿態誤差 | ≤1° | body→LVLH 相對指定對接姿態的最短 Quaternion 旋轉角 |
| 軸向接觸速度 | ≤0.05 m/s | 對接埠 y 向相對速度絕對值；在預接觸位置評估 |
| 橫向相對速度 | ≤0.01 m/s | 對接埠 x/z 相對速度向量大小 |
| 相對角速度 | ≤0.1°/s | 扣除 LVLH 旋轉後的 body 相對角速度大小 |
| 額外幾何條件 | 0.20±0.05 m | 軸向埠間距，防止在遠處就宣告 Capture Ready |

埠速度包含質心速度與旋轉槓桿臂項：`v_port = v_COM + R * cross(omega_relative, port_body)`。不是直接用質心速度代替。

飛行狀態機只用估測值；測試／Monte Carlo 另用真值驗證捕獲前 5 秒及所有 Ready 樣本。估測通過但真值失敗會被記為失敗。這是模擬驗證，不是機載取得真值，也不是接觸力學證明。

## 250 m/s 任務 ΔV 帳本

預設配置：

- 其他任務階段預留 `otherMissionDV = 200 m/s`。
- 保留量 `reserveDV = 20 m/s`。
- 本段一般可用餘額 30 m/s；其中 `retreatAllowanceDV = 5 m/s` 作開始撤退的預算門檻。
- `proximity_used = Σ ||u(k)|| dt`，最後一筆未執行命令不積分。
- `mission_committed = 200 + proximity_used`。
- `remaining = 250 - mission_committed`；`spendable_above_reserve = remaining - 20`。

200 m/s 是**其他階段配置額**，不是已模擬或已實際消耗的燃料。剩餘預算降至「保留 20 + 撤退需求 5」時中止接近並撤退。硬性命令限幅另確保本段不能超出 `250-200=50 m/s` 的全部剩餘分配額；緊急情況仍可能動用保留量，但成功評分要求保留量未被侵蝕。

每個樣本輸出本段 ΔV、任務已配置／已用總額、剩餘量、扣除保留量後餘額與推力；另輸出依任務模式分類的 ΔV。沒有把積分加速度當成動能或燃料量。

## 五感測器與 15 狀態融合

| 感測器 | 頻率 | 雜訊標準差／用途 |
|---|---|---|
| Infinity Leo2MP Camera | 10 Hz | 方位角／仰角 0.05°；朝向目標對接 fiducial |
| muRVS LiDAR | 20 Hz | 距離 0.05 m |
| LEORIX GNSS | 10 Hz | 相對質心位置 0.25 m/軸、速度 0.01 m/s/軸 |
| Auriga dual heads | 10 Hz | Quaternion，旋轉向量 10 arcsec/軸 |
| LN-200S IMU | 100 Hz | gyro 0.002°/s、accelerometer 2e-4 m/s²，每樣本標準差 |

參數為示範假設，不是硬體規格。GNSS 是合作式相對導航解，未建模偽距／星座／載波解算；星象儀是姿態產品，未建模影像辨識。IMU 含初始零偏與隨機漫步，加速度計只量測非重力比力，HCW 重力／Coriolis 不重複加入 IMU。

誤差 covariance 為 `[dr,dv,dtheta_body,dbg,dba]` 共 15 維。右乘 Quaternion 注入、Joseph update、NIS gate；Camera 更新包含位置及姿態 Jacobian。控制、光學幾何與推力分配使用估測姿態。`gyroHoldSigma=0.05°/s` 為獨立的保守取樣保持模型誤差，與硬體白雜訊不同；bias coupling 與 covariance reset 使用一階近似。

## 已確認的多頻率與設備功率更新

使用者確認設備名稱、處理後更新率與整組功率配置；加熱器暫不納入。
設備名稱不代表量測精度已由廠商規格驗證，雜訊與零偏仍採 `config.m` 所列暫定值。

動力學、IMU 與 ESKF 傳播步長 0.01 s（100 Hz）；任務狀態機與平移／姿態控制器 10 Hz。
兩個控制 tick 之間保持 LVLH 加速度命令與機體力矩命令，預算耗盡限幅仍逐步生效。
Camera/GNSS/星象儀各 10 Hz，LiDAR 20 Hz；雙頭星象儀仍合成一組 Quaternion 導航產品。
Capture Ready 的機載判斷在 10 Hz 執行，獨立真值檢查使用全部 100 Hz 樣本。

| 設備整組 | 配置 W | 峰值 W | 導航 payload bps |
|---|---:|---:|---:|
| Infinity Leo2MP Camera suite | 12 | 待定 | 640 |
| muRVS LiDAR | 25 | 30 | 640 |
| LEORIX GNSS | 15 | 待定 | 1920 |
| Auriga dual heads | 4.5 | 待定 | 1280 |
| LN-200S IMU | 12 | 待定 | 19200 |
| 感測器合計 | 68.5 | 待定 | 23680 |

32-bit 僅用於導航產品的資料流量計算，數值計算保持 double；未計原始影像、封包標頭、時間戳及 CRC。
Camera suite 的 12 W 是提供的配置額，是否包含處理器尚未指定。
反作用輪四顆整組功率上界：待機 <8 W、穩態 <152 W、加速 <680 W。
感測器標稱配置加上各輪系上界為 76.5 / 220.5 / 748.5 W，**不是整星峰值保證**。
加熱器、其他航電與配電損失均不在此表。沒有電池模型，也不以低電量觸發撤退。
1400 s 感測器全開配置能量為 26.6389 Wh；失去量測不自動等同設備斷電。

每筆量測雜訊維持既有標準差，且假設樣本獨立；不是在固定雜訊密度下只改頻率。
因此新舊結果差異不能單獨解釋成硬體更新率提高的收益。相同 seed 可重現本版本，
但變更總步數會改變亂數序列配置，與舊版本不保證相同初始隨機擾動。

新增輸出：`index.html`（完成 Python 驗證後產生的本機動畫／圖表總覽）、
`equipment_budget.csv/json/png`、各感測器 `<sensor>_timestamps.csv`（實際可用樣本）、
`replay_100hz.csv` 及 `python_replay_100hz.csv`（全率交叉驗證）。
`trajectory.csv` 與 `python_trajectory.csv` 每 0.1 s 輸出一次；
`capture_envelope.csv`、MAT 檔與 replay 保留 100 Hz，避免漏掉中間的安全／捕獲誤差。

## 三個代表情境

| 情境 | 失效安排 | 預期行為 |
|---|---|---|
| nominal | 無注入故障 | 完成 Capture Ready |
| failure | Camera 400 s；星象儀 450–550 s；LiDAR 600 s；GNSS 800 s | 光學逾時後 Abort，再制動 15 s 後 Retreat；後段以 IMU 推算平移 |
| final_failure | Camera 950 s、LiDAR 1050 s；其餘正常 | 最後接近光學逾時後 Abort，再制動 15 s 後 Retreat |

原 failure 的 IMU 預設保持正常；另有獨立 IMU 故障回歸測試。光學資料逾時在 30 m 內會中止接近，即使 GNSS 正常也不繼續對接。

Abort 原因：1 外部平移資料逾時、2 位置不確定度、3 禁入區／硬體距離保護、4 近距離 optical timeout、5 IMU timeout、6 姿態不確定度、7 ΔV 撤退預算門檻、8 最後接近走廊／軸向速度超限、9 對準重試用盡、10 Capture Check timeout。多項成立時依程式順序記錄第一項。

## 驗證、輸出與資料

三情境各 30 次 Monte Carlo，總 90 次；正常與失效使用配對 seed。正常成功要求終態 Ready、獨立真值 envelope 驗證通過；失效成功要求 Retreat、距撤退點 <5 m、全程未穿越 2.05 m 硬性距離。所有情境另要求姿態估測 RMSE <0.05° 且剩餘 ΔV ≥20 m/s。

MATLAB 回歸測試含 HCW 閉式解、感測器位置／姿態 Jacobian、Quaternion／covariance、IMU bias、控制真值隔離、故障恢復、五項捕獲門檻逐項失敗、埠旋轉速度、狀態重試／撤退、ΔV 積分及耗盡限幅。Python 以同一初值／雜訊獨立重算全部模型及狀態機，逐欄比較，不使用 MATLAB 控制命令作重算輸入。絕對誤差門檻 2e-8；缺測 NaN 位置也要相同。

| 輸出 | 內容 |
|---|---|
| `results/config.json` | 實際設定、SSO 參考傾角及所有暫定參數 |
| `results/matlab_tests.json` | 預設回歸測試 |
| `results/cross_validation.json` | 三情境逐欄差異 |
| `results/monte_carlo.csv`、`.png` | 90 次統計；scenario_id 0=normal、1=failure、2=final_failure |
| `results/<scenario>/mission_summary.json` | 捕獲／撤退結果、五項門檻及 ΔV 摘要 |
| `results/<scenario>/capture_envelope.csv`、`.png` | 埠間距及五項捕獲指標，真值與估測判定 |
| `results/<scenario>/phase_delta_v.csv`、`delta_v_budget.png` | 分模式 ΔV、預算餘額與推力 |
| `results/<scenario>/trajectory.csv` | 10 Hz，118 欄狀態／捕獲／預算資料 |
| `results/<scenario>/overview.png`、`diagnostics.png`、`sensor_fusion.png` | 軌跡、控制、感測器與零偏 |
| `results/<scenario>/rendezvous.mp4` | 全局軌跡＋對接埠近距離投影、任務模式與預算 |
| `results/<scenario>/simulation.mat` | MATLAB 結果結構與參數 |
| `results/<scenario>/initial.csv`、`noise.csv` | Replay 初值及標準常態雜訊 |
| `results/<scenario>/python_trajectory.csv` | Python 獨立結果 |

新增 trajectory 欄位：`port_true_*`／`port_est_*` 各 6 欄（gap、lateral、attitude、axial speed、lateral speed、relative rate），兩個 envelope pass flag、4 個 ΔV 帳本欄位、3 個力欄位及 alignment retries。trajectory 角度用 rad；capture_envelope.csv 明確將姿態和角速度轉為 deg、deg/s。

初值 29 個值：truth x(6)、estimate x(6)、truth q(4)、inertial body rate(3)、estimate q(4)、truth gyro bias(3)、truth accel bias(3)。雜訊 30 欄：實際加速度1:3、Camera4:5、LiDAR6、torque7:9、GNSS10:15、star16:18、gyro19:21、accelerometer22:24、gyro bias walk25:27、accel bias walk28:30。bias walk 乘 sqrt(dt)，其餘乘每樣本標準差。

`3 sqrt(trace(P))` 僅為 covariance 尺度參考，不是嚴格三維信賴球；NIS gate 與模型保守程度也不等於實際飛行精度保證。

## 參考與未涵蓋項目

- [NASA：Sun-synchronous orbit primer](https://science.nasa.gov/wp-content/uploads/2023/05/GDC_OrbitPrimer.pdf)
- [ESA NAPEOS：J2 與太陽同步軌道數學模型](https://dgnl7.esoc.esa.int/attachments/32834429/1/NAPEOS_MathModels_Algorithms.pdf)
- [NASA Navigation Filter Best Practices](https://soma.larc.nasa.gov/lws/pdf_files/14%20NASA_TP-2018-219822%2C%20Navigation%20Filter%20Best%20Practices.pdf)
- [MathWorks VideoWriter](https://www.mathworks.com/help/matlab/ref/videowriter.html)

仍未涵蓋：真實推進器分配與故障、推進劑耗損、J2／阻力長期軌道、目標自旋、光學影像處理、接觸力學與捕獲機構。Capture Ready 是符合暫定捕獲前條件，不能稱為已完成實體對接或飛行認證。
