# Space Tanker GNC

| 版本 | MATLAB 入口 | 設定與驗證 |
|---|---|---|
| 模擬一 · 400 km，Camera、LiDAR，6 狀態 EKF，接近至 8 m HOLD | [simulation-1/main.m](simulation-1/main.m) | [設定說明](simulation-1/README.md) · [驗證紀錄](simulation-1/VALIDATION.txt) |
| 模擬二 · 500 km，Camera、LiDAR、GNSS、星象儀、IMU，15 狀態 ESKF，最終接近至 Capture Ready | [simulation-2/main.m](simulation-2/main.m) | [設定說明](simulation-2/README.md) · [驗證紀錄](simulation-2/VALIDATION.txt) |

## 模擬動畫（MP4）

| 情境 | 模擬一 | 模擬二 |
|---|---|---|
| 正常接近 | [8 m HOLD](simulation-1/videos/nominal.mp4) | [Capture Ready](simulation-2/videos/nominal.mp4) |
| 接近途中感測器失效 | [光學失效與撤退](simulation-1/videos/failure.mp4) | [多感測器失效與撤退](simulation-2/videos/failure.mp4) |
| 最終接近失效 | — | [最終接近中止與撤退](simulation-2/videos/final_failure.mp4) |

點選影片連結後，可在 GitHub 檔案頁使用 **Download raw file** 下載 MP4。

## 執行

在 MATLAB 將目前資料夾切換到要執行的版本，再執行 `main`。同一工作階段要切換版本時，可先執行 `restoredefaultpath`、`clear functions`，再切到另一個版本，避免共用名稱的 `+gnc` 套件留在搜尋路徑上。

Python 交叉驗證使用各版本 `python/requirements.txt` 所列的依賴。每個版本執行後會在自己的 `results/` 產生 CSV、圖表與動畫。

各版本的 `videos/` 收錄驗證時產生的影片。重新執行後，最新版影片位於該版本的 `results/<情境>/rendezvous.mp4`。
