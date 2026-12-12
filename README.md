# Space Tanker GNC

| 版本 | MATLAB 入口 | 設定與驗證 |
|---|---|---|
| 模擬一：GNSS／星象儀／IMU 早期版 | [simulation-1/main.m](simulation-1/main.m) | [設定說明](simulation-1/README.md) · [驗證紀錄](simulation-1/VALIDATION.txt) |
| 模擬二：多頻率感測器與最終接近版 | [simulation-2/main.m](simulation-2/main.m) | [設定說明](simulation-2/README.md) · [驗證紀錄](simulation-2/VALIDATION.txt) |

在 MATLAB 將目前資料夾切換到要執行的版本，再執行 `main`。同一工作階段要切換版本時，可先執行 `restoredefaultpath`、`clear functions`，再切到另一個版本，避免共用名稱的 `+gnc` 套件留在搜尋路徑上。

Python 交叉驗證使用各版本 `python/requirements.txt` 所列的依賴。每個版本執行後會在自己的 `results/` 產生 CSV、圖表與動畫。

影片、MAT 檔與完整重算資料可隨 GitHub Release 提供下載。
