# c05-planner：C05 機器人向前衝 撞瓶規劃程式

這是我們自己寫的規劃節點（`c05_planner`，ROS2），取代車上原本的 c05_motion。
套件的詳細說明（模式 A／B、開機流程、參數）在 [PLANNER.md](PLANNER.md)。

**不含**隊伍原本的機器人程式、rosbag 錄影、YOLO 模型（模型太大，放在 Pi 和電腦備份裡）。

## 目錄

| 路徑 | 內容 |
|---|---|
| `c05_planner/` | ROS2 套件本體（規劃器、計分板、控制、模擬、測試） |
| `tools/photo_to_coords.html` | 照片轉瓶子座標工具（產生 bottles_prior.json） |
| `tools/c05_up.sh`、`c05_button.py`、`c05-button.service`、`probe_gpio.py` | 啟動腳本與按鈕相關工具 |
| `PLANNER.md` | 套件說明（跟著每個版本更新） |

## 版本

每一個版本是 `main` 上的一個 commit，另外有一個同名的分支 `version/vX.Y.Z` 固定指向那一版（當作版本標籤用，不要在這些分支上改東西）：

| 版本（分支 `version/…`） | 重點 |
|---|---|
| `v0.1` | 第一版：格點地圖＋路線、計分板、模擬 |
| `v0.2` | 模式 A 探索／模式 B 照片座標、鏡頭黑線校正、按鈕工具 |
| `v0.2.1` | 接上車上實際的 topic，裝到 Pi 上的第一版 |
| `v0.2.2`、`v0.2.3` | 實車測試後的修正 |
| `v0.2.4` | Run 4（照片模式，0.18 m/s）自評 23 分的版本，目前 Pi 上跑的版本 |
| `v0.2.5` | 鏟子撞擊範圍、轉彎成本排序、連續撞瓶、用實測速度估路線時間 |
| `v0.2.6` | 防卡死（離線太近時脫困、4 秒看門狗）。**之後的修改都以這版為基礎，一次一個小補丁、用參數開關** |
| `v0.3.0` | 小補丁（都可用參數關掉）：練習照片軟參考、記住多張擺法並自動比對、靠線瓶放寬、倒車轉彎與障礙區原路倒出（要 Guard 允許倒車）、每場記錄＋`tools/review_run.py`、規劃參數可調 |
| `v0.3.1` | 電源鍵手動選擺法 A～F、照片工具 Plan 合併檔、自動比對加強、手放起點（鏡頭修正）、角度修正後里程計方向跟著轉、右下起點 (3.33,0.18) |

之後每出一個新版本，就在 `main` 新增一個 commit，並建立分支 `version/v0.2.7` 指向它。

在 GitHub 網頁上：點左上角的分支選單（顯示 `main` 的地方）就能切換到任何一版瀏覽或下載。

## 怎麼退回舊版本

先取得程式（第一次）：
```bash
git clone https://github.com/willy950108/c05-planner.git
cd c05-planner
```

**只是想拿舊版來跑（最常用、最安全）：**
```bash
git branch -r                    # 列出所有版本
git checkout origin/version/v0.2.4   # 切到 v0.2.4 的檔案
# 裝到 Pi 後測試完，回到最新版：
git checkout main
```

**比較兩個版本改了什麼：**
```bash
git diff origin/version/v0.2.4 origin/version/v0.2.6 --stat
git diff origin/version/v0.2.4 origin/version/v0.2.6 -- c05_planner/c05_planner/mission.py
```

**確定舊版比較好，要讓主線退回去（保留歷史，不刪任何東西）：**
```bash
git checkout main
git revert --no-edit origin/version/v0.2.4..HEAD   # 把 v0.2.4 之後的改動反向做一次
git push
```
這樣新版本的程式碼還留在歷史裡，之後想再拿回來也可以。

**只想退回單一檔案：**
```bash
git checkout origin/version/v0.2.4 -- c05_planner/c05_planner/planner.py
git commit -m "planner.py 退回 v0.2.4"
```

不想用指令的話，也可以在 GitHub 網頁上用分支選單切到 `version/v0.2.4`，再按 Code → Download ZIP 下載那一版。

## 裝到 Pi

Pi 上的工作區是 `~/ros2_ws/c05_ours/ws`。把 `c05_planner/` 放到 `ws/src/` 後：
```bash
cd ~/ros2_ws/c05_ours/ws && colcon build --packages-select c05_planner && source install/setup.bash
```

## TODO

- [ ] 加入 Pi 端檔案：`up.sh`、`startkey`、Guard 設定檔副本、`bottles_prior.json`。
      這些檔案在 Pi 的 `~/ros2_ws/c05_ours/` 和電腦備份 `Downloads\c05_ours_backup_20261210\c05_ours_backup.tgz` 裡，之後由 Pi 測試那邊補上。
