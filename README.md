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
| `pi/` | Pi 端檔案（2026-12-10 從 Pi `~/ros2_ws/c05_ours/` 備份）：`up.sh` 啟動、`startkey/` 電源鍵、`guard/` Guard 設定檔副本與不接 IR 的啟動、`line_calib.json` 鏡頭校正、`field_ours.json`、`bottles_prior.json` 與 `priors/` 擺法、`run_report.py` 等工具 |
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
| `v0.3.2` | Run 13～20 之後的修正（都可用參數關掉）：目標鎖定、嚴格判定不見、沒路線不原地轉、順路撞、角落瓶 3 秒放棄、最後 15 秒不跑遠、角度修正上限 20°；加入 `pi/` Pi 端檔案 |
| `v0.3.3` | 探索模式：靠牆瞄一眼、中場掃描、場外偵測拉回、同色數量上限、重複瓶合併（修正重複計分）、倒瓶要確認才算紅瓶獎勵、順帶撞倒不算不見 |
| `v0.3.4` | 出發前先規劃好直接出發、撞了沒倒換目標（紅瓶例外）、找第 6 支紅瓶；順路撞、右下先掃右邊有寫但預設關 |
| `v0.3.5` | 每支瓶子時間上限 `time_cap`（預設關），PLANNER.md 加今天實車 A/B/C 測試的開關 |
| `v0.3.6` | 出發方式改回 v0.3.3（`armed_route` 預設關）、`time_cap` 預設開 |
| `v0.3.7` | `soft_margin`（遠離黑線走）、`nudge`（順手撞旁邊 8～20 cm 的瓶子），都預設關 |
| `v0.3.8` | 紀錄加 `time_cap_drops`、PLANNER.md 實車測試計畫（A／A0／C／D） |
| `v0.3.9` | 圓圈只照正投影（取消 50 cm 跳過）、目標掉了的三種接法 `drop_policy`、`giveup_final`、開場 5 秒不瞄、紀錄 `nearest_fallbacks` |
| `v0.3.10` | B 組設預設、靠線瓶擋板碰到就好（plow_reach）、黑線校正上限 45 cm、glance:=false 連中場掃描一起關、倒瓶確認／打滑脫困（開關）、擋板尺寸參數 |
| `v0.3.11` | 靠線／障礙區瓶子最後一段用鏡頭相對位置衝（relative_charge）、時間上限 5 秒（edge_cap） |
| `v0.3.12` | 照片地圖補正（廣角拉伸 x×0.957、y×0.930、黃瓶放菱形中心、框外 15 cm 內拉回不丟） |
| `v0.3.14-speed` | 加速預設組 speed_preset（cruise 直線 0.24／fast 0.22＋轉 1.3／fast_cruise），預設關，用 ~/ros2_ws/c05_ours/speed_preset 檔切換 |

之後每出一個新版本，就在 `main` 新增一個 commit，並建立分支 `version/v0.3.14-speed` 指向它。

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

- [x] 加入 Pi 端檔案（放在 `pi/`，2026-12-10 的 Pi 備份，已檢查沒有密碼或金鑰）。
- [ ] Pi 的 `startkey` 還要加上「開始前長按 = 換擺法」（v0.3.1 起的功能，`tools/c05_button.py` 已經有）。
- [ ] Run 32：下半部撞黃瓶前應該可以先撞紅瓶。等 Pi 連上、拿到 Run 32 紀錄後，確認是紅瓶還沒看到，還是被目標鎖定（30%）擋住。
- [ ] 擋板延伸：靠近目標後轉一小段，用擋板把旁邊的瓶子揮倒（高分瓶穩定之後再做）。
- [ ] 模擬改得像實車影片（瓶子卡車底、瓶推瓶、近距離漏看、轉彎打滑、障礙區角落對不準）。
- [ ] `pi/up.sh` 裡的註解還寫 v0.2.1，Pi 更新規劃器版本後一起改。

## 比賽最終版（12-12）
分支 `version/v0.3.15-final`：Pi 上實際比賽用的版本，從 Pi 備份 `c05_v0.3.15_final.tgz` 原樣放進來（Pi 版 v0.3.13 ＋ 加速預設組 ＋ 固定 26 點地圖、顏色由鏡頭決定、轉向 2.0、探索模式不再假設黃瓶在菱形）。Pi 端檔案（up.sh、run_planner.sh、speed_mode.sh、p0313_*.yaml、plans/、guard/、startkey/）在 `pi/`。這個分支沒有合併回 main。
