# C05 撞瓶規劃節點（c05_planner）v0.2

一套程式、兩種模式，共用計分板、規劃器、控制器。取代你們車上的 c05_motion（規劃＋控制那一層），
底盤、RealSense、YOLO vision、IR 節點、Guard 照舊。**不修改你們任何原始檔。**

| 模式 | 何時 | 運作 |
|---|---|---|
| A 自己探索 | 沒有瓶位檔／檔案壞掉／`mode:=explore` | 固定巡場路線（左上出發：左側→左下障礙區→下菱形→右側→右上障礙區→上菱形→中間；右下出發反向），看到瓶子就插隊；巡完去最近的未探索區 |
| B 照片座標 | 有 `~/c05/bottles_prior.json` | 開機時讀檔＋預排整條路線；跑時鏡頭沿路修正 |

兩顆黃瓶一律排進路線（到了沒看到就跳過）；撞瓶順序不設固定規則，依當下價值／時間選。

## 開機與比賽流程
1. 放車 → 開機。`c05-button.service` 開機自動執行，綠色 ACT 燈慢閃＝規劃器還沒好。
2. 啟動底層與規劃器（`tools/c05_up.sh left|right`）。規劃器一啟動就讀瓶位檔、預算路線 → ACT 燈恆亮＝ARMED；這段期間速度指令一直是 0。
3. **短按 Pi 5 電源鍵 → 出發**（燈快閃）。60 秒到自動停。
4. 出界後放回另一個出發區，**按住電源鍵 1.5–4 秒 → 第二次出發**：預設換另一個起點、保留瓶子地圖、已倒的不再撞、時間接續、分數從 0。
   千萬不要按住 7 秒以上（Pi 韌體會強制斷電）。
   第一次要先設定：`HandlePowerKey=ignore`（見 tools/c05_button.py 開頭），不然按一下會關機。
5. 備案：外接按鈕 `--source gpio --pin N`（不可用 17/27/22/23，那是 IR）。腳位等接上 Pi 實測後再定。

## 不出界
- 路線只走在「車中心離黑線（2 cm 寬）≥ 8 cm、離外框 ≥ 5 cm、不進中圓」的區域。
- 路徑是 B-spline 曲率連續（沒有尖點），從目前車頭方向順著出發；速度依彎度自動降。
- 控制器每步預測 0.6 秒，會碰線就改用安全的動作。
- **定位：里程計＋鏡頭黑線校正。** 每秒 5 次從畫面抓黑線（只接受寬度符合 2 cm 細線、兩側是白墊的像素），
  用 RANSAC 擬合直線，**只跟地圖上的牆線與外框比對**（方向差 15° 內、距離 15 cm 內），菱形、中圓（含圖案）、陰影、瓶子邊緣都不拿來比對。
- 防卡死：5 秒沒動 → 轉向最空曠的方向再重規劃（只能前進，不倒車）。

## IR 要不要拔（模擬結論）
模擬加入實際大小的里程計漂移（60 秒約 15–20 cm），每組 12 場：

| 做法 | 出界 |
|---|---|
| 不校正（拔 IR） | 7/12 |
| 現在的 Guard（IR 碰線永久鎖） | 10/12 被鎖停 |
| IR 只當校正 | 4/12 |
| 鏡頭黑線校正（離線 5.5 cm） | 1/12 |
| 鏡頭校正＋IR 校正 | 2/12（沒有更好） |
| **鏡頭校正，離線加大到 8 cm（目前版本）** | **1/16** |
| 同上，鏡頭安裝誤差 2 cm/0.5° 沒校好 | 0/16 |

→ 定位靠鏡頭校正，IR 不是必要；**前提是鏡頭安裝誤差先校正**（見下）。拔 IR 後 Guard 要改成不讀 IR 的設定，或改由本節點直接輸出。

## 鏡頭安裝校正（週五實車做一次）
用你們錄的起點畫面算，鏡頭投影到地上大約偏 2–5 cm、1.7°（和你們瓶位修正值方向一致）。
車子用尺放在起點、看得到兩條不平行的線，ARMED 時：
```bash
ros2 service call /c05/calibrate_lines std_srvs/srv/Trigger
```
會收 3 秒畫面、擬合 (dx, dy, dyaw)，存到 `~/c05/line_calib.json`，之後每次啟動自動載入。

## 介面（已對你們的程式）
| 用途 | topic / 服務 | 型別 |
|---|---|---|
| 位姿 | `/odom` | nav_msgs/Odometry，按開始時錨定到起點 |
| 瓶子 | `/c05/observations` | String `[stamp, [[color, fwd, left], ...]]`，用 odom 歷史插值到影像時間 |
| 黑線 | `/camera/camera/color/image_raw`（+ aligned depth） | sensor_msgs/Image |
| IR（選用校正） | `/c05/ir_sensors` | UInt8MultiArray |
| 速度 | `/c05/v5/cmd_vel` | TwistStamped（base_link）→ Guard → /cmd_vel |
| 黃瓶通過 | `/c05/v5/yellow_passage` | String `[t, zone]`（**格式待對 Guard 確認**） |
| 開始／停止 | `/c05/start`、`/c05/stop` | std_srvs/Trigger |
| 重啟 | `/c05/restart` | String：空字串＝另一個起點，或 `left` / `right`，加 `,reset` 表示裁判扶起倒瓶 |
| 狀態 | `/c05/planner_status` | String JSON（計分板、路線、每顆瓶狀態） |
| 本機控制 | UDP 127.0.0.1:47805 | `start` `restart` `stop` `status` `calibrate`（給按鈕腳本） |

launch 參數：`start` `mode` `prior_file` `field_file`（可直接吃你們的 c05/field.json）`v_max`（預設 0.18）`w_max`（實車目前用 1.0）`ir_safe`（Guard 照舊時 true）`forward_only`。

## 檔案
```
c05_planner/c05_planner/  field.py 場地  grid.py 路徑格點  planner.py 規劃  scoreboard.py 計分板
                          mission.py 任務/控制/定位校正  line_detect.py 黑線偵測  node.py ROS2
                          sim.py 模擬  cli.py 離線工具
tools/  photo_to_coords.html 拍照匯入  c05_button.py 按鈕+燈  c05-button.service  probe_gpio.py  c05_up.sh（草稿）
```
離線測試：`python3 -m pytest -q test`、`python3 -m c05_planner.cli sim --start left --seed 3 --svg run.svg`、`python3 -m c05_planner.cli check bottles_prior.json`

## 還沒定 / 要實車確認
- Guard 的轉速上限（0.42 rad/s 會讓分數掉很多）、IR 鎖停要不要關：你們決定，我不改你們的檔案。
- `/c05/v5/yellow_passage` 的格式；vision 單獨啟動的指令（c05_up.sh 裡標 TODO）。
- 你們那幾層瓶位修正值：等實車測完再一起調。
- 車子收押後能不能放照片檔，要問裁判。

## v0.2.5 變更（減少轉向與對準時間）
- 撞擊判定：瓶子進入推板範圍（車前 0~14.5 cm、左右 ±9 cm）就算撞到，不必把車中心對準瓶子。
- 路線排序：轉向小於 20° 不計時間，大轉向計「角度/轉速 + 0.3 s」，所以會偏好不用大轉彎的順序。
- 穿越式路徑：下一瓶已知時，規劃一條平滑曲線經過目前瓶子（5 cm 內）直接接到下一瓶，撞完不停車。
- 路線時間估計改用實測值，不再用速度上限：參數 `plan_speed`（預設 0.15 m/s）、`plan_slack`（預設 0.10，保留 10% 剩餘時間）。v_max 調高也不會多排瓶子。

## v0.2.6 變更（防止停住超過 10 秒）
- 找到的停住原因：車子因為漂移或校正跳動進到黑線安全邊距內時，原地轉和所有弧線都被判定不安全，程式就輸出零速度。現在改成沿著「完全不壓線、而且離線越來越遠」的弧線慢慢退出來。
- 看門狗：4 秒內沒前進 5 cm（用原始里程計判斷），就清掉目前目標，轉向最空曠的方向往前開 3 秒，再重新規劃。參數 `watchdog_s`（預設 4.0）。狀態裡的 `watchdog_escapes` 是觸發次數，實測時如果不是 0 請告訴我。
- 規劃執行緒 2 秒沒有回應（當掉或被搶 CPU）時，改在控制迴圈直接規劃。
- 控制迴圈和規劃執行緒的程式例外都會被攔下來記錄，車子不會因此停住。

## v0.3.0 變更（以 v0.2.6 為基礎的小補丁，每項都可以單獨關掉）
| 補丁 | 參數（node） | 預設 | 說明 |
|---|---|---|---|
| 練習照片當參考 | `mode: practice`、`prior_file` | 關（要指定 mode） | 練習場的照片座標當「軟參考」：瓶子要鏡頭確認才算數，原位明明看得到卻沒看到 3 次就刪掉（`practice_misses`），看到新的瓶子就加入。同一個擺法拍多張照片用逗號分開，會平均。 |
| 記住多張擺法 | `layout_memory` | 開 | `prior_file: "a.json;b.json;c.json"`，分號分開不同擺法。開機時每個擺法都先算好路線；起步前在出發區就用鏡頭比對，對上了（≥85% 吻合）直接用那個擺法和它的路線；對不上就用所有擺法的混合（越多擺法都有的瓶子信心越高）。 |
| 靠線瓶 | `near_line_hits` | 開 | 瓶子在黑線安全邊距內時，最後 35 cm 改成直線衝過去，只要求車中心離黑線至少「目前定位誤差」（剛校正完 2 cm，每開 1 m 多 4 cm，最多 7 cm；沒校正時就是原本的 7 cm）。 |
| 倒車轉彎 | `reverse_turns` | 開，但要 `forward_only: false` 才會動作 | 原地轉不了的時候倒退 10 cm。 |
| 障礙區原路倒出 | `zone_retrace` | 開，但要 `forward_only: false` 才會動作 | 記住進障礙區的路線，撞完沿原路倒車出來。 |
| 每場記錄 | `run_log_dir` | `~/c05/runs` | 每一趟（含重啟前那一趟）存成一個 JSON：軌跡、目標、命令、事件、記錄訊息、參數。用 `tools/review_run.py 檔案.json` 產生路線圖和摘要。 |
| 規劃參數可調 | `planner_params` | `{}` | JSON，例如 `{"yellow_bonus": 8, "explore_discount": 0.6, "hit_overhead": 0.8}`。 |

**倒車注意**：隊上的 Guard 目前會拒絕負的線速度。要用倒車，Guard 要設定成接受 linear.x < 0，而且 `forward_only` 要設成 false。鏡頭看不到後面，所以倒車都很短，只靠里程計。
