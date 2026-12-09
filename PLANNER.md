# C05 撞瓶規劃節點（c05_planner）＋ 拍照匯入工具

一套程式、兩種模式，共用計分板、規劃器和控制器：

| 模式 | 什麼時候用 | 怎麼運作 |
|---|---|---|
| **A 自己探索** | 沒有瓶位檔、檔案壞掉，或 `mode:=explore` | 照固定巡場路線走（左上出發：左側 → 左下障礙區 → 下菱形 → 右側 → 右上障礙區 → 上菱形 → 中間），YOLO 一看到瓶子就重新排順序插隊去撞；巡完還有沒找到的瓶子，就去最近的未探索區 |
| **B 照片座標** | 有 `bottles_prior.json` | 開機時讀檔、預先排好整條路線；跑的時候鏡頭沿路修正位置，照片上有但現場沒有的瓶子會被跳過，照片漏掉的會被補上 |

兩顆黃瓶一律強制排進路線（模式 A 預設在兩個菱形中心），到了沒看到就跳過。

## 開機流程（照你們的比賽流程）

1. 車子放進出發區，啟動鏡頭、底盤、YOLO，再啟動本節點。
2. 節點一啟動就**讀瓶位檔並預先算好路線**（約 1–2 秒），進入 `ARMED`。這段期間 `cmd_vel` 一直送 0，車子不會動。
3. 按開始鈕（發 `/c05/start`）才開始動，不用等讀檔。
4. 60 秒到自動停車。

## 第二次機會（重啟）

出界後把車放回出發區，發：

```bash
ros2 topic pub --once /c05/restart std_msgs/String "data: left"     # 或 right
ros2 topic pub --once /c05/restart std_msgs/String "data: left,reset"  # 裁判把倒的瓶子扶起來時
```

保留瓶子地圖、已倒的瓶子不再去撞、時間接續、本次分數從 0 起算，位姿重設到出發點。
「倒掉的瓶子會不會被扶起來」要問裁判，扶起來就加 `,reset`。

## 不出界的做法

- 路線只走在「車中心離每條黑線（寬 2 cm）至少 5.5 cm、離外框 4 cm、不進中圓」的區域，用地圖上的線段算。
- 控制器每一步往前預測 0.5 秒的軌跡，碰到任何黑線 1.2 cm 內就改成原地對準，絕不切彎。
- 防卡死：一直下指令卻 5 秒沒移動超過 3 cm → 後退（先確認後方安全）並換目標。這只是最後保險。
- 兩個菱形可以壓過，規劃器不避開。

## 檔案

```
c05_planner/                ROS2 ament_python 套件
  c05_planner/field.py      場地幾何（預設值＝我們確認過的地圖；可用 config/field.json 覆蓋）
  c05_planner/scoreboard.py 計分板＋瓶子追蹤（expected / upright / hit_pending / fallen / missing）
  c05_planner/planner.py    路線規劃（價值/時間的定向越野問題：貪婪插入＋2-opt＋隨機重啟）、鏡頭視野、巡場路線
  c05_planner/grid.py       3 cm 格點最短路徑＋拉直
  c05_planner/mission.py    任務流程：prestart / start / step / restart、控制器、防卡死
  c05_planner/node.py       ROS2 外殼（topic 名稱全部是參數）
  c05_planner/sim.py        模擬器（鏡頭漏看＋雜訊、撞倒機率、出界判定、10 秒不動判定）
  c05_planner/cli.py        不用 ROS 的工具：check（檢查瓶位檔＋印出路線）、sim
  test/test_core.py         單元測試
tools/photo_to_coords.html  拍照匯入工具（瀏覽器打開即可，可離線）
```

## 不用 ROS 先試

```bash
cd c05_planner
python3 -m pytest -q test
python3 -m c05_planner.cli sim --start left --seed 3 --svg run.svg          # 模式 A
python3 -m c05_planner.cli sim --start left --prior bottles_prior.json      # 模式 B
python3 -m c05_planner.cli check bottles_prior.json --start left            # 檢查照片檔、印出撞瓶順序
```

## 上車（ROS2 Humble）

```bash
cp -r c05_planner ~/ros2_ws/src/ && cd ~/ros2_ws && colcon build --packages-select c05_planner
source install/setup.bash
ros2 launch c05_planner c05_planner.launch.py start:=left mode:=auto \
     prior_file:=~/c05/bottles_prior.json pose_topic:=/odom detections_topic:=/c05/detections
```

**topic 介面目前是假設的，要對你們的程式確認：**

| 用途 | 預設 topic | 型別 | 內容 |
|---|---|---|---|
| 位姿 | `/odom` | nav_msgs/Odometry | `pose_in_field:=false` 時視為從出發點起算的里程計；`true` 時直接是場地座標 |
| 瓶子偵測 | `/c05/detections` | std_msgs/String | JSON：`[{"color":"blue","x":1.2,"y":0.8}]`，場地座標（或 `detections_frame:=base` 車身座標）；顏色 blue/red/yellow/green/fallen |
| 速度 | `/cmd_vel` | geometry_msgs/Twist | |
| 開始 | `/c05/start` | std_msgs/Empty | |
| 重啟 | `/c05/restart` | std_msgs/String | `left` / `right` / `left,reset` |
| 狀態 | `/c05/status` | std_msgs/String | JSON 計分板、目前目標、路線、每顆瓶子狀態 |

## 拍照工具用法

1. 從場邊拍一張看得到整個場地的照片（越高越好，四個角都要入鏡）。
2. 打開 `tools/photo_to_coords.html` → 選照片。
3. 對位：下拉選一個參考點（外框四角、線段端點……），按「標這個點」，在照片上點它；至少 4 點，建議 6 點以上。完成後照片上會疊出青色場地線，對不齊就是點錯了；右邊會顯示每點誤差。
4. 標瓶子：選顏色（鍵盤 1 藍 2 紅 3 黃 4 綠），點每顆瓶子的**底部中心**。右邊會即時算出座標、畫出俯視小地圖、提示各色數量是否符合 15/6/2/2。
5. 下載 `bottles_prior.json`，放到車上 `prior_file` 的位置。可先跑 `cli check` 確認。

## 假設（需要你們確認）

- 車身外形：前 11 cm、後 13 cm、半寬 11 cm（取自你們測試紀錄的 extents）；換大輪子後若變寬要改 `Field(footprint=...)`。
- 鏡頭在車頭中心往前 6 cm；可靠視野 40–90 cm、左右 ±28°。
- 速度上限 0.21 m/s、角速度 2.0 rad/s。
- 練習場只有 24 瓶，模擬時另加一顆假設的紅瓶 P25 (2.90, 0.50)。
- 左下障礙區開口 x=10–40 cm、右上開口 x=310–335 cm（照我們確認的地圖；你們舊程式裡是 12–42 cm，請以實際量的為準）。
- **賽前把檔案放進車子是否允許**（車子會被收押、不能無線控制）要先問裁判；不允許就只用模式 A。
