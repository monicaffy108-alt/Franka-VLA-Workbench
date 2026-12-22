# LIBERO-100 任务总览：提示与场景布置

本文整理 LIBERO-100 的全部 100 个任务，即 LIBERO-90（90 个短任务）加 LIBERO-10（10 个长任务）。任务名与英文提示取自 LIBERO 官方 `libero/libero/benchmark/libero_suite_task_map.py`，提示为 benchmark 从 BDDL 文件名还原的 language 字段；场景布置取自各任务对应的 BDDL（`libero_90/*.bddl`、`libero_10/*.bddl`）中的 `:fixtures`、`:objects`、`:regions`、`:init` 与 `:goal`。

几点说明：

- 每个任务带 50 个初始状态（`.pruned_init`）。BDDL 只给出桌面坐标系下的放置区域（`ranges` 为 `x_min y_min x_max y_max`），实际物体位置在每个区域内随机采样，所以下文只给相对方位，不给精确坐标。
- 方位按桌面坐标换算：`x` 正方向为“前”（靠近机器人一侧），负方向为“后”；`y` 正方向为“右”，负方向为“左”。
- 场景共三张桌子：`kitchen_table`（厨房）、`living_room_table`（客厅）、`study_table`（书房）。同场景组的家具与干扰物基本相同，任务差异集中在目标物体、初始摆放和目标条件。
- “官方 id”是该任务在所属 suite 内的 0 基编号，与 `Benchmark.get_task(i)` 一致；LIBERO-10 在多任务评测中默认会按 `task_order` 打乱顺序，这里按 suite map 的原始顺序列出。
- 柜子类场景中，`wooden_cabinet`/`white_cabinet` 都有顶层（top）、中层（middle）、底层（bottom）三个抽屉式区域，柜顶（top side）可放物体。
- 每条任务在表格最右侧附一张 512×512 截图，由 LIBERO/MuJoCo 仿真器按该任务的**第一个初始状态**（`.pruned_init` 第 0 个）渲染，视角为 `agentview`，图片存放在 `libero_100_screenshots/`。截图只反映第 0 个初始状态，其他采样状态的物体位置会略有不同。

---

## 一、LIBERO-90（90 个短任务）

### 厨房场景（46 个任务）

#### KITCHEN_SCENE10（6 个任务）

场景：厨房桌面。木质三层橱柜放在桌面左缘，**顶层抽屉初始打开**。桌面上有黑碗（后中）、黄油两块（右侧前、后各一块）、巧克力布丁（中央偏右）。

| 官方 id | 提示（英文原文） | 中文 | 初始布置与目标 | 截图 |
| --- | --- | --- | --- | --- |
| 0 | close the top drawer of the cabinet | 关闭橱柜顶层抽屉 | 初始：顶层抽屉打开，其余物体在桌上作干扰。目标：关闭顶层抽屉。 <img src="libero_100_screenshots/libero_90/000_KITCHEN_SCENE10_close_the_top_drawer_of_the_cabinet.png" width="160"> |
| 1 | close the top drawer of the cabinet and put the black bowl on top of it | 关闭顶层抽屉，并把黑碗放在柜顶 | 初始：顶层抽屉打开，黑碗在桌面后中。目标：关闭顶层抽屉，再把黑碗放到柜顶。 <img src="libero_100_screenshots/libero_90/001_KITCHEN_SCENE10_close_the_top_drawer_of_the_cabinet_and_put_the_black_bowl_on_top_of_it.png" width="160"> |
| 2 | put the black bowl in the top drawer of the cabinet | 把黑碗放进橱柜顶层抽屉 | 初始：顶层抽屉打开，黑碗在桌面后中。目标：把黑碗放入顶层抽屉。 <img src="libero_100_screenshots/libero_90/002_KITCHEN_SCENE10_put_the_black_bowl_in_the_top_drawer_of_the_cabinet.png" width="160"> |
| 3 | put the butter at the back in the top drawer of the cabinet and close it | 把后排黄油放进顶层抽屉并关上 | 初始：两块黄油在右侧，后排一块在右后、前排一块在右中。目标：把后排黄油放入顶层抽屉并关闭。 <img src="libero_100_screenshots/libero_90/003_KITCHEN_SCENE10_put_the_butter_at_the_back_in_the_top_drawer_of_the_cabinet_and_close_it.png" width="160"> |
| 4 | put the butter at the front in the top drawer of the cabinet and close it | 把前排黄油放进顶层抽屉并关上 | 初始：同上，区分右前/右后两块黄油。目标：把前排黄油放入顶层抽屉并关闭。 <img src="libero_100_screenshots/libero_90/004_KITCHEN_SCENE10_put_the_butter_at_the_front_in_the_top_drawer_of_the_cabinet_and_close_it.png" width="160"> |
| 5 | put the chocolate pudding in the top drawer of the cabinet and close it | 把巧克力布丁放进顶层抽屉并关上 | 初始：布丁在桌面中央偏右。目标：把布丁放入顶层抽屉并关闭。 <img src="libero_100_screenshots/libero_90/005_KITCHEN_SCENE10_put_the_chocolate_pudding_in_the_top_drawer_of_the_cabinet_and_close_it.png" width="160"> |

#### KITCHEN_SCENE1（5 个任务）

场景：厨房桌面。木质三层橱柜在桌面左缘，**三个抽屉初始全关**。桌面上有黑碗（中央）和盘子（右中）。

| 官方 id | 提示（英文原文） | 中文 | 初始布置与目标 | 截图 |
| --- | --- | --- | --- | --- |
| 6 | open the bottom drawer of the cabinet | 打开橱柜底层抽屉 | 初始：抽屉全关，黑碗与盘子在桌上。目标：拉开底层抽屉。 <img src="libero_100_screenshots/libero_90/006_KITCHEN_SCENE1_open_the_bottom_drawer_of_the_cabinet.png" width="160"> |
| 7 | open the top drawer of the cabinet | 打开橱柜顶层抽屉 | 初始：抽屉全关。目标：拉开顶层抽屉。 <img src="libero_100_screenshots/libero_90/007_KITCHEN_SCENE1_open_the_top_drawer_of_the_cabinet.png" width="160"> |
| 8 | open the top drawer of the cabinet and put the bowl in it | 打开顶层抽屉并把碗放进去 | 初始：顶层抽屉关闭，黑碗在中央。目标：打开顶层抽屉，把黑碗放入。 <img src="libero_100_screenshots/libero_90/008_KITCHEN_SCENE1_open_the_top_drawer_of_the_cabinet_and_put_the_bowl_in_it.png" width="160"> |
| 9 | put the black bowl on the plate | 把黑碗放到盘子上 | 初始：黑碗中央、盘子右中。目标：抓起黑碗放到盘子上。 <img src="libero_100_screenshots/libero_90/009_KITCHEN_SCENE1_put_the_black_bowl_on_the_plate.png" width="160"> |
| 10 | put the black bowl on top of the cabinet | 把黑碗放到柜顶 | 初始：黑碗在中央。目标：把黑碗放到橱柜顶部。 <img src="libero_100_screenshots/libero_90/010_KITCHEN_SCENE1_put_the_black_bowl_on_top_of_the_cabinet.png" width="160"> |

#### KITCHEN_SCENE2（7 个任务）

场景：厨房桌面。木质橱柜在左缘。桌面上有**三个黑碗**：前排（右前）、中间（右中）、后排（后中）；另有一个盘子（中央）。

| 官方 id | 提示（英文原文） | 中文 | 初始布置与目标 | 截图 |
| --- | --- | --- | --- | --- |
| 11 | open the top drawer of the cabinet | 打开橱柜顶层抽屉 | 初始：三个黑碗与盘子在桌上，抽屉关闭。目标：拉开顶层抽屉。 <img src="libero_100_screenshots/libero_90/011_KITCHEN_SCENE2_open_the_top_drawer_of_the_cabinet.png" width="160"> |
| 12 | put the black bowl at the back on the plate | 把后排黑碗放到盘子上 | 初始：后排碗在后中、盘子中央。目标：抓后排黑碗放到盘子上。 <img src="libero_100_screenshots/libero_90/012_KITCHEN_SCENE2_put_the_black_bowl_at_the_back_on_the_plate.png" width="160"> |
| 13 | put the black bowl at the front on the plate | 把前排黑碗放到盘子上 | 初始：前排碗在右前。目标：抓前排黑碗放到盘子上。 <img src="libero_100_screenshots/libero_90/013_KITCHEN_SCENE2_put_the_black_bowl_at_the_front_on_the_plate.png" width="160"> |
| 14 | put the middle black bowl on the plate | 把中间黑碗放到盘子上 | 初始：中间碗在右中。目标：抓中间黑碗放到盘子上。 <img src="libero_100_screenshots/libero_90/014_KITCHEN_SCENE2_put_the_middle_black_bowl_on_the_plate.png" width="160"> |
| 15 | put the middle black bowl on top of the cabinet | 把中间黑碗放到柜顶 | 初始：中间碗在右中。目标：把中间碗放到橱柜顶部。 <img src="libero_100_screenshots/libero_90/015_KITCHEN_SCENE2_put_the_middle_black_bowl_on_top_of_the_cabinet.png" width="160"> |
| 16 | stack the black bowl at the front on the black bowl in the middle | 把前排黑碗叠到中间黑碗上 | 初始：前排碗在右前、中间碗在右中。目标：把前排碗叠放到中间碗上。 <img src="libero_100_screenshots/libero_90/016_KITCHEN_SCENE2_stack_the_black_bowl_at_the_front_on_the_black_bowl_in_the_middle.png" width="160"> |
| 17 | stack the middle black bowl on the back black bowl | 把中间黑碗叠到后排黑碗上 | 初始：中间碗在右中、后排碗在后中。目标：把中间碗叠放到后排碗上。 <img src="libero_100_screenshots/libero_90/017_KITCHEN_SCENE2_stack_the_middle_black_bowl_on_the_back_black_bowl.png" width="160"> |

#### KITCHEN_SCENE3（4 个任务）

场景：厨房桌面。平面灶台（`flat_stove`）在桌面右后，**初始关闭**。桌面上有炒锅（左中）和摩卡壶（中央偏前）。

| 官方 id | 提示（英文原文） | 中文 | 初始布置与目标 | 截图 |
| --- | --- | --- | --- | --- |
| 18 | put the frying pan on the stove | 把炒锅放到灶台上 | 初始：炒锅在左中。目标：把炒锅放到灶台加热区。 <img src="libero_100_screenshots/libero_90/018_KITCHEN_SCENE3_put_the_frying_pan_on_the_stove.png" width="160"> |
| 19 | put the moka pot on the stove | 把摩卡壶放到灶台上 | 初始：摩卡壶在中央偏前。目标：把摩卡壶放到灶台加热区。 <img src="libero_100_screenshots/libero_90/019_KITCHEN_SCENE3_put_the_moka_pot_on_the_stove.png" width="160"> |
| 20 | turn on the stove | 打开灶台 | 初始：灶台关闭。目标：把灶台开关转到开启状态。 <img src="libero_100_screenshots/libero_90/020_KITCHEN_SCENE3_turn_on_the_stove.png" width="160"> |
| 21 | turn on the stove and put the frying pan on it | 打开灶台并把炒锅放上去 | 初始：灶台关闭、炒锅在左中。目标：先开灶台，再把炒锅放到加热区。 <img src="libero_100_screenshots/libero_90/021_KITCHEN_SCENE3_turn_on_the_stove_and_put_the_frying_pan_on_it.png" width="160"> |

#### KITCHEN_SCENE4（6 个任务）

场景：厨房桌面。白色三层橱柜在桌面右缘，**底层抽屉初始打开**；酒架（`wine_rack`）在左后。桌面上有黑碗（中央偏左）和酒瓶（后中）。

| 官方 id | 提示（英文原文） | 中文 | 初始布置与目标 | 截图 |
| --- | --- | --- | --- | --- |
| 22 | close the bottom drawer of the cabinet | 关闭橱柜底层抽屉 | 初始：底层抽屉打开。目标：推回底层抽屉。 <img src="libero_100_screenshots/libero_90/022_KITCHEN_SCENE4_close_the_bottom_drawer_of_the_cabinet.png" width="160"> |
| 23 | close the bottom drawer of the cabinet and open the top drawer | 关闭底层抽屉并打开顶层抽屉 | 初始：底层打开、顶层关闭。目标：关底层，再拉开顶层。 <img src="libero_100_screenshots/libero_90/023_KITCHEN_SCENE4_close_the_bottom_drawer_of_the_cabinet_and_open_the_top_drawer.png" width="160"> |
| 24 | put the black bowl in the bottom drawer of the cabinet | 把黑碗放进橱柜底层抽屉 | 初始：底层抽屉打开，黑碗在中央偏左。目标：把黑碗放入底层抽屉。 <img src="libero_100_screenshots/libero_90/024_KITCHEN_SCENE4_put_the_black_bowl_in_the_bottom_drawer_of_the_cabinet.png" width="160"> |
| 25 | put the black bowl on top of the cabinet | 把黑碗放到柜顶 | 初始：黑碗在中央偏左。目标：把黑碗放到白色橱柜顶部。 <img src="libero_100_screenshots/libero_90/025_KITCHEN_SCENE4_put_the_black_bowl_on_top_of_the_cabinet.png" width="160"> |
| 26 | put the wine bottle in the bottom drawer of the cabinet | 把酒瓶放进橱柜底层抽屉 | 初始：底层抽屉打开，酒瓶在后中。目标：把酒瓶放入底层抽屉。 <img src="libero_100_screenshots/libero_90/026_KITCHEN_SCENE4_put_the_wine_bottle_in_the_bottom_drawer_of_the_cabinet.png" width="160"> |
| 27 | put the wine bottle on the wine rack | 把酒瓶放到酒架上 | 初始：酒瓶在后中，酒架在左后。目标：把酒瓶放到酒架顶部。 <img src="libero_100_screenshots/libero_90/027_KITCHEN_SCENE4_put_the_wine_bottle_on_the_wine_rack.png" width="160"> |

#### KITCHEN_SCENE5（5 个任务）

场景：厨房桌面。白色三层橱柜在桌面右缘，**顶层抽屉初始打开**。桌面上有黑碗（中央偏左）、盘子（左中，更靠左）、番茄沙司（左后）。

| 官方 id | 提示（英文原文） | 中文 | 初始布置与目标 | 截图 |
| --- | --- | --- | --- | --- |
| 28 | close the top drawer of the cabinet | 关闭橱柜顶层抽屉 | 初始：顶层抽屉打开。目标：推回顶层抽屉。 <img src="libero_100_screenshots/libero_90/028_KITCHEN_SCENE5_close_the_top_drawer_of_the_cabinet.png" width="160"> |
| 29 | put the black bowl in the top drawer of the cabinet | 把黑碗放进橱柜顶层抽屉 | 初始：顶层打开，黑碗在中央偏左。目标：把黑碗放入顶层抽屉。 <img src="libero_100_screenshots/libero_90/029_KITCHEN_SCENE5_put_the_black_bowl_in_the_top_drawer_of_the_cabinet.png" width="160"> |
| 30 | put the black bowl on the plate | 把黑碗放到盘子上 | 初始：黑碗中央偏左、盘子左中。目标：把黑碗放到盘子上。 <img src="libero_100_screenshots/libero_90/030_KITCHEN_SCENE5_put_the_black_bowl_on_the_plate.png" width="160"> |
| 31 | put the black bowl on top of the cabinet | 把黑碗放到柜顶 | 初始：黑碗在中央偏左。目标：把黑碗放到白色橱柜顶部。 <img src="libero_100_screenshots/libero_90/031_KITCHEN_SCENE5_put_the_black_bowl_on_top_of_the_cabinet.png" width="160"> |
| 32 | put the ketchup in the top drawer of the cabinet | 把番茄沙司放进橱柜顶层抽屉 | 初始：顶层打开，番茄沙司在左后。目标：把它放入顶层抽屉。 <img src="libero_100_screenshots/libero_90/032_KITCHEN_SCENE5_put_the_ketchup_in_the_top_drawer_of_the_cabinet.png" width="160"> |

#### KITCHEN_SCENE6（2 个任务）

场景：厨房桌面。微波炉在桌面右缘，**门初始打开**。桌面上有白瓷杯（左后）和黄白相间的杯子（中央）。

| 官方 id | 提示（英文原文） | 中文 | 初始布置与目标 | 截图 |
| --- | --- | --- | --- | --- |
| 33 | close the microwave | 关上微波炉 | 初始：微波炉门打开。目标：把门关上。 <img src="libero_100_screenshots/libero_90/033_KITCHEN_SCENE6_close_the_microwave.png" width="160"> |
| 34 | put the yellow and white mug to the front of the white mug | 把黄白杯放到白杯前面 | 初始：白瓷杯在左后、黄白杯在中央。目标：把黄白杯移到白瓷杯前方的区域（左前）。 <img src="libero_100_screenshots/libero_90/034_KITCHEN_SCENE6_put_the_yellow_and_white_mug_to_the_front_of_the_white_mug.png" width="160"> |

#### KITCHEN_SCENE7（3 个任务）

场景：厨房桌面。微波炉在桌面左中，**门初始关闭**；白碗放在微波炉顶上。盘子在桌面中央。

| 官方 id | 提示（英文原文） | 中文 | 初始布置与目标 | 截图 |
| --- | --- | --- | --- | --- |
| 35 | open the microwave | 打开微波炉 | 初始：微波炉关闭，白碗在炉顶。目标：把微波炉门打开。 <img src="libero_100_screenshots/libero_90/035_KITCHEN_SCENE7_open_the_microwave.png" width="160"> |
| 36 | put the white bowl on the plate | 把白碗放到盘子上 | 初始：白碗在微波炉顶上、盘子中央。目标：取下白碗放到盘子上。 <img src="libero_100_screenshots/libero_90/036_KITCHEN_SCENE7_put_the_white_bowl_on_the_plate.png" width="160"> |
| 37 | put the white bowl to the right of the plate | 把白碗放到盘子右边 | 初始：白碗在微波炉顶上。目标：把白碗放到盘子右侧区域（中央偏右）。 <img src="libero_100_screenshots/libero_90/037_KITCHEN_SCENE7_put_the_white_bowl_to_the_right_of_the_plate.png" width="160"> |

#### KITCHEN_SCENE8（2 个任务）

场景：厨房桌面。平面灶台在桌面左后，**初始已打开**。桌面上有两只摩卡壶：右壶在右中、左壶在中央偏前。

| 官方 id | 提示（英文原文） | 中文 | 初始布置与目标 | 截图 |
| --- | --- | --- | --- | --- |
| 38 | put the right moka pot on the stove | 把右边的摩卡壶放到灶台上 | 初始：灶台已开，右壶在右中。目标：把右壶放到灶台加热区，且保持灶台开启。 <img src="libero_100_screenshots/libero_90/038_KITCHEN_SCENE8_put_the_right_moka_pot_on_the_stove.png" width="160"> |
| 39 | turn off the stove | 关闭灶台 | 初始：灶台已开。目标：把灶台开关转到关闭状态。 <img src="libero_100_screenshots/libero_90/039_KITCHEN_SCENE8_turn_off_the_stove.png" width="160"> |

#### KITCHEN_SCENE9（6 个任务）

场景：厨房桌面。平面灶台在桌面右后（初始关闭），两层木架（`wooden_two_layer_shelf`）在左中。桌面上有白碗（后右）和炒锅（中央偏前）。

| 官方 id | 提示（英文原文） | 中文 | 初始布置与目标 | 截图 |
| --- | --- | --- | --- | --- |
| 40 | put the frying pan on the cabinet shelf | 把炒锅放到柜架上层 | 初始：炒锅在中央偏前，木架在左中。目标：把炒锅放入木架的上层格内。 <img src="libero_100_screenshots/libero_90/040_KITCHEN_SCENE9_put_the_frying_pan_on_the_cabinet_shelf.png" width="160"> |
| 41 | put the frying pan on top of the cabinet | 把炒锅放到柜架顶部 | 初始：炒锅在中央偏前。目标：把炒锅放到木架顶面。 <img src="libero_100_screenshots/libero_90/041_KITCHEN_SCENE9_put_the_frying_pan_on_top_of_the_cabinet.png" width="160"> |
| 42 | put the frying pan under the cabinet shelf | 把炒锅放到柜架下层 | 初始：炒锅在中央偏前。目标：把炒锅放入木架的下层格内。 <img src="libero_100_screenshots/libero_90/042_KITCHEN_SCENE9_put_the_frying_pan_under_the_cabinet_shelf.png" width="160"> |
| 43 | put the white bowl on top of the cabinet | 把白碗放到柜架顶部 | 初始：白碗在后右。目标：把白碗放到木架顶面。 <img src="libero_100_screenshots/libero_90/043_KITCHEN_SCENE9_put_the_white_bowl_on_top_of_the_cabinet.png" width="160"> |
| 44 | turn on the stove | 打开灶台 | 初始：灶台关闭。目标：把灶台开关转到开启状态。 <img src="libero_100_screenshots/libero_90/044_KITCHEN_SCENE9_turn_on_the_stove.png" width="160"> |
| 45 | turn on the stove and put the frying pan on it | 打开灶台并把炒锅放上去 | 初始：灶台关闭、炒锅在中央偏前。目标：先开灶台，再把炒锅放到加热区。 <img src="libero_100_screenshots/libero_90/045_KITCHEN_SCENE9_turn_on_the_stove_and_put_the_frying_pan_on_it.png" width="160"> |

### 客厅场景（27 个任务）

#### LIVING_ROOM_SCENE1（4 个任务）

场景：客厅桌面。篮子（`basket`）在桌面右侧。桌面上有字母汤罐（中左）、奶油奶酪盒（后中）、番茄酱罐（前左）、番茄沙司（后左）。

| 官方 id | 提示（英文原文） | 中文 | 初始布置与目标 | 截图 |
| --- | --- | --- | --- | --- |
| 46 | pick up the alphabet soup and put it in the basket | 拿起字母汤罐放进篮子 | 初始：汤罐在中左。目标：把汤罐放入右侧篮子。 <img src="libero_100_screenshots/libero_90/046_LIVING_ROOM_SCENE1_pick_up_the_alphabet_soup_and_put_it_in_the_basket.png" width="160"> |
| 47 | pick up the cream cheese box and put it in the basket | 拿起奶油奶酪盒放进篮子 | 初始：奶油奶酪盒在后中。目标：放入右侧篮子。 <img src="libero_100_screenshots/libero_90/047_LIVING_ROOM_SCENE1_pick_up_the_cream_cheese_box_and_put_it_in_the_basket.png" width="160"> |
| 48 | pick up the ketchup and put it in the basket | 拿起番茄沙司放进篮子 | 初始：番茄沙司在后左。目标：放入右侧篮子。 <img src="libero_100_screenshots/libero_90/048_LIVING_ROOM_SCENE1_pick_up_the_ketchup_and_put_it_in_the_basket.png" width="160"> |
| 49 | pick up the tomato sauce and put it in the basket | 拿起番茄酱罐放进篮子 | 初始：番茄酱罐在前左。目标：放入右侧篮子。 <img src="libero_100_screenshots/libero_90/049_LIVING_ROOM_SCENE1_pick_up_the_tomato_sauce_and_put_it_in_the_basket.png" width="160"> |

#### LIVING_ROOM_SCENE2（5 个任务）

场景：客厅桌面，8 个物体。篮子（`basket`）在右侧；字母汤罐在后左、黄油在中央、牛奶在中左、奶油奶酪盒在前左、橙汁在左中、番茄酱罐在后中、番茄沙司在后左更远处。

| 官方 id | 提示（英文原文） | 中文 | 初始布置与目标 | 截图 |
| --- | --- | --- | --- | --- |
| 50 | pick up the alphabet soup and put it in the basket | 拿起字母汤罐放进篮子 | 初始：汤罐在后左。目标：放入右侧篮子。 <img src="libero_100_screenshots/libero_90/050_LIVING_ROOM_SCENE2_pick_up_the_alphabet_soup_and_put_it_in_the_basket.png" width="160"> |
| 51 | pick up the butter and put it in the basket | 拿起黄油放进篮子 | 初始：黄油在中央。目标：放入右侧篮子。 <img src="libero_100_screenshots/libero_90/051_LIVING_ROOM_SCENE2_pick_up_the_butter_and_put_it_in_the_basket.png" width="160"> |
| 52 | pick up the milk and put it in the basket | 拿起牛奶放进篮子 | 初始：牛奶在中左。目标：放入右侧篮子。 <img src="libero_100_screenshots/libero_90/052_LIVING_ROOM_SCENE2_pick_up_the_milk_and_put_it_in_the_basket.png" width="160"> |
| 53 | pick up the orange juice and put it in the basket | 拿起橙汁放进篮子 | 初始：橙汁在左中。目标：放入右侧篮子。 <img src="libero_100_screenshots/libero_90/053_LIVING_ROOM_SCENE2_pick_up_the_orange_juice_and_put_it_in_the_basket.png" width="160"> |
| 54 | pick up the tomato sauce and put it in the basket | 拿起番茄酱罐放进篮子 | 初始：番茄酱罐在后中。目标：放入右侧篮子。 <img src="libero_100_screenshots/libero_90/054_LIVING_ROOM_SCENE2_pick_up_the_tomato_sauce_and_put_it_in_the_basket.png" width="160"> |

#### LIVING_ROOM_SCENE3（5 个任务）

场景：客厅桌面。木质托盘（`wooden_tray`）在右侧。桌面上有字母汤罐（后左）、黄油（中央）、奶油奶酪（前左）、番茄沙司（后左）、番茄酱罐（后中）。

| 官方 id | 提示（英文原文） | 中文 | 初始布置与目标 | 截图 |
| --- | --- | --- | --- | --- |
| 55 | pick up the alphabet soup and put it in the tray | 拿起字母汤罐放进托盘 | 初始：汤罐在后左。目标：放入右侧托盘。 <img src="libero_100_screenshots/libero_90/055_LIVING_ROOM_SCENE3_pick_up_the_alphabet_soup_and_put_it_in_the_tray.png" width="160"> |
| 56 | pick up the butter and put it in the tray | 拿起黄油放进托盘 | 初始：黄油在中央。目标：放入托盘。 <img src="libero_100_screenshots/libero_90/056_LIVING_ROOM_SCENE3_pick_up_the_butter_and_put_it_in_the_tray.png" width="160"> |
| 57 | pick up the cream cheese and put it in the tray | 拿起奶油奶酪放进托盘 | 初始：奶油奶酪在前左。目标：放入托盘。 <img src="libero_100_screenshots/libero_90/057_LIVING_ROOM_SCENE3_pick_up_the_cream_cheese_and_put_it_in_the_tray.png" width="160"> |
| 58 | pick up the ketchup and put it in the tray | 拿起番茄沙司放进托盘 | 初始：番茄沙司在后左。目标：放入托盘。 <img src="libero_100_screenshots/libero_90/058_LIVING_ROOM_SCENE3_pick_up_the_ketchup_and_put_it_in_the_tray.png" width="160"> |
| 59 | pick up the tomato sauce and put it in the tray | 拿起番茄酱罐放进托盘 | 初始：番茄酱罐在后中。目标：放入托盘。 <img src="libero_100_screenshots/libero_90/059_LIVING_ROOM_SCENE3_pick_up_the_tomato_sauce_and_put_it_in_the_tray.png" width="160"> |

#### LIVING_ROOM_SCENE4（5 个任务）

场景：客厅桌面。木质托盘在右侧。桌面上有两个黑碗（左碗在后左、右碗在后中）、沙拉酱（后左更远处）、巧克力布丁（前左）。

| 官方 id | 提示（英文原文） | 中文 | 初始布置与目标 | 截图 |
| --- | --- | --- | --- | --- |
| 60 | pick up the black bowl on the left and put it in the tray | 拿起左边的黑碗放进托盘 | 初始：左碗在后左。目标：放入右侧托盘。 <img src="libero_100_screenshots/libero_90/060_LIVING_ROOM_SCENE4_pick_up_the_black_bowl_on_the_left_and_put_it_in_the_tray.png" width="160"> |
| 61 | pick up the chocolate pudding and put it in the tray | 拿起巧克力布丁放进托盘 | 初始：布丁在前左。目标：放入托盘。 <img src="libero_100_screenshots/libero_90/061_LIVING_ROOM_SCENE4_pick_up_the_chocolate_pudding_and_put_it_in_the_tray.png" width="160"> |
| 62 | pick up the salad dressing and put it in the tray | 拿起沙拉酱放进托盘 | 初始：沙拉酱在后左。目标：放入托盘。 <img src="libero_100_screenshots/libero_90/062_LIVING_ROOM_SCENE4_pick_up_the_salad_dressing_and_put_it_in_the_tray.png" width="160"> |
| 63 | stack the left bowl on the right bowl and place them in the tray | 把左碗叠到右碗上，再把两只碗一起放进托盘 | 初始：左碗在后左、右碗在后中。目标：先把左碗叠到右碗上，再把（叠好的）右碗移入托盘。 <img src="libero_100_screenshots/libero_90/063_LIVING_ROOM_SCENE4_stack_the_left_bowl_on_the_right_bowl_and_place_them_in_the_tray.png" width="160"> |
| 64 | stack the right bowl on the left bowl and place them in the tray | 把右碗叠到左碗上，再把两只碗一起放进托盘 | 初始：同上。目标：先把右碗叠到左碗上，再把左碗移入托盘。 <img src="libero_100_screenshots/libero_90/064_LIVING_ROOM_SCENE4_stack_the_right_bowl_on_the_left_bowl_and_place_them_in_the_tray.png" width="160"> |

#### LIVING_ROOM_SCENE5（4 个任务）

场景：客厅桌面。两只盘子分别放在桌面左右两端；三只杯子在桌后部：红杯在后中、白瓷杯（`porcelain_mug`）在后左、黄白杯在后右。

| 官方 id | 提示（英文原文） | 中文 | 初始布置与目标 | 截图 |
| --- | --- | --- | --- | --- |
| 65 | put the red mug on the left plate | 把红杯放到左边盘子上 | 初始：红杯在后中。目标：放到左端盘子。 <img src="libero_100_screenshots/libero_90/065_LIVING_ROOM_SCENE5_put_the_red_mug_on_the_left_plate.png" width="160"> |
| 66 | put the red mug on the right plate | 把红杯放到右边盘子上 | 初始：红杯在后中。目标：放到右端盘子。 <img src="libero_100_screenshots/libero_90/066_LIVING_ROOM_SCENE5_put_the_red_mug_on_the_right_plate.png" width="160"> |
| 67 | put the white mug on the left plate | 把白杯放到左边盘子上 | 初始：白瓷杯在后左。目标：放到左端盘子。 <img src="libero_100_screenshots/libero_90/067_LIVING_ROOM_SCENE5_put_the_white_mug_on_the_left_plate.png" width="160"> |
| 68 | put the yellow and white mug on the right plate | 把黄白杯放到右边盘子上 | 初始：黄白杯在后右。目标：放到右端盘子。 <img src="libero_100_screenshots/libero_90/068_LIVING_ROOM_SCENE5_put_the_yellow_and_white_mug_on_the_right_plate.png" width="160"> |

#### LIVING_ROOM_SCENE6（4 个任务）

场景：客厅桌面。盘子在桌面中央偏前，其左前、右前各有一个目标区域。三只杯子/布丁在桌后部：白瓷杯在后左、红杯在后中、巧克力布丁在后右。

| 官方 id | 提示（英文原文） | 中文 | 初始布置与目标 | 截图 |
| --- | --- | --- | --- | --- |
| 69 | put the chocolate pudding to the left of the plate | 把巧克力布丁放到盘子左边 | 初始：布丁在后右。目标：放到盘子左前区域。 <img src="libero_100_screenshots/libero_90/069_LIVING_ROOM_SCENE6_put_the_chocolate_pudding_to_the_left_of_the_plate.png" width="160"> |
| 70 | put the chocolate pudding to the right of the plate | 把巧克力布丁放到盘子右边 | 初始：布丁在后右。目标：放到盘子右前区域。 <img src="libero_100_screenshots/libero_90/070_LIVING_ROOM_SCENE6_put_the_chocolate_pudding_to_the_right_of_the_plate.png" width="160"> |
| 71 | put the red mug on the plate | 把红杯放到盘子上 | 初始：红杯在后中。目标：放到盘子上。 <img src="libero_100_screenshots/libero_90/071_LIVING_ROOM_SCENE6_put_the_red_mug_on_the_plate.png" width="160"> |
| 72 | put the white mug on the plate | 把白杯放到盘子上 | 初始：白瓷杯在后左。目标：放到盘子上。 <img src="libero_100_screenshots/libero_90/072_LIVING_ROOM_SCENE6_put_the_white_mug_on_the_plate.png" width="160"> |

### 书房场景（17 个任务）

#### STUDY_SCENE1（4 个任务）

场景：书房桌面。桌面收纳架（`desk_caddy`，四个格子：前/后/左/右）在后左。桌面上有黑色书本（右中）和黄白杯（前中）。

| 官方 id | 提示（英文原文） | 中文 | 初始布置与目标 | 截图 |
| --- | --- | --- | --- | --- |
| 73 | pick up the book and place it in the front compartment of the caddy | 拿起书放进收纳架前格 | 初始：书在右中。目标：放入收纳架前格。 <img src="libero_100_screenshots/libero_90/073_STUDY_SCENE1_pick_up_the_book_and_place_it_in_the_front_compartment_of_the_caddy.png" width="160"> |
| 74 | pick up the book and place it in the left compartment of the caddy | 拿起书放进收纳架左格 | 初始：书在右中。目标：放入左格。 <img src="libero_100_screenshots/libero_90/074_STUDY_SCENE1_pick_up_the_book_and_place_it_in_the_left_compartment_of_the_caddy.png" width="160"> |
| 75 | pick up the book and place it in the right compartment of the caddy | 拿起书放进收纳架右格 | 初始：书在右中。目标：放入右格。 <img src="libero_100_screenshots/libero_90/075_STUDY_SCENE1_pick_up_the_book_and_place_it_in_the_right_compartment_of_the_caddy.png" width="160"> |
| 76 | pick up the yellow and white mug and place it to the right of the caddy | 拿起黄白杯放到收纳架右边 | 初始：黄白杯在前中。目标：放到收纳架右侧的桌面区域。 <img src="libero_100_screenshots/libero_90/076_STUDY_SCENE1_pick_up_the_yellow_and_white_mug_and_place_it_to_the_right_of_the_caddy.png" width="160"> |

#### STUDY_SCENE2（4 个任务）

场景：书房桌面。收纳架在后左。桌面上有黑色书本（中央偏左）和红杯（右中）。

| 官方 id | 提示（英文原文） | 中文 | 初始布置与目标 | 截图 |
| --- | --- | --- | --- | --- |
| 77 | pick up the book and place it in the back compartment of the caddy | 拿起书放进收纳架后格 | 初始：书在中央偏左。目标：放入后格。 <img src="libero_100_screenshots/libero_90/077_STUDY_SCENE2_pick_up_the_book_and_place_it_in_the_back_compartment_of_the_caddy.png" width="160"> |
| 78 | pick up the book and place it in the front compartment of the caddy | 拿起书放进收纳架前格 | 初始：书在中央偏左。目标：放入前格。 <img src="libero_100_screenshots/libero_90/078_STUDY_SCENE2_pick_up_the_book_and_place_it_in_the_front_compartment_of_the_caddy.png" width="160"> |
| 79 | pick up the book and place it in the left compartment of the caddy | 拿起书放进收纳架左格 | 初始：书在中央偏左。目标：放入左格。 <img src="libero_100_screenshots/libero_90/079_STUDY_SCENE2_pick_up_the_book_and_place_it_in_the_left_compartment_of_the_caddy.png" width="160"> |
| 80 | pick up the book and place it in the right compartment of the caddy | 拿起书放进收纳架右格 | 初始：书在中央偏左。目标：放入右格。 <img src="libero_100_screenshots/libero_90/080_STUDY_SCENE2_pick_up_the_book_and_place_it_in_the_right_compartment_of_the_caddy.png" width="160"> |

#### STUDY_SCENE3（5 个任务）

场景：书房桌面。收纳架在后左。黑色书本初始就在收纳架左前格附近的桌面上（左中）；红杯在右前，白瓷杯在中央。

| 官方 id | 提示（英文原文） | 中文 | 初始布置与目标 | 截图 |
| --- | --- | --- | --- | --- |
| 81 | pick up the book and place it in the front compartment of the caddy | 拿起书放进收纳架前格 | 初始：书在左前格附近桌面。目标：放入前格。 <img src="libero_100_screenshots/libero_90/081_STUDY_SCENE3_pick_up_the_book_and_place_it_in_the_front_compartment_of_the_caddy.png" width="160"> |
| 82 | pick up the book and place it in the left compartment of the caddy | 拿起书放进收纳架左格 | 初始：书在左前格附近。目标：放入左格。 <img src="libero_100_screenshots/libero_90/082_STUDY_SCENE3_pick_up_the_book_and_place_it_in_the_left_compartment_of_the_caddy.png" width="160"> |
| 83 | pick up the book and place it in the right compartment of the caddy | 拿起书放进收纳架右格 | 初始：书在左前格附近。目标：放入右格。 <img src="libero_100_screenshots/libero_90/083_STUDY_SCENE3_pick_up_the_book_and_place_it_in_the_right_compartment_of_the_caddy.png" width="160"> |
| 84 | pick up the red mug and place it to the right of the caddy | 拿起红杯放到收纳架右边 | 初始：红杯在右前。目标：放到收纳架右侧桌面区域。 <img src="libero_100_screenshots/libero_90/084_STUDY_SCENE3_pick_up_the_red_mug_and_place_it_to_the_right_of_the_caddy.png" width="160"> |
| 85 | pick up the white mug and place it to the right of the caddy | 拿起白杯放到收纳架右边 | 初始：白瓷杯在中央。目标：放到收纳架右侧桌面区域。 <img src="libero_100_screenshots/libero_90/085_STUDY_SCENE3_pick_up_the_white_mug_and_place_it_to_the_right_of_the_caddy.png" width="160"> |

#### STUDY_SCENE4（4 个任务）

场景：书房桌面。两层木架（`wooden_two_layer_shelf`）在右侧。桌面上沿对角线放着三本书：黄书（左后）、黑书（左中，三本书的中间位置）、黄书（中央）。

| 官方 id | 提示（英文原文） | 中文 | 初始布置与目标 | 截图 |
| --- | --- | --- | --- | --- |
| 86 | pick up the book in the middle and place it on the cabinet shelf | 拿起中间的书放到柜架上层 | 初始：黑书在左中，介于两本黄书之间。目标：放入木架上层格内。 <img src="libero_100_screenshots/libero_90/086_STUDY_SCENE4_pick_up_the_book_in_the_middle_and_place_it_on_the_cabinet_shelf.png" width="160"> |
| 87 | pick up the book on the left and place it on top of the shelf | 拿起左边的书放到柜架顶部 | 初始：左边黄书在左后。目标：放到木架顶面。 <img src="libero_100_screenshots/libero_90/087_STUDY_SCENE4_pick_up_the_book_on_the_left_and_place_it_on_top_of_the_shelf.png" width="160"> |
| 88 | pick up the book on the right and place it on the cabinet shelf | 拿起右边的书放到柜架上层 | 初始：右边黄书在中央。目标：放入木架上层格内。 <img src="libero_100_screenshots/libero_90/088_STUDY_SCENE4_pick_up_the_book_on_the_right_and_place_it_on_the_cabinet_shelf.png" width="160"> |
| 89 | pick up the book on the right and place it under the cabinet shelf | 拿起右边的书放到柜架下层 | 初始：右边黄书在中央。目标：放入木架下层格内。 <img src="libero_100_screenshots/libero_90/089_STUDY_SCENE4_pick_up_the_book_on_the_right_and_place_it_under_the_cabinet_shelf.png" width="160"> |

---


## 二、LIBERO-10（10 个长任务）

长任务复用上述部分场景，但要求连续完成多个子目标或在复杂场景中完成较长的操作序列。

| 官方 id | 提示（英文原文） | 中文 | 初始布置与目标 | 截图 |
| --- | --- | --- | --- | --- |
| 0 | put both the alphabet soup and the tomato sauce in the basket | 把字母汤罐和番茄酱罐都放进篮子 | 场景同 LIVING_ROOM_SCENE2：篮子右侧，汤罐后左、番茄酱后中，另有黄油、牛奶、奶油奶酪、橙汁、番茄沙司作干扰。目标：依次把汤罐和番茄酱罐放入篮子。 <img src="libero_100_screenshots/libero_10/000_LIVING_ROOM_SCENE2_put_both_the_alphabet_soup_and_the_tomato_sauce_in_the_basket.png" width="160"> |
| 1 | put both the cream cheese box and the butter in the basket | 把奶油奶酪盒和黄油都放进篮子 | 场景同 LIVING_ROOM_SCENE2：奶油奶酪在前左、黄油在中央。目标：把两件都放入右侧篮子。 <img src="libero_100_screenshots/libero_10/001_LIVING_ROOM_SCENE2_put_both_the_cream_cheese_box_and_the_butter_in_the_basket.png" width="160"> |
| 2 | turn on the stove and put the moka pot on it | 打开灶台并把摩卡壶放上去 | 场景同 KITCHEN_SCENE3：灶台右后（关闭）、摩卡壶中央偏前、炒锅左中。目标：开灶台，再把摩卡壶放到加热区。 <img src="libero_100_screenshots/libero_10/002_KITCHEN_SCENE3_turn_on_the_stove_and_put_the_moka_pot_on_it.png" width="160"> |
| 3 | put the black bowl in the bottom drawer of the cabinet and close it | 把黑碗放进橱柜底层抽屉并关上 | 场景同 KITCHEN_SCENE4：白柜右缘、底层抽屉打开，黑碗中央偏左、酒瓶后中、酒架左后。目标：把黑碗放入底层抽屉，再关闭抽屉。 <img src="libero_100_screenshots/libero_10/003_KITCHEN_SCENE4_put_the_black_bowl_in_the_bottom_drawer_of_the_cabinet_and_close_it.png" width="160"> |
| 4 | put the white mug on the left plate and put the yellow and white mug on the right plate | 把白杯放到左边盘子，把黄白杯放到右边盘子 | 场景同 LIVING_ROOM_SCENE5：两只盘子分列左右两端，白瓷杯后左、黄白杯后右、红杯后中。目标：两杯分别放到对应盘子，顺序不限。 <img src="libero_100_screenshots/libero_10/004_LIVING_ROOM_SCENE5_put_the_white_mug_on_the_left_plate_and_put_the_yellow_and_white_mug_on_the_right_plate.png" width="160"> |
| 5 | pick up the book and place it in the back compartment of the caddy | 拿起书放进收纳架后格 | 场景同 STUDY_SCENE1：收纳架后左，黑书右中、黄白杯前中。目标：把书放入后格。 <img src="libero_100_screenshots/libero_10/005_STUDY_SCENE1_pick_up_the_book_and_place_it_in_the_back_compartment_of_the_caddy.png" width="160"> |
| 6 | put the white mug on the plate and put the chocolate pudding to the right of the plate | 把白杯放到盘子上，把巧克力布丁放到盘子右边 | 场景同 LIVING_ROOM_SCENE6：盘子中央偏前，白瓷杯后左、红杯后中、布丁后右。目标：白杯上盘，布丁放到盘子右前区域。 <img src="libero_100_screenshots/libero_10/006_LIVING_ROOM_SCENE6_put_the_white_mug_on_the_plate_and_put_the_chocolate_pudding_to_the_right_of_the_plate.png" width="160"> |
| 7 | put both the alphabet soup and the cream cheese box in the basket | 把字母汤罐和奶油奶酪盒都放进篮子 | 场景同 LIVING_ROOM_SCENE1：篮子右侧，汤罐中左、奶油奶酪后中，另有番茄酱、番茄沙司作干扰。目标：两件都放入篮子。 <img src="libero_100_screenshots/libero_10/007_LIVING_ROOM_SCENE1_put_both_the_alphabet_soup_and_the_cream_cheese_box_in_the_basket.png" width="160"> |
| 8 | put both moka pots on the stove | 把两只摩卡壶都放到灶台上 | 场景同 KITCHEN_SCENE8：灶台左后且初始已打开，右壶在右中、左壶在中央偏前。目标：把两只壶都放到加热区，并保持灶台开启。 <img src="libero_100_screenshots/libero_10/008_KITCHEN_SCENE8_put_both_moka_pots_on_the_stove.png" width="160"> |
| 9 | put the yellow and white mug in the microwave and close it | 把黄白杯放进微波炉并关上 | 场景同 KITCHEN_SCENE6：微波炉右缘且门开，黄白杯中央、白瓷杯左后。目标：把黄白杯放入微波炉加热区，再关门。 <img src="libero_100_screenshots/libero_10/009_KITCHEN_SCENE6_put_the_yellow_and_white_mug_in_the_microwave_and_close_it.png" width="160"> |

---

## 三、任务分布速查

| 场景组 | 任务数 | 官方 id 范围（LIBERO-90） |
| --- | --- | --- |
| KITCHEN_SCENE10 | 6 | 0–5 |
| KITCHEN_SCENE1 | 5 | 6–10 |
| KITCHEN_SCENE2 | 7 | 11–17 |
| KITCHEN_SCENE3 | 4 | 18–21 |
| KITCHEN_SCENE4 | 6 | 22–27 |
| KITCHEN_SCENE5 | 5 | 28–32 |
| KITCHEN_SCENE6 | 2 | 33–34 |
| KITCHEN_SCENE7 | 3 | 35–37 |
| KITCHEN_SCENE8 | 2 | 38–39 |
| KITCHEN_SCENE9 | 6 | 40–45 |
| LIVING_ROOM_SCENE1 | 4 | 46–49 |
| LIVING_ROOM_SCENE2 | 5 | 50–54 |
| LIVING_ROOM_SCENE3 | 5 | 55–59 |
| LIVING_ROOM_SCENE4 | 5 | 60–64 |
| LIVING_ROOM_SCENE5 | 4 | 65–68 |
| LIVING_ROOM_SCENE6 | 4 | 69–72 |
| STUDY_SCENE1 | 4 | 73–76 |
| STUDY_SCENE2 | 4 | 77–80 |
| STUDY_SCENE3 | 5 | 81–85 |
| STUDY_SCENE4 | 4 | 86–89 |
| LIBERO-10 | 10 | 0–9（独立 suite） |

合计：90 + 10 = 100 个任务。厨房 46 个、客厅 27 个、书房 17 个，长任务 10 个。
