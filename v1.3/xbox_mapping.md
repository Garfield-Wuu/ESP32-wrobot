# Xbox 手柄控制映射说明（v1.3）

本文基于当前仓库代码整理，主要对应 `processControllerData()` 的实际行为。

## 1. 生效前提

- 仅在上电锁定为手柄模式时生效（`Controller mode`）。
- 若动作组正在执行（`isExecutingAction == true`），`processControllerData()` 会直接返回，绝大多数输入被忽略。

参考：
- `src/main.cpp` 中 `loop()` 的模式分支
- `src/main.cpp` 中 `processControllerData(...)`

## 2. 按钮映射（开关量）

| 输入 | 类型 | 触发方式 | 功能 | 结果变量/动作 |
|---|---|---|---|---|
| `LB` | `bool` | 上升沿（`btnLB && !last_btnLB`） | 坐下；已坐下再按一次舵机失能 | `robot_enabled=false`, `sitting_down=1`; `EnableTorque(...,0)` |
| `RB` | `bool` | 条件触发（`btnRB && !robot_enabled`） | 起立 | `robot_enabled=true`, `sitting_down=0`, `stand_up_count++` |
| `Start` | `bool` | 上升沿 | 切换龙头模式 | `dragon_head_mode` 翻转，LED 紫色/熄灭 |
| `DirRight` | `bool` | 电平（按住） | 触发动作组：右摆 | `currentAction=&action_step_right` |
| `DirLeft` | `bool` | 电平（按住） | 触发动作组：左摆 | `currentAction=&action_step_left` |
| `DirUp` | `bool` | 电平（按住） | 触发动作组：升高 | `currentAction=&action_step_up` |
| `DirDown` | `bool` | 电平（按住） | 触发动作组：降低 | `currentAction=&action_step_down` |
| `LS` | `bool` | 电平 | 姿态参数还原 | `roll_adjust/leg_height_base/pitch_zeropoint` 重置 |
| `RS` | `bool` | 上升沿 + `robot_enabled` | 原地跳 | `wrobot.jump=1`, `place_jump_flag=1` |
| `X` | `bool` | 上升沿 + `robot_enabled` | 左跳 | `wrobot.jump=1`, `left_jump_flag=1` |
| `B` | `bool` | 上升沿 + `robot_enabled` | 右跳 | `wrobot.jump=1`, `right_jump_flag=1` |
| `Y` | `bool` | 上升沿 + `robot_enabled` | 前跳 | `wrobot.jump=1`, `forward_jump_flag=1` |
| `A` | `bool` | 上升沿 + `robot_enabled` | 后跳 | `wrobot.jump=1`, `back_jump_flag=1` |
| `Share` | `bool` | 上升沿 + 未执行动作组 | 打招呼动作 | `currentAction=&action_say_hello` |
| `Select` | `bool` | 上升沿 | 超级平衡模式开关 | `super_balance_mode` 翻转；开启时蓝灯 |
| `Select + Start` | `bool`组合 | 组合条件 | 舵机中位校准 | `CalibrationOfs(ID[0/1])` |

## 3. 摇杆/扳机映射（数字变量）

| 输入 | 原始范围 | 映射后范围 | 类型 | 用途 |
|---|---|---|---|---|
| `joyRVert`（右摇杆Y） | `0..65535` | `-100..100`（死区 `deadZone=10`） | 数字量 | 前后速度输入 `wrobot.joyy` |
| `joyLHori`（左摇杆X） | `0..65535` | `-100..100`（非龙头模式） | 数字量 | 左右转向输入 `wrobot.joyx` |
| `joyRHori`（右摇杆X） | `0..65535` | `-100..100`（龙头模式） | 数字量 | 龙头模式下转向输入 `wrobot.joyx` |
| `trigLT`（左扳机） | `0..1023` | 判定 `>0` | 数字量转触发 | RGB 序列闪烁（红红黄黄绿绿） |
| `trigRT`（右扳机） | `0..1023` | 原值保留 | 数字量 | 手柄震动强度 + 越障模式进入/保持 |

## 4. 龙头模式说明

龙头模式是一个“转向输入源切换模式”：

- 关闭龙头模式（默认）：
  - 转向 `wrobot.joyx` 来自左摇杆 X（`joyLHori`）
  - 前后 `wrobot.joyy` 来自右摇杆 Y（`joyRVert`）
  - 即双手分工：左手转向，右手前后

- 开启龙头模式：
  - 转向 `wrobot.joyx` 改为来自右摇杆 X（`joyRHori`）
  - 并乘以系数 `dragon_joyx_factor`
  - 前后依然来自右摇杆 Y（`joyRVert`）
  - 即右手同时承担“前后 + 转向”，左手压力更小

切换方式：
- 按 `Start` 一次切换一次
- LED 紫色表示龙头模式开启，熄灭表示关闭

实现关键变量：
- `dragon_head_mode`
- `dragon_joyx_factor`
- `wrobot.joyx`

## 5. 未绑定或基本未使用输入

- `btnXbox`：解析了，但当前主控逻辑未绑定动作
- `joyLVert`：解析了，但当前主控逻辑未直接使用

