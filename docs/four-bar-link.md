# 四连杆结构：扳机 → 阻铁（0.1.5 实验模式）

> **0.1.9：四连杆已按新锤/阻铁几何重新物理化并恢复入口。** 扳机枢轴
> `T(-0.85,0.66)`、阻铁枢轴 `S(-1.30,0.86)`；扳机锚点 `rT=-0.20`（反向曲柄尾），
> 阻铁锚点 `rS=+0.14`（阻铁臂上），固定连杆 **`L=0.363`**。待机/扣尽传动角约
> `72°/69°`，远离 toggle；工作台实时小图逐帧显示 `|AB|≈L=0.3626`。指尖力矩
> `8 N·m`，早松扳机由保持伺服+回位弹簧送回真正待机分支，下一次 `PullTrigger`
> 释放伺服并再次成功打实弹。最新实机截图：[four-bar-live.png](screenshots/four-bar-live.png)、
> [four-bar-live-shot.png](screenshots/four-bar-live-shot.png)。
> 下面关于 `rT=0.30/rS=-0.194`、旧 `restAngle=-0.35` 的原始几何图示与旧卡点轨迹
> 保留为 0.1.5/0.1.6 的历史实现记录，已被新参数取代。

这张图是 `--sear-link` 当前实际使用的几何。**它是实验模式**：主程序和
`--contact` 仍然使用 0.1.4 的阻铁舵机映射模式，不使用这里的连杆。

![四连杆几何、rest/pulled target 与提前松扳机卡住姿态](four-bar-link.png)

## 在游戏里看动态映射（0.1.6）

工作台里点击 **`开始四连杆实验（动态物理映射）`**（或先进入稳定实时模式，再点
**`切到四连杆实验（动态结构）`**）。进入后，侧栏出现 `LIVE JOLT` 实时小图：

- 蓝色/金色扳机杆、**橙色阻铁臂**、灰色击锤、绿色连杆 `L` 和 `T/S/A/B` 铰点都取自
  当前 `RealtimeFireMechanism` 的真实 Jolt 角度/销点，逐帧更新；**图内直接标有
  `阻铁`、`扳机`、`击锤`、`连杆 L`**，图下方图例为 `橙=阻铁 灰=击锤 蓝/金=扳机
  绿=连杆`；
- 侧栏直接显示击锤/扳机/撞针角度、**`阻铁 θs`**、`|AB| / L`；`|AB|` 与设定 `L` 的
  误差超过 `0.01` 时连杆会变红；
- 主 3D 场景也叠加绘制真实的阻铁臂、连杆和两个销点，并在阻铁、击锤、扳机、
  连杆实体旁显示同名中文标签；`H` 待击、`T` 扣压时可以看见整根连杆随物理
  状态转动；
- **`切回稳定阻铁模式`** 回到默认实时阻铁舵机映射，**`切回烘焙击发组`** 回到三个
  烘焙包。

![游戏内四连杆实验的实时小图与 3D 叠加](screenshots/four-bar-live.png)

这张截图是待击后的状态：hammer 2.047 rad、trigger -1.240 rad、sear 0.481 rad，
面板显示 `|AB| = 1.2909 / L = 1.2909`，连杆保持绿色。下文的提前松扳机卡住
姿态如果发生在游戏里，小图会直接显示实际的 `θt/θs` 位置和红色连杆误差。

## 杆件与铰点

世界坐标与 Jolt 场景一致，`X` 向右、`Y` 向上；角度为绕 `+Z` 的绝对角度（rad）。

| 名称 | 含义 | 数值 / 坐标 |
| --- | --- | --- |
| `T` | 扳机枢轴 | `(-0.850, 0.660)` |
| `S` | 阻铁枢轴 | `(-1.850, 0.700)` |
| 扳机角 `θt` | rest → pulled | `-1.020 → -1.420` |
| 扳机杆 | 枢轴到杆端长度 / 质量 | `0.40` / `0.15 kg` |
| 扳机铰链限位 | | `[-1.480, -0.960]` |
| 阻铁角 `θs` | rest → pulled | `+0.868 → -0.200` |
| 阻铁臂 | 枢轴到臂端长度 / 质量 | `0.70` / `1.00 kg` |
| 阻铁铰链限位 | | `[-0.260, +0.928]` |
| `A` | 扳机上的连杆铰点 | 半径 `a = +0.300`，沿扳机杆 `+X` |
| `B` | 阻铁上的连杆铰点 | 半径 `b = -0.194`，沿阻铁杆 `+X`（反向曲柄尾） |
| `L` | 固定连杆长度 | `|A-B| = 1.2909`，`minDistance = maxDistance = L` |

连杆约束使用的世界坐标：

| 姿态 | `A` 扳机销 | `B` 阻铁销 | 连杆方向 (B-A) |
| --- | --- | --- | --- |
| rest (`θt=-1.020`, `θs=+0.868`) | `(-0.6930, 0.4044)` | `(-1.9754, 0.5520)` | `(-1.2824, +0.1476)` |
| pulled target (`θt=-1.420`, `θs=-0.200`) | `(-0.8049, 0.3634)` | `(-2.0401, 0.7385)` | `(-1.2352, +0.3751)` |

固定长度方程：

```text
| T + a·u(θt) − S − b·u(θs) | = L
a = +0.300,  b = -0.194,  u(θ) = (cos θ, sin θ),  L = 1.2909
```

两行世界坐标都满足该长度（pulled target 是求解出来的同长位置）。实际动力学中
`θt = -1.420` 时 `θs` 可能到不了 `-0.200`：`θs = -0.200` 只是几何目标/装配姿态，
`sear` 实际角度由 `DistanceConstraint` 与碰撞、铰链限位和舵机共同决定。

## 当前驱动方式

实现在 [RealtimeFireMechanism.cpp](../src/modules/RealtimeFireMechanism.cpp)，
约束由 [PhysicsWorld.cpp](../src/physics/PhysicsWorld.cpp) 的
`CreateDistanceLink()` 创建。

- **Cocking**：打开待击后，扳机舵机用 `pulledAngle=-1.420`、`pullSpeed*4` 把扳机
  拉下；扳机通过同一根 `DistanceConstraint` 带动阻铁（此时阻铁在
  `Mechanism` 层，暂不与击锤碰撞）。锤到 Cocked 角度后关闭扳机舵机、打开阻铁
  `ContactC` 层，扳机回位弹簧把扳机/阻铁带回；击锤—阻铁真实接触建立后才发出
  `HammerCocked`。
- **Pulling / Held**：`PullTrigger()` 里对阻铁调用 `StopBody()` 关闭待机保持舵机。
  此时只有指尖力矩驱动扳机，扳机通过刚性连杆带动阻铁；`TriggerBreak` 仍然只来自
  击锤—阻铁接触的 `OnContactRemoved`。
- **Cocked / Idle 与 Returning**：阻铁舵机只在此时做保持/回位辅助
  （`searRestAngle=0.868`），不是在拉动阶段按扳机角度直接设定阻铁目标。
- **提前松扳机（尚未 Break）**：这是当前失败点。

## 已知卡点：提前松扳机卡在 Returning

```powershell
.\build\Debug\GunForgeRealtimeLab.exe --sear-link --early-release-steps 2 --trace-link
```

拉下扳机 2 个 480 Hz 步后松开，跑 4 秒的最终状态：

```text
hammer  = Cocked      hammerAngle  = 2.1000
trigger = Returning   triggerAngle = -1.2420
searAngle = +0.4762
searContactsAdded = 1, searContactsRemoved = 0
没有 TriggerBreak / HammerStruck
```

也就是说扳机/阻铁停在四连杆的另一个装配支路附近，回位弹簧和阻铁舵机都无法让它们
沿当前约束返回 rest；正常射击后再松手则可以回来（`TriggerReset 2.385 s`）。
成功射击轨迹和卡住轨迹已分别保存在
[link-success.txt](traces/link-success.txt) 和
[link-early-release-stuck.txt](traces/link-early-release-stuck.txt)。

正常链对照（`--sear-link --settle-before-pull 0.5`）：

```text
空等 0.5 s：Hammer=Cocked，角度约 2.046 rad，Pin=Rest

HammerCocked   1.5167 s
TriggerBreak   2.0688 s
TriggerPulled  2.0688 s
HammerStruck   2.1333 s
PrimerStruck   2.1521 s
PinReturned    2.2688 s
TriggerReset   2.3854 s
```

## 相关代码与复现

- 几何和约束代码：[RealtimeFireMechanism.cpp](../src/modules/RealtimeFireMechanism.cpp)；
  参数在 [RealtimeFireMechanism.hpp](../src/modules/RealtimeFireMechanism.hpp) 的
  `triggerSearLinkRadius`、`searLinkRadius`、`useSearLinkConstraint`。
- 画图脚本：[draw_four_bar.py](../scripts/draw_four_bar.py)（重新生成
  `docs/four-bar-link.png`）。
- 正常链：`GunForgeRealtimeLab.exe --sear-link --settle-before-pull 0.5`
- 卡住复现：`GunForgeRealtimeLab.exe --sear-link --early-release-steps 2 --trace-link`
- 主程序仍用 0.1.4 模式：`MakeContactFireMechanismDesign()` 没有设置
  `useSearLinkConstraint=true`，`--contact` 也没有启用它。
