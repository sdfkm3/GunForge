# GunForge

一个以“从零设计枪械机构，并完成进弹、闭锁、击发、抽壳、抛壳循环”为目标的 C++ 原型项目。

当前框架包含：

- C++20 + CMake
- raylib：窗口、输入、摄像机与基础 3D 渲染
- Jolt Physics：已承载枪机滑块约束、击锤铰链约束和固定机架，后续扩展传感器与射线检测
- Dear ImGui：工作台面板 + 行为包工坊
- 击发循环状态机：验证最小单发栓动枪流程，带扳机锁存与击锤复位约束
- 部件行为包：击锤、枪机与配套撞针、扳机、子弹；离线全物理解算、逐帧碰撞代理、无物理回放、可命令的装配运行时
- 主程序默认以行为包装配模式驱动击锤、枪机/撞针、扳机和子弹，并在 3D 场景叠加碰撞代理；工作台可分别切回实时模式对比
- 行为包工坊：选模块、调参数、烘焙、查看事件表和逐帧碰撞箱预览，导出 JSON，并可一键替换正在运行的主程序模块（`F2` 打开）
- 自动化测试：循环状态机 + Jolt 约束 + 击锤/枪机/扳机/子弹行为包与装配运行时

![GunForge 工作台与原型界面](docs/screenshots/workbench.png)

完成一次实弹循环后（弹壳抛出的瞬间，循环计数加一）：

![完成一次实弹循环](docs/screenshots/cycle-complete.png)

行为包工坊（0.0.10）：四个标签页分别是击锤、枪机 + 撞针、扳机、子弹。调好参数后点击「烘焙行为包」，即可播放 2D 碰撞代理预览、查看事件并导出 JSON；顶部「应用并返回原型」会把当前包装入正在运行的主程序。

![行为包工坊 · 击锤](docs/screenshots/package-studio.png)

![行为包工坊 · 枪机与撞针](docs/screenshots/package-studio-bolt.png)

![行为包工坊 · 扳机](docs/screenshots/package-studio-trigger.png)

![行为包工坊 · 子弹](docs/screenshots/package-studio-projectile.png)

应用工坊包后的主原型：左侧 HUD 仍显示行为包装配，工作台模块面板显示已应用的包哈希。

![应用工坊包后的主原型](docs/screenshots/package-studio-applied.png)

## 环境要求

- Windows 10 / 11
- Visual Studio 2022，安装“使用 C++ 的桌面开发”
- CMake 3.24 或更高版本
- Git

## 构建

如果已安装 Visual Studio 2022，可以直接使用预设：

```powershell
cmake --preset windows-vs2022
cmake --build --preset windows-vs2022-debug
ctest --preset windows-vs2022-debug
```

也可以手动执行：

```powershell
cmake -S . -B build
cmake --build build --config Debug
```

运行测试（会运行 `FiringCycle`、`PhysicsConstraints`、`HammerBehaviorPackage`、`HammerAssemblyRuntime`、`BoltGroupBehavior` 和 `TriggerBulletBehavior` 六组测试）：

```powershell
ctest --test-dir build -C Debug --output-on-failure
```

运行程序：

```powershell
.\build\Debug\GunForge.exe
```

如果使用的是单配置生成器，路径可能是：

```powershell
.\build\GunForge.exe
```

首次构建时，CMake 会通过网络获取 raylib、Jolt Physics、Dear ImGui 和 rlImGui。

如果 GitHub 克隆很慢，可以先手动准备本地依赖：

```powershell
powershell -ExecutionPolicy Bypass -File .\scripts\prepare-dependencies.ps1 -ProxyPrefix https://gh-proxy.com
```

脚本会把依赖下载到 `third_party`，支持断点续传；准备完成后再重新配置 CMake。

## 当前交互原型

当前版本（0.0.10）仍只验证循环，不模拟真实枪械细节：

- `F2` 或工作台顶部按钮：打开/关闭行为包工坊；工坊里 `Esc` 或右上角按钮返回原型（原型里 `Esc` 退出程序）
- 鼠标右键拖动：环绕检视枪械
- 滚轮：缩放
- 鼠标左键：在“实时 Jolt”枪机模式下，按住拉机柄（枪机上方伸出的柄，悬停时有金色高亮框）拖动枪机前后移动，靠近端点自动吸附。行为包模式下枪机参数锁定，改用 `B` 或工作台开锁/闭锁按钮
- 鼠标左键：在“实时 Jolt”击锤模式下，按住击锤端部（机匣后端的杠杆，悬停时变金色）向下/向后扳动，扳过阈值会卡入待击位；没到阈值松手会弹回；击发后击锤自动回落。行为包模式下击锤角度参数锁定，鼠标拖动暂停
- `B`：在前后端点之间切换枪机。行为包模式下触发 `Opening/Closing` 烘焙轨迹；实时 Jolt 模式下使用速度伺服吸附
- `R`：向空膛装填一发实弹（每个空膛周期只能装一发；待击或已闭锁的空膛也可直接装填）
- 枪机闭锁：推弹入膛、枪机到位后自动咬合；把枪机拉离到位位置自动脱开（无需按键）。闭锁阻力会让枪机先缓慢后移，越过开锁阈值后放开
- 未击发退弹：闭锁后拉开枪机，实弹进入开锁→抽壳→抛壳，抛出后弹膛被清空且不计入完成循环数；子弹仍完整，抛壳动画中显示为实弹
- 空击（dry fire）：无弹时枪机推到位也会闭锁，扣扳机击锤正常撞击撞针，但不计循环数。空仓开锁会直接回到空仓，不会凭空抽壳/抛壳
- 扳机锁存：击发后必须松开 `T`，击锤复位后才能再次待击击发；按住 `T` 时用 `H` 把击锤扳起也不会连发
- 待击开锁：击锤处于待击位时仍可拉开枪机；有实弹则正常退弹且不计循环数
- 启动默认进入**击锤 + 枪机/撞针 + 扳机 + 子弹 = 行为包装配**模式：3D 场景叠加锤身/锤头/外部撞针代理盒、枪机机身/拉机柄/枪机内撞针代理盒、扳机杆/扳机片代理盒，以及实弹击发后的弹头代理盒
- 行为包模式下 `H`：Rest/Struck 时开始待击，Cocked 时直接释放（不当作扣扳机）；行为包模式下 `T` 先经过 baked 扳机的 `Pulling` 阶段，到达释放点时发出 `Break`，只有此时才会检查“击锤已待击、枪机已闭锁且循环状态机已处于待击”，满足才释放击锤。之后必须依次经过 `FiringPinStruck`（击锤撞针代理）→ `BoltGroup::StrikeFiringPin()` → `PrimerStruck`（撞针到前止点），循环状态机才收到一次击发脉冲，随后 `BulletAssembly` 从膛内开始弹道
- 工作台“击锤模块”“枪机与撞针模块”“扳机模块”“子弹模块”四个面板：分别显示模块状态、Host/轨道时间、最近事件；各有 `切回实时…`/`装入…行为包`、`重置` 按钮；枪机另有 `开锁`、`闭锁`，扳机有 `扣下`、`释放`，子弹有 `试射`
- `H`：实时 Jolt 模式下击锤直接吸附到另一端（调试）；行为包模式下在待击/释放之间切换
- `T`：按住扣动扳机（默认由 baked 扳机轨迹驱动，`Break` 才释放击锤；松开后轨迹回位 `Reset`）；切回实时按键后恢复为直接由 `T` 驱动
- `X`：抽壳一次（仅在“抽壳”阶段有效，抽壳钩带着弹壳随枪机后退）
- `E`：抛壳一次（仅在“抛壳”阶段有效；弹壳会短暂飞出并旋转，膛内同时清空）
- `U`：调试用强制开锁，非正常流程必要键
- 工作台：显示状态、循环数、状态计时；实时 Jolt 模式下枪机/击锤参数拖动实时生效；装入对应行为包会按当前角度或前后端位置重新烘焙；行为包模式锁定对应结构参数；`还原默认参数` 会自动重烘焙所有当前启用的行为包；只还原结构参数，不重置当前循环状态

## 机构物理实现

- **固定机架**：`PhysicsWorld` 初始化时创建一个隐藏的静态 Jolt 刚体作为固定约束锚点。
- **枪机滑块**：枪机是动态盒形刚体，通过 `SliderConstraint` 沿世界 X 轴滑动，Y/Z 平移与全部旋转由约束消除。滑块的上下限来自工作台参数；拖动、`B` 吸附和端点自动吸附都通过沿滑块的速度伺服驱动。松开拉机柄会立即停止，不会滑行到旧目标。
- **击锤铰链**：击锤是动态杠杆刚体（质心位于杠杆中点），通过 `HingeConstraint` 固定在机匣后端的枢轴并绕 Z 轴转动。扳动、回弹、下落与 `H` 键都通过角速度马达伺服驱动；Jolt 铰链约束保证枢轴位置始终不脱开。击锤静止角、待击角与卡入阈值仍可实时调节。
- **参数实时生效**：工作台改变枪机行程会同步更新滑块限位；当新行程不再包含原约束零点时，会在钳制后的当前位置重建约束。击锤限位也会同步更新，并保证 Jolt 要求的零角始终可达。
- **单发循环记账**：`FiringCycle` 区分实弹击发、空击和未击发退弹；只有实弹击发且弹壳离膛才把完成循环数加一。每个状态只上报一次事件，避免同一帧多个固定步丢失/重复计数。
- **碰撞过滤**：当前阶段只启用“运动机构 vs 静态世界”的碰撞，关闭运动件相互碰撞，避免滑块/铰链约束被内部接触求解干扰。

## 部件行为包实验：击锤

为验证“先独立设计部件并烘焙行为，再装配进整枪”的路线，项目新增了击锤部件行为包；自 0.0.6 起它已接入 `GunForge.exe` 主程序，并成为默认的击锤驱动。它仍保留可单独运行的烘焙器、回放器和 JSON 产物：

1. `BakeHammerBehavior` 在独立 `PhysicsWorld` 中创建动态杠杆击锤和 Jolt `HingeConstraint`，以 480 Hz 固定步长求解。
2. 待击阶段用角速度马达把击锤拉到待击角并保持；释放后关闭马达，只施加弹簧/阻尼力矩 `τ = -k(θ - rest) - cω`，直到撞上静止位硬限位并继续记录衰减。
3. 每一帧保存时间、相位、相位进度、绝对角度、角速度，以及两个世界空间 OBB 碰撞代理：`shank`（杆身）和 `head`（锤头）。
4. 行为包记录 `Cocked → Released → RestImpact → Settled` 事件、设计哈希、求解器步长、静止位撞击角速度、待击储能与有效性声明。
5. `EvaluateHammerPlayback` **不步进任何刚体**，只在烘焙轨迹间插值并重建碰撞箱；`PredictHammerStrikeFromProxy` 只对锤头代理和外部撞针代理做 SAT 相交，即可预测接触时刻。

运行烘焙器（默认输出到 `docs/hammer-cycle.json`）：

```powershell
.\build\Debug\GunForgeHammerBake.exe --out docs\hammer-cycle.json
```

默认样例产物为 [docs/hammer-cycle.json](docs/hammer-cycle.json)，结果是：

- 659 帧，总长 1.3708 秒；设计哈希 `0x33f59e15`。
- `Cocked` 0.5271 秒、`Released` 0.6063 秒、`RestImpact` 0.8708 秒、`Settled` 1.3708 秒。
- 静止位撞击角速度约 `-5.82 rad/s`，最终角度回到静止角附近。
- 无物理回放用默认外部撞针代理检测到第一次接触在 **0.8406 秒**，比孤立击锤的静止位硬限位撞击早约 **30.3 ms**。这是预期行为：整枪里外部的撞针会提前挡住击锤，装配器应以代理接触事件作为实际击发时刻，而不是继续等到孤立模型撞到自己的硬限位。

这个样例同时暴露了“行为包”必须携带的东西：除了几何，它还需要相位、事件、时间/速度、邻接端口和有效范围。当前 JSON 中的 `validity.scope` 明确限定为**单组标称设计参数**；只要设计尺寸、质量、弹簧或采样率改变，就必须重新烘焙。

### 主程序集成（0.0.6）

- `GunForge.exe` 链接 `GunForgeHammerCore`；启动时调用 `BakeHammerBehavior`（取当前 `tuning_.hammerRestAngle` 与 `hammerCockedAngle`），再创建 `HammerAssembly`，默认直接进入行为包装配模式。如果烘焙或装配校验失败，会保留实时 Jolt 模式并在工作台显示错误。
- 行为包模式下，主循环每个 1/240 s 物理步调用 `HammerAssembly::Advance()`，不再调用 Jolt 击锤伺服；0.0.7 起枪机和配套撞针也由独立的 `BoltGroupAssembly` 轨迹驱动。
- 行为包模式有专门的逻辑适配：扣 `T` 时先让模块进入 `Falling`，循环状态机暂时保持在 `Cocked` 并屏蔽原始扳机信号；等到 `HammerAssembly` 进入 `Struck` 的那一个物理步，注入一次 `triggerPressed` 脉冲，才让 `FiringCycle` 进入击发。因此 HUD 的“击发：实弹/空击”、子弹消耗与循环计数都对齐到**代理接触时刻**，而不是按下扳机的时刻。
- `H` 在行为包模式下：`Rest/Struck` → 重新待击，`Cocked` → 直接释放但不扣扳机。实时 Jolt 模式下 `T`、`H` 语义保持原样。
- 3D 场景叠加显示行为包导出的锤身、锤头碰撞盒和外部撞针代理盒；`Struck` 时接触的锤头/撞针盒变红。工作台面板可切换两种模式、待击、释放、重置，并显示 Host 时间、行为包时间、计划接触时刻与最近事件。
- 行为包模式下“击锤静止角 / 击锤待击角 / 待击卡入阈值”滑块被锁定，切换回实时 Jolt 后可调，再装回行为包会按新角度重新烘焙。

### 装配消费回放：`HammerAssembly`

仅仅能播放碰撞箱还不够。本版新增了 `HammerAssembly`，把行为包变成另一个模块/装配器可以下命令的运行时对象；它仍然**完全不需要创建 Jolt 世界或步进刚体**：

```text
Rest --Cock()--> Cocking --(到达烘焙的 Cocked 时间)--> Cocked
     --Release()--> Falling --(撞针代理首次接触)--> Struck
     --(RestImpact 前都没有接触)--> MissedNoContact
```

- `Cocked` 不会像动画一样自动释放，会一直保持到装配器调用 `Release()`。
- `Release()` 时用外部撞针代理计算首次接触时刻；`Advance()` 把运行时钟钳制到该时刻，发出 `FiringPinStruck`，然后冻结在接触姿态。不会继续播放到 `RestImpact` 而造成穿模。
- 撞针够不到时发出 `FiringPinMissed` 并停在 `MissedNoContact`，不会拿孤立的 `RestImpact` 冒充击发。
- 每个事件同时带 `hostTimeSeconds`（装配器时钟）和 `cycleTimeSeconds`（行为包查表时间）。`Cocked` 之后宿主时钟暂停；`Reset()` 可开始下一发。
- 转移在事件/接触时刻被精确求解，和调用者帧率无关；30 Hz 与 240 Hz 的测试调用得到相同接触时间。

默认样例的装配时钟结果：

| 事件 | Host 时间 | 行为包时间 | 角速度 |
| --- | ---: | ---: | ---: |
| `Cocked` | 0.5271 s | 0.5271 s | +0.2113 rad/s |
| `Released` | 0.5271 s | 0.6063 s | +0.0686 rad/s |
| `FiringPinStruck` | 0.7614 s | 0.8406 s | **-7.5726 rad/s** |

接触姿态的锤头代理确实与外部撞针代理相交，且 `FiringPinStruck` 只发出一次。由于撞针在击锤撞到自身硬限位之前就拦住了它，接触时的速度比孤立击锤的 `RestImpact` 更快，这是装配环境改变模块事件的实际例子。

当前装配运行时仍只接受一个**静态**外部代理盒，没有独立撞针模块、反作用力或声音；同一个包每次 `Reset()` 只能重播一发。它已接入主程序，但仍是“模块缓存 → 邻接代理接触 → 装配事件”的消费链原型，不是通用模块装配器。

## 枪机与配套撞针行为包（0.0.7）

第二个部件模块是**枪机组**：枪机本体和它的撞针一起烘焙、一起回放。它同样默认装入主程序，也可以在“枪机与撞针模块”面板切回实时 Jolt 滑块对比。

### 两条独立 Jolt 轨道

1. **枪机循环**：动态盒形枪机挂在世界 X 轴 `SliderConstraint` 上，由速度伺服从 `closedX` 推到 `openX`，停住后再推回 `closedX`。逐帧保存 `boltX`、速度，以及三个代理盒：`bolt_body`、`bolt_handle`、`pin_at_rest`（随枪机一起移动的撞针静止位置）。
2. **撞针撞击**：在相对枪机的独立 X 滑块世界中，给撞针施加 `hammerImpulse = 0.25 N·s` 的冲量（初速 = 冲量 / 质量 = 5 units/s），随后只施加回位弹簧/阻尼力 `F = -k·offset - c·v`。撞针到达前止点（`pinTravel = 0.08`）时记录 `PrimerStruck`，再继续记录弹簧把撞针拉回静止位置的过程，直到 `PinReturned`。

行为包数据在 [BoltModule.hpp](src/modules/BoltModule.hpp) / [BoltModule.cpp](src/modules/BoltModule.cpp)：

- `BoltCycleFrame`：时间、相位（`Opening`/`Closing`）、相位进度、枪机 X/速度、三个碰撞箱。
- `PinStrikeFrame`：时间、相位（`Driving`/`Returning`）、进度、撞针相对枪机的偏移/速度、随动撞针碰撞箱。
- `BoltGroupEvent`：`Opened`、`Closed`、`PrimerStruck`、`PinReturned`，带轨道时间和该事件的速度。
- 包还包含设计哈希、固定步长、轨道总时长、`primerImpactVelocity` 和有效性说明。

#### 默认样例

```powershell
.\build\Debug\GunForgeBoltBake.exe --out docs\bolt-group-cycle.json
```

产物 [docs/bolt-group-cycle.json](docs/bolt-group-cycle.json) 的默认设计：

- 设计哈希 `0x5e72a3e5`，480 Hz 烘焙。
- 枪机轨道 466 帧、0.9688 s：`Opened` 0.4854 s、`Closed` 0.9688 s。
- 撞针轨道 68 帧、0.1396 s：`PrimerStruck` 0.0250 s，速度 1.9014 units/s；`PinReturned` 0.1396 s。
- 无物理 `BoltGroupAssembly` 按 `Open → Close → StrikeFiringPin` 命令回放时产生：`BoltOpened` host 0.4854 s、`BoltClosed` 0.9667 s、`PrimerStruck` 0.9917 s、`PinReturned` 1.1063 s，最终回到 `Closed` 且 `pinOffset = 0`。

### 主程序里的模块击发链

默认（击锤与枪机行为包均开启）时，一次实弹击发的因果链是：

```text
T 扣扳机（循环状态机已 Cocked）
  -> HammerAssembly.Release()            击锤沿烘焙轨迹回落
  -> FiringPinStruck                     击锤头代理接触撞针代理
  -> BoltGroupAssembly.StrikeFiringPin() 枪机必须 Closed 才接受
  -> PinDriving -> PrimerStruck          撞针撞到前止点，约 25 ms 后
  -> FiringCycle 收到一次 trigger 脉冲   进入 Firing / Unlocking，子弹计数
```

在 `PrimerStruck` 之前，循环状态机一直被适配层保持在逻辑 `Cocked` 并屏蔽原始扳机信号，所以 HUD 的“击发：实弹/空击”、子弹消耗、循环计数都对齐到撞针真正撞到底火的那一刻，而不是按下 `T` 的时刻。`H` 仍是调试退击锤，不会启动这条击发链。

主程序还支持两种混合模式：

- **行为包击锤 + 实时 Jolt 枪机**：没有烘焙撞针轨道，击锤 `FiringPinStruck` 直接产生一次循环击发脉冲。
- **实时 Jolt 击锤 + 行为包枪机**：实时击锤通过原状态机击发；击发后启动撞针轨道作为配套的枪机内撞针响应，但不会再次触发循环计数。

### 枪机模块运行时

[BoltGroupAssembly.hpp](src/modules/BoltGroupAssembly.hpp) / [BoltGroupAssembly.cpp](src/modules/BoltGroupAssembly.cpp) 完全不创建 Jolt 世界，状态机和命令为：

```text
Closed --OpenBolt()--> Opening --> Open（保持，直到 CloseBolt）
Open   --CloseBolt()--> Closing --> Closed
Closed --StrikeFiringPin()--> PinDriving --(PrimerStruck)--> PinReturning --> Closed
```

- `Open` 和 `Closed` 都是显式保持状态，不会自动跑完整段轨迹。
- `PrimerStruck` 发出后停在 `PinReturning`；再次 `Advance()` 才完成回位并发出 `PinReturned`。
- 命令在错误状态会被拒绝；`Reset()` 回到 `Closed` 且撞针回到静止位。
- 转移时刻按事件/撞针止点精确钳制，30 Hz 与 240 Hz 调用者得到相同事件时间。

当前限制：枪机循环是固定速度的烘焙轨迹，不接收外力反作用；撞针的击锤冲量取标称值，并没有根据实际击锤接触速度计算；行为包击锤用的外部撞针接触代理仍是静态盒，没有随枪机实际位置移动。这些是下一阶段模块端口与工况域要解决的问题。

## 行为包工坊（0.0.10）

从主程序 `F2` 或工作台顶部按钮进入全屏 **Behavior Package Studio**。打开工坊时主原型循环暂停，键盘输入也不会再落到枪机/扳机按键上；返回后回到原来的循环状态。

### 能做什么

- **模块切换**：`击锤`、`枪机 + 撞针`、`扳机`、`子弹` 四个标签页各自保留自己的参数、烘焙结果和脏状态。
- **参数编辑**：左侧按几何、动力学、求解分组列出可选参数，例如击锤的枢轴/杆长/角度/弹簧/待机速度，枪机的行程/截面积尺寸/质量/循环速度，撞针的质量/行程/击锤冲量/回位弹簧/阻尼，扳机的枢轴/杆长/静止角/扣下角/扣压速度/释放点进度，子弹的起点/枪口/终点/质量/推进力/推进时间/阻力/采样率。`恢复默认` 只重置当前模块参数并把结果标为需重新烘焙。
- **烘焙**：点击金色 `烘焙行为包`，调用 `BakeHammerBehavior` / `BakeBoltGroupBehavior` / `BakeTriggerBehavior` / `BakeBulletBehavior`（Jolt 隔离求解），成功后显示设计哈希、帧数、总时长和事件表；烘焙失败会在面板显示原因且不会用坏结果覆盖上一个可用包。
- **脏状态保护**：任何参数改动都会提示“参数已修改，需要重新烘焙”，同时禁用导出；重新烘焙后才会更新哈希、事件和预览。
- **2D 预览**：不是新的物理模拟，而是逐帧读取烘焙包的碰撞箱并投影绘制。击锤页显示枢轴、锤身、锤头、外部撞针代理以及相位/帧号；枪机页显示枪机、拉机柄、撞针、轨道与枪管参考线；扳机页显示枢轴、扳机杆与扳机片；子弹页显示起点/枪口/终点标记、弹头代理盒和位置/速度读数。`播放/暂停`、`回到开头`、时间条拖动，预览速度 0.1x–2.0x（默认 0.5x）。枪机预览时间轴先播放枪机开闭锁轨道，再接着播放撞针 Driving/Returning 轨道。
- **事件表**：显示 `Cocked/Released/RestImpact/Settled`、`Opened/Closed/PrimerStruck/PinReturned`、`Break/Pulled/Reset` 或 `Ignited/MuzzleExit/DownrangeEnd` 的事件时间与轨道速度；扳机的 `Break` 是释放击锤的时刻。
- **导出 JSON**：输入包名后点击 `导出 JSON`。文件名会过滤路径字符；如果重名会自动加 `-2`、`-3` 后缀，不会静默覆盖。导出目录是**当前工作目录**下的 `exports`，界面会显示完整目录。导出的 JSON 与命令行烘焙器相同格式，包含 design、hash、phase frames、逐帧碰撞箱、events、validity。
- **应用并返回原型**：顶部绿色按钮是真正的一键替换。它把当前已烘焙且未修改的行为包复制进运行中的主程序，重建对应的 `HammerAssembly`、`BoltGroupAssembly`、`TriggerAssembly` 或 `BulletAssembly`，切到行为包模式并关闭工坊。主程序暂停在打开工坊前的循环状态，但模块位置会回到新包的起始姿态；连续运动用新包的轨迹继续。

例如把枪机 `循环速度` 从 4 改成 8 后重新烘焙：哈希从 `0x5E72A3E5` 变为 `0x86CE08EE`，帧数从 534 变为 525，事件表变为 `Opened 0.4750 / Closed 0.9500 / PrimerStruck 0.0250 / PinReturned 0.1396`。这样导出的样例在 [docs/studio-example.json](docs/studio-example.json)。

### 一键应用时实际替换了什么

- **击锤包**：`hammerPackage_` 与 `HammerAssembly` 换成工坊包，碰撞箱、枢轴、杆长、锤头/半高半厚、静止角/待击角、弹簧参数都按包里的设计生效；3D 锤杆的枢轴、长度和可摆动范围也跟着包的设计重画，`MakeHammerFiringPinProbe(package.design)` 重新生成击锤头接触的外部撞针代理。主程序滑块中的静止角/待击角同步为包的值。
- **枪机与撞针包**：`boltPackage_` 与 `BoltGroupAssembly` 换成工坊包；枪机与撞针的绘制尺寸、拉机柄高度、行程端点、撞针静止位置/行程、撞针代理盒都按包设计生效。主程序枪机阈值按包的前后端位置重算（仍保持原来 25%/75% 的行程比例），所以自定义行程也能正常解锁/闭锁。
- **扳机包**：`triggerPackage_` 与 `TriggerAssembly` 换成工坊包；3D 扳机杆使用包里的枢轴、杆长与铰链角重画，碰撞箱、静止角、扣下角、释放点与回程都按包生效。
- **子弹包**：`bulletPackage_` 与 `BulletAssembly` 换成工坊包；实弹击发后从包里的 `startX` 出发，3D 弹头绘制尺寸、位置、膛口与下游范围以及 `MuzzleExit` 时刻按包生效。
- **循环状态保护**：只有主程序处于 `Empty`、`Locked` 或 `Cocked` 这类稳定状态时才允许替换；如果打开工坊时循环正停在 `Firing/Unlocking/Extracting` 等中间状态，工坊会保留打开并显示失败原因，不会把不完整的循环硬塞进新包。`Esc` 返回后可以先完成循环再应用。
- **验证**：新包先在临时装配上校验，失败会保留旧模块和旧包，并在工坊里显示装配器给的原因。成功后工坊自动返回原型，工作台对应模块面板显示“已应用工坊包 · 0x…”。
- **回退**：之后在主程序里切回实时 Jolt、重新装入行为包或“还原默认参数”，都会回到主程序参数烘焙的版本，不会永久锁定在工坊自定义设计上。

当前仍不支持从外部 JSON 文件导入行为包；工坊的“一键替换”只在本次运行中替换已烘焙的四种行为包。实时 Jolt 对比模式仍然使用主程序的固定几何，只同步了角度/行程等可调参数。

## 扳机与子弹行为包（0.0.10）

### 扳机：`Break` 才是释放击锤的时刻

[TriggerModule.hpp](src/modules/TriggerModule.hpp) / [TriggerModule.cpp](src/modules/TriggerModule.cpp) 把扳机做成第二个铰链行为包：独立 Jolt 世界中，动态扳机杆通过 Z 轴铰链固定，扣压阶段由速度伺服把角度从 `restAngle` 推到 `pulledAngle`，回位阶段再由回位伺服推回静止角。默认设计（480 Hz）：

- 帧数 298、总时长 0.6188 s；设计哈希 `0xF8B70A1F`。
- `Break` 0.0312 s（释放点进度 0.35，速度 −3.700 rad/s）；`Pulled` 0.3104 s（到达扣下底线）；`Reset` 0.6188 s（回位完成）。
- 每帧保存绝对角度、角速度，以及 `lever` 和 `shoe` 两个碰撞代理盒。

[TriggerAssembly.hpp](src/modules/TriggerAssembly.hpp) / [TriggerAssembly.cpp](src/modules/TriggerAssembly.cpp) 是零物理运行时：

```text
Idle --Pull()--> Pulling --(Break)--> [继续扣压] --(Pulled)--> Held
Held --Release()--> Returning --(Reset)--> Idle
```

- `Advance()` 先把时钟精确钳制到 `Break` 并只发一次 `Break` 事件；下一次 `Advance()` 才继续到 `Pulled/ Held`。
- `Break` 发出后必须继续用 `Advance()` 完成底线，`Held` 可以无限保持；`Release()` 只在 `Held` 有效。
- 30 Hz 与 240 Hz 调用者得到相同事件时间；`Reset()` 回到 Idle 并清空事件。

主程序默认用 `TriggerAssembly` 驱动扳机。`T` 按下时调用 `Pull()`；在 `Break` 瞬间，`AdvanceBakedTrigger()` 检查击锤已 Cocked 且循环状态机 Cocked，满足才调用 `ReleaseBakedHammer(true)`。所以按下扳机后先扣压约 31 ms，然后才进入原来的 `Falling → FiringPinStruck → PrimerStruck → FiringCycle`。松开 `T` 后，等待扳机到达 `Held` 再 `Release()`，回位完成 `Reset` 后才能再次扣压。默认的实弹击发从按下 `T` 到进入 `FiringCycle.Firing` 约 0.29 s（扳机 0.031 + 击锤 0.234 + 撞针 0.025）。

工坊的扳机页可以调整枢轴、杆长、角度、质量、扣压速度、回位速度、释放点进度与采样率，并应用回主程序。工作台扳机面板提供 `扣下 / 释放 / 重置` 调试按钮；`切回实时按键` 可恢复只由 `T` 驱动的旧路径。

### 子弹：从膛内推进到出膛下游

[BulletModule.hpp](src/modules/BulletModule.hpp) / [BulletModule.cpp](src/modules/BulletModule.cpp) 是弹头行为包。弹头是 Jolt 滑块上的动态盒形刚体：

1. 初始在 `startX`，速度 0；`Ignited` 事件发出。
2. 在 `propulsionDuration` 内施加恒定推进力，同时始终施加线性阻力 `F = propulsionForce - dragCoefficient·v`。
3. 弹头通过 `muzzleX` 时记录 `MuzzleExit` 与当时速度；继续滑行到 `endX` 记录 `DownrangeEnd`，运行结束在 Exited 状态。

默认设计（480 Hz）：120 帧、总时长 0.2479 s；`Ignited` 0.0000 s、`MuzzleExit` 0.1125 s（26.45 units/s）、`DownrangeEnd` 0.2479 s（18.71 units/s）；哈希 `0x6B515B30`。逐帧保存 `bulletX`、`bulletVelocityX`、`Accelerating/Coasting/Downrange` 相位和随弹头移动的碰撞代理盒。工坊导出的完整样例见 [docs/bullet-behavior.json](docs/bullet-behavior.json)；扳机样例见 [docs/trigger-behavior.json](docs/trigger-behavior.json)。

[BulletAssembly.hpp](src/modules/BulletAssembly.hpp) / [BulletAssembly.cpp](src/modules/BulletAssembly.cpp) 的运行时是：

```text
Idle --Launch()--> BoreTravel --(MuzzleExit)--> Downrange --(DownrangeEnd)--> Exited
```

`Advance()` 先把时钟钳制到 `MuzzleExit`，下一次 `Advance()` 才继续到 `DownrangeEnd`；`Launch()` 只允许在 Idle 使用，`Reset()` 回到 Idle/`startX`。主程序在循环状态机报告 `liveRoundFiredThisStep` 后立即启动弹道：3D 场景里的金色金属弹头从 `startX` 出发，经过 `MuzzleExit` 后继续飞向下游终点；实弹击发会自动启动，工作台的 `试射` 按钮只播放弹道而不改变循环状态。

当前限制：子弹包只覆盖**击发后的弹头弹道**，不负责进弹、推弹入膛、击针能量传递或抽壳抛壳；弹道使用简化的恒定推进力 + 线性阻力，不是膛压曲线或真实弹道；没有穿透、命中或损伤。扳机包的碰撞代理尚未作为真实机械接触求解，扳机与击锤之间目前通过 `Break` 事件耦合。

## 自动化测试

| CTest 名称 | 可执行文件 | 覆盖内容 |
| --- | --- | --- |
| `FiringCycle` | `GunForgeTests` | 完整实弹循环、空击、扳机锁存/击锤复位、空仓开锁不伪造弹壳、未击发退弹不计循环、待击开锁退弹、待击空膛装填后击发 |
| `PhysicsConstraints` | `GunForgePhysicsTests` | Jolt 滑块和铰链的动态行为、行程/角度限位、伺服到达、约束收窄与锚点重建、停止与刚体释放、非法句柄拒绝 |
| `HammerBehaviorPackage` | `GunForgeHammerTests` | 击锤隔离烘焙、四相位与事件顺序、逐帧 OBB 与枢轴关系、确定性重烘焙、JSON 产物、无物理插值回放、外部撞针代理 SAT 接触预测与无效设计拒绝 |
| `HammerAssemblyRuntime` | `GunForgeHammerAssemblyTests` | `Rest→Cocking→Cocked→Falling→Struck/Missed` 命令状态机、显式保持与释放、代理接触钳制、撞针失效/干涉、事件时钟、Reset、30/240 Hz 帧率无关性、无效包拒绝 |
| `BoltGroupBehavior` | `GunForgeBoltGroupTests` | 枪机/撞针两条轨道的确定性烘焙与 JSON、逐帧碰撞箱与相位顺序、枪机行程/撞针行程与弹簧回位、四事件 `Opened/Closed/PrimerStruck/PinReturned`、无物理命令运行时、错误状态拒绝、重复击针、Reset、30/240 Hz 帧率无关性 |
| `TriggerBulletBehavior` | `GunForgeTriggerBulletTests` | 扳机隔离烘焙/相位/代理盒/JSON/确定性、`Break→Pulled→Reset` 事件顺序、命令运行时、30/240 Hz 事件时间一致性；子弹推进/阻力烘焙、起点-枪口-终点、`Ignited→MuzzleExit→DownrangeEnd`、命令飞行运行时、错误状态拒绝与无效设计校验 |

主程序集成层目前由窗口交互回归覆盖：默认行为包模式下完成 `H→待击`、`T→扳机 Break→FiringPinStruck→PrimerStruck→实弹击发→子弹弹道→B 开锁→抽壳→抛壳`、实弹循环计数 +1；验证枪机 `B` 的开锁/闭锁与 `Opened/Closed` 事件、空击不计数、扳机 `扣下/释放` 与再次击发、工作台按钮操作、枪机/击锤/扳机/子弹切换到实时模式再装回行为包；并验证了工坊自定义击锤（杆长 0.5→0.7）、自定义枪机（速度 4→8、半高 0.25→0.32）、扳机和子弹包烘焙后一键应用、循环中拒绝应用、应用后主程序继续工作。

## 开发进度与下一步

- [x] 编译并运行状态机原型。
- [~] 将键盘输入替换为可拖动零件：枪机和击锤已接入鼠标拖动与物理伺服；实弹装填仍使用 `R`，可拖动子弹/从弹匣供弹尚未实现。
- [x] 在 Jolt 中建立滑块、铰链和固定约束。
- [x] 完成第一个部件行为包样例：击锤离线烘焙、逐帧碰撞代理和无物理回放验证。
- [x] 完成行为包的装配消费原型：外部撞针代理接触触发 `FiringPinStruck`，支持显式待击保持、漏撞诊断与按事件重置。
- [x] 将击锤行为包装入 `GunForge.exe`：默认装配模式、3D 碰撞代理叠加、接触驱动击发、循环状态机适配、工作台模式切换。
- [x] 完成枪机与配套撞针行为包：枪机开闭锁轨道、撞针受击/回位轨道、逐帧代理盒、JSON 产物、无物理命令运行时与 30/240 Hz 测试。
- [x] 将枪机与撞针行为包装入主程序：`FiringPinStruck → PrimerStruck → FiringCycle` 击发链，枪机/击锤独立模式切换。
- [x] 新增行为包工坊：模块选择、参数编辑、烘焙校验、可拖动 2D 碰撞预览、事件表与带重名保护的 JSON 导出。
- [x] 工坊一键应用：将当前烘焙包复制并装配进运行中的击锤、枪机、扳机或子弹模块，按包设计重画几何与碰撞箱、重算阈值，循环中保护与失败回退。
- [x] 新增扳机行为包：扣压/释放点/回位 Jolt 烘焙、`Break/Pulled/Reset` 事件、零物理命令运行时，`T` 经 `Break` 释放击锤；工坊可编辑/预览/导出/应用。
- [x] 新增子弹行为包：膛内推进、惯性滑行、出膛下游弹道的 Jolt 烘焙、`Ignited/MuzzleExit/DownrangeEnd` 事件、零物理飞行运行时，实弹击发自动启动；工坊可编辑/预览/导出/应用。
- [ ] 进弹、推弹入膛和弹壳抽抛仍由循环状态与视觉驱动；子弹包只覆盖击发后的弹头弹道，弹壳尚未做成独立行为包。
- [ ] 实现独立几何体的抽壳钩、抛壳挺和弹匣供弹。
- [ ] 增加慢动作、接触点显示和循环失败定位。

## 目录说明

```text
src/
├─ app/          应用入口、窗口和主循环
├─ assembly/     零件、连接点和装配图
├─ math/         基础变换
├─ mechanism/    击发循环状态机与机构调参结构
├─ modules/      部件行为包：击锤、枪机/撞针、扳机、子弹的烘焙、回放、代理碰撞与装配运行时（已接入主程序）
├─ physics/      Jolt 物理封装（固定机架、枪机滑块、击锤铰链、伺服）
├─ render/       零件配色
└─ workbench/    工作台 UI（Workbench）与行为包工坊（PackageStudio）

tests/           状态机测试 + Jolt 约束测试 + 击锤/枪机/扳机/子弹行为包及装配运行时测试
assets/          字体，以及后续的模型、贴图和枪械配置
docs/            截图与击锤/枪机撞针/扳机/子弹行为包 JSON 等文档资源
```
