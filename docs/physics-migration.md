# 从烘焙回放到实时物理解算：迁移准备

## 为什么开始这一步

当前 0.0.x 的击锤、枪机/撞针、扳机、子弹默认播放的是**行为包帧轨**：
它们由独立的 Jolt 求解烘焙出来，但主程序运行时不再积分这些刚体，只按
命令和事件查帧。优点是确定、可预览、可导出；限制是部件之间靠阈值和
事件拼接，不能自然产生能量反馈、接触反作用或未预期的过载行为。

0.1.0 开始为“把动画换成实时物理解算”做基础设施；0.1.1 把
`RealtimeFireMechanism` 作为**可选实时物理击发组**接入主程序工作台，
0.1.2 把击锤→撞针改成真实 Jolt 碰撞，0.1.3 把撞针→底火改成真实静态挡块接触，
0.1.4 把扳机阻铁—击锤改成真实接触闩锁；0.1.5 增加实验性扳机→阻铁刚性连杆；
0.1.6 把该连杆的工作台动态小图与主场景 3D 叠加接入游戏；0.1.8 把接触预设的
击锤改为下置中央枢轴、约 29° 短行程、在枪管轴线上竖直向上击发；0.1.9 按新锤/阻铁
枢轴重算四连杆并恢复动态实验入口；0.2.0 先在工坊加入通用关节点—连杆图底层；
0.3.0 将其重做为 `手绘零件 · 物理设计`：手绘轮廓 → 在零件上点选端点/拖画碰撞箱 →
铰接/机架销/刚性连杆装配 → Jolt 刚体复合碰撞形状与碰撞/约束求解；0.4.0 又加入连接
两端点的真实轴向弹簧/阻尼元素（拉伸/压缩/偏心力矩，L0/k/c 可编辑）；0.5.0 又用
矢量蓝图图元（直线/矩形/圆/圆弧）替代画笔像素轮廓、加回橡皮擦；0.6.0 加回
整件拖动（蓝图图元+碰撞箱+端点整体平移，连接跟随）见 README 0.6.0 节；
0.7.0 用蓝图扳机片+真实回位弹簧在 480 Hz 物理解算烘焙扳机行为包并默认替换原型扳机，
见 README 0.7.0 节；
但**默认启动仍是可重复的行为包装配**。
实时模式替换的是扳机、击锤、撞针三个烘焙包；枪机/闭锁和子弹仍保留行为包。

## 已经落地的基础

### 1. 多个 Jolt 世界可以共存

`PhysicsWorld` 以前每次初始化都会注册/注销 Jolt 的进程级类型工厂。现在改为
引用计数：应用世界、离线烘焙器、实时实验可以同时存在，最后一个世界销毁时
才调用 `JPH::UnregisterTypes()`。`GunForgeRealtimeMechanismTests` 覆盖了
“两个实时机制同时存在”的场景。

### 2. 实时扳机—击锤—撞针实验

`src/modules/RealtimeFireMechanism.*` 拥有一个真实 `PhysicsWorld`：

- **扳机**：动态杠杆挂在 Z 铰链上；每步施加回位弹簧/阻尼力矩
  `-k·(angle-rest) - c·omega`。扣压时额外施加恒定指尖力矩，松开后只靠回位弹簧。
  `TriggerBreak` 在实时角度首次越过释放点角度时产生。
- **击锤**：动态杠杆挂在第二个 Z 铰链上。待击阶段用铰链速度马达驱动到 Cocked；
  释放后关闭马达，每步只施加主簧力矩 `-k·(angle-rest) - c·omega`，由 Jolt
  积分整个下落过程。
- **撞针**：同一个 Jolt 世界中的 X 滑块动态盒形刚体。阈值模式（默认）下，
  击锤头代理与撞针代理首次重叠的**接触角**由代理几何扫描得到；击锤到达时停止
  并施加标称冲量，随后撞针由 Jolt 积分前进和弹簧回位。
- **没有行为包、没有帧轨、没有 `HammerAssembly` / `TriggerAssembly`** 参与这次运行。

### 3. 真实击锤—撞针碰撞层（0.1.2）

- `PhysicsWorld` 新增 `CollisionGroup::ContactA/ContactB` 对象层。默认机制仍是
  `Mechanism`，只与非静态世界碰撞；0.1.2 的运动件互撞对是
  `ContactA ↔ ContactB`，0.1.4 增加 `ContactC` 阻铁并放行 `ContactA ↔ ContactC`，
  不会影响已有滑块/铰链机构。
- 击锤刚体放入 `ContactA`；撞针滑块放入 `ContactB`，是带朝向的盒形动态体，
  对齐到锤杆静止面的方向，放在物理锤杆轮廓之外 3 mm。待击和静止时两者不接触，
  下落中的击锤真实撞上撞针后，由 Jolt 解算碰撞冲量。
- `HammerStruck` 由 Jolt `OnContactAdded` 的锤杆—撞针配对事件发出；不再在某个
  角度 `StopBody(hammer)` 并 `AddBodyImpulseX(pin)`，0.1.3 也不再依赖撞针
  首次位移的启发式检测。碰撞后不冻结击锤，让求解器继续处理动量、反弹与约束。
- **真实底火挡块（0.1.3）**：在撞针行程前端加入静态 `NonMoving` 盒形挡块；
  撞针滑块上限放宽到挡块之后，停住撞针的是 Jolt 接触而不是约束限位。
  `PhysicsWorld` 在每步收集 `OnContactAdded` 配对，`PrimerStruck` 只在撞针—
  挡块接触新增时发出（带接触前速度），旧阈值模式才继续用行程阈值。
- 推荐碰撞预设 `MakeContactFireMechanismDesign()`：`useContactConstraints=true`，
  锤主簧刚度 `12 N*m/rad`（阈值模式仍为默认的 `4`）。没有恢复系数的箱体接触
  比阈值模式的标称冲量耗散更大，`4` 时撞针最多只走约 2.8 cm；`12` 时可推满
  8 cm 前止点并完成回位。
- 仍保留阈值模式用于 A/B：`RealtimeMechanismDesign{}` 默认 `useContactConstraints=false`，
  `GunForgeRealtimeLab.exe` 无参数输出旧链；`--contact` 使用真实碰撞预设。
  主程序工作台的“开始实时物理”已切到真实碰撞预设。
- **真实阻铁接触闩锁（0.1.4）**：接触预设还创建一个独立阻铁摆臂，挂在 `ContactC`
  层的独立 Z 铰链上（枢轴位于击锤下方）；`ContactA` 击锤与它是允许互撞的第二对
  运动件。待击时阻铁被枢轴舵机收回、暂时切到不接触的层；锤到达 Cocked 角度后
  阻铁返回、接触层恢复，**只有真实阻铁—击锤接触建立后才发出 `HammerCocked`**。
  此后主簧力矩直接加载到阻铁接触上，不再用舵机托住击锤。扣压扳机时，阻铁目标角
  按扳机行程由舵机映射为 pulled 角，阻铁摆臂退出；`TriggerBreak` 来自击锤—阻铁
  接触的 `OnContactRemoved`，不再看 `breakProgress` 角度。`PhysicsWorld` 新增
  `CollisionGroup::ContactC`、`SetBodyCollisionGroup()`（待击/回落时暂时移出
  接触层）与 `GetContactRemovedEvents()`。
  提前松开扳机时阻铁回到 rest 接触，击锤保持 Cocked，不产生 `TriggerBreak`。
- **实验性扳机→阻铁刚性连杆（0.1.5，未接入主程序预设）**：
  `PhysicsWorld::CreateDistanceLink()` 在扳机杠杆的半径 `0.30` 铰点与阻铁反向曲柄
  销 `-0.194` 之间建立固定长度 `DistanceConstraint`（四连杆）。`--sear-link` 开启后，
  `Pulling/Held` 时关闭阻铁舵机，指尖力矩驱动扳机并**只经过刚性连杆**带动阻铁；
  待机 Cocked 与回程用阻铁舵机保持/辅助回位；待击用扳机舵机通过同一连杆把
  扳机/阻铁列车拉离锤路径再放回。`--sear-link --settle-before-pull 0.5` 的完整输出：
  `HammerCocked 1.517 s → TriggerBreak 2.069 s → TriggerPulled 2.069 s →
  HammerStruck 2.133 s → PrimerStruck 2.152 s → PinReturned 2.269 s →
  TriggerReset 2.385 s`，空等 0.5 s 后锤角约 2.046 仍由阻铁保持。
  已知问题：**提前松扳机（未 Break）时四连杆回程可能停在另一装配支路，
  `TriggerState` 可停在 Returning**；所以主程序的 `MakeContactFireMechanismDesign()`
  仍是 0.1.4 的阻铁舵机映射模式，`--contact` 也不启用 `--sear-link`。
- **游戏内动态四连杆视图（0.1.6）**：工作台新增
  `开始四连杆实验（动态物理映射）` 与 `切到四连杆实验（动态结构）`，进入后侧栏
  显示 `LIVE JOLT` 实时小图：扳机杆、阻铁臂、击锤和刚性连杆逐帧使用
  `GetTriggerAngle()/GetSearAngle()/GetHammerAngle()` 与两个连杆销的世界坐标；
  同时显示 `θt/θs/|AB|/L` 并校验约束误差（>0.01 时连杆变红）。主场景叠加
  橙色阻铁臂、绿色连杆与 `A/B` 销点，全部来自同一个 Jolt 世界。可随时
  `切回稳定阻铁模式` 或 `切回烘焙击发组`；工作台中段仍显示该连杆模式的已知
  提前松扳机卡点，不隐藏失败状态。详细几何和复现见 [four-bar-link.md](four-bar-link.md)。
  **0.1.9：该实验入口恢复**——新四连杆 `rT=-0.20`（扳机反向曲柄尾）、
  `rS=+0.14`（阻铁臂）、`L=0.363`；待机/扣尽传动角约 `72°/69°`，远离 toggle。
  早松扳机的保持伺服持续到下一次 `PullTrigger` 再释放，扳机/阻铁回到
  `-1.020/-1.5708 rad`、击锤回到 `2.160 rad`，随后复拉可再次实弹成功。
- **下置短行程击锤（0.1.8）**：击锤枢轴降到 `y=0.50`，锤长 `0.50`，所以竖直向上
  `restAngle=+π/2` 时锤尖恰在 `y=1.00` 的枪管/撞针轴线上；`cockedAngle=2.08 rad`
  只是后仰 `\`，实测坐稳约 `2.05 rad`，到 `HammerStruck` 的
  `hammerStrikeAngle=+1.5519 rad`（≈ `88.9°`，竖直向上 `|`）只走约 `0.50 rad ≈ 29°`。
  撞针改为轴线上水平滑块（`pinContactRotation=0`、`offsetY=0`、
  `pinContactOffsetX=0.191`），沿 `+X` 推向前止点；主簧 `springStiffness=40`。
  阻铁重排为枢轴 `(-1.30,0.86)`、长 `0.30`、rest `-π/2`、pulled `-0.90`（逆时针让开）；
  待机预坐在位，`searMass=2.0`；`HammerCocked` 等主簧在真实阻铁上稳定 24 步后才发出。

480 Hz 真实接触预设（下置短行程击锤 + 重排阻铁，指尖力矩 8 N·m）的一次输出：`HammerCocked 0.281 s →
TriggerPulled 0.310 s → TriggerBreak 0.317 s → HammerStruck 0.348 s →
PrimerStruck 0.367 s → PinReturned 0.510 s → TriggerReset 0.513 s`；撞针最大
位移 `0.0795`、最大速度约 `3.93 units/s`，最终回到 Rest。空等 0.5 s 后击锤仍由
阻铁接触保持在 Cocked（约 `2.06 rad`），撞针仍在 Rest。新四连杆 `--sear-link` 的
一次输出为 `HammerCocked 0.590 s → TriggerBreak/TriggerPulled 0.613 s →
HammerStruck 0.648 s → PrimerStruck 0.665 s → PinReturned 0.790 s →
TriggerReset 0.873 s`，锤击角 `+1.557 rad ≈ 89.2°`，最大速度约 `4.88 units/s`。

### 4. 主程序里的可选实时模式（0.1.1 / 0.1.2 / 0.1.4 / 0.1.6 / 0.1.8 / 0.1.9）

工作台新增 `开始实时物理：扳机 + 击锤 + 撞针`。激活后：

- 主程序不再推进烘焙的击锤/扳机装配，改由 `RealtimeFireMechanism` 的
  共享 Jolt 世界每 1/240 s 调用一次 `Advance()`（内部累加到 480 Hz 固定步）。
- `H` 调用实时 `CockHammer()/ReleaseHammer()`；按住 `T` 调用
  `PullTrigger()`，松开 `T` 调用 `ReleaseTrigger()`。
- 实时机制的 `TriggerBreak` 在循环状态机 Cocked 时建立 shot pending；
  `PrimerStruck` 才产生一次 `bakedPrimerPulse_` 交给 `FiringCycle`，之后
  原有的实弹计账和 `BulletAssembly` 弹道照常运行。
- UI 用实时铰链角绘制锤杆和扳机杆，用实时撞针位移替代烘焙枪机的撞针轨迹；
  工作台实时面板显示 `Hammer / Trigger / Pin` 状态和实时角度、事件数。
- `切回烘焙击发组` 会销毁实时世界、重置隐藏的烘焙击锤/扳机装配并恢复
  原来的模块面板。处于 `Firing/Unlocking/Extracting` 等循环中间状态时拒绝切换。
- 这个模式只替换击发组，不是默认路径。`GunForgeRealtimeLab.exe` 仍可用于
  不启动 GUI 的独立输出；完整窗口流程见 README 的实时击发组章节。

运行：

```powershell
.\build\Debug\GunForgeRealtimeLab.exe
```

默认 480 Hz 实时实验的一次输出（时间为各自世界时间，约值）：

| 事件 | 时间 |
| --- | --- |
| HammerCocked | 0.5062 s |
| TriggerBreak | 0.5354 s（扣压约 29 ms 后） |
| TriggerPulled | 0.5562 s |
| HammerStruck | 0.7708 s（Break 后约 235 ms） |
| PrimerStruck | 0.7958 s（撞针约 25 ms 到达前止点） |
| PinReturned | 0.9104 s |
| TriggerReset | 0.9417 s（松开后回位弹簧使其回 Idle） |

对比烘焙链路（`IntegratedEventChain` 测试）：`TriggerBreak → HammerStruck →
PrimerStruck` 约为 `33 ms → 267 ms → 292 ms`（从 Pull 开始计）；实时链从 Pull
开始约为 `29 ms → 264 ms → 289 ms`。时间接近，但实时版本不是查表得到，而是由
弹簧、阻尼和刚体惯量积分得到——改变质量、刚度、采样率或指尖力矩会自然改变时序。

## 目前仍是“传感器阈值”，还不是完整接触物理

这是有意的第一步，不要把当前实验当成已经完成替换：

1. 击锤由真实 `ContactC` 阻铁摆臂接触保持，`TriggerBreak` 来自该接触消失
   （0.1.4）。但**阻铁摆臂的目标角目前是由扳机行程通过铰链舵机映射的运动学
   从动件**，还没有建模扳机—连杆/推杆—阻铁的真实机械接触链；`TriggerPulled`
   与 `TriggerReset` 仍由 trigger 的限位/回位弹簧决定，不是独立接触事件。
2. 击锤→撞针已改为真实 `ContactA/ContactB` Jolt 碰撞（0.1.2），撞针→底火已改为
   撞针—静态底火挡块的真实接触事件（0.1.3）。阈值模式仍保留作 A/B，但不再是
   主程序实时模式的路径。
3. 底火挡块是静态盒，不是可变形的弹壳/底火网格，也没有真实的底火击发能量模型
   或弹壳反馈；它只是把“撞针到达前止点”从一个距离判断换成了接触事件。
4. 实时实验目前只包含扳机、击锤、撞针；枪机/闭锁、撞针随枪机运动、子弹、
   弹壳、抛壳、供弹还没有进入共享实时世界。
5. 默认主程序仍使用行为包；实时物理击发组是工作台里的可选模式。激活后
   实时机制接管扳机、击锤、撞针，枪机和子弹仍是行为包；原来的逐模块
   “切回实时 Jolt”按钮与这个共享实时世界是两套不同的实现。
6. 实时链使用固定步长 480 Hz；连续调用者通过累加器进入固定步。30/240 Hz
   帧调用的物理事件相对 `TriggerBreak` 的时序一致；外部命令（如松开扳机）
   仍在调用者帧边界发出，因此它触发的回位完成时间会随帧边界略有差异。

## 下一步迁移阶段

### 阶段 A：真实接触层（0.1.2 击锤—撞针；0.1.4 阻铁接触保持/释放）

- 为“同一世界内有意义的运动件”增加专用 ObjectLayer / BroadPhaseLayer
  （`ContactA/ContactB`），只在这些层之间开启运动件碰撞，避免破坏现有滑块/铰链件。
  （已完成；BroadPhase 仍共用 moving 层，对象层对过滤只放行 A↔B。）
- **击锤头—撞针尾部**真实 Jolt 接触已完成：碰撞冲量推动撞针，`HammerStruck` 由
  撞针首次位移/获得速度检测，不再手加冲量。（已完成。）
- **阻铁—击锤**真实接触保持/释放已完成（0.1.4）：`HammerCocked` 等真实接触，
  `TriggerBreak` 等接触消失，主簧直接加载在阻铁上。下一步继续做**扳机→连杆→
  阻铁**的真实机械传递。0.1.5 的固定长度连杆原型已经能让一次射击由扳机经连杆
  带动阻铁，但提前松扳机的回程支路仍未解，尚未替换主程序的阻铁舵机映射。
- 底火前端的静态边界已完成（0.1.3）；撞针接触后由 `OnContactAdded` 产生
  `PrimerStruck`，并记录接触前速度。继续增加接触冲量、能量和反弹的观测/测试。

### 阶段 B：共享枪机世界

- 将枪机滑块、闭锁/开锁约束、撞针滑块和击锤放进同一个世界；撞针是枪机内部
  的相对滑块，不再独立于枪机世界。
- 将复进簧、击锤簧、扳机回位簧统一为每步施加的力/力矩；录制能量收支。
- 用枪机后端凸轮/待击面与击锤的真实接触实现“枪机推击锤回待击位”。
- 引入弹药/燃气冲量事件（弹药压力曲线或等效冲量）推动枪机，让循环由能量驱动，
  而不是由 `B` 或 `Open()` 动画命令驱动。

### 阶段 C：统一运行时与界面

- 抽出一个 `MechanismRuntime` 接口：`Step(dt)`、`Command(...)`、`PollEvents()`；
  行为包装配和实时装配都实现同一接口，主程序可以在两者之间切换做 A/B。
- 默认仍保留行为包作为可复现的参考/回退；当实时物理在目标工况内连续通过
  事件顺序、能量、稳定性和性能回归后，再把默认路径切过去。
- 在 3D 视图叠加实时世界刚体/接触点/能量 HUD，并把 `GunForgeRealtimeLab` 的
  输出接入工坊的“实时实验”页面。

### 阶段 D：工况域与失败状态

- 弹药冲量不足/过量、卡滞、未完全闭锁、击锤未挂住、双发、空击和哑火。
- 用多组质量/弹簧/弹药参数扫描验证收敛域；实时结果不再有“一个包固定对应一个
  设计”的 validity 声明，而由能量与约束求解实时给出。

## 验证入口

```powershell
.\build\Debug\GunForgeRealtimeLab.exe
.\build\Debug\GunForgeRealtimeLab.exe --contact
.\build\Debug\GunForgeRealtimeLab.exe --sear-link --settle-before-pull 0.5
ctest --preset windows-vs2022-debug --output-on-failure
```

- `GunForgeRealtimeMechanismTests`：实时初始化、待击、扣压、提前松手取消、
  TriggerBreak、HammerStruck、PrimerStruck、PinReturned、TriggerReset、
  30/240 Hz 调用、提前松手后二次扣压、Reset、无效设计；**ContactC 阻铁接触闩锁
  （`OnContactRemoved` 释放、提前松扳机保持 Cocked）、ContactA/ContactB
  锤—撞针碰撞与撞针—静态底火挡块 `OnContactAdded` 接触链的事件顺序、完成状态**；
  0.1.9 新 `--sear-link` 四连杆恢复正常实弹链，并新增早松恢复与复拉实弹回归；`--pull-again --pull-again-delay 2.0` 可复现。
- `GunForgeIntegratedEventChainTests`：不改物理路径下的四模块行为包完整事件链。
- 其余六组：原有状态机、约束和四个行为包测试。
