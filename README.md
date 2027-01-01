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
- 实时物理击发组（0.1.9）：**下置短行程击锤已重新物理化为新的四连杆**——扳机与重排阻铁之间用长度 `0.363` 的 Jolt `DistanceConstraint` 刚性连杆连接（锚点 `rT=-0.20, rS=+0.14`，传动角约 `69–72°`）；工作台四连杆实验入口恢复，`|AB|/L` 实时校验、实弹链及早松扳机恢复均已跑通
- 行为包工坊 · 手绘枪械零件物理设计（0.3.0）：`F2` 行为包工坊的 **`手绘零件 · 物理设计`** 页；画笔/橡皮绘制轮廓，在零件上点画端点、拖画碰撞箱，再用机架销/两体铰接/刚性连杆把多块手绘零件连接，工坊内实时 Jolt 480 Hz 求解（碰撞箱参与碰撞、端点参与真实约束）
- 枪械弹簧零件（0.4.0）：手绘零件之间新增 **轴向弹簧** 元素：选择两个端点即可创建，装配成可见螺旋线；真实弹簧力 `k(L-L0)+c·v_rel` 在两端点施加力与力矩（拉伸回拉/压缩推开），连接列表可编辑 `L0 / 刚度 k / 阻尼 c / 启用`；默认手绘示例加入固定锚座 + 弹簧，GUI 实测双摆带弹簧运行
- 蓝图绘制枪械零件（0.5.0）：**画笔/橡皮被矢量蓝图绘制取代**：`直线`（拖起点→终点）、`矩形`（拖对角）、`圆`（圆心拖半径）、`圆弧`（圆心拖起点+扫角）；蓝图图元可列表删除/单删/清空、几何包围盒中心为刚体质心；端点/碰撞箱/弹簧与 Jolt 求解保留
- 蓝图橡皮擦（0.5.1）：工具栏加回 `橡皮`（在直线/矩形/圆/圆弧之后）；点击或按住拖过当前零件的蓝图轮廓即整条擦除被碰到的图元，红色圆形橡皮预览；碰撞箱、端点、弹簧/连接不动，可在运行前/暂停时使用
- 零件拖动（0.6.0）：工具栏新增默认工具 `拖动`；暂停设计时点击零件蓝图轮廓或碰撞箱内部，按住即可平移整个零件（蓝图图元、碰撞箱、端点一起走）；已连接的刚性连杆自动更新长度跟随、弹簧保留 L0 可被拉伸/压缩预紧；可借此在工坊内排布、搭建机构
- 蓝图扳机物理烘焙并替换原型扳机（0.7.0）：用 `PaintedPartAssembly` 画一块扳机片（矩形蓝图图元+碰撞箱+端点+机架铰链）和固定弹簧座、真实轴向回位弹簧；480 Hz 逐步施加指尖力→释放，采出 `Break 0.050 s / Pulled 0.117 s / Reset 0.321 s` 共155帧行为包，原型启动默认用它（不再用旧的参数化伺服扳机）：扳机模块显示行为包0.321s，扣下→Held(Pulled)→释放→Reset；装好击锤后扣下能触发 FiringPinStruck
- 蓝图工作台直接烘焙扳机包（0.8.0）：蓝图页右侧新增“从当前蓝图零件直接烘焙扳机行为包”面板（扣压角°/Break进度/指尖力 N）；当前选中零件需有机架铰链+启用的回位弹簧，离枢轴最远端点自动作为按压端点；`烘焙蓝图扳机包`写入工坊触发器包，`烘焙并替换原型扳机`直接应用回原型；自动从实际铰链、按压距离、质量、初始角推导 `TriggerDesign` 并在隔离 `PaintedPartAssembly` 中真实求解
- 蓝图修复（0.8.1）：碰撞箱列表收窄选择行避免“删箱”按钮被长坐标挤出，并新增 `清空此零件所有碰撞箱`；运行中点删箱会先暂停再删，删除失败显示真实错误；蓝图扳机烘焙若默认指尖力不够会自动按 1×/2×/4× 重试并显示实际使用力；应用失败反馈直接显示在蓝图烘焙面板，不再藏在导出区
- 蓝图扳机原样预览/替换（0.8.2）：`TriggerBehaviorPackage` 现在携带实际蓝图的图元、碰撞箱、枢轴和静止角；扳机行为包预览按时间帧旋转并绘制你画的直线/矩形/圆/圆弧与真实碰撞箱，不再画参数化代理杠杆；`TriggerAssembly` 每帧输出旋转后的 `blueprintBoxes`，原型三维线框也画这些真实碰撞箱，并隐藏旧的参数化枢轴线/尖端
- 0.8.2 位置修复：蓝图自由设计区的扳机在烘焙时以“枢轴→按压端点”向量为基准，平移对齐到原型扳机安装位（默认 `(-0.85,0.66)`），保留原绘制形状相对枢轴的大小/方向；原型视口按该安装位绘制蓝图图元三维轮廓（直线/矩形/圆/圆弧 + 碰撞箱），扣下绕安装位铰链旋转
- 蓝图保存/导入（0.9.0）：蓝图页新增文件名输入、`保存蓝图`、`导入蓝图`；文件保存到 `exports/blueprints/<名称>.gfblueprint`（UTF-8文本 `GUNFORGE_BLUEPRINT 1`），完整包含零件名/质量/固定、全部直线/矩形/圆/圆弧图元、碰撞箱、端点、铰链/刚性连杆/弹簧参数、机架锚点与启用状态；导入事务化，损坏/未知文件拒绝而不破坏当前设计；保存后重启/导入可恢复继续编辑或烘焙
- 蓝图扳机自动调力（0.9.1）：新建蓝图烘焙不再轻易卡在 Break 角；指尖力不足时自动按 1×/2×/4×/8×/16×/32× 尝试，失败会报告需要的 Break 角、实际到达的最远角、当前指尖力；若扳机零件误勾选“固定”会明确提示取消固定；扣压角/Break进度/指尖力均有悬停说明（扣压角=总行程，Break角=扣压角×Break进度）
- 击锤蓝图前置（0.9.2）：`HammerBehaviorPackage` 携带 `usesBlueprintShape/blueprintPivot/blueprintShapes/blueprintBoxes`；`HammerPlaybackPose` 输出按击锤角度旋转的真实 `blueprintBoxes`；新增 `BakeBlueprintHammerBehaviorFromAssembly()`（从选中蓝图零件推导机架枢轴/最远击锤头/质量/静止角/行程，经现有 Jolt 击锤全周期烘焙并挂钩蓝图轮廓）；蓝图页增加击锤烘焙参数与两个按钮。预览/原型三维绘制原样蓝图轮廓的接线仍待下一步完成（目前仍画参数化杆身/锤头）。
- 击锤蓝图原样绘制（0.9.3）：击锤行为包预览在有蓝图 artwork 时改画实际 `blueprintShapes`（金线/填充）与 `blueprintBoxes`（蓝框、撞针接触变红），不再画参数化杆身/锤头代理；预览边界加入蓝图轮廓半径。原型运行时对应分支也改画真实蓝图碰撞箱线与三维图元轮廓，隐藏参数化代理盒。击锤烘焙按钮/替换原型已接通；专用 `BlueprintHammerBake` 自动化断言尚待补充。
- 三维蓝图工作台（0.10.0）：行为包工坊新增 **`三维蓝图 · 真实三角网格`** 页，旧二维蓝图页改名 `二维蓝图 · 物理设计（兼容）` 并保持原文档/烘焙流程不变；同屏提供固定 **上视图 XY** 与 **前视图 XZ** 两个可编辑轮廓区，手柄拖动、双击边插点、坐标字段、5 mm 吸附与示例轮廓/删除/恢复全部即时调用 `BlueprintSolid3D` 重建真实封闭三角网格；透视视口逐三角面消隐、Lambert 着色并显示三角剖分、金色上轮廓、三维顶点、落地网格/投影和坐标轴，支持左键环绕、滚轮缩放、轴测/俯视/正视预设。每次修改更新顶点/三角面/体积/质心与重建计数；非法自交轮廓显示明确错误而不是旧网格。新增独立的 `GUNFORGE_SOLID3D 1` 文本实体保存/导入（`.gfsolid`），不读写旧 `.gfblueprint`。
- 三维蓝图物理设计（0.11.0）：三维蓝图页补齐旧二维页的物理设计主干——可编辑 XYZ 碰撞箱、三维端点、到静态机架的 **XYZ 铰链 / 刚性距离杆 / 端部弹簧-阻尼器**、重力、固定机架开关、真实 Jolt 480 Hz 运行/暂停/姿态重置与约束误差 HUD；新增 `PhysicsWorld::CreateCompoundBoxBody3D` 等真 3D 刚体/受力 API 与 `Blueprint3DPhysics` 模块。视口实时按刚体的位置+四元数旋转三角网格、碰撞箱与端点/弹簧代理，显示 `RUNNING/PAUSED` 与时间；几何/物理设计变更自动暂停并在下次运行时重建世界。`.gfsolid` 升到 `GUNFORGE_SOLID3D 2`（兼容 v1）保存全部物理设计；左栏“行为包烘焙”可把三维设计 XY 平面化后送入既有扳机/击锤烘焙器，并支持写回工坊包或直接替换原型。
- 三维碰撞箱自动细分（0.11.1）：三维蓝图默认开启 **轮廓改形时自动细分碰撞箱**——`DecomposeExtrudedBlueprintCollisionBoxes()` 按可调网格间距（默认 12.5 mm）在多边形内部采样并贪心合并最大矩形，每个箱横跨整个真实 Z 拉伸范围；修改 XY 手柄、双击插点、拖动 XZ 高度或重建网格时，碰撞箱和 Jolt 复合形状一同重建，缺口/斜边不再被单个大 AABB 吞掉。关掉自动模式后可逐箱编辑/增删/仅用单包围箱。
- 三维简易扳机闭环（0.12.0）：三维蓝图内置 `简易三维扳机` 示例（14 点 S 形扳机片、70 mm 厚、0.35 kg、10 mm 自动细分碰撞箱、顶部 Z 轴机架铰链 + 底部按压端点 + 机架回位弹簧）；实机操作 `烘焙并替换原型` 成功生成 `0x8AE29F8A · 174 帧 / 0.360 s · 16 N` 的扳机行为包并替换原型扳机。原型回读为 `Held / 事件 #2 / 最近 Pulled`，随后装弹、待击并触发新扳机：HUD 显示 `击发中 / 击发：实弹`，击锤 `Struck/FiringPinStruck`、枪机/撞针 `PinReturning/PrimerStruck`，证明该三维扳机已真实接入原型击发链。
- 空白三维零件入口（0.12.1）：三维蓝图左栏 `实体与示例` 顶部新增 **`＋ 新建空白三维零件`** 按钮；点击后**向当前三维装配追加** `未命名三维零件 #N` 毛坯（160 × 140 × 50 mm、1.0 kg、4 个 XY 手柄、合法封闭网格、默认自动碰撞箱、无预设端点/连接），可直接拖手柄/双击插点改形。
- 多零件三维装配（0.13.0）：三维页现在是真正的多实体装配。`三维零件装配 · N 个零件` 列表可点击切换当前编辑/烘焙零件、可删零件；点 `＋ 新建空白三维零件` 会把新多边形追加进装配而不替换扳机。连接构建器新增 `连接目标 → 静态机架 / 其他三维零件`（支持镜像目标端点、跨零件铰链/刚性杆/弹簧）；`运行求解` 用 Jolt 同时求解多刚体（示例 `#3005 简易三维扳机` + `#4001 扳机回位弹簧固定座`，状态栏显示 `2 体`）。`行为包烘焙` 将全部零件投影后以当前选中零件作为扳机/击锤烘焙对象——示例把扳机回位弹簧改接到第二多边形端点并成功烘焙 `0x8AE29F8A · 167 帧 / 0.346 s · 16 N`。`.gfsolid` 升级为 v3 多零件容器并兼容 v1/v2。
- 烘焙过程可视化（0.13.1）：扳机烘焙面板下方新增 **`烘焙诊断 · 可视化`**：投影成功 + 8 项预检逐条显示 ✓/✗（选中件、碰撞箱、可动、机架铰链、回位弹簧、姿态角、按压端点、参数范围），带 **枢轴 E1 → 按压 E2 → 静止角/目标角/Break 扇形图**；每次指尖力倍率扫描都保留真实 480 Hz Jolt 曲线：扣压角度-时间图（0°/Break/目标角横线、最大角点）、回位角度-时间图、每个力倍率的“最大角度 / 未跨 Break / 未到目标 / 成功”结果列表和下一步建议。低力失败示例显示 `0.16 N → 最大 8.7° · ✗ 未到目标角 20.0°`；成功示例显示 `16 N → 20.8° ✓`、扣压 `0.035 s` / 回位 `0.325 s`。`TriggerBakeDiagnostics` 记录预检布尔项与完整样本，`BakeBlueprintTriggerBehaviorFromAssembly` 增加可选出参且不破坏既有调用。
- 原型实装扳机模型修复（0.13.2）：修复 3D 扳机烘焙包实装后“没有模型、只有碰撞箱且运动时才显示”的问题。`BuildPlanarized2DAssembly` 不再只给 3D 圆角/多边形零件一个包围矩形，而是把 `solid.topXY` 的每条边作为 `BlueprintShapeType::Line` 写入行为包（S 形扳机的 14 段轮廓完整保留）；`BakeBlueprintTriggerBehaviorFromAssembly` 再把闭合线段耳切成 `blueprintFillPolygon / blueprintFillTriangles`，原型渲染时先画填充实体轮廓、再画碰撞箱线框（静止时也显示）。`TriggerAssembly::SetIdlePose` 现在同样填充 `blueprintBoxes`，修掉 Idle 状态碰撞箱为空、只有 `Pull()` 后才出现的问题。
- 自动化测试：循环状态机 + Jolt 约束 + 击锤/枪机/扳机/子弹行为包与装配运行时 + 端到端事件链 + 实时物理机制 + 连杆图求解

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

运行测试（会运行 `FiringCycle`、`PhysicsConstraints`、`HammerBehaviorPackage`、`HammerAssemblyRuntime`、`BoltGroupBehavior`、`TriggerBulletBehavior`、`IntegratedEventChain` 和 `RealtimeFireMechanism` 八组测试）：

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

当前版本（0.9.1）默认仍只验证循环，不模拟真实枪械细节：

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
- **碰撞过滤**：默认运动机构仍只与静态世界碰撞，避免滑块/铰链约束被内部接触求解干扰；实时物理实验新增 `ContactA/ContactB/ContactC` 对象层，只放行击锤↔撞针、击锤↔阻铁这两对运动件碰撞。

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

## 实时物理解算准备与可选实时击发组（0.8.0）

这一阶段开始为“用实时物理解算替代烘焙回放”搭基础，**默认启动仍然使用行为包**；但实时物理击发组已作为工作台里的可选模式接入主程序。完整路线见 [docs/physics-migration.md](docs/physics-migration.md)。

![实时物理击发组：一次实弹击发后的状态](docs/screenshots/realtime-fire-group.png)

![阻铁真实接触保持待击：Cocked / Pin Rest，事件 #1 HammerCocked](docs/screenshots/realtime-sear-latched.png)

### 在主程序里试

1. 启动 `GunForge.exe`，在工作台点击 **`开始实时物理：扳机 + 击锤 + 撞针`**。
2. 此时 HUD 第三行会变为绿色“击锤：实时物理 · 扳机与撞针共享 Jolt 世界”；工作台显示实时击锤/扳机/撞针状态、角度、撞针位移和事件计数，原来的击锤/扳机烘焙面板被替换。
3. `R` 装弹、`H` 用实时铰链待击，等 `HammerCocked`（此时阻铁已经真实咬住击锤）；按住 `T` 扣压扳机。独立阻铁摆臂随扳机行程转动，直到击锤—阻铁接触真正消失才产生 `Break`；随后击锤撞上撞针、撞针撞上静态底火挡块，全部由共享实时 Jolt 世界和接触事件产生。`PrimerStruck` 事件再驱动循环状态机击发；`B`、`X`、`E` 的枪机开闭锁/抽壳/抛壳仍使用枪机行为包。
4. 回到 `Empty / Locked / Cocked` 任一稳定状态后，点击 **`切回烘焙击发组`** 即可恢复三个行为包；切回时隐藏的烘焙装配会重置为干净状态。

### 击锤下置、短行程、沿枪管轴线击发（0.1.8）

- **下置枢轴**：`hammer.pivotY = 0.50`（原先在轴线 `y=1.00` 上），锤长仍为 `0.50`；竖直向上时锤尖正好到达 `y=1.00` 的枪管/撞针轴线。
- **待发姿态 `\`**：`cockedAngle = 2.08 rad`，实坐稳角度约 `2.05 rad`（向后仰约 `118°`），位置与原先后仰的待发位置基本一致。
- **击发姿态 `|`**：`restAngle = +π/2 ≈ 1.5708 rad`，是**竖直向上**，不是上一版的竖直向下。`HammerStruck` 记录 `hammerStrikeAngle = 1.5519 rad`（约 `88.9°`），锤只从 `2.05 rad` 走到 `1.552 rad`，行程约 **`0.50 rad ≈ 29°`**（旧版长行程为 `2.43 rad`，上一版错误方向为 `3.65 rad`）。
- **撞针在轴线上**：物理撞针盒改为水平，`pinContactRotation=0`、`pinContactOffsetY=0`，尾部位于竖直锤右侧约 1 mm：`pinContactHammerAngle=π/2`，`pinContactOffsetX=halfHeight+pinHalfX+0.001 = 0.191`。撞针中心 y 始终为 `1.00`，与枪管同轴，沿 `+X` 推到同轴的底火挡块。
- **阻铁随新锤位重排**：`searPivot=(-1.30,0.86)`、`searLength=0.30`、`searRestAngle=-π/2`（朝下待机）、`searPulledAngle=-0.90`（扳机带动阻铁逆时针让开）；待机时阻铁已预坐在位，只在接近待发角度时启用真实接触。`searMass=2.0`，主簧为短行程加密到 `springStiffness=40`，让锤仍能把撞针推到前止点。
- `HammerStruck` 现在在真实接触时记录 `hammerStrikeAngle`。旧长行程为 `-0.308 rad`（≈ -17.6°，几乎水平），上一版错误方向为 `-1.481 rad`（竖直向下），本版为 **`+1.552 rad`（≈ 88.9°，竖直向上）**。
- `HammerCocked` 只等主簧在真实阻铁接触上稳定（普通接触预设 24 步；连杆模式 96 步）且角速度 ≤ 0.5 rad/s 后发出；`--settle-before-pull 0.5` 后击锤仍在 Cocked（约 `2.06 rad`）、撞针仍在 Rest，30/240/480 Hz 调用得到同一锤击角。
- 真实接触链（0.1.9 指尖力矩改为 8 N·m 后）：`HammerCocked 0.281 s → TriggerPulled 0.310 s → TriggerBreak 0.317 s → HammerStruck 0.348 s → PrimerStruck 0.367 s → PinReturned 0.510 s → TriggerReset 0.513 s`；锤击角 `+1.549 rad ≈ 88.7°`，最大撞针位移 `0.0795`、最大速度约 `3.93 units/s`。主程序 **`开始实时物理：扳机 + 击锤 + 撞针`** 使用这个新几何。

### 重新物理化的四连杆实时映射（0.1.9，入口已恢复）

**新四连杆（0.1.9）**：扳机枢轴 `T(-0.85,0.66)`、重排阻铁枢轴 `S(-1.30,0.86)`；扳机锚点在反向曲柄尾 `rT=-0.20`，阻铁锚点在阻铁臂上 `rS=+0.14`。两端点（待机 `θt=-1.02, θs=-π/2`；扣尽 `θt=-1.48, θs=-0.90`）解得固定连杆 **`L=0.363`**，实测 `|AB|=0.3626/L=0.3626`。传动角待机约 `72°`、扣尽约 `69°`，**不是近似死点的分支**——此前试过的 `rT=+0.28, rS=-0.20` 家族在扣尽接近 `175°` 会成为 toggle，空等约 0.8 秒后拉扳机会换支路卡住，已弃用。

- 连杆模式下 `Pulling/Held` 时关闭扳机/阻铁伺服，指尖力矩 `8 N·m` 经 `DistanceConstraint` 带动阻铁；待机保持/回程辅助仍由舵机提供。`HammerCocked` 等主簧在真实阻铁接触上稳定 96 步后才发出，避免刚捕到锤就拉扳机换支路。
- **早松扳机恢复**：未 Break 就松手时，`linkAbortRecovery_` 以伺服把已坐稳的击锤保持在待发角（卸载阻铁），让扳机回位弹簧把扳机和连杆送回真正的待机分支；该保持持续到下一次 `PullTrigger()`，释放瞬间 `StopBody(hammer)` 关闭伺服并把主簧载荷交回真实阻铁接触。随后再次拉扳机可正常打实弹，不再卡在 Returning 或把锤带落到 `1.65 rad`。

在工作台点击 **`开始实时物理：扳机 + 击锤 + 撞针`** 进入稳定映射，或点击 **`开始四连杆实验（动态物理映射）`** 进入新的刚性连杆实验；稳定模式实时面板可点 **`切到四连杆实验（动态结构）`**。进入实验后：

- 工作台实时面板显示一张 **`LIVE JOLT`** 实时小图：蓝色/金色扳机杆、**橙色阻铁臂**、灰色击锤、绿色刚性连杆以及 `T/S/A/B` 铰点，全部按当前 `RealtimeFireMechanism` 的真实 Jolt 角度和两个连杆销位置逐帧计算；图内直接标有 **`阻铁`、`扳机`、`击锤`、`连杆 L`**，面板状态行也用中文显示 **`阻铁 θs`**；
- 面板同时实时显示击锤/扳机/撞针角度、`θs`、`|AB|` 与固定长度 `L`；红色连杆表示约束误差超过 `0.01`（正常应保持绿色）；图下方还有颜色图例 `橙=阻铁 灰=击锤 蓝/金=扳机 绿=连杆`；
- 主 3D 场景也叠加绘制物理阻铁臂、连杆和图上的两个销点，并在 **阻铁、击锤、扳机、连杆** 实体旁显示同名中文标签；按 `H` 待击、`T` 扣压、`R` 装弹时，可以直观看到整根连杆跟着实时状态转动；
- **`切回稳定阻铁模式`** 会回到默认的实时阻铁舵机映射；**`切回烘焙击发组`** 回到三个行为包。

![游戏内四连杆实验：动态小图与 3D 阻铁/连杆叠加](docs/screenshots/four-bar-live.png)

这个视图显示的是**物理状态本身**，不是预先画好的动画。四连杆实验本身仍有已知的提前松扳机回程卡点；小图和 3D 叠加会把真实的卡住姿态直接显示出来。细节和复现见 [docs/four-bar-link.md](docs/four-bar-link.md)。

实时击发组模式下的枪机/子弹仍是行为包：枪机的 `PinDriven` 烘焙撞针轨迹不再被驱动，撞针显示改用实时机制的位移；子弹仍由实弹击发事件启动原有弹道包。工坊应用新的击锤或扳机包时会自动退出实时击发组并回到烘焙版本。

### 已落地

- `PhysicsWorld` 的 Jolt 全局注册/注销改为引用计数，应用世界、离线烘焙器、实时实验现在可以同时存在。这修补了此前多世界嵌套时“第一个世界销毁就注销全局类型”的隐患。
- 新增 [RealtimeFireMechanism.hpp](src/modules/RealtimeFireMechanism.hpp) / [RealtimeFireMechanism.cpp](src/modules/RealtimeFireMechanism.cpp)：一个共享实时 `PhysicsWorld` 里同时放置**扳机铰链、击锤铰链、撞针 X 滑块**三个动态 Jolt 刚体。
  - 扳机：回位弹簧/阻尼力矩 + 扣压时的指尖力矩；`TriggerBreak` 由实时角度越过释放点产生。
  - 击锤：Cocking 阶段由铰链速度马达待击，释放后关闭马达，只施加实时弹簧/阻尼力矩，由 Jolt 积分整个下落。
  - **真实接触层（0.1.2 / 0.1.3）**：`ContactA` 锤杆与 `ContactB` 撞针是唯一允许互撞的运动件对。撞针是带朝向的滑块刚体，放在锤杆静止轮廓尖端之外并留 3 mm 间隙；下落中的锤杆实际撞上撞针后由 Jolt 解算碰撞冲量，撞针才开始前进。`HammerStruck` 来自 Jolt `OnContactAdded` 的锤杆—撞针配对事件，不再用角度阈值加 `AddBodyImpulseX`。碰撞预设将击锤主簧刚度提高到 `12 N*m/rad`，因为无恢复系数的箱体碰撞耗散比阈值模式的标称冲量更大，默认 `4` 不足以把撞针推满 8 cm。
- **真实底火挡块（0.1.3）**：物理世界中新增静态 `NonMoving` 挡块，位于撞针实际行程的前端；撞针滑块上限放宽到挡块之后，因此停住撞针的是 Jolt 刚体接触而不是约束限位。`PhysicsWorld` 记录每步的 `OnContactAdded` 配对，`PrimerStruck` 由撞针—挡块的真实接触新增事件触发，阈值模式才继续使用“行程 >= travel - tolerance”的旧判定。
  - **真实阻铁接触闩锁（0.1.4）**：新增 `ContactC` 层的独立阻铁摆臂（铰链位于击锤下方），与 `ContactA` 击锤真实碰撞。待击时阻铁先被舵机收回并暂时退出碰撞层，锤到 Cocked 角度后阻铁返回、接触建立，**只有真实接触出现后才发出 `HammerCocked` 并让主簧加载到阻铁上**；扳机扣压通过电机映射驱动阻铁摆臂退出，击锤—阻铁接触在 `OnContactRemoved` 中消失时才发出 `TriggerBreak`。接触预设不再依赖 `breakProgress` 角度阈值。`PhysicsWorld` 为此新增 `SetBodyCollisionGroup()` 与 `GetContactRemovedEvents()`。
  - **重新物理化的扳机→阻铁刚性连杆（0.1.9，入口已恢复）**：`PhysicsWorld::CreateDistanceLink()` 用 Jolt 固定长度 `DistanceConstraint`（`L=0.363`）把扳机反向曲柄尾锚点（`rT=-0.20`）与重排阻铁臂锚点（`rS=+0.14`）连成四连杆。`--sear-link` 开启后，在 `Pulling/Held` 期间**关闭扳机/阻铁伺服**，指尖力矩 `8 N·m` 驱动扳机经过刚性连杆让阻铁退出，释放仍以击锤—阻铁真实接触消失为准；待机保持与提前松手后的回位才用伺服辅助，并在下一次 `PullTrigger` 释放伺服把主簧载荷交回真实阻铁接触。早松扳机不再换支路卡住：`--early-release-steps 2` 后扳机/阻铁回到 `-1.020/-1.5708 rad`、击锤回到 `2.160 rad`；`--early-release-steps 2 --pull-again --pull-again-delay 2.0` 可再次打出完整实弹链。完整测试覆盖见 [docs/four-bar-link.md](docs/four-bar-link.md)；默认稳定实时模式仍保留阻铁舵机映射，四连杆是新锤位下的可选真实约束模式。
  - 阈值模式仍保留：`RealtimeMechanismDesign{}.useContactConstraints=false` 时走旧的接触角 + 标称冲量路径，方便 A/B 对比和回归测试。
- 已作为可选模式接入 `GunForge.exe`：工作台 `开始实时物理：扳机 + 击锤 + 撞针` / `开始四连杆实验（动态物理映射）` / `切回烘焙击发组`，实时面板提供 `待击/扣下/释放扳机/重置`，并接上同一套 `T`/`H`、`FiringCycle`、子弹弹道和循环计数逻辑。循环中间状态拒绝切换。
- 运行实时实验：

  ```powershell
  .\build\Debug\GunForgeRealtimeLab.exe
  ```

  无参数运行 `GunForgeRealtimeLab.exe` 是旧的阈值模式，输出约为：`HammerCocked 0.506 s → TriggerBreak 0.535 s → TriggerPulled 0.556 s → HammerStruck 0.771 s → PrimerStruck 0.796 s → PinReturned 0.910 s → TriggerReset 0.942 s`。

  运行 **`GunForgeRealtimeLab.exe --contact`** 是更新后的真实接触模式（下置短行程、竖直向上击发锤 + 重排阻铁）：`HammerCocked 0.281 s`，`TriggerPulled 0.310 s`，`TriggerBreak 0.317 s`，`HammerStruck 0.348 s`（锤角 `hammerStrikeAngle=+1.5490 rad ≈ 88.8°`，竖直向上），`PrimerStruck 0.367 s`，`PinReturned 0.510 s`，`TriggerReset 0.513 s`；撞针最大位移 0.0795、最大速度约 3.93 units/s。`--settle-before-pull 0.5` 验证空等 0.5 s 后击锤仍停在 Cocked（约 2.06 rad）、撞针仍在 Rest。主程序工作台的“开始实时物理”使用这个预设；旧长行程锤角是 `-0.308 rad`（约 `-17.6°`，几乎水平）。

  运行 **`GunForgeRealtimeLab.exe --sear-link`** 是新的四连杆真实约束模式：`HammerCocked 0.590 s → TriggerBreak/TriggerPulled 0.613 s → HammerStruck 0.648 s → PrimerStruck 0.665 s → PinReturned 0.790 s → TriggerReset 0.873 s`；锤击角 `+1.557 rad ≈ 89.2°`，最大撞针位移 `0.0795`、最大速度约 `4.88 units/s`，`PASS`。

### 这还只是“准备”

- 默认的“开始实时物理”里击锤由独立阻铁摆臂的真实接触保持，接触消失才释放，但阻铁仍由扳机行程通过伺服映射驱动；**“开始四连杆实验”已改为扳机—刚性连杆—阻铁的真实 Jolt `DistanceConstraint` 求解**，待机保持/回程辅助伺服在下一拉时释放。击锤→撞针、撞针→底火均为真实 Jolt 接触/接触事件。
- 实时世界目前只有扳机、击锤、撞针；枪机/闭锁、撞针随枪机运动、子弹、弹壳和供弹尚未进入同一实时世界。
- 默认启动仍是行为包回放；实时击发组是工作台里的可选模式，没有设为默认。下一步是把扳机/阻铁接触也做成真实接触，再把枪机和能量输入放进共享世界，最后才用统一运行时接口做 A/B 替换并切换默认路径。
- `GunForgeRealtimeMechanismTests` 覆盖实时初始化、待击、扣压、提前松手取消、事件顺序、30/240 Hz 调用、再次扣压、Reset 和无效设计；`GunForgeIntegratedEventChainTests` 保护当前四行为包链路的完整顺序。

## 蓝图工作台直接烘焙扳机行为包（0.8.0）

- `TriggerModule.hpp/.cpp` 新增 `BakeBlueprintTriggerBehaviorFromAssembly(source, triggerPartId, pressEndpointId, pullMagnitudeRadians, breakProgress, fingerForceNewtons, *outDesign, *error)`：
  - 直接读取当前 `PaintedPartAssembly` 的全部蓝图图元、碰撞箱、端点、连接、质量/固定属性和弹簧参数，在隔离的新 `PaintedPartAssembly` 中重建同一装配并以 480 Hz 求解；
  - 自动从“机架铰链（`Hinge`，partB=0）”识别枢轴；按压端点传 0 时自动取触发零件上离枢轴最远的端点；要求至少有一条启用的 `Spring` 连接在触发零件上；
  - 从实际枢轴、按压端点向量、质量、碰撞箱推导 `TriggerDesign`（`restAngle=atan2(press-pivot)`、`pulledAngle=restAngle-扣压角`、`length=按压距离`）；沿切向施加可调指尖力，跨过 Break → 到目标角撤销力 → 仅靠装配里的真实弹簧回位，输出完整 480 Hz 帧、事件、时长、设计哈希；
  - 若没有跨过 Break/扣不到目标角/释放回不到静止，会给出可操作失败原因（增大指尖力、降低弹簧刚度/质量、检查弹簧座等）。
- [PackageStudio.cpp](src/workbench/PackageStudio.cpp) 蓝图页右侧（滚动到连接列表下方）新增面板：
  - 参数：`扣压角°` 默认20、`Break进度` 默认0.35、`指尖力 N` 默认16；
  - `烘焙蓝图扳机包`：把烘焙结果写入工坊 `triggerPackage`，可切到“扳机”页预览/导出；
  - `烘焙并替换原型扳机`：烘焙成功后立即发出 `ApplyTriggerPackage` 命令，回原型用新包替换当前扳机；
  - 烘焙前必须暂停并重置设计姿态；勾选零件列表选中要作为扳机的零件（它必须已有对应连接/碰撞箱）。
- `BlueprintTriggerTests` 新增 2 项直接蓝图装配烘焙断言（现共9项）：真实编辑装配可直接烘焙、推导出的枢轴/长度/静止角/扣下角与帧/事件有效；`BlueprintTriggerBake`仍为独立测试。

![0.8.0 蓝图页右侧：从当前蓝图零件直接烘焙扳机行为包（物理解算），可只烘焙或烘焙并替换原型](docs/screenshots/studio-blueprint-trigger-bake.png)

## 蓝图扳机物理烘焙并替换原型扳机（0.7.0）

- `TriggerModule.hpp/.cpp` 新增 `MakeBlueprintTriggerDesign()` 与 `BakeBlueprintTriggerBehavior()`：
  - 蓝图绘出扳机片：平面矩形 `0.40 × 0.08`、用户碰撞箱、机架端点与扳机尖端端点、`mass=0.80 kg`、真实机架铰链；上方蓝图固定弹簧座 + 两端点 + 轴向回位弹簧 `L0=0.18 m, k=88 N/m, c=7.2 N·s/m`。
  - `gravityScale=0`；480 Hz `PaintedPartAssembly::Advance()`。扣压阶段在扳机尖端施加 `16 N` 向下指尖力（力施加点读取端点实时世界坐标）；到 `-0.34 rad` 停力；释放阶段只靠真实弹簧回正，阻尼收敛到 `restAngle=0 rad`。
  - 烘焙输出 `TriggerBehaviorPackage`：155 帧轨迹/代理碰撞盒、`fixedDelta=1/480`、`designHash`、事件 `Break 0.050 s`、`Pulled 0.116667 s`、`Reset 0.320833 s`，总时长 `0.321 s`。旧参数化伺服烘焙器仍在（老测试使用）。
- `Application::ActivateBakedTrigger()` 默认改调 `BakeBlueprintTriggerBehavior(MakeBlueprintTriggerDesign())`，启动原型就激活这份蓝图物理烘焙行为包；工坊 Trigger 页默认设计/烘焙也切到同一蓝图扳机。
- 原型 GUI 实测：启动左上 `扳机：行为包`；右栏扳机模块 `行为包 0.321 s`。扣下到 `Held / Pulled Host 0.117 s`；释放到 `Idle / Reset Host 0.321 s`。待击击锤后扣下扳机：扳机 `Held`、击锤 `Struck / FiringPinStruck`，证明新行为包已替代原型扳机并接通原有击发链。

![0.7.0 原型：新蓝图物理烘焙扳机被扣下到 Held / Pulled](docs/screenshots/prototype-blueprint-trigger-held.png)

![0.7.0 原型：待击锤后扣下蓝图扳机，击锤 Struck/FiringPinStruck](docs/screenshots/prototype-blueprint-trigger-fires.png)

## 行为包工坊：蓝图枪械零件 → 加端点/碰撞箱/弹簧 → 物理解算（0.7.0）

0.2.0 的通用“关节点—连杆图”只是低层能力；0.3.0 按枪械零件设计流程重做为 **`手绘零件 · 物理设计`** 页（`F2` 打开行为包工坊后点左侧同名页签）：**先在画布上画出零件轮廓，再在这个零件上点选位置增加端点和碰撞箱，最后把不同零件的端点铰接/固定/用刚性连杆相连，在工坊里直接运行 Jolt 物理解算。**

![蓝图枪械零件工坊：直线/圆弧等矢量图元画轮廓，碰撞箱/端点/弹簧参与 Jolt 求解](docs/screenshots/studio-blueprint.png)

### 从绘画到物理

- **用蓝图绘制零件（0.5.0 替代画笔；0.5.1 加回蓝图橡皮；0.6.0 加回零件拖动）**：左侧 `＋ 新建空白零件` 建零件（默认给一个矩形图元）。工具栏为 `拖动 / 直线 / 矩形 / 圆 / 圆弧 / 橡皮 / 端点 / 碰撞箱`：
  - **`拖动`（0.6.0，默认工具）**：暂停设计时，点击任意零件的蓝图轮廓内部或碰撞箱内部，按住左键拖动即可把整个零件平移；蓝图图元、碰撞箱、端点、质心同步跟随；已连接的刚性连杆 `restLength` 自动更新为新端点距离，弹簧保留 `L0` 因而移动后会拉长/压缩产生预紧，铰链/弹簧线随端点移动。运行求解中需先暂停；鼠标没有命中零件时状态栏有提示。
    实测：用 `拖动` 把示例零件 #1 向左下拖动，轮廓/碰撞箱/两个端点整体移动，零件列表图元不变而坐标更新，机架端点和连接线跟随（`docs/screenshots/studio-part-drag.png`）。两个不同零件之间的铰接要求两端点保持同一位置：若只拖开其中一块，约束误差会显示分离量，需把另一块对齐/重接；同一零件自带的机架销会随零件移动。
  - `直线`：按住左键拖起点→终点，生成矢量线段；
  - `矩形`：拖两个对角，生成轴对齐蓝图矩形；
  - `圆`：从圆心拖到半径点；
  - `圆弧`：从圆心拖起点，圆弧扫过角度由 `圆弧角度°` 滑条控制（默认 180° 半圆，支持负角/整圆）；
  - 蓝图图元是矢量 `BlueprintShape`（Line/Rectangle/Circle/Arc），不再靠像素网格；拖动会显示蓝色预览，松手创建。图元随刚体一起旋转平移。左侧 `蓝图图元` 列表显示每个直线长度、矩形宽高、圆/圆弧半径和圆弧起角/扫角，可单个 `删图元`；`清空蓝图` 只清轮廓，碰撞箱/端点保留。
  - **`橡皮`（0.5.1）**：红色圆形橡皮光标，点击或按住拖过当前零件的蓝图轮廓，会整条擦除被碰到的 `Line / Rectangle / Circle / Arc` 图元；同一条轮廓多次擦除即删多个图元。擦除只改蓝图轮廓，碰撞箱/端点/弹簧连接不受影响；求解运行中需先暂停。
  - 质量中心取全部蓝图图元的几何包围盒中心（矩形/圆/圆弧/直线都参与）；加装碰撞箱/端点后以该原点作为刚体质心。原始像素掩码 API 仅保留兼容旧行为包/旧测试，界面已没有画笔/橡皮。
- **在零件上增加碰撞箱**：切到 `加碰撞箱`，在画布上**拖出一个矩形**（也可以单击放默认尺寸箱）；它立刻成为这块手绘零件的真实 Jolt 碰撞体。没有碰撞箱的零件只有轮廓、不参与刚体求解；一块零件可叠加多个碰撞箱，组成真正的 `StaticCompoundShape` 复合碰撞体。左侧 `碰撞箱列表` 可选中、改 `中心 X/Y / 半宽W / 半高H` 或删除；画布绿色/金色框就是当前碰撞箱。动态手绘零件在 `Design` 碰撞层会互相碰撞，也会与 `固定` 勾选的静态手绘零件碰撞。
- **在零件上增加端点**：切到 `加端点`，在画布上想放关节的位置点一下，就在**当前选中的手绘零件上**添加一个端点（洋红圆点、`e#id`）。左侧端点列表可选中、改 `端点 X/Y`、删除；选中端点会成为接下来的连接端点 A/B。画布上直接点击已有端点也能依次选 A、B。
- **端点连接**：在右侧连接区：
  - `A 固定到机架（销）`：把端点 A 铰接到静态机架，手绘零件可绕该点转动；
  - `A ↔ B 铰接`：两个手绘刚体在端点处形成真实 Jolt `HingeConstraint` 转轴（建议 A/B 放在同一坐标）；
  - `A ↔ B 刚性连杆`：两端点之间生成真实固定长度 `DistanceConstraint`，长度自动取当前端点距离，只传拉/压。
  - **`A ↔ B 弹簧`（0.4.0）**：轴向弹簧连接两端点（可一端在固定机架零件上）；在列表可编辑 `L0`（自然长度）、`k N/m`（刚度）、`c`（阻尼）。每个固定步在两端点施加真实轴向力 `magnitude = k·(L-L0) + c·v_rel`：拉伸拉回、压缩推开，因施力点在端点而非质心，还会对刚体产生真实力矩；画布以橙色螺旋线显示实时伸缩。停用/删除弹簧同其它连接。
  可用连接列表勾选启用/停用或删除；端点删除会级联删除它的约束。两个手绘零件可共享多个端点连接，形成链、四连杆或更复杂装配。
- **实时求解**：`▶ 运行求解` 让整个工坊设计在 Jolt 480 Hz 世界推进；`重力` 可开关并调 `g 倍率`；`Ⅱ 暂停求解` 冻结姿态用于继续绘画/摆放端点/碰撞箱；`重置零件姿态` 让所有刚体回到绘制时位置/角度并清零速度。状态行实时显示 `t`、最大约束误差、`RUNNING/PAUSED`。编辑/绘制前需暂停（运行中不会改写轮廓/碰撞箱/端点）。

![蓝图编辑实测：在示例零件上用直线和圆弧增添轮廓；端点/碰撞箱列表仍可编辑](docs/screenshots/studio-blueprint.png)

![0.4.0 枪械弹簧：手绘双摆 + 固定锚座 + 可编辑弹簧；运行时橙色螺旋线随两端点伸缩](docs/screenshots/studio-painted-spring.png)

### 实现

- 新增 [PaintedPartAssembly.hpp](src/modules/PaintedPartAssembly.hpp) / [PaintedPartAssembly.cpp](src/modules/PaintedPartAssembly.cpp)：每块 `PaintedGunPart` 持有矢量蓝图图元 `shapes`（`BlueprintShape` Line/Rectangle/Circle/Arc）、旧像素掩码 `mask`（兼容回退）、`boxes`（碰撞箱）、`endpoints`（端点）和刚体属性；`PaintedConnection` 持有 `Hinge` / `RigidLink` / `Spring`。新增 `AddBlueprintLine/Rectangle/Circle/Arc()`、`UpdateBlueprintShape()`、`RemoveBlueprintShape()`、`ClearBlueprintShapes()`；改图元/碰撞箱/端点/连接后重建独立 `PhysicsWorld`，按蓝图几何包围盒中心放置刚体原点；Jolt `StaticCompoundShape` 由用户放的碰撞箱组成，铰链/固定销用 `HingeConstraint`，刚性连杆用 `DistanceConstraint`，弹簧按轴力公式施加；重力/显式外力在每个固定子步施加。
- [PhysicsWorld.hpp](src/physics/PhysicsWorld.hpp) / [PhysicsWorld.cpp](src/physics/PhysicsWorld.cpp) 新增：`CollisionGroup::Design`（允许手绘零件之间碰撞）、`CreateCompoundBoxBody()`（多碰撞箱复合刚体）、`CreateRevoluteJoint()`（任意两体/机架铰链）、`AddBodyForceAtPoint()`（在拖拽点施加力产生力矩）；并保留通用 `CreateDistanceLink()`、`CreatePointMassBody()` 等底层能力。
- [PackageStudio.cpp](src/workbench/PackageStudio.cpp) 的 `Kind::Linkage` 页改为 `DrawPaintParams/DrawPaintPreview/DrawPaintControls`：蓝图直线/矩形/圆/圆弧拖拽输入及预览、圆弧扫角、矢量图元列表、端点/碰撞箱/弹簧/连接编辑器、实时求解视图。旧 0.2.0 通用关节点—连杆图 UI 被本页取代；`LinkageSystem` 底层能力与 `LinkagePhysics` 回归保留为内部工具。
- 弹簧（0.4.0）：`PaintedConnectionKind::Spring` 存 `restLength / stiffness / damping`，`ConnectSpring()` / `UpdateSpring()` 编辑；`PaintedPartAssembly::Advance()` 在每个 Jolt 480 Hz 子步按两端点世界坐标、线速度+角速度的端点相对速度计算弹簧轴力，分别用 `AddBodyForceAtPoint()` 施加在 A/B 端点上（固定件只受不施力）。零件拖动（0.6.0）：`PaintedPartAssembly::MovePart()` 平移该零件的图元/箱/端点并重算重心，更新涉及其端点的刚性连杆长度、机架锚点跟随、保留弹簧 L0；`HitTestPart()` 在零件当前姿态的逆变换下检查蓝图轮廓/碰撞箱内部。`GunForgePaintedPartTests` / `PaintedPartPhysics` 现有 **32 项断言**：0.4.0 新增弹簧连接/拉伸/参数编辑/压缩/停用/偏心力矩 6 项；0.5.0 新增蓝图图元 4 项；0.6.0 新增拖动命中检测、整体平移（图元/箱/端点/质心）、刚性连杆更新+机架锚点跟随+弹簧 L0 保持、移动后命中 5 项。

## 三维蓝图工作台：真实三角网格（0.10.0）

`F2` → 左栏 **`三维蓝图 · 真实三角网格`**。这一页不再是二维图元的轴测线框：`BlueprintSolid3D::BuildExtrudedBlueprintMesh()` 生成真正的封闭三角网格 `BlueprintMesh3D`，视口直接用它的 `vertices` / `triangles` 做透视投影、背面剔除、深度排序和逐面着色。

![三维蓝图工作台：顶部真实三角网格，底部固定 XY / XZ 双轮廓，页脚实时统计](docs/screenshots/blueprint3d-workbench.png)

### 两个固定可编辑轮廓

- **上视图 XY（金色）**：固定 X→、Y↑ 正交视图。显示并填充 `BlueprintSolid3D` 对凹多边形做 ear clipping 后得到的真实封盖三角剖分；拖动任意黄色手柄即可改形，双击轮廓边插入新顶点，左侧还能按选中点改 X/Y、在选中点后插入顶点或删除顶点。
- **前视图 XZ（青色）**：固定 X→、Z↑ 正交视图。四角手柄的上下边即 `zMin/zMax`，拖动上下角（或在左栏改 `底 Z` / `顶 Z`）会改变真实拉伸厚度；X 随上视图包围范围同步，不伪造未参与网格的侧面形状。
- 默认吸附 5 mm；每次手柄拖动、字段修改、插点/删点、换示例或导入后，**同一帧**调用 `BuildExtrudedBlueprintMesh()` 重建，页脚更新 `顶点 / 三角面 / 体积 / 质心 / 重建 #N`，视口与两个轮廓同步刷新。若拖成自交或退化轮廓，显示 `轮廓无效` 与具体原因并撤下旧网格，修正后自动恢复。
- 内置 4 个可载入示例：三叉机匣卡座（凹形 14 点）、L 形安装支架、燕尾卡榫、梯形枪机滑块。

![上视图 P4 改到 (0.345, 0.325) 并把 Z 顶抬高到 0.075 后：轮廓、三维网格、体积与质心同步变化](docs/screenshots/blueprint3d-edited.png)

![前视图 XZ 直接改上下 Z 后，视图更新为高度 0.143 m、体积 0.01047 m³](docs/screenshots/blueprint3d-front.png)

真实指针路径也已用 Release 实测：`--scenario pointer-edit` 把窗口光标移到 XY 的 P4，向 ImGui 发送左键按下、移动到 (0.345, 0.325)、松开；命中测试/拖动状态机走 `InvisibleButton → 手柄命中 → SetTopPoint → RebuildMesh`，页脚体积从 0.00732 变 0.00688 m³（重建 #2）。`--scenario pointer-front-edit` 同样拖前视图 `Z max` 手柄（0.055→0.075 m），体积变 0.00879 m³（重建 #2）。两者都不是直接调用模型 setter 后重画。

![真实指针拖拽上视图 P4 后的 Release 帧：选中、坐标、三维网格与体积同步更新](docs/screenshots/blueprint3d-pointer-drag.png)

![真实指针拖动前视图 Z max 手柄后的 Release 帧：高度 0.120 m、体积 0.00879 m³](docs/screenshots/blueprint3d-pointer-front.png)

### 透视视口与兼容

- 视口显示真实三角剖分线（可开关）、金色上轮廓、三维顶点/当前点标签、三角面投影的地面阴影、透视地面网格与 XYZ 轴罗盘；顶部按钮切 `轴测 / 俯视 / 正视 / 复位视角`，视口内左键拖动环绕、滚轮缩放，`三角线框` / `轮廓点` 可分别关闭。
- 旧二维页仍为 **`二维蓝图 · 物理设计（兼容）`**：`PaintedPartAssembly`、旧 `.gfblueprint` 保存/导入、碰撞箱/端点/弹簧与扳机/击锤烘焙全部保留原样，不读取也不改写三维实体文档。
- 三维页的 `保存 / 导入实体` 使用独立可读文本格式 `GUNFORGE_SOLID3D 2`（`.gfsolid`，默认在 `exports/solids/`），v2 同时保存固定机架、重力、全部 XYZ 碰撞箱、端点、铰链/刚性杆/弹簧参数；早期 `GUNFORGE_SOLID3D 1` 文件仍可导入并自动获得一个包围箱。解析出错时事务性拒绝，不破坏当前实体。
- 实现拆在独立 [Blueprint3DWorkbench.hpp](src/workbench/Blueprint3DWorkbench.hpp) / [Blueprint3DWorkbench.cpp](src/workbench/Blueprint3DWorkbench.cpp)，由 `PackageStudio` 新 `Kind::Blueprint3D` 页签承载；`BlueprintSolid3D` 增加实体序列化/文件读写。
- Release 真实运行验证（程序内 `TakeScreenshot` 截取实际帧缓冲）：`GunForge.exe --studio3d --capture <png> --width 1440 --height 900 [--scenario edit|front-edit|orbit|legacy2d|invalid|pointer-edit|pointer-front-edit|physics|bake-panel|bake-trigger|bake-hammer|collision-panel|trigger-design|trigger-bake|trigger-apply|trigger-install|trigger-fire|new-blank|trigger-pair|trigger-pair-run|trigger-pair-bake|trigger-bake-trace|trigger-bake-fail|trigger-bake-chart|trigger-bake-blocked]`。`--scenario edit` 在运行中走与手柄相同的 `SetTopPoint`/`SetZExtents`/`RebuildMesh` 路径，随后截图确认轮廓、视口、统计同时变化（`blueprint3d-edited.png`）；`legacy2d` 截图确认旧二维页仍正常；`trigger-install` 走真实 `ApplyTriggerPackageToPrototype` 后**不扣扳机**，截取 Idle 静止状态以确认 S 形填充模型和碰撞箱都在；`trigger-apply` / `trigger-fire` 还会扣压/装弹待击并观测原型 `Held`、`击发中/实弹` 帧；`trigger-pair*` 依次验证两件装配编辑、2 体 Jolt 求解和双零件联合投影响烘焙；`trigger-bake-trace` 截取预检+schematic，`trigger-bake-chart` 截取成功曲线，`trigger-bake-fail`（`指尖力基准 0.005 N`，最大尝试 0.16 N）截取失败曲线与建议，`trigger-bake-blocked` 截取预检红色 ✗ 示例（当前扳机被勾成固定件）。

![切回旧二维蓝图页（兼容）：PaintedPartAssembly 零件、弹簧、碰撞箱/端点与烘焙控件仍正常显示](docs/screenshots/blueprint3d-legacy2d.png)

### 物理设计、实时 Jolt 与行为包烘焙（0.11.0）

三维蓝图页现在不止是几何编辑，也接管了旧二维物理设计页的物理设计主干。为了保持轮廓编辑直接，三维页仍以**一个可编辑三维实体 ↔ 静态机架**为模型（二维页的多零件 A↔B 装配仍原样保留在兼容页）。

- **碰撞箱**：自动细分默认开启，也可手动 `仅用单个包围箱` / `＋ 小箱`，列表选中后编辑中心 X/Y/Z 与半尺寸 HX/HY/HZ。它们通过新增的 `PhysicsWorld::CreateCompoundBoxBody3D()` 组成真实 3D `StaticCompoundShape`，不是显示用线框。
- **端点与机架连接**：在网格质心添加三维端点，编辑 X/Y/Z；连接类型为 `机架铰链`（自由轴可选 X/Y/Z）、`机架刚性杆`（固定 XYZ 距离约束）或 `机架弹簧`（对刚体旋转后的真实端点施加 `k·(L-L0)+c·v_radial` 端部力）。连接可启用/停用、删除，锚点/杆长/L0/k/c/轴可编辑。
- **真实 Jolt 求解**：`▶ 运行求解 / Ⅱ 暂停求解 / 重置姿态`、重力开关与 `g 倍率`、`代理` 显隐；480 Hz 固定步长，重力以真实 XYZ 力施加，隐藏静态地面与复合碰撞体碰撞，约束误差 = 实际端点世界位置相对机架铰链/杆长的偏差。状态行实时显示 `Jolt 480 Hz · t · 约束误差`。视口用刚体四元数旋转全部三角网格、碰撞箱、端点与弹簧代理，地面投影随之改变；几何/碰撞箱/端点/连接/质量/固定状态修改会自动暂停求解并在下次运行时重建 Jolt 世界。
- **保存 / 导入**：`GUNFORGE_SOLID3D 2` 保存以上所有物理设计（v1 兼容）。
- **从三维烘焙行为包**：左栏 `行为包烘焙 · 三维设计 → XY 物理投影` 会把三维实体、碰撞箱、端点、机架铰链/弹簧送入隔离的 `PaintedPartAssembly`：包围矩形 + XY 投影碰撞箱成为二维代理，机架铰链作为平面 Z 轴枢轴，弹簧保持 k/c 并按端点-锚点的 XY 距离重标定自然长度；若三维弹簧的 XY 锚点落在实体投影内，会沿端点相对质心的径向被推到包围范围外，作为“行为包平面杠杆”代理。随后调用既有 `BakeBlueprintTriggerBehaviorFromAssembly()` / `BakeBlueprintHammerBehaviorFromAssembly()`，支持 `烘焙…包` 写回工坊对应页或 `烘焙并替换原型` 直接应用。默认三叉机匣示例（12 个自动细分箱）实测：扳机在 16 N 指尖力下成功（747 帧 / 1.554 s / 0x83466445），击锤成功（660 帧 / 1.373 s / 0x0ED2B89E）；失败时面板显示具体原因（例如未跨过 Break 角或缺少铰链/弹簧）。

![三维蓝图物理设计暂停态：绿色 XYZ 复合碰撞箱、洋红端点 E1/E2、橙色机架弹簧与顶部物理 HUD](docs/screenshots/blueprint3d-workbench.png)

![Release 实机运行 Jolt 480 Hz：刚体绕 X 轴机架铰链倾斜，三角网格/碰撞箱/接地投影一同旋转，t=0.475 s、约束误差 0.00003](docs/screenshots/blueprint3d-physics-run.png)

![三维设计投影扳机烘焙成功：0x83466445 · 747 帧 / 1.554 s · 16 N](docs/screenshots/blueprint3d-bake-trigger.png)

![三维设计投影击锤烘焙成功：0x0ED2B89E · 660 帧 / 1.373 s](docs/screenshots/blueprint3d-bake-hammer.png)

- **自动细分碰撞箱（0.11.1）**：`Blueprint3DWorkbench` 物理设计面板默认勾选 `轮廓改形时自动细分碰撞箱`，可调 `细分间距 mm`（5..30 mm；默认 12.5 mm，实际值显示为 12.3 mm 网格、12 个合并箱）。`Blueprint3DPhysics` 的 `DecomposeExtrudedBlueprintCollisionBoxes()` 以单元中心在多边形内为判据、按扫描顺序扩展最大矩形并合并，每箱覆盖多边形内部矩形单元并横跨全部 `zMin..zMax`；箱数超过上限时自动放粗网格。修改 XY/XZ 轮廓、插入/删除顶点、拖动高度都会在同一帧重新细分并重建 Jolt 复合形状；切换到手动编辑任一箱/加箱/删箱会自动关闭同步，保留当前箱继续精修。`Blueprint3DPhysics` 测试含 L 形网格自动分解成多个有效 XYZ 箱及体积校验。
- 实现：新增 [Blueprint3DPhysics.hpp](src/modules/Blueprint3DPhysics.hpp) / [Blueprint3DPhysics.cpp](src/modules/Blueprint3DPhysics.cpp)；`PhysicsWorld` 新增 `LocalCollisionBox3D`、`CreateCompoundBoxBody3D`、`AddBodyForce3D`、`AddBodyForceAtPoint3D`、`GetBodyAngularVelocity`；`Blueprint3DWorkbench` 新增物理栏、物理设计面板、代理叠加、v2/v3 读写、多零件装配、跨零件连接构建器与烘焙面板。`Blueprint3DPhysicsAssembly` 用一个 Jolt 世界求解多刚体（跨零件铰链/距离杆/等反作用弹簧）；`Blueprint3DWorkbenchDocument` v3 读写多零件；`BuildPlanarized2DAssembly(vector<bodies>)` 将全部零件与跨零件连接投影后复用 `BakeBlueprintTriggerBehaviorFromAssembly` / 击锤烘焙器；`PackageStudio` 消费烘焙结果并复用既有 `Apply*Package` 命令；新增 `Blueprint3DPhysics` CTest（15 项断言：L 形自动细分/亚 5 mm 箱安全投影/复合刚体/重力/地面碰撞/X 轴铰链/端部弹簧/X-Y-Z 距离杆/平面化后扳机+击锤烘焙/v2 往返/v1 兼容/**多体跨零件弹簧**/**v3 多零件往返**/**两件联合投影烘焙**）。

![0.11.1 自动细分碰撞箱：轮廓改形时自动细分勾选、12.5 mm 细分间距、实际 12.3 mm / 12 箱列表，视口与上视图显示逐箱绿色代理](docs/screenshots/blueprint3d-auto-collision.png)

![把 P4 改到 (0.345, 0.325) 并把 Z 顶抬到 0.075 后，自动细分碰撞箱随轮廓同步重建并贴合新斜边/缺口](docs/screenshots/blueprint3d-auto-edited.png)

### 用三维工作台做一枚简易扳机并实装进原型（0.12.0）

`F2` → `三维蓝图 · 真实三角网格` → 左栏 `示例轮廓` 选 **`简易三维扳机`** → `载入`。示例直接以 14 个可拖动 XY 手柄画出一片 S 形扳机片（Z 拉伸 `-0.035..0.035 m`，0.35 kg），默认 10 mm 自动细分生成贴合轮廓的绿色碰撞箱。物理设计预置：

- 端点 `E1=(0.120, 0.282, 0)` 位于扳机顶部枢轴孔，连接 `机架铰链 #1`（Z 轴，XY 平面回转）；
- 端点 `E2=(0.135, 0.078, 0)` 位于扳机下端按压面，连接 `机架弹簧 #2` 到 `(0.225, 0.210, 0.055)`，`L0≈0.169 m / k=20 N·m⁻¹ / c=1.2`；
- 左栏滚到 `行为包烘焙 · 三维设计 → XY 物理投影`，默认 `扣压角 20° / Break 0.35 / 指尖力 16 N`，点击 **`烘焙并替换原型`**。

实测结果：

- 烘焙成功：**`0x8AE29F8A · 174 帧 / 0.360 s · 16.0 N`**，面板同时写入“已写入扳机页可预览/导出”（或替换原型）。
- 替换原型后 `ApplyTriggerPackageToPrototype()` 返回成功：原型右栏 `扳机模块 · 行为包装配` 显示 `驱动：烘焙轨迹（扣压→Break→回位）`、`模块状态：Held`、`事件 #2`、`最近事件：Pulled`、`Host 0.035 s / 行为包 0.360 s`。
- 全链路实弹验证：装填实弹、待击并让新装扳机走到 Break；原型 HUD 变为 **`状态：击发中 / 击发：实弹`**，击锤模块 `Struck / FiringPinStruck`（事件 #3），枪机/撞针 `PinReturning / PrimerStruck`（事件 #1），扳机 `Held / Pulled`（事件 #2）。

![三维工作台设计简易 S 形扳机：14 个 XY 手柄、70 mm Z 厚度、机架铰链+底部按压端点+右侧回位弹簧](docs/screenshots/blueprint3d-trigger-design.png)

![三维简易扳机烘焙成功：0x8AE29F8A · 174 帧 / 0.360 s · 16 N](docs/screenshots/blueprint3d-trigger-bake.png)

![烘焙并替换原型后：扳机模块行为包装配状态 Held、事件 #2、最近 Pulled](docs/screenshots/blueprint3d-trigger-apply.png)

![装弹待击后扣下三维设计的新扳机：原型状态 击发中 / 击发：实弹，击锤 Struck/FiringPinStruck，撞针 PrimerStruck](docs/screenshots/blueprint3d-trigger-fire.png)

### 追加空白三维零件与多零件装配（0.12.1 / 0.13.0）

进入 `F2 → 三维蓝图 · 真实三角网格` 后，左栏 `实体与示例` 顶部即可看到 **`＋ 新建空白三维零件`**：

- 点击后会**向当前装配追加**一个 `未命名三维零件 #N`，而不是替换现有零件；`三维零件装配 · N 个零件` 列表会列出旧零件与新零件，当前活动项高亮。
- 新毛坯默认是一块 `160 × 140 × 50 mm` 的矩形（XY 范围 `0.13..0.29 × 0.10..0.24`，Z 范围 `-0.025..0.025`，质量 `1.0 kg`）；初始即为合法封闭三角网格（8 顶点 / 12 三角面），带 4 个可直接拖动的 XY 手柄与一个自动生成的包围碰撞箱，**不包含**任何示例端点、铰链或弹簧连接；
- 此时 `示例轮廓` 显示 `自定义（当前）`，可从上视图改四个角、双击边插入新顶点、拖前视图上下角改厚度，再在左侧补碰撞箱/端点/连接；
- 点击零件列表项即可切换当前编辑、运行与烘焙对象；每个零件行右侧 `删零件` 可删除它，并同时清理其他零件指向它的跨零件连接（至少保留一件）；
- 需要只保留一块新空白件时，先载入一个示例或逐个删除旧零件；展开 `保存 / 导入三维装配 · v3 多零件` → `保存实体` 可把整组零件存成一个 `.gfsolid`（旧 v1/v2 文件仍可导入，自动作为单件装配）。

![追加空白三维零件：列表出现 #3001 三叉机匣与原活动件、#4001 新毛坯；活动件 4 个 XY 手柄、1 个自动包围箱](docs/screenshots/blueprint3d-new-blank.png)

### 给扳机追加第二块多边形，并共同解算与烘焙（0.13.0）

1. `F2 → 三维蓝图 · 真实三角网格 → 示例轮廓：简易三维扳机 → 载入`。
2. 点 `＋ 新建空白三维零件`：追加 `#4001` 并成为当前活动件。把它改造成所需的第二块多边形，例如一块固定在旁边的弹簧座：
   - XY 四个角改到 `(0.220,0.190) .. (0.270,0.250)`，前视图 Z 范围改到 `0.015..0.080`，质量 `0.25 kg`，名称 `扳机回位弹簧固定座`；
   - 勾选物理面板的 `固定机架（静态体，不运动）`，点 `＋ 添加端点（网格中心）` 后选中该端点，把坐标改为 `E1=(0.225,0.210,0.055)`，让自动细分碰撞箱保留启用。
3. 点列表里的 `#3005 简易三维扳机` 切回扳机。在连接构建器里：
   - `连接目标` 下拉从 `静态机架` 改为 `#4001`，`目标端点` 选 `E1`；类型可选 `铰链 / 刚性杆 / 弹簧`；
   - 铰链/刚性杆需要重合位置时，可点 `＋ 在目标零件镜像源端点` 自动在目标零件同坐标建端点；弹簧则选现有目标端点并设 `L0 / k / c`；
   - 示例中先 `删连接` 旧的机架弹簧 `#2`（或取消其启用），再新建 `弹簧`：源 `E2 (0.135,0.078,0)`，目标 `#4001:E1`，`L0≈0.162 m`，`k=20 N·m⁻¹`，`c=1.2 N·s·m⁻¹` → `＋ 创建连接`。
4. 点 `▶ 运行求解`：状态栏显示 **`Jolt 480 Hz · 2 体 · t 0.471 s · 约束误差 0.00000`**；扳机青绿、第二块多边形以紫钢色显示并标 `#4001`，两块实体同处一个 Jolt 世界。第二块也可以是动态体，运行求解会对它同样施加重力/弹簧/铰链。
5. 保持当前选中 `#3005` 扳机，展开 `行为包烘焙 · 三维装配 → XY 物理投影` → `烘焙扳机包`（或 `烘焙并替换原型`）。投影包含全部零件及其跨零件连接，以当前选中件为烘焙对象；示例成功：**`0x8AE29F8A · 167 帧 / 0.346 s · 16.0 N`**（与单件时同样的设计 hash，帧数因第二块固定座作为真实弹簧端点而变为 167 帧）。若当前选中的是第二块固定座（没有机架铰链/不可动），烘焙会明确提示当前零件不能作为扳机。
6. `保存实体` 会写 `GUNFORGE_SOLID3D 3` 多零件文件，含每个实体的轮廓、Z 范围、碰撞箱、端点及 `targetPartId / targetEndpointId` 跨零件连接。

![两件三维装配：零件列表 #3005 简易三维扳机 + #4001 扳机回位弹簧固定座（固定）；右侧紫钢色第二多边形与扳机同框](docs/screenshots/blueprint3d-trigger-pair.png)

![两件装配 Jolt 实际运行：状态栏显示 Jolt 480 Hz · 2 体 · t 0.471 s · 约束误差 0.00000，三角网格预览底部 RUNNING](docs/screenshots/blueprint3d-trigger-pair-run.png)

![两件装配联合投影烘焙成功：当前烘焙零件 #3005 简易三维扳机 · 装配 2 件；0x8AE29F8A · 167 帧 / 0.346 s · 16.0 N](docs/screenshots/blueprint3d-trigger-pair-bake.png)

### 烘焙过程可视化：看曲线找失败点（0.13.1）

在 `行为包烘焙 · 三维装配 → XY 物理投影` 点 `烘焙扳机包` 后，同面板下方出现 **`烘焙诊断 · 可视化`**（失败时也会保留上次尝试的轨迹）：

- **预检清单**：逐项显示 ✓/✗：三维装配→XY 投影是否成功、是否找到当前零件、当前零件是否有碰撞箱、是否非固定、是否有启用的机架铰链（枢轴）、是否有启用的回位弹簧、设计姿态是否约 0、按压端点是否有效（非枢轴且 ≥0.05 m）、设计参数是否合法。第一项失败标红 `✗ … ← 先修这里`，后续标灰 `未检查（先修复上方）`，并给出对应的修复提示（例如固定了当前扳机、缺机架铰链、缺回位弹簧、残余转角未重置）。
- **枢轴/按压扇形图**：画 `枢轴 E1 → 按压 E2`、静止角到目标角的圆弧、目标角射线和 Break 角射线，并在标题显示杠杆长度（如 `0.207 m`）、扣压 `20.0°`、Break `7.0°（35%）`。若没找对按压点，可直接对照端点和图中按压点位置。
- **静止角与目标角数值**：扇形图下方直接显示 `静止角 -85.8° → 目标角 -105.8°（扣压 20.0°）· Break 7.0°（35%）`。静止角不是另外设的：它是 `枢轴 E1 → 按压 E2` 相对 +X 轴的绝对角 `atan2(pressY - pivotY, pressX - pivotX)`（逆时针为正）；默认 E1 `(0.120,0.282)` → E2 `(0.135,0.078)` 得到 `atan2(-0.204, 0.015) ≈ -85.8°`，扣压 20° 后的目标角为 -105.8°，Break 在二者之间（约 -92.8°）。改按压端点 XY 或枢轴位置时数值会随图一起变。
- **逐次指尖力扫描表**：烘焙器会按 `1×,2×,4×,8×,16×,32×` 自动放大指尖力。每次尝试保留真实隔离 PaintedPartAssembly/Jolt 扫描，显示 `指尖力 → 达到的最大角 · 阶段结果`：`未跨过 Break`、`未到目标角` 或 `✓ 成功（扣压/回位时间）`；图表选中“最佳尝试”。
- **扣压角度–时间曲线**：横轴是扣压时间，纵轴是从静止角起的角度，标出 `目标` 与 `Break` 横线，并圈出最大角点。曲线中途变平或停在哪条横线下方，就能判断是力不足还是被别的零件卡住。
- **回位角度–时间曲线**：成功扣到目标角后单独显示，能看见松指后的过冲/回位是否回到 0°。
- **下一步建议**：根据诊断自动给出如 `继续增大指尖力、降低回位弹簧刚度/阻尼或减小扣压角`；若已扣到目标但释放不回位，则建议增大弹簧刚度/减小阻尼并检查固定座是否碰撞扳机。

失败复现：把 `指尖力` 临时设成 `0.005 N` 后点 `烘焙扳机包`（自动最大只到 `0.16 N`）。`烘焙诊断` 的扫描表显示各次尝试的 `最大 0.3°/0.5°/1.1°/2.1°/4.3°/8.7°` 都没到目标 `20°`；图表横线下方能直接看到扣压只走到 `Break 7°` 附近的平台，并提示“已跨过 Break，但还没扣到目标角：继续增大指尖力、降低回位弹簧刚度/阻尼，或减小扣压角”。把 `指尖力` 改回 `16 N` 后重烘焙：图表显示约 `0.035 s` 扣到 `20.8°`，曲线触及目标；回位图显示松指后 `0.325 s` 回到 `0°`，扫描表为 `✓ 成功`。

`TriggerBakeDiagnostics` / `TriggerBakeSample` 是 `BakeBlueprintTriggerBehaviorFromAssembly` 的新可选出参（默认关闭，不影响旧调用）；`Blueprint3DPhysics` 测试中对两件联合烘焙断言 `diagnostics.succeeded` 且样本数与帧数一致。Release 截图：

![烘焙成功后的预检清单与枢轴/按压/目标角扇形图](docs/screenshots/blueprint3d-trigger-bake-trace.png)

![16 N 成功烘焙的扣压角度–时间图与回位角度–时间图：最大 20.8°，0.035 s / 回位 0.325 s](docs/screenshots/blueprint3d-trigger-bake-chart.png)

![0.005 N 基准指尖力的失败诊断：每次尝试的最大角均低于目标，图下给出下一步建议](docs/screenshots/blueprint3d-trigger-bake-fail.png)

另外，如果预检阶段就不通过（例如把当前扳机误勾成 `固定机架`），面板会在第一处红字 `✗ 当前零件不是固定件（可转动）← 先修这里` 停下，后续项显示 `未检查（先修复上方）`，下方直接给出“取消当前扳机零件的固定机架勾选；固定座可以保持固定”——不用再猜是哪条文字提示对应哪个条件：

![预检阻塞示例：当前扳机被勾选固定，诊断红色 X 指出先修这里，后续条件未检查](docs/screenshots/blueprint3d-trigger-bake-blocked.png)

### 原型实装后的扳机模型与静止态碰撞箱（0.13.2）

之前从 3D 扳机烘焙出的行为包只有碰撞箱线框和用于占位的包围矩形，实装到原型后看不出扳机形状；同时 `TriggerAssembly::SetIdlePose()` 没有填充 `blueprintBoxes`，所以 Idle 静止时连碰撞箱也不显示，只有第一次 `Pull()` 进入运动状态后才出现。现在修复为：

- `BuildPlanarized2DAssembly` 对每个被投影的 3D 零件不再只添加一组包围矩形，而是按 `solid.topXY` 的点顺序逐边添加 **`BlueprintShapeType::Line`**（简易 S 形扳机的 14 条轮廓边全部保留；只有所有边都短到无法生成时才回退矩形）。
- `BakeBlueprintTriggerBehaviorFromAssembly` 识别首尾闭合、顺序连接的线段环，做耳切三角化并写入 `blueprintFillPolygon` / `blueprintFillTriangles`（无自交凹多边形也支持）。
- 原型 `Application` 绘制已实装扳机时，先用这些三角形画**填充的扳机实体轮廓**（静止为铜金色，扣压为亮金色），再画碰撞箱线框和金色外轮廓；填充面放在轮廓线后 0.02 m 的深度层，不会遮住可读的碰撞箱。
- `TriggerAssembly::SetIdlePose()` 在构造/重置/回位到 Idle 时也按 `package.blueprintBoxes` 填充 `pose_.blueprintBoxes`，所以**扳机静止时碰撞箱也显示**，不再随运动才出现。
- `Blueprint3DPhysics` 测试同步增加校验：3D 投影零件的第一组图元是逐边 `Line`；两件联合烘焙包产生 `N` 个填充点和 `N-2` 个三角形；`TriggerAssembly` 在 Idle 的 `blueprintBoxes` 数量与包内碰撞箱一致。

实机截图（`--scenario trigger-install`，替换原型后不扣扳机）：S 形扳机现在是填充的铜金色实体，橙色碰撞箱线框在右下角清晰可见；右侧扳机模块为 `Idle / 事件 #0`。

![实装后静止 Idle：填充的 S 形扳机模型 + 静止也显示的碰撞箱线框](docs/screenshots/blueprint3d-trigger-installed.png)

![同一已实装扳机扣压到 Held：模型随 TriggerPose 旋转，轮廓高亮为亮金色](docs/screenshots/blueprint3d-trigger-apply.png)

## 自动化测试

| CTest 名称 | 可执行文件 | 覆盖内容 |
| --- | --- | --- |
| `FiringCycle` | `GunForgeTests` | 完整实弹循环、空击、扳机锁存/击锤复位、空仓开锁不伪造弹壳、未击发退弹不计循环、待击开锁退弹、待击空膛装填后击发 |
| `PhysicsConstraints` | `GunForgePhysicsTests` | Jolt 滑块和铰链的动态行为、行程/角度限位、伺服到达、约束收窄与锚点重建、停止与刚体释放、非法句柄拒绝 |
| `HammerBehaviorPackage` | `GunForgeHammerTests` | 击锤隔离烘焙、四相位与事件顺序、逐帧 OBB 与枢轴关系、确定性重烘焙、JSON 产物、无物理插值回放、外部撞针代理 SAT 接触预测与无效设计拒绝 |
| `HammerAssemblyRuntime` | `GunForgeHammerAssemblyTests` | `Rest→Cocking→Cocked→Falling→Struck/Missed` 命令状态机、显式保持与释放、代理接触钳制、撞针失效/干涉、事件时钟、Reset、30/240 Hz 帧率无关性、无效包拒绝 |
| `BoltGroupBehavior` | `GunForgeBoltGroupTests` | 枪机/撞针两条轨道的确定性烘焙与 JSON、逐帧碰撞箱与相位顺序、枪机行程/撞针行程与弹簧回位、四事件 `Opened/Closed/PrimerStruck/PinReturned`、无物理命令运行时、错误状态拒绝、重复击针、Reset、30/240 Hz 帧率无关性 |
| `TriggerBulletBehavior` | `GunForgeTriggerBulletTests` | 扳机隔离烘焙/相位/代理盒/JSON/确定性、`Break→Pulled→Reset` 事件顺序、命令运行时、30/240 Hz 事件时间一致性；子弹推进/阻力烘焙、起点-枪口-终点、`Ignited→MuzzleExit→DownrangeEnd`、命令飞行运行时、错误状态拒绝与无效设计校验 |
| `BlueprintTriggerBake` | `GunForgeBlueprintTriggerTests` | 0.7.0/0.8.0 蓝图扳机：内建模板+真实编辑装配直接烘焙、矩形图元+碰撞箱+机架铰链+固定座弹簧在480Hz真实施力、155帧/三事件时间顺序、首尾回到静止角、`TriggerAssembly` 接受、扣压 Break→Held/Pulled、释放回Idle/Reset、推导枢轴/长度/角度（9项断言） |
| `IntegratedEventChain` | `GunForgeIntegratedEventChainTests` | 不经过 GUI 的四模块端到端编排：扳机 `Break` 释放击锤、击锤 `FiringPinStruck` 驱动撞针、`PrimerStruck` 发射子弹、弹头出膛/到达终点、松开扳机回位；按住扳机不产生 Reset |
| `RealtimeFireMechanism` | `GunForgeRealtimeMechanismTests` | 共享实时 Jolt 世界中的扳机—击锤—撞针：真实力矩/力积分、待击、扣压、提前松手取消、实时事件顺序、30/240 Hz 调用、再次扣压、Reset、无效设计、多世界共存；**ContactC 阻铁接触闩锁、ContactA/ContactB 真实锤—撞针碰撞、静态底火挡块接触事件链、下置短行程锤在约 89° 竖直击中轴线上的撞针** |
| `LinkagePhysics` | `GunForgeLinkageTests` | 工坊物理连杆：新建自由/固定关节点与带长度刚性连杆，多个连杆共享关节点成四连杆/双摆，重力/暂停/重置，外力经过耦合约束传递，修改长度/端点/启用/删除，约束长度误差校验 |
| `PaintedPartPhysics` | `GunForgePaintedPartTests` | 工坊蓝图枪械零件：矢量直线/矩形/圆/圆弧绘制与可编辑轮廓/包围中心、整件拖动与命中检测、碰撞箱生成复合刚体、端点随刚体运动、机架销/两体铰接/刚性连杆/轴向弹簧、弹簧力与偏心力矩、碰撞箱落体碰撞、删除级联（32 项断言） |
| `BlueprintSolid3D` | `GunForgeBlueprintSolid3DTests` | 双轮廓封闭拉伸网格/质心/体积/质量属性、完整 XYZ 盒体/Jolt 刚体与铰链/距离约束、凹形 L 轮廓的 ear clipping、独立 `.gfsolid` 文本与文件往返、旧二维 magic 事务拒绝（14 项断言） |
| `Blueprint3DPhysics` | `GunForgeBlueprint3DPhysicsTests` | 挤出 L 形网格自动贪心分解为多个有效 XYZ 精细碰撞箱及体积校验、亚 5 mm 单元碰撞箱的扳机片安全投影、真实 3D 复合碰撞刚体、XYZ 重力下落与静态地面防穿透、X 轴机架铰链约束误差/刚体转动、端部弹簧力抬升、XYZ 距离杆守恒、三维装配 XY 平面化后成功烘焙扳机与击锤包、v2 物理设计文本往返、v1 兼容自动包围箱、多体跨零件弹簧拉动第二多边形、v3 多零件文件往返、两件联合投影烘焙（15 项断言） |

主程序集成层目前由窗口交互回归覆盖：默认行为包模式下完成 `H→待击`、`T→扳机 Break→FiringPinStruck→PrimerStruck→实弹击发→子弹弹道→B 开锁→抽壳→抛壳`、实弹循环计数 +1；验证枪机 `B` 的开锁/闭锁与 `Opened/Closed` 事件、空击不计数、扳机 `扣下/释放` 与再次击发、工作台按钮操作、枪机/击锤/扳机/子弹切换到实时模式再装回行为包；并验证了工坊自定义击锤（杆长 0.5→0.7）、自定义枪机（速度 4→8、半高 0.25→0.32）、扳机和子弹包烘焙后一键应用、循环中拒绝应用、应用后主程序继续工作。

0.1.1 的主程序实时模式已通过窗口实测：`开始实时物理 → R 装弹 → H 待击 → T 扣压 → 实弹击发 → B/X/E 完成循环 → 切回烘焙击发组`，实弹循环数 +1；实时击发后的工作台显示击锤 Struck、扳机 Idle、撞针 Rest、事件 #7 最近 `PinReturned`，而烘焙枪机模块保持事件 #0。0.1.2 将主程序实时模式切到 `MakeContactFireMechanismDesign()` 后再次实测：`T → 击发：实弹 → 开锁`，撞针 `Rest`、事件 #7 `TriggerReset`、枪机行为包事件 #0 保持不变。0.1.3 的 `--contact` 核心链已用真实接触事件重新跑通：`HammerStruck 0.652 s → PrimerStruck 0.677 s → PinReturned 0.794 s`；0.1.4 的 `MakeContactFireMechanismDesign()` 启用阻铁接触闩锁后测试链重跑：`HammerCocked 0.577 s → TriggerBreak 0.623 s → HammerStruck 0.719 s → PrimerStruck 0.748 s → PinReturned 0.873 s`；测试同时确认阻铁接触添加/移除各至少一次、空等 0.5 s 仍保持 Cocked/Rest，并且提前松扳机不会产生 `TriggerBreak`，击锤保持被阻铁扣住。默认行为包链路仍由 `IntegratedEventChain` 等测试保护。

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
- [x] 继续完善：四模块 HUD 状态行、扳机空闲姿态清理、无 GUI 的四行为包端到端事件链 `IntegratedEventChain` 回归测试。
- [x] 实时物理解算准备的第一阶段：Jolt 多世界引用计数、共享实时世界 `RealtimeFireMechanism`（真实力矩/力积分驱动扳机—击锤—撞针）、`GunForgeRealtimeLab` 演示、实时机制测试与 [docs/physics-migration.md](docs/physics-migration.md) 迁移路线。
- [x] 实时物理击发组可选模式接入主程序：工作台切换、实时状态面板、`H/T` 输入、`Break → HammerStruck → PrimerStruck` 驱动 `FiringCycle`、实弹发射及切回烘焙组；默认启动仍为行为包。
- [x] 真实运动件接触层（0.1.2）：`PhysicsWorld` 新增 `ContactA/ContactB` 对象层；实时机制新增 `useContactConstraints` 真实锤杆—撞针 Jolt 碰撞预设（主簧 12），当时 `HammerStruck` 由撞针首次位移触发；阈值模式保留用于 A/B 对比；主程序实时模式使用碰撞预设并通过窗口实弹回归。
- [x] 真实底火挡块与接触事件（0.1.3）：`PhysicsWorld::CreateStaticBox` + `GetContactEvents`（`OnContactAdded`）；`PrimerStruck` 改为撞针—静态挡块真实接触，滑块上限放宽避免约束限位抢答；`HammerStruck` 也改为锤杆—撞针接触事件；`--contact` 链与测试通过。
- [x] 真实阻铁接触闩锁（0.1.4）：`PhysicsWorld` 新增 `ContactC`、`SetBodyCollisionGroup()`、`GetContactRemovedEvents()`；实时机制新增独立阻铁摆臂/接触相位管理，`HammerCocked` 等真实阻铁接触、`TriggerBreak` 等接触消失；提前松扳机保持 Cocked；`--contact` 链与测试通过。阻铁摆臂目前由扳机行程电机映射驱动，尚未做扳机→阻铁的机械连杆接触。
- [x] 扳机→阻铁刚性连杆重新物理化（0.1.9）：新四连杆 `rT=-0.20, rS=+0.14, L=0.363`，传动角约 `69–72°` 远离 toggle；`--sear-link` 正常打实弹，空等 `0/0.5/1/2/5 s` 和 `30/240/480 Hz` 均通过；早松扳机由保持伺服+回位弹簧送回真正待机分支，`--pull-again --pull-again-delay 2.0` 随后再次实弹成功；完整仓实弹 GUI 验证通过（见 `docs/screenshots/four-bar-live-shot.png`）。
- [x] 游戏内动态四连杆视图（0.1.6，0.1.9 已恢复）：工作台 `开始四连杆实验（动态物理映射）`、实时小图（逐帧取自 Jolt 的扳机/阻铁角度与连杆销点、`|AB|`/`L` 校验、新锚点 `A(-0.955,0.830)/B(-1.300,0.720)`）、3D 阻铁臂与短连杆/销点叠加；截图更新为 `docs/screenshots/four-bar-live.png`。
- [x] 物理解算进入行为包工坊，通用关节点—连杆图（0.2.0）：`LinkageSystem` 与 `LinkagePhysics` 保留为内部底层约束能力；其通用图 UI 已被 0.3.0 手绘流程取代。
- [x] 手绘枪械零件物理设计（0.3.0）：`手绘零件 · 物理设计` 页；144×104 绘图像素轮廓，画笔/橡皮实时改形；用户通过 `加端点` 工具点选、`加碰撞箱` 工具拖矩形；每块手绘零件由绘制质心 + 用户碰撞箱组成 Jolt 复合刚体；端点支持机架销/两体铰接/刚性连杆；`PaintedPartPhysics` 17 项断言；GUI 实测双摆手绘件运行 `t=1.133 s` 误差 `0.00008`，并实测绘制添画、添加端点 #5、添加碰撞箱 #3（`docs/screenshots/studio-painted-*.png`）。
- [x] 枪械弹簧零件（0.4.0）：弹簧作为可连接两个手绘零件端点的真实轴向弹簧/阻尼元素，在右侧 `A ↔ B 弹簧` 一步创建；默认示例添加固定锚座和橙色螺旋弹簧；连接列表实时编辑自然长度/刚度/阻尼/启用；测试新增 6 项弹簧断言（共23项）；GUI 实测带弹簧手绘双摆运行 `t=1.233 s` 约束误差 `0.00001`，截图 `docs/screenshots/studio-painted-spring.png`。
- [x] 蓝图绘制替代画笔（0.5.0）：页签改名 `蓝图枪械 · 物理设计`；矢量 `BlueprintShape` 支持直线（拖两端）、矩形（拖对角）、圆（圆心拖半径）、圆弧（圆心拖起点+扫角）；图元列表可删/清空，包围盒中心作为刚体质心；GUI 实测拖拽创建直线 #4 与半圆弧 #5，零件图元计数 1→3，截图 `docs/screenshots/studio-blueprint.png`；PaintedPartPhysics 增至 27 项断言。
- [x] 蓝图橡皮擦加回（0.5.1）：工具栏 `橡皮` 位于圆弧后；点击/拖动擦除被触碰的矢量轮廓图元，保留碰撞箱/端点/连接；GUI 实测点击示例零件上边轮廓后，零件 #1 图元 1→0，碰撞箱/2 个端点/铰链/弹簧全部保留，状态栏提示擦除 1 个图元（`docs/screenshots/studio-eraser.png`）。
- [x] 零件拖动功能（0.6.0）：工具栏默认 `拖动`（在直线前）；暂停设计时点击蓝图轮廓或碰撞箱内部拖走整个零件；`MovePart()` 整体平移图元/碰撞箱/端点并重算质心，刚性连接更新长度、机架锚点跟随、弹簧保留自然长度；`HitTestPart()` 姿态感知；PaintedPartPhysics 增至 32 项断言（含 5 项拖动）。
- [x] 拖动 GUI 实测（0.6.0）：默认工具 `拖动`；把示例零件 #1 从屏幕 (765,260) 拖到 (745,320)，轮廓/箱/2 端点整体下移，状态栏 `已移动蓝图零件 #1：轮廓/碰撞箱/端点整体平移，连接已跟随`；截图 `docs/screenshots/studio-part-drag.png`。
- [x] 蓝图扳机物理烘焙并替换原型扳机（0.7.0）：`BakeBlueprintTriggerBehavior()` 用真实 `PaintedPartAssembly` + 轴向回位弹簧烘焙 `155` 帧/`0.321 s` 的 `TriggerBehaviorPackage`；`Application` 启动默认激活；新 CTest `BlueprintTriggerBake` 7项断言；原型 GUI 实测扣下→Held/Pulled、释放→Idle/Reset、待击后扣下→击锤 FiringPinStruck（`docs/screenshots/prototype-blueprint-trigger-*.png`）；共11/11测试。
- [x] 蓝图工作台直接烘焙扳机包（0.8.0）：`BakeBlueprintTriggerBehaviorFromAssembly()` 从真实画布装配（图元/箱/端点/连接/弹簧/质量）隔离重建并480Hz求解、自动识别机架枢轴与最远按压端点、给出可调扣压角/Break/指尖力；蓝图右侧新增两个烘焙按钮（可只写入包或直接替换原型）；`BlueprintTriggerBake` 9项断言；GUI截图 `studio-blueprint-trigger-bake.png`；共11/11测试。
- [x] 蓝图删箱与烘焙修复（0.8.1）：碰撞箱行固定宽228px让“删箱”始终可点，新增“清空此零件所有碰撞箱”；运行中删箱先暂停；烘焙失败自动指尖力倍率重试，面板显示实际指尖力及应用失败原因（原 `exportMessage` 在导出区不可见）。
- [x] 蓝图保存/导入（0.9.0）：`PaintedPartAssembly::SerializeBlueprint()/LoadBlueprint()/SaveBlueprintFile()/LoadBlueprintFile()`；蓝图页文件名+保存/导入按钮，固定目录 `exports/blueprints`；`PaintedPartPhysics` 增加3项断言（保存导入往返/弹簧连杆锚点参数保持/坏文件事务回滚），共35项；11/11测试通过。
- [x] 三维蓝图工作台（0.10.0）：行为包工坊新增 `Kind::Blueprint3D` 独立页；固定 XY/XZ 双轮廓手柄/字段/插删点全部即时重建 `BlueprintSolid3D` 真实封闭三角网格，透视视口直接绘制 `BlueprintMesh3D` 的 vertices/triangles 并支持环绕、缩放、轴测/俯视/正视、线框/顶点与非法轮廓错误态；`BlueprintSolid3D` 新增 `GUNFORGE_SOLID3D 1` 文本/文件往返与 3 项测试；旧二维蓝图页、文件与烘焙流程保持原样；Release 程序内截图验证 `blueprint3d-workbench.png`、`blueprint3d-edited.png`（体积 0.00732→0.00825 m³，重建 #3）及 `blueprint3d-front.png`。
- [x] 三维蓝图物理设计与烘焙（0.11.0）：新增 `Blueprint3DPhysics` + `PhysicsWorld` 真 3D 复合碰撞/XYZ 受力 API；三维页补齐碰撞箱/端点/机架 XYZ 铰链/刚性杆/弹簧编辑、重力与 480 Hz Jolt 运行/暂停/重置/误差 HUD、按四元数旋转的网格与物理代理叠加、v2 实体文件；左栏烘焙面板将三维设计 XY 平面化后生成真实扳机/击锤行为包并写入工坊或替换原型；`Blueprint3DPhysics` 测试见 0.11.1；Release 截图 `blueprint3d-workbench.png`、`blueprint3d-physics-run.png`（t=0.475 s、误差 0.00003）、`blueprint3d-bake-trigger.png`、`blueprint3d-bake-hammer.png`。
- [x] 三维碰撞箱自动细分（0.11.1）：默认 12.5 mm 精细分解三叉机匣为 12 个 XYZ 箱；XY/XZ 轮廓改动同步重建，手动编辑自动切换为自由箱；`Blueprint3DPhysics` 增至 11 项断言；Release 截图 `blueprint3d-auto-collision.png`（物理面板 + 12 箱列表）、`blueprint3d-auto-edited.png`（P4 改形后重新细分）、`blueprint3d-physics-run.png`（12 箱刚体运行）、`blueprint3d-bake-trigger.png`（747 帧 / 0x83466445）与 `blueprint3d-bake-hammer.png`（660 帧 / 0x0ED2B89E）。
- [x] 三维简易扳机闭环（0.12.0）：新增 `简易三维扳机` 示例（14 点 S 形扳机片、10 mm 自动细分碰撞箱、Z 轴机架铰链 E1、按压端点 E2 与机架回位弹簧）；烘焙并替换原型成功：`0x8AE29F8A · 174 帧 / 0.360 s · 16 N`；原型回读 `Held/事件#2/Pulled`，再装弹待击并扣下新扳机实测 `状态：击发中 / 击发：实弹`、`FiringPinStruck`、`PrimerStruck`；`trigger-apply` / `trigger-fire` 走真实 ApplyTriggerPackageToPrototype 与击发链；`Blueprint3DPhysics` 增至 12 项断言（含亚 5 mm 细分箱投影防回归）；Release 截图 `blueprint3d-trigger-design.png`、`blueprint3d-trigger-bake.png`、`blueprint3d-trigger-apply.png`、`blueprint3d-trigger-fire.png`。
- [x] 新建空白三维零件（0.12.1）：三维页左栏新增 `＋ 新建空白三维零件` 按钮，创建合法封闭的 `未命名三维零件 #N` 矩形毛坯（160×140×50 mm、1.0 kg、4 个 XY 手柄、自动碰撞箱、无示例连接）；Release 实机截图 `blueprint3d-new-blank.png`。
- [x] 多零件三维装配与联合烘焙（0.13.0）：`＋ 新建空白三维零件` 改为追加进装配；零件列表可切换/删除；跨零件连接构建器支持 `连接目标 → 静态机架/其他三维零件`、镜像目标端点及目标端点选择；新增 `Blueprint3DPhysicsAssembly` 同世界多刚体求解（2 体示例 Jolt 480 Hz t 0.471 s 误差 0.00000）、`Blueprint3DWorkbenchDocument` v3 多零件文件、`BuildPlanarized2DAssembly(vector<bodies>)` 全装配投影；示例 `#3005 简易三维扳机 + #4001 扳机回位弹簧固定座` 联调后烘焙成功 `0x8AE29F8A · 167 帧 / 0.346 s · 16 N`；`Blueprint3DPhysics` 增至 15 项断言（多体弹簧/v3 往返/两件联合烘焙）；Release 截图 `blueprint3d-trigger-pair.png`、`blueprint3d-trigger-pair-run.png`、`blueprint3d-trigger-pair-bake.png`。
- [x] 烘焙过程可视化（0.13.1）：新增 `TriggerBakeDiagnostics` 预检与完整 Jolt 样本；烘焙面板下方增 `烘焙诊断 · 可视化`（8 项 ✓/✗ 清单、枢轴→按压扇形图、逐倍率力扫描表、扣压角度–时间图、回位角度–时间图、下一步建议）；`trigger-bake-trace` / `trigger-bake-chart` / `trigger-bake-fail` / `trigger-bake-blocked` Release 截图；失败例（基准 0.005 N，最大 0.16 N）显示最大 8.7°<目标 20°；成功例 16 N 显示最大 20.8°、0.035 s 扣压 / 0.325 s 回位；预检阻塞例显示“当前零件被固定”红 X，后续项未检查；两件联合烘焙测试同时校验诊断样本数 == 帧数。
- [x] 原型实装扳机模型修复（0.13.2）：3D 投影把 `topXY` 实际轮廓逐边写为 `BlueprintLine`（不再用包围矩形冒充模型）；闭合线段环耳切成 `blueprintFillPolygon / blueprintFillTriangles`，原型先画填充铜金色/亮金色实体、再画碰撞箱与轮廓；`TriggerAssembly::SetIdlePose` 填充 `blueprintBoxes`，修复 Idle 静止时无碰撞箱、运动才出现的问题；新增 `trigger-install` 实机截图展示 Idle 模型+碰撞箱、`trigger-apply` 展示旋转扣压；测试校验轮廓线、填充点数 N/三角形 N-2 与 Idle blueprintBoxes 数量一致。
- [x] 击锤几何修正（0.1.8）：枢轴下移到 `y=0.50`，rest 改为竖直向上 `+π/2`，cocked 保持约 `2.05 rad`，行程缩到约 `0.50 rad ≈ 29°`；撞针改为轴线 `y=1.00` 上的水平滑块；阻铁枢轴/长度/角度重排（`(-1.30,0.86) / 0.30 / -π/2 → -0.90`），主簧 40、`searMass=2.0`；实测锤击角 `+1.5519 rad ≈ 88.9°`，通过 30/240/480 Hz 调用、空等保持和实弹链测试。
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
├─ modules/      部件行为包：击锤、枪机/撞针、扳机、子弹的烘焙、回放、代理碰撞与装配运行时；实时物理实验 RealtimeFireMechanism
├─ physics/      Jolt 物理封装（固定机架、枪机滑块、击锤铰链、伺服）
├─ render/       零件配色
└─ workbench/    工作台 UI（Workbench）、行为包工坊（PackageStudio）与三维蓝图工作台（Blueprint3DWorkbench）

tests/           状态机测试 + Jolt 约束测试 + 击锤/枪机/扳机/子弹行为包测试 + 端到端事件链 + 实时物理机制测试
assets/          字体，以及后续的模型、贴图和枪械配置
docs/            截图、四个行为包 JSON 与 physics-migration.md 等文档资源
```
