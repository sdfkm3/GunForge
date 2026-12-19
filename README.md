# GunForge

一个以“从零设计枪械机构，并完成进弹、闭锁、击发、抽壳、抛壳循环”为目标的 C++ 原型项目。

当前框架包含：

- C++20 + CMake
- raylib：窗口、输入、摄像机与基础 3D 渲染
- Jolt Physics：后续承载刚体、约束、传感器和射线检测
- Dear ImGui：工作台面板
- 击发循环状态机：先验证最小单发栓动枪流程
- 基础测试：验证状态机能否完成一次循环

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

运行测试：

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

第一版只验证循环，不模拟真实枪械细节：

- 鼠标右键拖动：环绕检视枪械
- 滚轮：缩放
- 鼠标左键：按住拉机柄（枪机上方伸出的柄，悬停时有金色高亮框）拖动枪机前后移动，靠近端点自动吸附
- 鼠标左键：按住击锤端部（机匣后端的杠杆，悬停时变金色）向下/向后扳动，扳过阈值会卡入待击位；没到阈值松手会弹回；击发后击锤自动回落
- `B`：让枪机在前后端点之间直接吸附
- `R`：装填一发子弹入膛（按一次装一发；击发后子弹消耗，弹壳留在膛内）
- 枪机闭锁：推弹入膛、枪机到位后自动咬合；把枪机拉离到位位置自动脱开（无需按键）
- 未击发退弹：闭锁后直接拉开枪机，实弹不经过击发直接进入开锁→抽壳→抛壳，且不计入完成循环数
- 空击（dry fire）：无弹时枪机推到位也会闭锁，扣扳机击锤正常撞击撞针，但不计循环数
- `H`：击锤直接吸附到另一端（调试）
- `T`：按住表示扣动扳机
- `X`：抽壳一次（按一次抽一次）
- `E`：抛壳一次（按一次抛出弹壳）
- `U`：调试用强制开锁，非正常流程必要键

## 建议开发顺序

1. 编译并运行当前状态机原型。
2. 将键盘输入替换为可拖动的枪机、击锤和子弹。
3. 在 Jolt 中建立滑块、铰链和固定约束。
4. 给子弹、枪机和弹壳加入传感器及状态判定。
5. 实现抽壳钩、抛壳挺和弹匣供弹。
6. 增加慢动作、接触点显示和循环失败定位。

## 目录说明

```text
src/
├─ app/          应用入口、窗口和主循环
├─ assembly/     零件、连接点和装配图
├─ mechanism/    击发循环状态机
├─ physics/      Jolt 物理封装
└─ workbench/    工作台 UI

tests/           状态机测试
assets/          后续存放模型、贴图和枪械配置
```
