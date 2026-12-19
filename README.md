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

## 当前键盘原型

第一版只验证循环，不模拟真实枪械细节：

- `R`：切换“子弹已进入枪膛”
- `B`：切换“枪机推到位”
- `L`：切换“枪机已闭锁”
- `H`：切换“击锤已待击”
- `T`：按住表示扣动扳机
- `U`：切换“枪机已开锁”
- `X`：切换“弹壳已抽出”
- `E`：切换“弹壳已抛出”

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
