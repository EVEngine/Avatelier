# 胸部与臀部重力弹性块

示例采用 female_recipe()。构建后运行 avatelier_gravity，标准输出为各段末帧 CSV。提供一个已有目录下的文件前缀即可额外导出 6 个 GLB 快照和逐帧 CSV。

```powershell
cmake --build build/body-audit --config Release --target avatelier_gravity
build/body-audit/Release/avatelier_gravity.exe build/gravity
```

每个角色保留一个 GravityTissue 实例。普通蒙皮接口保留原有行为。以下调用先做重力变形，再做肌肉、脂肪和跨帧接触求解。

```cpp
#include "avatelier/gravity_tissue.hpp"
using namespace avatelier;
auto recipe = female_recipe();
auto bind = build_character(recipe);
MotionRig rig(recipe);
GravityTissue tissue(bind);
TissueHistory history;
MotionRequest request;
request.pose = {{"spine.pitch",55}};
auto pose = rig.solve(request);
auto layers = tissue.muscles(rig,pose,{{"biceps_short.L",.35}},1./60,&history);
// layers.layers.skin 为当前帧外表面。
```

单独模拟时每帧改用 tissue.step(rig,pose,dt)，直接得到 Character。两种接口每帧二选一。切换镜头需要清除动力学历史时调用 tissue.reset() 并清空 history。世界加速度用 mm/s² 表示，默认沿负 Y。内部分步不超过 1/120 秒，单次输入最长一秒。

四个独立的局部体积网格分别跟随 chest 和 pelvis 的姿势坐标系。每个弹性块为 5×5×4 节点，深面 25 点固定，288 个四面体交替使用体对角线。按角色地标、表面采样和脂肪厚度建立代理体。以单位自由节点质量、边长约束、带符号体积约束和速度阻尼模拟。顶层位移双线性映射到原皮肤并在边界渐弱。胸部阻尼和边刚度低于臀部。参数用于动画，未经人体组织测量标定。

测试每段 48 帧，60 Hz。零重力、站立、脊柱前倾 55°、骨盆俯仰 −90°、骨盆侧转 90°、回正并关闭重力。姿势直接切换，内部状态连续。GLB 为各段末帧的技术模型。CSV 中 vertices 是受影响皮肤顶点数，dx_mm、dy_mm、dz_mm 是相对同姿势普通蒙皮的区域加权平均位移。volume_error 是各块整体相对体积误差，min_ratio 与 max_ratio 为局部体积比范围（包含 1）。

目前只计算重力在局部坐标系中的分量，未加入床椅支撑、块间接触、躯干加速度与角速度引起的惯性力。后续接触求解不会反向加载四个代理体。GLB 验证的是重力单独作用，组合求解另有一组站立激活测试。

## Studio 实时重力与 MCP

打开 build/studio/studio.exe，选择女性角色和皮肤层。左侧「显示接触」旁的「重力」按钮与 MCP 共享同一状态。女性默认启用，男性、手部特写和骨骼或肌肉展示层不执行该表层模拟。动作播放使用当前骨骼姿势。切换角色、重建体型时重新绑定。设置仅在当前进程中有效。

Studio 使用当前角色形变后的接触节点、胸廓和骨盆姿势矩阵。节点分区和厚度按工作台模板及身高估算，胸部、臀部基准厚度分别为 30、20 mm。体积求解结果进入接触和表面发布流程，随后使用原有渲染网格。节点统计是参与映射的接触节点数量。mesh_peak_mm 为插值到当前显示网格的重力位移最大长度，不包括关节运动和其他接触位移。

工具 `avatelier_simulate_gravity` 由 `avatelier mcp` 直接提供。客户端通过标准输入输出交换逐行 JSON-RPC。操作仅影响运行中的工作台，不启动独立模拟程序或导出 GLB。每次调用等待工作台更新显示网格并回报。绘制服装、手部特写或窗口暂停时，请先返回身体视口。

| 参数示例 | 功能 |
| --- | --- |
| `{"action":"status"}` | 查询当前角色、启用状态、实际显示状态、帧数、重力向量和四块组织统计 |
| `{"action":"enable","select_female":true}` | 切换到女性皮肤视图并开启标准重力 |
| `{"action":"enable","gravity":[0,0,0]}` | 保留动力学历史，观察卸载回弹 |
| `{"action":"reset"}` | 清空弹性状态并恢复标准重力向量，保留开关 |
| `{"action":"disable"}` | 关闭并清空弹性状态 |

不指定 select_female 不会切换角色。gravity 为世界坐标 XYZ 加速度，单位 mm/s²，默认 [0,-9810,0]。enabled 表示开关，active 表示当前显示的网格正在应用弹性块。服务默认读取 build/studio，也可以在启动服务前将 AVATELIER_STUDIO 设为工作台目录。每个目录使用一个工作台实例，命令经本地文件传送，10 秒未受理即过期。

用 `cmake -S . -B build -DAVATELIER_STUDIO=ON` 配置后，执行 `cmake --build build --config Release --target studio`。从仓库根目录运行以下测试。第二条会改变当前视图、切换重力，最后保留女性角色及标准重力。

```powershell
python tests/scripts/mcp_stdio.py build/core/Release/avatelier.exe
python tests/scripts/mcp_stdio.py build/core/Release/avatelier.exe --studio
```
