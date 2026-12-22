# 全身肌肉与屈肘预览

默认的 anatomy_geometry 输出 118 对肌肉代理体。用同一份 BodyRecipe 生成角色和内部几何，坐标以米为单位，运动输入和接触距离以毫米为单位。

- 上臂的肱二头肌长短头、肱肌、喙肱肌和肱三头肌三个头与肩部专项模型共用肌腹参数。全身模型采用每圈 24 点的截面，专项模型保留自己的离散方式。
- 原有 arm_flexor.L 控制名仍能调节 biceps_short.L，triceps.L 同时调节三个头。单头控制优先。右侧使用 .R。读取 OBJ 的程序应改用新的分头名称。
- 腹直肌有三条腱划。腹壁、颈部、竖脊肌、髋部和腿部使用骨架和骨面上的标志点。部分旧名称保留作简化肌腹，例如 quadriceps、hamstrings、gluteus 和 adductors。
- 面部、手和脚的静态外形已在角色基础网格中，新增肌腹只传递控制量的变化。眼轮匝肌和口轮匝肌使用上下弧段。手指和脚趾的肌腱是近似路径，尚无滑车和腱鞘动态模拟。

## 调用

```cpp
#include "avatelier/body_muscles.hpp"

using namespace avatelier;
BodyRecipe recipe;
auto skin = build_character(recipe);
auto parts = anatomy_geometry(recipe);
auto elbow = flex_elbow(skin, parts, Side::left, 90);
auto calf = solve_body_muscles(skin, parts, {{"soleus.R", {.65}},
                                              {"gastrocnemius.R", {.8}}});
```

flex_elbow 从伸直的绑定姿势生成 0° 到 110° 的单帧快照，以一个铰链和近似力臂计算肌腱位移。三条肘部肌腱的近端跟随相应肌腹，远端随前臂旋转。输出的 layers.skin 保留原绑定骨架，不能对相同顶点重复施加屈肘。

solve_body_muscles 接受一致的体表和内部几何。调用方可以为单个肌腹给出 0 到 1 的激活量和两个附着点的增量。固定姿势下，肌腹中段缩短，截面按轴向伸缩补偿。前后两端保持指定位置。普通肌腹按闭合截面划分四面体，使用有符号体积和接触平面联合修正。肩部六组共 42 个组件保留专项求解路径。可传入其已求解表面作为支撑，不要在普通激活表里重复驱动。

- muscles、bones、tendons 为快照几何。通用激活接口不重建被调用方移动的肌腱，需传入相应姿势的几何。
- layers.fat_inner 表示皮下脂肪内界面，fascia_slide_mm 是同一拓扑上的切向拖移。内外层共用切向位移，脂肪厚度控制法向扩散和衰减。体表更新会检查相对于输入网格的面朝向。
- mean_local_error 为被驱动肌腹的平均单元体积相对误差。max_volume_error 为最大整块肌肉体积相对误差。peak_contact_mm 为活动肌腹自由顶点相对原有骨骼及邻肌包络的新增穿入量。原始代理体可能重叠，非激活肌腹作为被动障碍物，不参与双向动力学。该统计不覆盖面与面之间的所有相交。

## 本地验证

```powershell
cmake -S . -B build/body-audit -DAVATELIER_WITH_EVENGINE=OFF -DBUILD_TESTING=ON
cmake --build build/body-audit --config Release --target ALL_BUILD
ctest --test-dir build/body-audit -C Release --output-on-failure
python tests/scripts/elbow_preview.py build/body-audit/Release/avatelier_elbow.exe build/elbow.gif
```

预览脚本需要 NumPy 和 Pillow。颜色显示相对屈肘蒙皮的法向位移，橙色外凸，蓝色内收，色标在正负 4 毫米处饱和。

## 四面体内部接触球

每个受驱动的普通肌腹在四面体内心放置一个探针。对面面积归一化后得到球心的四个重心权重，参考半径为三倍体积除以总表面积。参考形状来自本次输入的姿势。接触球对骨骼和其他肌肉分别计算有符号距离，保留各自初始间隙不足的部分。骨面接触比肌肉接触更硬。球间不直接配对，球和对方表面距离场接触，防止将同一肌腹内的相邻单元相互推开。

前两轮进行表面投影和局部体积修正，后十一轮同时优化内部球、表面接触、四面体体积及截面位移的二阶差分。体积低于参考值四分之一时加大压缩惩罚。附着端保持指定位置。

### 被动邻肌和斜方肌

MotionRig::muscles 开启被动响应。单独调用 solve_body_muscles 时可将第四个参数 passive_neighbors 设为 true，默认保持原有的单肌隔离行为。先预测主动收缩，若直接相邻的普通肌腹顶点比静止时额外穿入超过 0.05 毫米，则将该肌腹加入共同求解。被动肌腹没有主动缩短，具有回到初始形状的弹性约束。每轮根据同一份快照更新，保留两端附着。直接邻肌求解四轮后，再由被动肌腹检查第二圈邻肌，secondary_solids 记录第二圈数量。传播最多两圈。passive_solids 与 passive_spheres 记录参与的肌腹和单元数量，passive_displacement_mm 记录最终表面顶点最大位移。测试导出中的 passive 为单侧主动、另一侧被动。

MotionRig::geometry 先生成斜方肌的双层初始姿势，再把上、中、下束共用边合并。每侧两层共 850 个独立节点，三角柱按固定对角线分成 2304 个四面体。内外两层独立求解，目标包括静止有符号体积、抗塌缩、剪切、曲率和骨面间隙。保留上位肋骨后缘的支撑约束，避免薄骨两侧的法线切换。穿过骨面的三角形采用更密的接触球和面内采样，并为每对面与骨保留最深的局部接触平面。静止姿势直接复用初始网格。斜方肌没有单独的激活通道，在普通肌腹接触求解中作为已变形支撑。

avatelier_motion_audit --shoulder-faces 从输出网格独立重建双侧 4608 个斜方肌四面体。trap cells 行中 flips 为单元翻转数，min 为最小有符号体积比，mean 为单元绝对相对误差均值，band 为六束中最大的整体相对体积误差。这些数据独立于普通肌腹的统计。

interior_spheres 仅计受驱动的普通肌腹。bone_sphere_contacts 与 muscle_sphere_contacts 分别累计每轮开始时有正缺口的内部球数。peak_bone_sphere_mm 和 peak_muscle_sphere_mm 是最终相对参考间隙的最大缺口，不能当作肌肉表面穿入深度。peak_contact_mm 是表面顶点的最大新增穿入。mean_local_error 为各参与求解的普通肌腹四面体绝对相对体积误差的算术平均。

运行以下测试可导出自由收缩、两侧夹压和相邻双肌腹的表面节点。夹具使用六圈圆形截面、20.2 毫米板间距、0.7 激活量，两端各向内移动 7 毫米。结果用于比较形变，不代表真实人体材料的标定值。

```powershell
build/body-audit/Release/body_muscles_tests.exe build/pressure.csv
```


### 肌间筋膜滑动和分层传递

开启 passive_neighbors 后，普通实体肌腹在接触带内跟踪对侧肌肉局部材料点的位移。相对运动分解为法向挤压和切向滑移，切向阻力随载荷增加，并限制大滑移时的阻力。fascia_contacts 为求解过程中的接触采样次数，peak_fascia_slip_mm 为峰值相对滑移。斜方肌保留专用求解路径。

脂肪内面和皮肤分别使用 fascia_slide_mm 和 skin_slide_mm。脂肪受压后按邻域面积重新分配位移，切向运动随厚度和压缩量衰减。表面修正检查变化肌肉引起的新增顶点穿入和三角面相交，并对内外面翻转做回退。启用邻肌时增加一次反向加载，详见下节。

- 运行 body_muscles_tests rings.csv patch.csv 导出肌腹节点和表层网格。夹压对照保持收缩输入相同，初始脂肪厚度为 6 mm，夹板间距为 20.2 mm。
- 运行 avatelier_motion_audit --fascia overhead.mesh 并将标准输出保存为 CSV。22 个姿势分别激活左侧冈上肌 0.65、冈下肌 0.4、肱二头肌短头 0.7。每次以同姿势未激活状态为基准。rest_faces 与 loaded_faces 按皮肤三角面统计与本次变化肌肉的相交，new_faces 只计原先完全无相交的面。new_creases 统计相邻皮肤面法线夹角新跨过 90° 的边。新增相交面、急折或翻转使检查失败。急折统计不覆盖细小皱纹或全部自碰撞。
- overhead.mesh 每行 v 依次为皮肤坐标（米）、内外法向位移、内外切向位移向量、原厚度和当前厚度（后者均为毫米）。f 为从零开始的三角形索引。


### 初始间隙、反向加载与连续接触

开启被动邻肌且有活动实体时，先对同姿势、未激活的参与肌肉做局部间隙校准。沿平滑法线扫出相交面，尝试留出 0.65 mm 余量，最大移动 16 mm。按网格边长向外衰减。新增相交、急折或面积投影过小时回退相应连通区域。fit_mm 记录校准距离，inner_mm 和 outer_mm 仍为相对校准后表面的位移。校准不改写原始资产，也不改变无驱动的绑定姿势。

第一次分层求解后，从脂肪厚度损失估算反作用。12 mm 内向外运动的肌肉节点接收法向修正，单次上限 0.08 mm。随后重新投影体积、接触并求解外层。reaction_mm 记录体积投影前的峰值修正，单位为毫米。这里用位移近似压力响应，未标定真实压强，也未迭代至力平衡。

skin_impact 输入同拓扑的首尾皮肤和单块肌肉。三角形顶点线性插值，按端点凸包的分离轴排除安全区间，其余区间二分到帧长的 1/4096。返回最早可能接触的区间下界，无接触返回 2。允许保守误报。--fascia 按角度顺序检查相邻两帧任一端发生形变的肌肉。CSV 的 first_hit 为区间内时间比例，0 包括起点已接触，-1 表示没有候选或没有前帧。hit_muscle 为首个候选。在有历史记录的序列中，先修正再独立复测，剩余连续接触计入退出码。

引入跨帧求解前，22 组的 loaded_faces 累计由上一版 322 降至 144。组合抬臂 0° 到 110° 的 11 段未检出接触。110° 到 120° 的首次候选为 biceps_long.L，后续三段从已有接触开始。110° 的峰值校准量 15.88 mm 在 120° 回退至零，有外形跳变风险。该扫描不是全身所有肌肉的连续自碰撞检查。


### 跨帧表层接触

每段连续动作使用独立的 TissueHistory，按时间顺序逐帧传入。切换角色、跳帧、改变拓扑或开始另一段动作时重置。未传入历史时仍可独立求解单帧。首帧负责初始化，应从无穿插的姿势开始。

```cpp
TissueHistory history;
for (const MotionResult &frame : frames)
{
    auto result = rig.muscles(bind, frame, activation, &history);
    // result.layers.skin and result.layers.fat_inner contain the corrected surfaces.
}
```

以本帧独立求解为预测，检测上一帧到预测位置之间的运动。按相交三角面记录保守接触时间，用两面质心的剩余相对行程估算回退量。法向分量提供支撑，切向分量引导局部滑动。沿网格边传播位移并平均方向。两层共用同一修正以保持原有厚度，局部急折或面法线反转时收缩相邻面的位移差。每次重新分配后重新检测，最多修正十轮。单次响应目标上限为 48 mm，上一帧支撑的法向释放量按每次调用 3 mm 估算，随采样频率变化。这里没有回退骨架动作，也没有重新计算肌肉四面体受力。

- avatelier_motion_audit --fascia 检查六个独立姿势和 0° 至 150°、步长 10° 的组合抬臂。--fascia-cycle 从 100° 出发，步长 5°，抬到 150° 后返回 100°。
- predicted_hit 和 first_hit 分别是预测与最终路径的最早接触候选。transport_mm 是额外跨帧位移的最大长度，不代表脂肪厚度变化。程序中的 BodyMuscles::transport_mm 保存逐点向量。
- step_mm 为相邻帧逐顶点扣除基础姿势皮肤坐标后的位移向量之差的最大长度。independent_step_mm 用同一公式比较两次独立预测。predictor_step_mm 则比较上一帧最终结果和当前预测。指标使用世界坐标方向，包含局部旋转影响。
- 只对相邻帧任一端参与形变的肌肉与外层皮肤检查连续接触。未检查全身自碰撞、脂肪内面与所有肌肉的连续相交或细小皱纹。跨帧表层修正可能很大，仍须核对轮廓。

本次 10° 组合序列的 15 个区间和 5° 往返序列的 20 个区间均未检出残余接触或新增超过 90° 的急折。22 组累计相交面为 48，来自未提供历史的独立姿势。10° 序列的最大帧间变化由 15.82 mm 降至 11.31 mm，峰值移至 130° 到 140°。150° 时的额外修正达 41.53 mm。5° 往返序列的最大帧间变化从 15.84 mm 降至 9.00 mm，回到 100° 时与初始外形仍有最大 7.65 mm 差异。相同角度的上行与下行峰值未必发生在同一顶点，不能直接相减作为逐点误差。
