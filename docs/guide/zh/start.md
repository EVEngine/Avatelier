# 生成第一个人台 {#user_zh}

需要 CMake 3.24+ 和支持 C++20 的编译器。以下命令从仓库根目录运行，适用于 Windows Visual Studio 和 PowerShell 7.4+。

```powershell
cmake -S . -B build/core -DAVATELIER_WITH_EVENGINE=OFF -DCMAKE_BUILD_TYPE=Release
cmake --build build/core --config Release
ctest --test-dir build/core -C Release --output-on-failure
./build/core/Release/avatelier body 1750 420 960 800 980 > body.obj
./build/core/Release/avatelier_fit_example 800
```

使用 Ninja 或 Unix Makefiles 时，程序位于 build/core 下，路径中去掉 Release。
旧版 Windows PowerShell 请用 cmd 执行重定向，避免把 OBJ 写成 UTF-16。

五个参数顺序固定，单位均为毫米。全部省略时使用默认值。

| 参数 | 默认值 | 接受范围 |
| --- | ---: | ---: |
| 身高 | 1750 | 1400–2100 |
| 肩宽（不含上臂） | 420 | 320–540 |
| 胸围 | 960 | 700–1300 |
| 腰围 | 800 | 550–1250 |
| 臀围 | 980 | 750–1350 |

OBJ 以米为单位，Y 轴朝上，正 Z 朝前。导入后默认身高应为 1.75 米。
人台包含六个在关节处搭接的封闭网格，没有骨骼、UV 或手指。参数范围只约束输入，不保证任意组合都符合人体比例。

围度样例使用独立的方形测试环，范围为 600–1000 毫米，不读取 body.obj。
返回码 0 表示达到目标，1 表示未达到，2 表示参数错误。请求 1100 时最接近的值为 1000，残差为 −100 毫米。

## 左右臂控制

```sh
./build/core/Release/avatelier body --left-arm 1.15 1.05 16 4 6 > left.obj
```

基础五项尺寸可省略，或写在选项之前。左右分别用 --left-arm 和 --right-arm。每组依次指定上臂倍率、前臂倍率（均为 0.75–1.25），以及肌腹（0–20）、肘部筋腱（0–6）、脂肪（0–15）的外形增量，单位毫米。默认倍率 1，增量 0。

## 全身绑定姿态

```powershell
./build/core/Release/avatelier body --legs 1.10 1.05 > long-legs.obj
./build/core/Release/avatelier body --legs 1.10 1.05 --skeleton > skeleton.json
```

--legs 的两项分别控制双侧大腿、小腿的纵向跨度，范围均为 0.85–1.15。固定踝高、肩高和总身高，躯干相应缩放。
--skeleton 将标准输出切换为 25 个关节的 JSON。父索引从 0 开始，根节点 pelvis 的父索引为 −1。local 是相对父节点的平移，world 是模型空间位置，单位毫米。OBJ 单位为米，两者对齐时需换算。左右分别以 .L 和 .R 结尾。当前不含蒙皮权重。

## 内部几何预览

```powershell
./build/core/Release/avatelier body --left-arm 1.15 1.05 16 4 6 --layer anatomy > anatomy.obj
```

--layer 支持 [bones（228 个显示部件）和 collision（260 个原碰撞部件）](docs/design/studies/display-bones.md)、muscles（244 个肌肉代理体）、tendons（80 个肌腱、腱划或韧带代理体）和 anatomy（显示骨架、肌肉与肌腱合并）。不指定时仍生成外表面，不能和 --skeleton 同时使用。OBJ 的 o 行标记部件名，g 行标记组织层，单位米。使用相同参数分别导出外表面和内部几何即可叠放检查。

[股骨模型](docs/design/studies/femur.md)采用 DBCLS 的 BodyParts3D 数据，按 CC BY-SA 2.1 日本许可改编。用 --layer anatomy --legs 1.15 1 测试大腿加长，第一项控制髋膝高度差，第二项控制小腿。股骨头、股骨颈、大转子和内外侧髁已并入 femur.L 和 femur.R。每侧 17 个肌肉端点随骨面变形。

[骨盆、胫骨和腓骨](docs/design/studies/leg-bones.md)采用同一来源及许可。每侧髋骨合并为 hip_bone.L 或 hip_bone.R，骶骨单独导出。用 --layer bones --legs 0.85 1.15 可查看短大腿、长小腿。leg_joint_geometry 返回单侧髋骨、股骨、胫骨、腓骨和髌骨的屈曲姿势。leg_fit_tests --csv 可以导出不同腿长和角度的骨面间距，增加 --fine 可将采样步长从 5° 调到 1°。皮肤检查仅覆盖站姿。

查看骨形用 --layer bones。--skeleton 只列出动画控制关节。碰撞层单列部分骨突和骨端，显示层将它们并入对应骨骼。两层均包含软骨，不能直接换算成人体骨数。颈椎 C1–C7、胸椎 T1–T12 和腰椎 L1–L5 逐节生成，骶骨和尾骨分别建模。每手有 8 块腕骨、5 块掌骨和 14 块指骨，每足有 7 块跗骨、5 块跖骨和 14 块趾骨。指趾骨随手足尺寸变化，关闭可选指趾关节也能导出。头骨采用 [BodyParts3D 分件模型](docs/design/studies/skull.md)，由 DBCLS 提供，按 CC BY-SA 2.1 日本许可改编。用 --layer bones --jaw 1 可查看下颌与下牙一起张开的状态。

每个代理体独立闭合，允许部件间重叠。胸廓包含胸椎、棘突、肋骨、肋软骨和分段胸骨。骨盆包含骶骨、左右髂骨、髂嵴、坐骨、耻骨及髋臼缘。前臂和小腿均为双骨。连续体表仍使用平滑的胸廓与骨盆包络。静态导出不执行组织接触求解。肌肉组件包含分头和分束，数量不代表独立解剖肌肉的数目。模型不能用于医学测量。

## 连续蒙皮角色

使用 --surface 输出连续 OBJ，或用 --glb 写入带 25 关节和逆绑定矩阵的 GLB。肌肉倍率为 0.5–1.6，脂肪增量为 0–25 毫米。部件名可查 anatomy 导出的对象行。三围为约束目标，增脂会在保持三围时改变局部轮廓。

```sh
avatelier body --surface > skin.obj
avatelier body --muscle vastus_lateralis.L 1.2 --fat abdomen 8 --glb character.glb
```

### 肩胸肌束

胸大肌 pectoralis（clavicular、sternal、costal）、斜方肌 trapezius（upper、middle、lower）、背阔肌 latissimus（thoracic、iliac、costal）、三角肌 deltoid（anterior、lateral、posterior）均可分束调整。整组名称保留为控制参数。OBJ 使用分束名称，读取旧对象名的工具应改用新名称。

`--muscle deltoid.L 1.3 --muscle deltoid_posterior.L 0.9` 将左三角肌前束和中束设为 1.3，后束单独设为 0.9。各束从当前骨面取起止点，增厚不改变附着点。背阔肌和斜方肌下束使用静态肋面绕行，其他接触尚未求解。

每侧包含一块大圆肌和八束前锯肌，分别对应第 1 至 8 肋。可使用 `--muscle teres_major.L 1.2 --muscle serratus_anterior.L 1.1 --muscle serratus_anterior_rib6.L 0.9`，单束倍率优先于整组倍率。背阔肌在绑定姿态下还会参考这两组肌肉后侧的采样点。

胸大肌、背阔肌和斜方肌各由三个闭合薄片组成。相邻薄片分别保存同位置的边界顶点，方便逐束显示。骨面锚点之间的附着线为插值近似，肌肉厚度由纤维方向位置、横向位置和倍率控制。背部通过静态肋骨和肩胛骨采样绕行。体表按薄片面积及厚度采样。三角肌仍使用分束放样，当前没有动态组织接触。

### 骨肌轮廓

使用 `avatelier body --definition 1 --glb character.glb` 调整体表。该参数仅适用于 --surface 和 --glb，范围为 0 到 1.5，默认 1。0 关闭附加轮廓，保留原有肌肉与脂肪场。肩胛、髌骨等标志点决定作用区域，局部脂肪减弱起伏，最后再校正三围。仅在绑定姿态计算。

### 分区脂肪和结构检查

脂肪参数是毫米级的造型增益，范围 0–25。base 默认按身高缩放，1750 毫米身高取 5。设为 0 可关闭基础增量。全身区域包括 abdomen、upper_abdomen、lower_abdomen、flanks、hips、back、chest。arm、thigh、calf、glute、inner_thigh、outer_thigh 需加 .L 或 .R。叠加后平滑限幅。脂肪图显示避碰和三围校正前的位移场，不代表实测组织厚度。

在仓库根目录运行下列命令。调试图依赖 Node.js 和可选的 `\@napi-rs/canvas`，输出 PNG、带顶点色的 OBJ 及可离线查看的 bones.html。图例按角色自身左右标注。肌肉和骨骼代理体可重叠，只有已有的建模部件。

```sh
npm install --prefix build/atlas @napi-rs/canvas@1.2.1
```

PowerShell 7 示例，先把 avatelier 加入 PATH。

```powershell
$env:NODE_PATH = "$PWD/build/atlas/node_modules"
avatelier body --layer anatomy > build/internal.obj
avatelier body --fat lower_abdomen 18 --fat-map > build/map.obj
node tests/scripts/atlas.cjs build/internal.obj muscles build/muscles 2
node tests/scripts/atlas.cjs build/internal.obj bones build/bones 2 build/muscles.json
node tests/scripts/atlas.cjs build/map.obj fat build/fat 2
```

肋骨截面沿弧线扭转，髂翼使用弯曲截面。肩胛骨板按静止姿态的后侧肋面调整，未模拟运动中的滑移。骨骼图按系列合并图例，离线查看器仍能单选每个部件。以下局部视图分别显示胸廓、骨盆和左肩带。

```powershell
node tests/scripts/atlas.cjs build/internal.obj thorax build/thorax 2
node tests/scripts/atlas.cjs build/internal.obj pelvis build/pelvis 2
node tests/scripts/atlas.cjs build/internal.obj scapula build/scapula 2
```
