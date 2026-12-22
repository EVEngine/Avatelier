# 服装设计语言 · Pattern 1 {#garment_guide}

## 编写与检查

`avatelier garment` 读取 UTF-8 无 BOM 文本。每行一条指令，井号后为注释。名称由英文字母、数字和下划线组成，区分大小写，最长 64 个字符。几何输入采用整数毫米。下面是腰围 800 mm、松量 20 mm 的腰带，两片净宽各 410 mm。

```text
pattern 1
step 10
panel front 410 80 0 980 130 front
panel back 410 80 0 980 -130 back
edge fl front 0 0 0 80
edge bl back 0 0 0 80
edge fr front 410 0 410 80
edge br back 410 0 410 80
sew fl bl
sew fr br
pin fl
pin fr
```

```sh
avatelier garment data/patterns/vest.ava --check
avatelier garment data/patterns/vest.ava --obj > vest.obj
avatelier garment data/patterns/vest.ava --cloth > vest.cloth.json
```

Agent 可以把文件名换为 `-`，从标准输入提供源码。默认检查输出 JSON。错误返回 2，标准错误包含行号和原因，整体验证错误定位到文件末尾。成功只代表编译完成。检查最大相对边长偏差、固定点数、缝线粒子和渲染结果后再决定是否采用。

## 指令

顺序为版本、步长、裁片及裁剪、边与约束。引用对象必须先定义。局部平面原点在左下角，两个面的局部 X 都朝世界正 X，Y 向上。

| 语法 | 作用 |
| --- | --- |
| `step mm` | 网格间距 2 至 1000。裁片尺寸及局部坐标必须是其整数倍。 |
| `panel id w h cx y z front` | 宽、高、世界中心线 X、底边 Y、前片中心初始深度 Z。前片 Z 为正，后片用 back 和负 Z。 |
| `cut id x y w h` | 从局部左下角移除矩形，可组合出领口和袖窿。 |
| `taper id y` | 从指定高度起逐渐展开弧面、减小深度，用于肩缝过渡。 |
| `edge name id x0 y0 x1 y1` | 命名一段连续的水平或垂直边界，含两端点。 |
| `sew a b` | 首端对首端、末端对末端，要求等长且边界绕向相反。前后片同侧通常同向书写。不允许重复缝合。 |
| `pin edgeName` | 将整段固定在缝合后的初始位置，作用于共享粒子。 |
| `anchor id x y X Y Z` | 将任意网格点固定到世界坐标，优先于 pin。共享点的显式目标必须一致。 |

未缝边保持开放。用子线段划定局部约束，例如仅缝合腋窝以下。固定为硬约束，无需指定粒子编号。每个程序上限为 256 KiB、裁剪前 30000 格、命名边累计 180000 个采样点。单个表达式限 1024 字符，结果绝对值不超过 100000。

## 连袖上衣和开衩

[完整示例](https://github.com/EVEngine/Avatelier/blob/main/data/patterns/side_slit.ava) 先缝左右肩，再从开衩顶部沿侧缝绕过腋下，一直缝到袖口。

```text
path leftF front 140 0 140 400 0 400
path leftB back 0 400 140 400 140 0
slice fl leftF 80 540
slice bl leftB 0 460
sew fl bl auto
```

- `path 名称 裁片 x0 y0 x1 y1 x2 y2 ...` 沿裁片边界依次连接各点。每段水平或垂直，不能折返、自交或闭合。
- `slice 名称 原边 起点 终点` 按设计网格上的累计行程截取边段，单位毫米。允许反向截取，可供 sew、pin、support 使用。
- `sew a b auto` 仅在边界绕向相同时翻转第二条边的副本。原命名边保持不变，曲线变形后仍须逐段等长。

前片从下摆起走 400 mm，再沿袖底走 140 mm。后片从袖口起走。各取 460 mm 后缝合，保留下摆 80 mm 开衩。要改成 100 mm 开衩，将前片区间改为 100 到 540，后片改为 0 到 440。

```sh
avatelier garment data/patterns/side_slit.ava --sewing > side_slit.svg
avatelier garment data/patterns/side_slit.ava --obj > side_slit.obj
```

SVG 是毫米单位的 1:1 净样。按编号顺序将同色同号的起点对齐，空心圆为配对标记。深色边保持开放，玫红线为省道。图例长度按展开裁片计算，每道缝只计一次。打印时关闭页面缩放，先核对 100 mm 校准线。裁剪前须另加缝份、袖口和下摆折边量。

## Agent reference

Use the commands above with a file or stdin. Coordinates are integer millimetres on a shared grid. Declare rectangular panels, subtract rectangles, then name axis-aligned boundary spans. Name the two sides of each seam in corresponding point order. The oriented boundaries must oppose one another. A seam welds particles permanently while OBJ keeps separate local UV indices. Unsewn spans remain open. Pin a named span in its assembled position or anchor a local grid point to explicit world XYZ. Conflicting anchors are errors.

The default report lists zero-based particle IDs for pins and seam chains. The maximum absolute strain measures the worst relative edge length change from flat triangles. The static projection relaxes stretch, shear and bending. Body contact and sizing are opt-in. Static fitting omits gravity, self-contact and seam allowance. It does not guarantee a wearable fit.

OBJ vertices use metres. Texture coordinates are local flat metres. The cloth output uses the EVEngine eve.cloth-model version 1 schema and inverse mass zero for fixed particles. Load with ClothModel::fromJson. The engine derives rest lengths from assembled coordinates. Flat pattern lengths remain the design reference and may differ from the assembled model.


## 曲线与双尖省 · Curves and waist darts

```text
pattern 1
step 20
panel front 520 620 0 901 137 front
taper front 320
curve front top 100 420 160 160 0
curve front left 320 620 116 88 80
curve front right 320 620 116 88 80
dart front 160 20 160 320 30
dart front 360 20 160 320 30
```

在 edge 和 anchor 之前定义，坐标使用变形前的网格，单位毫米。完整的四省背心见 data/patterns/adaptive.ava。

- `curve panel side start end c1 c2 finish` 沿 top、bottom 从左向右，沿 left、right 从下向上。起止位置必须对齐网格，跨度至少两格。四个三次贝塞尔控制点的内缩量分别为 0、c1、c2、finish。控制点沿区间等距离分布。正数向内，负数向外。只有区间到达整条边末端时才允许非零 finish。每边区间不可重叠。上下边先调整 Y，再按新的 Y 调整 X。指定 taper 时顶边变形只在其上方展开。曲线由网格采样，非任意方向的自由路径。缝合时须逐段等长。
- `dart panel x lower waist upper intake` 在指定列定义纵向双尖省，前三个高度严格递增。intake 为腰线处两条省边总间距，必须大于零且小于两倍步长。每排按比例向两端缩减。相邻省道至少相隔两列，不允许穿过裁剪缺口。OBJ 的平面坐标保留两条省边，成衣共用一条顶点链。报告中的 darts 给出每条省道的裁片、收量和粒子编号。当前模拟几何收量，不生成折叠布层、缝份或针脚。

从边界起点开始的曲线可以在末尾加 `from 起始内缩量`。例如 `curve skirtF left 0 540 -108 -42 0 from -180` 让前裙片左侧下摆向外放宽 180 毫米，腰线宽度保持不变。

Use curve for a cubic inward offset sampled on a named panel side. Parameters are grid start and end, two control offsets and the final offset. When the interval begins at zero, append `from offset` to change the starting offset from its default of zero. In data/patterns/dress.ava the line `curve skirtF left 0 540 -108 -42 0 from -180` adds 180 mm to the left hem and preserves the waist width. Use dart for a vertical double-ended intake with a shared seam in 3D and two distinct legs in flat coordinates. Its arguments are panel, column X, lower tip Y, waist Y, upper tip Y and total intake in millimetres. These commands edit the design grid before sewing.


## 人体测量与静态试穿

```sh
avatelier garment data/patterns/adaptive.ava --body 1750 420 960 800 980
avatelier garment data/patterns/adaptive.ava --body 1750 420 960 800 980 --obj > vest.obj
avatelier body 1750 420 960 800 980 --surface > body.obj
```

命令行参数依次为身高、肩宽、胸围、腰围和臀围，单位毫米。省略 --body 时使用默认角色。两个 OBJ 文件使用同一世界坐标系，单位米，导入时保持原点和缩放一致。C++ 调用 compile_pattern 时也可传入 BodyRecipe。

```text
pattern 1
step 20
fit 5
let ease = 40
let half = up((max(body.chest, max(body.hip, body.waist)) + ease) / 4)
let width = 2 * half
```

- `body.height` 和 `body.shoulder` 为角色输入。胸腰臀 `body.chest`、`body.waist`、`body.hip` 通过生成的角色体表截面测量。骨架高度包括 `body.pelvis_y`、`body.lumbar_y`、`body.chest_y`、`body.upper_chest_y`、`body.neck_y`。
- 在 step 之后、edge 或 anchor 之前用 `let 名称 = 表达式` 声明变量。表达式支持十进制、括号、负号、加减乘除、min、max、round、snap（就近网格）和 up（向上网格）。变量不可重定义。let 可包含空格，其他命令中的每个数值表达式须写为一个连续参数，结果必须为整数毫米。局部尺寸还须满足步长。
- `fit 5` 以 5 mm 为目标间距，启用静态体表接触投影，范围 0 至 50 mm。目标作用在可移动粒子上，不保证所有面片达到此间距。
- `support 边名` 在 fit 模式下沿世界 Y 轴寻找肩面，将边固定到肩面上方。请用于肩缝，避开颈部。未命中时返回错误。
- 报告的 values 包含测量及公式结果。sample_count 统计顶点、唯一边中点和面心。inside_samples 统计局部法线估算在体内的点数，min_gap_mm 为最小有符号间距。max_abs_strain 同时包含拉长和压缩。默认静态试穿不含重力和摩擦，动态模式见下文。

## Body-driven fitting

Pass height, shoulder span, chest, waist and hip in mm using --body. The body namespace exposes the two dimension inputs, measured chest, waist and hip girths, and skeleton landmark heights. Declare variables with let after step. Use arithmetic, parentheses, min, max, round, snap (nearest grid) and up (grid ceiling). Only let accepts spaces within expressions. Use fit to specify a target offset in mm and support to bind a named shoulder seam to the mesh. The static solver projects free particles toward the outside of the bind mesh. The report samples vertices, edge midpoints and face centres; a zero inside count is not a continuous collision guarantee.



## 动态布料 · CPU simulation

在 step 之后、edge 之前可写一条 `fabric cotton`。预设名称为 cotton、denim、silk 和 stretch。也可以按下表列顺序写 `fabric custom 165 1650 280 38 2.1 0.42 0.85`。每个参数可使用已定义的表达式。

| 预设 | 面密度 g/m² | 拉伸 N/m | 剪切 N/m | 抗弯等效弹簧 N/m | 阻尼 1/s | 摩擦 | 风阻 |
|---|---:|---:|---:|---:|---:|---:|---:|
| cotton | 165 | 1650 | 280 | 38 | 2.1 | 0.42 | 0.85 |
| denim | 390 | 5000 | 1200 | 520 | 3.8 | 0.56 | 0.78 |
| silk | 65 | 950 | 65 | 2 | 1.25 | 0.18 | 0.94 |
| stretch | 215 | 22 | 9 | 3 | 3.1 | 0.50 | 0.73 |

这些参数用于比较 20 mm 网格的动态表现，未经实物标定。动态模拟默认使用相邻三角面二面角约束和布料自碰撞。当前不区分经纬向，不计算空气遮挡或人体运动。人体为静止绑定姿态，使用 fit 启用体表接触。

```sh
avatelier garment data/patterns/adaptive.ava --fabric cotton --simulate 96 --wind 4.5 --frames > cotton.jsonl
avatelier garment data/patterns/adaptive.ava --fabric denim --simulate 96 --wind 4.5 --frames > denim.jsonl
avatelier garment data/patterns/adaptive.ava --fabric silk --simulate 96 --wind 4.5 --frames > silk.jsonl
avatelier garment data/patterns/adaptive.ava --fabric stretch --simulate 96 --wind 4.5 --frames > stretch.jsonl
```

--fabric 覆盖纸样预设。--simulate 接受 1 至 1440 帧，输出频率 24 Hz，内部时间步 1/240 s，每步投影 18 次。重力为 9.81 m/s²。--wind 指定沿 Z 轴的阵风峰值，范围 -10 至 10 m/s，默认零。第 1 至 2.5 秒施加正弦平方脉冲。--frames 每行一个 JSON 对象，包含初始帧及后续帧，positions_mm 按 OBJ 顶点顺序展开。hem_y_mm 和 hem_z_mm 取初始最低点以上 12 mm 内所有顶点的平均位置。max_abs_strain 为拉伸和剪切弹簧相对纸样的最大绝对边长偏差。--check 返回末帧指标，--obj 和 --cloth 保存最后一帧几何。EVEngine ClothModel 从导出形状重新计算静止长度，不携带当前速度或动态面料参数。

The standalone XPBD solver uses flat rest lengths, area-weighted mass, gravity, steering by a two-sided pressure pulse and frictional contact with a static character. Presets are illustrative. Use --frames for a JSON Lines stream including frame zero. Mesh topology stays fixed. The engine export is a geometry snapshot, not a simulation checkpoint.


## Accordion skirt

Run the standard cotton example with a 4.5 m/s peak gust.

    avatelier garment data/patterns/pleated.ava --simulate 96 --wind 4.5 --frames > skirt.jsonl

The final instruction creates one closed panel with a fixed waist. It replaces
the explicit panel and seam declarations. Use fit before this instruction for
mannequin collision. The last field sets the crease response independently of
fabric. Compare 0, 1 and 8 with the same starting geometry.

    pleated_skirt name count drop waist_y inner_rx inner_rz depth flare_percent crease_nmm

Count is 6 to 64 mountain/valley pairs. Drop spans 2 to 200 grid steps.
The inner waist ellipse has radii of 50 to 600 mm. The raised folds add 1 mm
to half the smaller radius to both axes. Flare scales the hem to 105 to 250
percent of the waist. The unfolded conical sector must fit within one turn.
The waist height and dimensions are millimetres. Check clearance on other
bodies because the pinned waist does not adjust during simulation.

Each vertical edge stores a signed rest angle from the folded geometry before
body projection. XPBD uses a per-segment rotational stiffness of 0 to 1000
N mm/rad. Zero disables the hinges. Changing resolution changes the response.
Self-contact is enabled by default during dynamic simulation.
The OBJ and engine cloth exports capture geometry only. Replay the pattern in
Avatelier to retain the crease constraints.

## Self-contact and distributed bending

Dynamic simulation enables both by default. Each 1/240 s step uses a sweep
of triangle bounds, discards pairs sharing a particle and finds vertex-face
and edge-edge contacts within twice the separation distance. The solver
projects mass-weighted unilateral constraints along the previous contact
normal. The default 3.5 mm separation is a numerical shell for the example
grid. Set SimulationOptions::separation_mm to zero to disable it. This
discrete model has no cloth-cloth friction, continuous collision detection
or guaranteed recovery from existing intersections. It can miss fast motion.
Use a shell smaller than local mesh spacing.

Ordinary interior edges use signed dihedral constraints targeting flat
panels. Authored pleat edges still use their own stiffness, including zero
for free hinges. The reference conversion is 0.008 times the fabric bend
coefficient in N mm/rad at a 20 mm grid. This heuristic is not calibrated
across mesh resolutions. The two-hop springs remain in static assembly.
Set SimulationOptions::continuous_bending to false for the legacy dynamic
spring approximation.

For the unpressed control, copy data/patterns/pleated.ava to free.ava and set
the last number to 0. Repeat at 1 and 8 for light and firm creases.

    avatelier garment free.ava --simulate 96 --wind 4.5 --frames --legacy-bend --no-self-contact > before.jsonl
    avatelier garment free.ava --simulate 96 --wind 4.5 --frames --no-self-contact > bend.jsonl
    avatelier garment free.ava --simulate 96 --wind 4.5 --frames > after.jsonl

The contact_projections field counts cumulative solver corrections across
iterations. It does not count intersecting triangles. Measure intersections
separately from positions_mm using the OBJ topology.


## Moving body and waistband

Use data/patterns/belted.ava for the 24-pleat skirt with a separate waistband.
Declare waistband 40 before pleated_skirt to add a closed rectangular panel
40 mm tall. Specify one to eight rows aligned to the grid, up to 120 mm.
The lower edge shares a seam with the skirt and retains separate UVs.
Only the top edge is kinematic. The band uses the skirt fabric and fold settings.

    avatelier garment data/patterns/belted.ava --simulate 96 --motion walk --frames > walk.jsonl

Choose walk (in place), turn (90 degrees), spin (360 degrees) or squat.
The four-second procedural tests use skin weights to pose the bind mesh,
refit collision bounds every substep and transfer tangential surface movement.
The waist follows the lumbar centre at the band height with 35 percent of its
pitch. The clips use an approximate grounded pose without foot locking.
Motion requires fit and a pleated skirt. Omit --motion for static-body tests.

Moving frame streams include body_mm in character vertex order and yaw_rad
in addition to garment positions_mm. Each stream includes frame zero.
A stitched waistband cannot detach and its top edge cannot slip freely.
Large local strains may occur during squats. Inspect max_abs_strain before use.

## Elastic waistband and woven pleats

Use data/patterns/flex.ava and data/patterns/belted.ava for paired motion tests.

    avatelier garment data/patterns/flex.ava --motion squat --simulate 96 --frames > squat.jsonl

Before pleated_skirt, add weave 380 145 92 and elastic 120 35.
The weave fields are warp and weft stiffness percentages (10 to 1000)
and maximum reversible crease softening (0 to 100 percent).
Warp runs along the pleats. Weft crosses them. The shear preset is unchanged.
Crease stiffness falls smoothly between 1 and 7 percent local tensile strain,
using the previous substep. Ordinary bending retains the fabric value.
The woven solver also projects excess extension above 10 percent on yarns
and 15 percent on diagonals. Later contacts can exceed these targets.

Elastic requires waistband. Its first value sets the per-vertex waist
attachment stiffness in N/m (1 to 5000). Its second sets circumferential
stiffness as a percentage of base stretch (5 to 100). The reported pins
remain bind anchors for static assembly. They move against compliant
attachments during dynamics. Elastic bands enable additional midpoint
body contact. Either opt-in feature uses 480 Hz instead of 240 Hz.
The presets are illustrative and resolution-dependent.

The four-second actions include fast-spin (one revolution in 1.05 s),
sit (sit and stand with a rounded bench), squat and raise (one knee).
The bench is an analytic support for cloth, spanning the body width.
Body poses are scripted, with no balance or friction model for the seat.
The standard height uses a 395 mm seat top plus 3 mm garment clearance.
The reported max_abs_strain includes compression and both shear diagonals.
Compare the whole configuration, including timestep, when evaluating a run.


## Pleated skirt ease and motion fitting

Place **ease 16 16 16** before pleated_skirt. The first two integers add
front and back drop in mm, tapering with cosine squared to zero at the sides.
Each is limited to 60 mm or 12 percent of the nominal drop, whichever is
smaller. The third adds 0 to 45 percentage points to the hem scale, up to
250 percent total. The cut grows in the flat pattern. The waist, seam
connectivity and material values stay fixed. More cloth increases mass.

Check other actions with the garment executable. For example

    avatelier garment data/patterns/optimized.ava --motion fast-spin --simulate 96 --frames > spin.jsonl
    avatelier garment data/patterns/optimized.ava --motion raise --simulate 96 --frames > raise.jsonl

## Joint grading for four body recipes

Use the same data/patterns/graded.ava for all sizes. The fixed-allowance
control is data/patterns/optimized.ava. The --body arguments are in mm.

| Recipe | Height | Shoulder | Chest | Waist | Hip |
| --- | ---: | ---: | ---: | ---: | ---: |
| Petite | 1550 | 360 | 810 | 635 | 855 |
| Standard | 1750 | 420 | 960 | 800 | 980 |
| Athletic | 1880 | 500 | 1130 | 860 | 1020 |
| Full | 1660 | 440 | 1090 | 1030 | 1180 |

    avatelier garment data/patterns/graded.ava --body 1550 360 810 635 855 --motion sit --simulate 96 --frames > sit.jsonl

Repeat the same pattern with each recipe's `--body` measurements.
The pattern expressions interpolate front and back drop, added sweep
and extra waist clearance versus the measured waist/hip ratio. The extra
girth is a drafting input for the ellipse radii, not a new body measurement.
The skirt length still scales with height. Values clamp at the end knots.
Intermediate ratios are interpolations and require validation on new bodies.
The allowance for a narrow waist can make the waistband loose. The test
uses elastic attachments and cannot certify real-world retention.

Measure sit, squat, raise and fast-spin separately. Heat values are
fractional length changes. Check the maximum over time separately from
the value displayed at one video frame. Body contact and clearance need
independent validation. Coplanar overlap and tunnelling can escape a
discrete segment-triangle test.



## 在立体网格和裁片上绘制

绘制在 Studio 的「服装搭配」→「服装绘制」里完成。输入需为 UTF-8 三角形 OBJ，每片一个 g 组，面角使用正索引 v/vt，vt 是裁片局部坐标。打包时按组顺序等比例排列裁片，保留缝线两侧独立的 UV。任意已有 UV 的模型会重新排版，原贴图可能不再匹配。

## EVEngine Studio 绘制

在 Studio 构建中使用 `cmake/StudioRuntime.cmake` 注册原生模块。将更新后的 studio.exe、`apps/studio/main.nut` 和服装资源放在同一 Studio 运行目录，保留原有男女模型、字体、config.nut 和 load.nut。以下示例用 PowerShell 7，打包工具依赖 NumPy 和 Pillow。

```powershell
build/core/Release/avatelier.exe garment data/patterns/vest.ava --obj > build/vest-paint.obj
python tools/garment/pack_garment.py build/vest-paint.obj build/studio
```

打包生成 garment.bin 和配套的 garment.obj，后者保留原始空间尺寸和重排后的 UV。每个运行目录对应一套服装，请在更换服装前另存旧的 garment.png 与 OBJ。

1. 进入「服装搭配」→「服装绘制」。左边直接在衣服上画，拖动下方旋转条查看背面。右边直接在裁片上画。两个视图共享一张 1024² 贴图。
2. 选择色块、硬圆或柔圆。大小以贴图像素计，硬度、不透明度、流量以百分比计。间距是笔尖直径的百分比。流量逐次叠加，不透明度限制同一笔的最大覆盖率。白色橡皮用白色覆盖。每次按下开始新笔划，可撤销或重做最多 16 笔。
3. 保存贴图写入运行目录的 garment.png。下次进入后点读取贴图。重启不会自动恢复。人物配置和贴图分别保存，服装单独预览，未绑定到人物的程序化上衣。
4. 测试时同时设置 AVATELIER_TEST 和 AVATELIER_PAINT_TEST 为 1，再运行启动脚本。检查 review7.png 的正面、review6.png 的背面以及 test-garment.png。测试坐标针对示例背心。

### 纹理笔尖与动力学

绘制页底部可选圆头、粉笔、干鬃、喷点、织纹、缝线、海绵。切换预设会恢复该笔尖的默认参数。纹理由程序生成，粉笔与织纹固定在 UV 画布上，干鬃和缝线跟随 UV 笔划方向。织纹密度固定，调节间距会改变盖印间隔。

点「动力学」切换顶栏，点「基础笔尖」返回。速度缩径根据 UV 移动速度缩小笔尖，渐隐每单位对应 10 个贴图像素，0 表示关闭。散布控制笔尖偏移，大小抖动随机缩小每次盖印，角度抖动对干鬃和缝线等有方向的笔尖最明显。当前输入来自鼠标，不读取数位笔压力。参数仅在当前会话有效。

原生试笔测试生成 review9.png。左片从上到下为七个默认预设，右片分别调整渐隐、散布、角度抖动、大小抖动、速度缩径、角度抖动和渐隐。速度测试连续发送坐标，不能用于校准实际手速。

### Krita 位图笔尖

额外的排刷、粗绘、水渍、飞溅读取 David Revoy（www.davidrevoy.com）的原始 PNG，见 [上游笔刷包](https://github.com/Deevad/deevad-krita-brushpresets/tree/3bdb52a4f2c9ebbddc438820bc03057212a345e3/brushes) 和 [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/)。排刷参考 deevad 2c flat 的 2% 间距，其他参数由 Studio 设置。原图灰度作为覆盖率，硬度 100 时使用完整笔尖，降低硬度会加入圆形衰减。未导入 Krita 完整预设。

pack_garment.py 从 data/studio/brushes 复制笔尖和署名文件到运行目录。缺少位图包时仅显示七个程序笔尖。review10.png 的 UV 左片显示单次盖印，右片显示连续运笔，3D 预览显示右片对应的正面。

### 布料表面与动作

「布料」可切换原画、毛衣针织、衬衣平纹、牛仔斜纹和灯芯绒。三维视图叠加程序织纹、切线空间法线和粗糙度。UV 视图保留绘制层。「保存贴图」只保存绘制层。「导出材质」在运行目录写出 garment-basecolor.png、garment-normal.png、garment-roughness.png，重复导出会覆盖同名文件。材质选择和动作不随 PNG 保存。

旧 garment.bin 需要用新版 pack_garment.py 重新打包，保留原始米制坐标。动作预览假设腰腹位于 175 cm 模板对应高度。上下两段躯干变换同时驱动人物骨骼和上衣。每个顶点沿竖直方向取 44 mm 标距，长度缩短超过 1.2% 后，根据压缩量和预设褶距计算表面位移，受拉区不增加褶皱。每次从静止网格重新计算位置和法线，并同步更新拾取三角形。连续动作按住鼠标时暂停，可在变形后的位置绘制。

「单独衣服」只对上衣腰腹作姿态近似。角色试穿见下节。参数为视觉预设，未按实测材料校准。测试截图 review11–14 为材质，review15–18 为直立、左右侧弯和前屈，review19 为侧弯，review20 为复位，review21 为衬衣侧弯。

### 角色试穿和穿模检查

正常进入「服装绘制」会显示穿衣角色。左侧选择直立、抬手、弯腰、屈肘或连续动作。按住鼠标暂停，拖动底部旋转条可以换视角。「单独衣服」返回原始裁片模型。「角色试穿」重新按当前身体拟合上衣。

试穿采用独立的带袖贴身上衣。保留人物皮肤三角形，替换工作台旧上衣。图案按中立姿势的前后两片投影，袖子借用贴图边缘，不能保证任意 OBJ 的裁片和袖子对应。角色与衣片共用关节矩阵。每个粒子沿身体法线积分，邻边长度变化决定局部压缩和起伏，带阻尼、重力、邻点平滑和单侧接触约束。肩部另用附近的已变形体表采样作接触限制。切向随骨骼运动，未模拟自由滑动、自碰撞、风或衣摆甩动。

原生绘制自动测试另输出 review22–25.png 及 fit0.bin 至 fit11.bin。前四个样本为四种姿势，后八个为连续动作抽样。以下命令在仓库根目录执行。

```powershell
clang++ -std=c++20 -O2 -DGLM_ENABLE_EXPERIMENTAL -Ithird_party/EVEngine/third-party/glm apps/studio/check_fit.cpp -o build/check_fit.exe
$frames = 0..11 | ForEach-Object { "build/studio/fit$_.bin" }
build/check_fit.exe @frames
```

检查器对 CPU 蒙皮身体三角形和模拟衣片做空间分桶，再双向检测边与三角形相交。每个命中的衣片三角形只计一次，CSV 输出索引与包围盒中心（米）。结果只覆盖采样姿势，不检测完全共面的重合、完全嵌入的孤立组件、裤子或两次采样之间的交叉。

### 组合服装试穿

在原生 Studio「服装搭配 → 服装绘制」进入角色试穿，使用展开图上方的四个按钮切换衣服。需要已打包的 garment.bin。没有穿戴部件时可选择「基础上衣」恢复预览。

- 水手百褶裙带条纹领片、背部方领、蝴蝶结、腰封和 24 道裙褶。
- 双排扣风衣带翻领、两列纽扣、腰带、扣环、斜袋边和下摆开衩。
- 连帽卫衣带后垂帽、抽绳、前袋和下摆罗纹位置的束带。

三套预设共用可绘制的带袖上衣。新增的立体部件由 outfit.hpp 生成，使用独立色板。前片部件采样变形后的上衣，裙摆按髋部造型并在弯腰时加入阻尼摆动。后帽随躯干移动。附加件没有独立的布料求解、UV 绘制或裁片导出。切换到单独衣服或退出绘制页会取消套装。原画保存和材质导出只覆盖基础衣片。

在已有 Studio 测试环境中同时设置 AVATELIER_TEST 和 AVATELIER_OUTFIT_TEST 为 1，启动 studio.exe 可生成 review40 至 review54。再设置 AVATELIER_PAINT_TEST 为 1 后运行一次，生成另一人体模板的 review60 至 review74。每组按上述三套服装排列，每款依次为直立、抬手、弯腰、屈肘及背面。前四帧的同编号 fit 文件包含基础上衣和所有附加件，供 check_fit 检查人体交叉。检查不覆盖衣片之间或衣片和头发之间的碰撞。


### Studio 原生裁片试穿验证

当前常规试穿使用 StudioDrape 和 ResidentCloth。上面的贴身衣壳和额外装饰件测试保留为旧版回归。构建 CMake 目标 `studio` 前应按 docs/design/nedo.md 准备本地权重，VulkanNet 初始化时会读取权重，当前 XPBD 路径的神经预测步频为零。

在运行目录将 AVATELIER_TEST 设为 1，AVATELIER_DRAPE_TEST 设为 1 至 5 可分别运行牛津衬衣、连衣裙、西装、连帽卫衣、双层套装，设为 6 则连续换装。启动 studio.exe。截图编号为 100 + 10 × 款式下标 + 阶段，款式下标从零开始，阶段 0–2 为缝合及放臂，3–6 为直立、抬手、弯腰和屈肘。用 check_fit.exe 检查同编号的 fit*.bin，包含完整蒙皮人体与求解后的基础布料三角面。此检查不包含纽扣、饰边、头发、下装或衣物之间的相交，也不能排除采样时刻之间的穿透。
