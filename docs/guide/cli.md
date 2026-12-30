# 命令参考 · CLI {#cli_reference}

从仓库根目录执行，以下假设 `avatelier` 已在 PATH 中。未安装时用[入门](zh/start.md)里的程序路径替换。顶层接受 `body`、`garment`、`inspect`、`recipe`、`engine`、`mcp`。
用 `avatelier --version` 查看构建版本，未指定版本的本地构建默认返回 0.0.0。

## avatelier body

~~~sh
avatelier body 1750 420 960 800 980 > body.obj
avatelier body --preset female --height 1750 --glb character.glb
avatelier body --legs 1.10 1.05 --skeleton > skeleton.json
avatelier body --layer anatomy > anatomy.obj
~~~

五项位置参数须整组提供或整组省略。依次为身高 1750（1400–2100）、肩宽 420（320–540）、胸围 960（700–1300）、腰围 800（550–1250）、臀围 980（750–1350），单位 mm。以上为普通人台默认值。

| 用途 | 参数及顺序 |
| --- | --- |
| 比例 | `--preset male/female`、`--age toddler/child/teen/adult/senior`、`--style natural/anime/heroic/chibi`。斜线分隔可选值，每项取一个 |
| 轮廓 | `--heads 头身比`、`--height 毫米`、`--leg-fraction 腿长占比`、`--head-width 倍率`、`--body-width 倍率` |
| 肢段 | `--left-arm`、`--right-arm` 各接上臂与前臂倍率（0.75–1.25，默认 1）、肌腹、肌腱、脂肪增量（分别 0–20、0–6、0–15 mm，默认 0）。`--legs 大腿 小腿` 为 0.85–1.15 倍 |
| 手足与关节 | `--hand 宽 长 厚`、`--foot 长 宽 足弓`、`--scapulae`、`--fingers`、`--toes` |
| 组织 | `--muscle 名称 倍率`（0.5–1.6）、`--fat 区域 毫米`（0–25）可重复。`--definition 强度`（0–1.5，默认 1）用于连续表面 |
| 姿势 | `--grip 左 右`、`--arm-raise 左 右` 配合 GLB。`--shoulder-slide` 需抬臂，和 `--slide-targets` 二选一，后者需要 GLB |
| 头部 | `--detailed`、`--face 间距 眼 鼻 嘴`、`--face-shape 眉 颊 颌 颏`、`--nose-width 鼻梁 鼻翼`、`--buzz-cut` |
| 表情 | `--brows 左 右`、`--smile 幅度`、`--smile-squint 比例`、`--jaw 开度`、`--tongue 抬升量`、`--eyelids 左 右` |
| 眼睛和导出 | `--eye-rig`、`--gaze 偏航 俯仰`、`--focus 毫米`、`--face-colors`（别名 `--eye-colors`）。形变目标使用 `--brow-targets`、`--smile-target`、`--blink-targets`、`--jaw-target`，建议配合 GLB |

各组选项独立解析。省略的选项保留预设或默认值，例如可直接使用 `--gaze 15 5 --glb eyes.glb`。

### 数值范围与组合限制

| 参数 | 约束和单位 |
| --- | --- |
| `--height`、`--heads` | 造型身高 600–2500 mm，头身比 2.5–10。与五项量体输入中的身高范围不同 |
| `--head-width`、`--body-width`、`--leg-fraction` | 宽度倍率各 0.6–1.5。腿长占比至少 0.20，髋关节与下巴之间至少留出身高的 0.15 |
| `--hand`、`--foot` | 手部三项倍率 0.9–1.1，厚度倍率不超过宽度倍率的 1.05 倍。前脚长宽倍率 0.85–1.15，足弓 0–1.5 |
| `--grip`、`--arm-raise` | 握拳 0–1，抬臂 0–150°。每侧单独给值，左、右按角色自身定义 |
| `--face` | 眼距 0.9–1.1、眼宽 0.85–1.15、鼻突度 0.5–1.5、嘴宽 0.8–1.2，中性值均为 1 |
| `--face-shape`、`--nose-width` | 各项 −1 至 1 |
| `--eyelids`、`--brows`、`--smile`、`--smile-squint`、`--jaw`、`--tongue` | 0–1。眼睑 0 为闭眼，1 为睁眼。舌抬升默认 0.5 |
| `--gaze`、`--focus` | 偏航 ±30°，俯仰 ±18°，默认均为 0。焦距 0 表示平行视线，有限距离至少 150 mm |

### 输出选择

默认输出量体 OBJ。每次选一种主要输出。`--cage` 输出控制笼，`--surface` 输出连续表面，`--quads` 和 `--fat-map` 是表面变体。`--layer` 取 bones、collision、muscles、tendons 或 anatomy。`--skeleton` 输出关节 JSON。`--glb 文件` 直接写二进制文件。面部颜色、眨眼和下颌形变目标需要 GLB。控制笼不接受详细模式、肌肉或脂肪调整。详见[进阶参数与导出示例](../reference/character.md)。

## avatelier garment

~~~sh
avatelier garment data/patterns/adaptive.ava --body 1750 420 960 800 980 --check
avatelier garment data/patterns/vest.ava --simulate 2 --frames > frames.jsonl
~~~

首项为 UTF-8 版型路径或 `-`（标准输入）。`--body` 接上述五项尺寸，`--fabric 名称` 覆盖版型材料，可选 cotton、denim、silk、stretch。见[版型语法与材料](../design/garments.md)。

| 互斥输出选项 | 标准输出 |
| --- | --- |
| `--check`（默认） | 静态 JSON 报告，模拟时为末帧统计 |
| `--obj` | 组装网格 |
| `--cloth` | 布料模型 JSON |
| `--sewing` | SVG 缝制图 |
| `--frames` | 每帧一行 JSON，必须指定模拟帧数 |

`--simulate N` 接 1–1440 的整数，默认不模拟。模拟时可加 `--wind`（−10 至 10 m/s，默认 0）、`--motion`（walk、turn、spin、fast-spin、sit、raise、squat，默认静止）、`--no-self-contact`（关闭自接触）、`--legacy-bend`（旧弯曲模型）。

## avatelier inspect

~~~sh
avatelier inspect
avatelier inspect --preset female --pattern data/patterns/vest.ava
~~~

只读输出 JSON。`--recipe` 读取 schema 1 配方中的修订号、预设、五项尺寸、手臂控制和钉住项。五项尺寸与 `body` 相同。`--pattern` 按当前尺寸编译版型，并把报告绑在当前修订号上。`--revision` 若与配方不符则拒绝。`inspect` 不改配方。

## avatelier recipe

~~~sh
avatelier recipe --pin height --revision 1
avatelier recipe --fit waist 820 --revision 2
~~~

在 `inspect` 的读取选项之外，每次只接受一种写入：`--pin 测量名`、`--unpin 测量名` 或 `--fit 测量名 毫米`。写入必须带上次读到的 `--revision`。过期修订、钉住后再给同一测量新目标、或拟合后钉住值漂移超过 0.1 mm，都保持原配方。成功后修订号加一。`--write 文件` 保存更新后的配方 JSON。可写测量为 `height`、`shoulder`、`chest`、`waist`、`hip`、`upper_arm.L` 和 `upper_arm.R`。

## avatelier engine

~~~sh
avatelier engine list
avatelier engine inspect
avatelier engine inspect --engine momentum --package /path/to/package
avatelier engine export --engine metahuman --package /path/to/package --glb imported.glb
~~~

`list` 列出已登记引擎。`inspect` 默认读取自建人体。`momentum` 和 `metahuman` 必须提供 `--package`，目录内含清单和绑定 GLB，见[可选人体引擎](../design/body-engines.md)。`export` 需要 `--glb`。缺包、摘要不符或拓扑不符时返回 2。本命令不下载模型。

## avatelier mcp

逐行交换 JSON-RPC，保持 stdin 打开。使用[接入指南](mcp.md)完成初始化、工具发现和调用。

## 脚本约定

body 和 garment 成功返回 0，写出或运行失败可返回 1，参数或版型错误返回 2。`body --help` 和 `garment --help` 打印用法到 stderr 并返回 2。重定向会提前创建文件，应先检查退出码，再解析[输出内容](../reference/formats.md)。
