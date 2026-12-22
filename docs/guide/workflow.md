# 从角色到试衣 · Character to garment {#workflow}

先完成[中文构建](zh/start.md)或 [English build](en/start.md)。从仓库根目录运行，按当前终端选择下方一条 PATH 命令。以下输出写到 build，重复运行将覆盖同名文件。

~~~sh
export PATH="$PWD/build/core:$PATH"
~~~

~~~powershell
$env:PATH = "$PWD/build/core/Release;$env:PATH"
~~~

Run one PATH command above from the repository root. The examples overwrite the named files under build. Use PowerShell 7.4+ for redirection on Windows.

## 1. 生成人体 · Export a body

默认量体代理适合测量。这里用连续表面叠放衣服，再单独导出蒙皮角色。Use the same five measurements in mm for both exports.

~~~sh
avatelier body 1750 420 960 800 980 --surface > build/skin.obj
avatelier body 1750 420 960 800 980 --glb build/character.glb
avatelier body 1750 420 960 800 980 --skeleton > build/skeleton.json
~~~

确认 OBJ 有顶点和面，GLB 可作为蒙皮角色打开，骨架 JSON 中 pelvis 的 parent 为 −1。Skeleton coordinates are in mm. OBJ uses metres.

## 2. 检查版型 · Check an adaptive vest

~~~sh
avatelier garment data/patterns/adaptive.ava --body 1750 420 960 800 980 --check > build/fit.json
avatelier garment data/patterns/adaptive.ava --body 1750 420 960 800 980 --obj > build/vest.obj
~~~

先确认 `ok` 为 true，`particles` 大于 0，`seams` 非空。`values` 里的 `body.chest` 应接近 960 mm。改胸围时同步改所有命令，比较两份报告。固定尺寸的 panel 不随输入自动缩放。

Check that ok is true, particles is positive and seams is nonempty. The fitted body.chest should be close to 960 mm. Update the measurements in every command when changing sizes.

Import skin.obj and vest.obj at the same origin and scale. Inspect the shoulders, armholes and waist. A valid pattern may still intersect the body.

## 3. 查看模拟 · Inspect simulation

~~~sh
avatelier garment data/patterns/adaptive.ava --body 1750 420 960 800 980 --simulate 2 --frames > build/frames.jsonl
~~~

按行解析，依次应看到帧 0、1、2。比较 `max_abs_strain` 和 `contact_projections`，再增加时长或添加 `--motion walk`。Three records include the initial state. Two steps only check the pipeline. They do not establish a stable fit.

[命令参考](cli.md) · [格式](../reference/formats.md) · [试穿与绘制](studio.md) · [排错](troubleshooting.md)
