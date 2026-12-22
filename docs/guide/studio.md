# Studio 操作指南 {#studio_guide}

## 启动

使用 Windows x64、Vulkan 显卡和微软雅黑字体。成品包解压到可写目录。源码构建先按[资源清单](assets.md)核对四份 GLB 和 NeDO，再安装 Visual Studio C++、Vulkan SDK、CMake、Python 及 NumPy。以下从仓库根目录运行。

~~~powershell
git submodule update --init --recursive
cmake -S . -B build -DAVATELIER_STUDIO=ON
cmake --build build --config Release --target studio
./build/studio/studio.exe
~~~

外部人体目录可在配置命令后追加 `-DAVATELIER_STUDIO_INPUT=C:/models`。用打包目录的 studio.exe 启动，保留旁边的脚本、模型和 patterns 目录。

## 第一次编辑和试穿

1. 在「基础体型」选择模板和身高。这里的身高使用厘米。拖动视窗旋转，暂停呼吸以便前后对照。
2. 切换头部和发型面板，调整五官、发色和长度。外部发片缺失时先用程序发型。骨骼和肌肉层仅供检查，切回皮肤再试穿。
3. 进入「服装搭配」调整上下装与松量。打开「服装绘制」，选择款式，等待引导缝合结束。检查背部和腋下。固定尺码可能穿插。
4. 按下笔刷时求解暂停，松开后继续。点击「保存贴图」，切回相同款式用「读取贴图」验证。
5. 保存配置，退出前备份 `character.txt`、贴图 PNG 和使用过的 `generated-hair`。再次保存会覆盖配置。重新打开后读取配置核对姿势和体型。按 Esc 退出。

保存配置不会生成 GLB。需要可交换角色时使用[CLI 导出](workflow.md)，工作台配置不能直接传给 body。[随包说明](../../apps/studio/README.md)包含摆姿、手部操作和截图测试。[实时重力](mcp.md)需要保持身体视口运行。

## 摆姿和动作导出

1. 从左侧进入「自动摆姿」，拖动绿色腕点后松开，蓝点表示固定。切到侧面调整深度。右键解除固定，检查 PIN 显示的最大目标偏差（mm）。没有研究模型时可用内置预测器和原生 IK。
2. 顶部「动作编辑」提供 90 帧挥手示例，无需额外权重。空格播放，左右键逐帧检查。调整关节偏移会在当前通道写关键帧。
3. 若已准备 [Kimodo](../design/motion.md)，可输入英文动作描述生成新动作。也可用「载入最近的 MCP 动作」，或复制 motion.csv 的完整路径后点「导入路径」。
4. 点击「导出动作」，检查工作台目录下的 motions/edit-N.csv。该文件包含逐帧通道，保留原始 NPZ 供日后重新处理。角色配置不保存动作和编辑历史。
