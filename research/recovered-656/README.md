# Avatelier 运动研究恢复档案

从断线前会话中保留的写入记录重建，按原相对路径存放。此目录独立于默认构建，供后续比对和恢复使用。仓库主线没有应用这些实验。

- [实验记录](docs/design/joint-tracking.md) 涵盖第 635–656 轮。
- [前锯肌求解器](tools/body/serratus_glide.py) 包含绑定顺序、截面滑动和拉伸分配。
- [肩锁求解器](tools/body/acromial_glide.py) 处理锁骨抬升及肩胛协同。
- axilla.hpp 在当前 dev 文件上重放了第 645 轮的文本修改，不能保证与断线前逐字节相同。

档案不完整。尚缺运动回放依赖、原始数据、构建目录及图像。恢复时检查了 Python 语法，实验记录中的测试结果来自先前工作区。请勿将历史测量当作本次检出的运行结果。

[早期实验记录](docs/design/earlier.md) 按可恢复的写入顺序排列，轮次有缺口。[早期源码快照](snapshots/) 来自可辨认的整文件写入与追加，可能缺少后来的局部修订。各文件的时间点不同，不能视作同一版本。Python 文件仅通过语法检查。

补充找回了[肩带联合求解设计](snapshots/docs/design/shoulder-coupling.md)、全身运动、地面接触和组织回放的早期快照。依赖版本仍不齐全。

[costal.patch](costal.patch) 根据记录的文本修改重建了前锯肌肋骨附着实验。为适配 dev 的 4019a9b，补建了最小声明头文件并调整了构造函数中的插入位置。在该基线上通过 git apply --check，并在独立副本中用 g++ -std=c++20 -Iinclude -Isrc -Isrc/body -fsyntax-only 检查了补丁涉及的三个翻译单元。未链接或运行，也未进行视觉验证。该检查不覆盖 snapshots 中的其他 C++ 源码。

## 第二次恢复

[局部编辑重建](replay/) 在内存中按历史顺序还原可识别的文件复制、追加和 Python 字符串编辑。缺失临时文件、未匹配的替换、缺失的历史记录以及曾经撤销的实验都可能造成偏差。此目录用于人工比对，保留第一批 snapshots 作为独立依据。不要直接覆盖项目。

- [已有文件的差异](replay/existing-files.patch) 以 4019a9b 的源码为基线，涉及 11 个文件，已通过 git apply --check。与 costal.patch 有重叠，请独立检查。
- 新文件保留相对路径，Python 均通过语法解析。tissue_view.py 仅找回局部函数。全身运动和测试依赖不完整。
- 使用 replay/include、snapshots/include、include、src/body 和 replay/src/body 作为头文件搜索目录时，肩部体积求解器及其测试驱动通过 g++ -std=c++20 -fsyntax-only。未链接或运行。空间肩关节求解器缺少 tracking、activeRhythm 等定义，肩关节测试驱动缺少 plane，二者未通过编译。未用猜测值填充缺失参数。

## 独立函数、片段和可运行检查

- [functions](functions/) 保留 69 份从临时文件写入中辨认出的 Python 函数和测试片段。文件名双下划线后是历史临时文件名。为方便阅读移除了公共缩进，保留多个试验版本。使用 .py.txt 避免被测试框架误收集。多数缺少依赖或上下文。
- [fragments](fragments/) 收录 200 段在局部替换中用到的多行字符串，按关联文件整理。文本可能是待替换的旧代码、修订内容或同一次写入涉及的其他文件，不能直接拼成模块。
- [checks](checks/) 独立还原第 162 轮的转身过滤和第 163 轮的腾空识别。原始 f162 版的平移滤波在边界上没有保持匀速。根据随后移入 floor_contact 的修改，改用对称差分，并恢复测试中欧拉角输入的列维度修正。测试外壳和局部导入为此次恢复新增。

从仓库根目录运行 `python -B research/recovered-656/checks/verify.py -v`，依赖 NumPy 和 SciPy。两项合成数据测试通过，尚未验证真实动作或外观。
