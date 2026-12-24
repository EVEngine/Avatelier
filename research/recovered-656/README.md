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
