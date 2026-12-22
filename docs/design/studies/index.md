# 研究索引 · Research notes {#research_index}

这些记录按研究问题归类。P10 编号指实验阶段。阅读时先确认姿势、网格、步长和测量指标，再比较结果。当前工作台采用的流程以[运行时说明](../body.md)和对应测试为准。

## 解剖资产和来源

- [显示骨骼与碰撞代理](display-bones.md)说明展示层与接触层的差别，导出或再分发前核对来源。
- [头骨](skull.md)、[股骨](femur.md)、[骨盆与小腿](leg-bones.md)记录部件构造和变形边界。可用 [解剖导出](../../guide/zh/anatomy.md)重现静态检查。
- [全身肌肉](body-muscles.md)、[软组织](soft-tissue.md)和[肌肉压缩](muscle-compression.md)分别讨论附着、接触和受压响应。代理体统计只覆盖所采样的部位。

## 肩部研究

| 问题 | 阅读顺序 | 比较时注意 |
| --- | --- | --- |
| 参考数据 | [行业调研](shoulder-industry.md)、[三角肌资料](shoulder-references.md)、[影像](shoulder-mri.md) | 区分影像依据、授权和工程近似 |
| 绑定与内部结构 | [绑定](bind-shoulder.md)、[实体](solid-shoulder.md)、[肌束](fiber-shoulder.md)、[筋膜](fascia-shoulder.md) | 统一骨架和静止姿态 |
| 接触与分层 | [接触场](shoulder-field.md)、[区域层](shoulder-layers.md)、[主动响应](shoulder-active.md)、[匹配模板](shoulder-template.md) | 统一采样区域和姿势集 |
| 腋下与表面 | [组织反馈](shoulder-link.md)、[材料配准](shoulder-material.md)、[膜](shoulder-membrane.md)、[滑移](shoulder-sliding.md) | 分开观察穿插、褶皱和滑移 |
| 跨帧行为 | [动态皮肤](shoulder-dynamics.md)、[恢复](shoulder-recovery.md)、[材料输运](shoulder-transport.md) | 分开报告首周期、回零和多周期漂移 |

新增研究请记录状态（资料、实验、已接入或已替代）、实现路径、命令、数据版本、结论与失败案例。若已接入，附回归测试和适用范围。
