# 输入输出格式 {#formats}

| 文件 | 读取约定 | 常见误用 |
| --- | --- | --- |
| .ava | [Pattern 1](../design/garments.md)，UTF-8 无 BOM，按行解析，几何尺寸为整数毫米 | 混用厘米，或把固定裁片当自适应版型 |
| OBJ | v 为米，Y 向上，+Z 向前，f 使用从 1 起的索引。解剖层用 o 区分部件、g 区分组织 | 对人体和服装分别居中会破坏对齐 |
| GLB | `body --glb 文件` 写带蒙皮的二进制 glTF。关节和形变目标随选项变化。可选引擎包使用绑定姿态蒙皮 GLB | 用 stdout 重定向替代文件参数 |
| 引擎包清单 | `manifest.json` 含 schema、engine、revision、mesh、sha256、vertex_count、joint_count 和 tapes。`mesh` 是包目录内的文件名 | 摘要、拓扑不符，或网格路径离开包目录时拒绝加载 |
| 骨架 JSON | schema、unit、up、forward 和 joints。每项含 name、parent、local、world，父索引从 0 起，根为 −1，坐标 mm | 直接和 OBJ 叠加时漏除以 1000 |
| 版型 JSON | 静态 --check 读取 ok、values、particles、triangles、seams 和 max_abs_strain。--cloth 为求解输入，--sewing 输出 SVG | 模拟末帧统计与静态报告字段不同 |
| 配方 JSON | `inspect` 与 `recipe` 输出 schema、revision、dimensions_mm、pins 和 measurements。每项测量含 target、value、residual、space | 量体代理和连续表面的测量 id 不同，不能混用顶点索引 |
| JSONL | --frames 从帧 0 开始，每行一帧。time_s 用秒，positions_mm 按 XYZ 展平，动作可附带 body_mm 和 yaw_rad | 将整个文件作为单个 JSON 解析 |
| character.txt | Studio 私有配置，由相应版本读写。贴图、生成发型单独保存 | 直接当作 CLI 配方 |
| SOMA NPZ 和 MotionRig CSV | [Kimodo](../design/motion.md) 输出动画数组和重定向通道，30 Hz。按 CSV 表头读取，保留生成参数和两份文件 | 用列位置猜测关节含义 |

自动化程序应先判断进程退出码。版型错误可在 stderr 返回含 ok、line、error 的 JSON，line 为 0 时先检查文件、参数和全局约束。保留原始诊断以处理非 JSON 的用法提示。
