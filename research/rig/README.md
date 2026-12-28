# 全身骨骼回放恢复

[六秒回放](exercise.mp4) 展示同一组下蹲、举臂、转身合成动作的正面与背面。[肩部对照图](shoulder.png) 另用 0–180° 双侧外展，固定同一视角跟随左肩锁关节。黄色为锁骨，青色为肩胛骨，橙红色为肱骨。

从仓库根目录运行。构建需要 CMake 3.24 以上和 C++20，运动学需要 NumPy、SciPy。渲染脚本还使用 Linux、c++、Pillow 和 DejaVu Sans，视频需带 libx264 的 FFmpeg。

```sh
cmake -S . -B build/core -DAVATELIER_WITH_EVENGINE=OFF -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build/core --target avatelier_motion motion_tests -j 4
build/core/motion_tests
python -m pip install --target build/tools --no-deps python-fcl==0.7.0.11
export PYTHONPATH="$PWD/build/tools:$PYTHONPATH"
python research/rig/verify.py -v
python research/rig/audit.py
python research/rig/compare.py
OPENBLAS_NUM_THREADS=1 python research/rig/movie.py
```

## 双侧肩部三角面接触

[前后对照](contact.png) · [抬臂与旋转](contact.csv) · [其他动作](additional.csv)

movie.py 和 tissue.py 现在都在基础运动学之后调用 contact.resolve。compare.py 和 surface.py 仍保留较早的对照实验。下文中的旧图和旧测试只描述基础解。原生 C++ 运动求解器没有引入 FCL 依赖。

在默认显示骨上，先保持骨头形状不变，绕肘部调整肱骨模板 1.5°，绕胸锁点调整锁骨模板 4.2°，左右镜像。角度为本模板的试验参数。在肩胛坐标系中，根据最近三角面法线迭代投影，对肩盂代理区设置 1.7 mm 目标距离，对其余骨面保留安全余量。肩盂代理区是相对肩中心按位置选取的肩胛三角面子集，未经医学分割。所有阈值都是工程参数。平移整个上肢以维持肘、腕和手指的连接，不再强制肱骨与肩胛骨上的肩中心标记重合。平滑结果逐帧重新检查。超出可行范围会报错。

audit.py 以 1° 步长检查 0–180° 外展、35° 斜向上举和前举，五种外展高度下的 ±75° 轴向旋转，以及 60° 后伸、30° 内收和 90° 高度下从侧向前水平扫过 130°。此外检查六秒动作的 361 帧。CSV 每行一个单肩样本，angle 为扫描角度或 exercise 的帧号。H、S、C 分别代表肱骨、肩胛骨和锁骨。input 列记录修正前的三角面相交；修正后任一对相交或距离越界均会终止测试。

本次 3,764 个单肩样本中三对骨面及肩胛骨与肋骨均未检出相交。肱骨与肩胛骨最小距离范围 0.68–1.97 mm，肩盂代理区 1.35–2.10 mm。肩胛骨与肋骨最小距离为 1.079 mm（内收扫描 −13°）。整条手臂平移最大 13.83 mm，六秒回放内最大 6.49 mm。手部绝对目标可能因此改变。未检验所有复合姿态或连续帧之间的相交，也未验证真实软骨间距。模板刚性调整只作用于显示网格，肌肉求解使用修正后运动帧及原生代理骨，肌腱附着和代理骨仍需另行配准。

## 恢复范围

原生驱动新增 --bind-bones，输出带关节坐标和骨骼所属坐标系的 OBJ。现有运动求解器仍按原来方式运行。Python 回放取自 [full_body.py](../recovered-656/replay/tools/body/full_body.py) 的运动学部分，结合历史文本修改恢复肩锁枢轴、锁骨抬升补偿和胸廓近似约束。测试取自 [test_full_body.py](../recovered-656/replay/tests/test_full_body.py)，直接使用合成输入，未恢复跟踪滤波、GLB 导出、肌肉和皮肤回放。渲染器是新增工具。

原始快照与重建版本在左肩锁标记点上的最大分离分别为 20.05 mm 和小于 1e-9 mm。标记点是由关节中心偏移得到的代理点，共用枢轴时几何上必然重合。150° 时肱骨头和肩胛骨投影仍有可见间隙，需要单独验证三维关节面间距和模板配准。没有真人动作误差结论。

## 模型来源

BodyParts3D © The Database Center for Life Science，颅骨、骨盆和下肢长骨使用 CC BY-SA 2.1 Japan，其他模型使用 CC BY 4.0。[来源说明](https://dbarchive.biosciencedbc.jp/data/bodyparts3d/LATEST/README_e.html)。[OpenEar ZETA](https://doi.org/10.5281/zenodo.1473724)，Sieber 等，CC BY 4.0。Mint 尾骨 CC0。图像和视频对显示骨骼做了姿态变换、着色与投影。

## 组织采样与骨面检查

在上面的构建步骤完成后，从仓库根目录执行。骨面检查另需 VTK Python 绑定，本次使用 9.3.1。

```sh
c++ -O2 -std=c++20 -Iinclude research/rig/tissue.cpp build/core/libavatelier_body.a -o build/core/tissue_replay
OPENBLAS_NUM_THREADS=1 python -B research/rig/tissue.py
python -B research/rig/surface.py
```

[组织对比](tissue.png) 与 [指标](tissue.csv) 来自六秒合成动作每半秒一次的离线采样。上排是显示骨，下排叠加原生 MotionRig::muscles 的肌肉和肌腱。它在碰撞代理骨上求解，显示骨和代理骨有几何差异。筋膜以界面滑移数据表示，图中未绘制独立筋膜层。接触点的峰值滑移和肌肉与脂肪界面的最大切向位移是不同量，单位均为毫米。

本次新增的适配器复用同一组骨骼帧和 TissueHistory，输入以米为单位，传给 C++ 时平移转换为毫米。肱二头肌连接点暂随上臂，未复原屈肘滑移。仅在举臂阶段给双侧冈上肌和冈下肌施加合成激活，峰值为 0.65 和 0.4。其余采样的零接触计数不代表人体没有筋膜作用。该方法在指定姿势上求解组织响应，没有恢复肌力反馈至关节的动态求解。采样间隔不适用于判定连续运动稳定性。

[肩部近景](surface.png) 和 [双侧测量](surface.csv) 是独立的显示骨配准实验。外展 0–180° 每 5° 采样一次。取绑定时距肩中心 60 mm 以内的肱骨顶点，计算到整块肩胛骨三角面的最小有符号距离。负值表示采样点位于表面内侧。该数字可能反映肩峰等处的接触，无法代替关节盂软骨间距，也不能排除采样点之间的相交。

候选骨模绕绑定肘部的 Z 轴旋转一度，左右方向相反，保持骨长和肘中心。角度来自本模型的探索性试验。双侧每个角度最小距离的绝对值均值由 3.68 降至 1.17 mm，但 180° 由 +1.17 变成 −3.15 mm。没有把这个试验改动应用到默认骨架或组织采样中。模型来源同上。

## 实测肩胛运动对照

[右肩前举重放](reference-blade.png) · [误差曲线](reference.png) · [逐角度数据](reference.csv)

在前述环境下运行 `python research/rig/reference.py`。另需 curl、Matplotlib 与 Noto Sans CJK。首次下载 189 个 CSV 到 build/study，按已归档脚本中的 SHA-256 校验。数据来自 [SPARTACUS](https://doi.org/10.1016/j.jbiomech.2025.112642) 固定版本，分别为 [Ludewig 等 #11](https://github.com/Spartacus-shoulder-kinematics-dataset/shoulder-kinematics/tree/ec0677cf0b8b7522dd64e44f6e20a0127e412544/spartacus/data/%2311_Ludewig_et_al) 和 [Henninger 等 #6a_PA](https://github.com/Spartacus-shoulder-kinematics-dataset/shoulder-kinematics/tree/ec0677cf0b8b7522dd64e44f6e20a0127e412544/spartacus/data/%236_Henninger_et_al/6a_PA)。

采用右侧肩胛相对胸廓的三维姿态，按归档坐标约定把 ISB YXZ 映射到模型 YZ(-X)。在 30° 对齐，比较 R(t)R(30°)⁻¹ 的最短角差。Ludewig 由均值欧拉角重建，Henninger 为个体相对旋转向量的算术平均。三个平面分别有 20、18、20 条记录覆盖全部范围（侧举、前举、肩胛平面）。阴影为个体误差 10–90 百分位。图中只把 Ludewig 转动施加于相同显示骨，使用模型的肩锁点轨迹，没有实测平移，不用于判断肋骨接触。输入为合成动作，肩胛平面取前偏 35°。当前接触步骤不改变肩胛朝向。对照不能证明绝对解剖角度、个体差异或 120° 以上的误差。

### 三方向实测标定

[初版转轴](calibration/01-axis.png) · [第二版初始配准](calibration/02-anchor.png) · [最终版三方向对照](calibration/03-planes.png)

在 Henninger 每一平面的配对记录中，按肩胛相对胸廓的转动向量取平均，对 (抬臂角 − 30°) / 90° 做过原点的最小二乘拟合。程序在前偏 0°、35° 和 90° 之间插值，左侧按轴向量对称映射。30° 以下用平滑入口，120° 以上限制增幅，接近竖直时减弱方向差异。这些区间没有通过同一实测精度验证。13° 和 8° 的初始配准是默认模型的工程参数，用来避免肋骨穿插，不能作为实测绝对姿态。

验证命令重新拟合并核对 AXES，再以 Ludewig 组均值计算误差。每个平面在 30° 处对齐，用 35° 至 120° 每 5° 共 18 点计算三维转动最短角差的均方根。任一方向达到或超过 5° 即报错。基线为 a06c9bd，标定范围限定于研究用 Python 回放。原生求解器未改动。

|右肩运动|原模型 RMS|标定后 RMS|标定后最大角差|Henninger 个体合并 RMS|
|---|---:|---:|---:|---:|
|侧举|19.93°|2.85°|5.46°|6.04°|
|前举|24.93°|3.40°|4.69°|4.64°|
|肩胛平面上举|21.71°|4.36°|7.31°|4.78°|

第一版仅改变转轴，前举和侧举都出现肩胛与肋骨相交。第二版调整初始配准和锁骨轨迹，第三版进一步平滑低角度起抬并减小肩胛与肋骨的分离。三版都按同一相对转动基准评分。最终图上、中、下分别是基线、标定模型、用标定模型的 30° 姿态和肩锁点轨迹重放参考转动。该重放只展示朝向差异。

### 胸锁关节与肩胛下角

在仓库根目录使用上述 Python 环境运行 `python -B research/rig/girdle.py`。按 Ludewig 同一批次的胸锁关节三轴曲线，先合成旋转，再相对 30° 计算转动向量。每个方向用 30° 至 120° 每 10° 的十点拟合二次曲线。下表在其间九个留出角度计算 RMS，箭头左侧为 9744d6c。这里只验证同一组均值的插值，未验证其他人的锁骨运动。模型在 30° 的锁骨配准为偏航 10°、右侧下倾 4.5°，保留输入相对于标准抬臂的额外锁骨转动。

|右肩运动|胸锁三维角差 °|肩锁点偏差 mm|肩胛下角偏差 mm|
|---|---:|---:|---:|
|侧举|6.59 → 0.37|4.43 → 1.04|7.82 → 6.54|
|前举|11.12 → 0.62|15.41 → 2.14|12.63 → 5.48|
|肩胛平面上举|8.85 → 0.50|8.99 → 1.56|9.33 → 7.10|

[逐角度结果](girdle.csv) 中两项位置均为推算值。固定胸锁点，用实测胸锁转动带动模型的锁骨向量，再用实测肩胛转动带动肩锁点到肩胛最低顶点的向量。两条向量均从各模型 30° 姿态取得，无法验证绝对位置。[120° 对比图](calibration/04-sc.png) 从上到下为上版、当前模型、从当前模型 30° 姿态重放两组实测转动。前举时肩锁点降低最明显，肩胛下角仍有偏差。

### 低角度内收

5f491c6 的锁骨残差只用无符号抬臂角，内收 18° 时肩胛与胸廓只剩 0.136 mm。根据肱骨朝内的水平分量混合有符号抬臂角，在 30° 至 90° 抬臂间平滑退出。锁骨长度和肩胛朝向不变。对照图上排为旧版，下排为各候选。右肩 30° 内收时[完全修正](calibration/05-full.png)使间隙增至 10.735 mm，[三分之一修正](calibration/06-third.png)在全段最小仅 0.898 mm。[最终取 40%](calibration/07-adduction.png)，30° 时为 3.468 mm。双侧 0–30° 每 0.1° 加密复查共 602 个样本，最小为 1.068 mm（13.2°）。常规 audit.py 每度检查，内收低于 1 mm 即失败。权重和下限是当前骨模的工程选择，缺少内收实测轨迹，尚不能验证生理间距。
