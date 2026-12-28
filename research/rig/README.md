# 全身骨骼回放恢复

[六秒回放](exercise.mp4) 展示同一组下蹲、举臂、转身合成动作的正面与背面。[肩部对照图](shoulder.png) 另用 0–180° 双侧外展，固定同一视角跟随左肩锁关节。黄色为锁骨，青色为肩胛骨，橙红色为肱骨。

从仓库根目录运行。构建需要 CMake 3.24 以上和 C++20，运动学需要 NumPy、SciPy。渲染脚本还使用 Linux、c++、Pillow 和 DejaVu Sans，视频需带 libx264 的 FFmpeg。

```sh
cmake -S . -B build/core -DAVATELIER_WITH_EVENGINE=OFF -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build/core --target avatelier_motion motion_tests -j 4
build/core/motion_tests
python research/rig/verify.py -v
python research/rig/compare.py
OPENBLAS_NUM_THREADS=1 python research/rig/movie.py
```

## 恢复范围

原生驱动新增 --bind-bones，输出带关节坐标和骨骼所属坐标系的 OBJ。现有运动求解器仍按原来方式运行。Python 回放取自 [full_body.py](../recovered-656/replay/tools/body/full_body.py) 的运动学部分，结合历史文本修改恢复肩锁枢轴、锁骨抬升补偿和胸廓近似约束。测试取自 [test_full_body.py](../recovered-656/replay/tests/test_full_body.py)，直接使用合成输入，未恢复跟踪滤波、GLB 导出、肌肉和皮肤回放。渲染器是新增工具。

原始快照与重建版本在左肩锁标记点上的最大分离分别为 20.05 mm 和小于 1e-9 mm。标记点是由关节中心偏移得到的代理点，共用枢轴时几何上必然重合。150° 时肱骨头和肩胛骨投影仍有可见间隙，需要单独验证三维关节面间距和模板配准。没有真人动作误差结论。

## 模型来源

BodyParts3D © The Database Center for Life Science，颅骨、骨盆和下肢长骨使用 CC BY-SA 2.1 Japan，其他模型使用 CC BY 4.0。[来源说明](https://dbarchive.biosciencedbc.jp/data/bodyparts3d/LATEST/README_e.html)。[OpenEar ZETA](https://doi.org/10.5281/zenodo.1473724)，Sieber 等，CC BY 4.0。Mint 尾骨 CC0。图像和视频对显示骨骼做了姿态变换、着色与投影。
