# 肩臂建模技术调研

## HAELE 3D 的可证实范围

[Pose Studio Max 产品页](https://store.steampowered.com/app/4048520/)说明可编辑姿势、切换写实和简化角色、观察肌肉与骨骼以及调整灯光。本次未找到开发者公开的绑定图、训练集或接触求解器实现。切换组织可见性无法证明各层共享力学解。把它用作交互和外观基准。验证时按肩峰、肘中心、胸骨三点配准，再检查肩峰到三角肌止点的切线、腋前后襞的遮挡顺序和回程一致性。

## 可复核的行业方法

- [Disney 的 Zootopia 制作报告](https://media.disneyanimation.com/uploads/production/publication_asset/134/asset/flesh_final_2016_04_22_10_00.pdf)描述用绑定运动驱动体积模拟，再让紧贴肌肉的筋膜沿切向滑动。Avatelier 的近壁连接条缺少独立切向自由度。建议为腋前后襞建立独立膜单元，胸壁和上臂端受约束，中间沿接触面滑动。禁止跨腋腔封口。
- [Epic Chaos Flesh 与 ML Deformer](https://dev.epicgames.com/community/learning/tutorials/RZwB/unreal-engine-chaos-flesh-muscle-simulation-tutorial-5-6)给出离线四面体模拟和训练游戏运行时形变器的实例。建议先以姿势空间插值作为可解释基线。待参考配准和实体体积验收通过后再训练残差模型，输入肩胛相对胸廓、肱骨相对肩胛的旋转和体型，输出局部皮肤偏移。需要迟滞时增加速度和历史。留出整条复合动作和一种体型作验证，避免相邻帧泄漏。

## 可参考的开源实现

|项目|具体用途|首个实验|
|---|---|---|
|[Z-Anatomy](https://github.com/Z-Anatomy/Unity-app_Z-Anatomy)|核对层次、附着位置和观察角度|隐藏三角肌检查肩袖顺序。应用、模型和文本许可分别核对|
|[OpenSim](https://github.com/opensim-org/opensim-core) 和 [Arm26](https://github.com/opensim-org/opensim-models/blob/master/Models/Arm26/arm26.osim)|肌腱路径、关节、肌肉长度|检查关节轴与肌腱长度曲线。简化臂模型不能直接提供肩袖表面|
|[BioMesh](https://github.com/opendihu/biomesh)|肌腹网格生成|从分割面生成纵向对应，比较单元质量和截面积曲线|
|[ArtiSynth](https://www.artisynth.org/doc/html/uiguide/uiguide.html)|纤维束、横观各向同性主动材料|以单肌腹标定纵向收缩与横向增厚|
|[SOFA](https://github.com/sofa-framework/sofa)|交互有限元|建立两个肌腹夹压的独立对照，比较体积和接触力|
|[PositionBasedDynamics](https://github.com/InteractiveComputerGraphics/PositionBasedDynamics)|可变形体、体积约束、距离场|对比不同时间步和迭代次数的残余压缩|
|[IPC Toolkit](https://github.com/ipc-sim/ipc-toolkit)|连续碰撞、屏障势与摩擦|健壮体型抬臂 70–80°，检查点面和边边相交。先构造无交叠初态，再限制求解步长|

仅做技术对照，未引入上述依赖、模型或权重。优先在离线验证工具中比较。当前的法向惩罚修正没有经过材料参数或压力标定。不可将其读作帕斯卡。
