# 全身姿势与运动求解

在已有构建目录中构建 avatelier_motion 和 motion_tests。下面使用 PowerShell 7.4+，OBJ 从标准输出写入，误差写入标准错误。

~~~powershell
cmake --build build/body-audit --config Release --target avatelier_motion motion_tests
$exe = "./build/body-audit/Release/avatelier_motion.exe"
& $exe lift.L=58 elbow.L=55 grip.L=0.7 lift.R=20 elbow.R=25 hip.R=45 knee.R=65 spine.yaw=15 > step.obj
& $exe --stand hip.L=48 hip.R=48 knee.L=72 knee.R=72 lift.L=15 lift.R=15 reach.L=65 reach.R=65 spine.pitch=20 > squat.obj
& $exe --collision lift.L=58 elbow.L=55 grip.L=0.7 lift.R=20 elbow.R=25 hip.R=45 knee.R=65 spine.yaw=15 > proxies.obj
& $exe --contact abduct.L=-12 > corrected.obj
ctest --test-dir build/body-audit -C Release -R '^motion$' -V
~~~

[骨架资产来源和许可](studies/display-bones.md)同样适用于动态导出。--collision 只切换显示的几何层。默认自动检查全身碰撞代理。--audit 保留请求姿势并输出自动检查结果。--contact 额外指定左右股骨、左右胫骨、左右尺骨和左右桡骨四对进行检查。--stand 固定双脚并求解根位移和脚踝角度。

## 接口

见 include/avatelier/pose/motion.hpp 和 tests/motion.cpp。每套 BodyRecipe 构造一次 MotionRig。绑定坐标为毫米，Y 向上，Z 向前，角色左侧为正 X。几何和皮肤顶点保留米制。轴范围由 axes() 返回，采用项目中的动画范围及近似工程限位。

* root.x/y/z 使用毫米。pelvis 和 spine 可选 pitch、yaw、roll，neck 可选 pitch、yaw。旋转使用度。
* 每侧加 .L 或 .R。上肢通道为 lift、reach、twist、elbow、pronation、wrist 和 grip。grip 取 0 到 1。下肢为 hip、abduct、turn、knee、ankle、invert、toe。
* solve 返回各关节从绑定空间到当前世界空间的刚体变换 frames 和关节坐标 skeleton。内部保留指趾关节。肩胛随抬臂贴合胸廓，膝关节滚滑与髌骨轨迹复用单腿研究的公式。躯干运动按比例分摊到腰胸椎，肋骨随上胸段运动。
* geometry(result,true) 返回精细骨架和软组织，false 返回原碰撞骨架和软组织。skin 接收同一配方的绑定角色。两骨间的肌肉和肌腱沿首尾连线旋转、伸缩。attachment_frames 可查询两端的绑定。肩带、上臂、前臂、髋、大腿和小腿的主要肌群使用显式附着规则，其余按静止时最近的骨顶点估计。片状肌的首尾不代表整条附着线。
* targets 的每项指定变换帧、绑定点、目标和权重。free_axes 只列可调通道。求解器迭代计算数值雅可比和带阻尼的最小二乘更新。planted 将脚跟与前掌两点锁定到静止足印，balance 约束分段加权重心在支撑矩形内。检查 target_error_mm、floor_error_mm 和 imbalance_mm 判断是否可达。
* contacts 接收碰撞骨名对。对双方顶点采样对方网格的有符号距离，允许原有重叠及 0.1 毫米容差。超限时优先只回退相关侧的上肢或下肢。如果仍有阻挡，保留根和骨盆并二分回退其余通道，重新报告目标误差。contact_correction 是回退比例。自动检测和指定骨对都只检查终态，不能检测所有边面穿越和帧间穿透。
* step 用肌肉路径长度对关节弧度的导数求力臂，乘激活度和最大力后得到力矩。角速度阻尼系数为每秒 4，按指定单轴惯量半隐式积分，再由限位和约束修正速度。每步建议 1/60 秒，同一关节的驱动使用相同惯量。状态中的已有通道覆盖请求初值。未建模完整多刚体惯性、重力和地面反力。
* 将 step 的结果和相同激活值传给 muscles 运行已有肌腹和组织求解器。专用肩肌仍需其独立求解器。检查 inversions 等诊断，尤其是大幅屈伸时。几何附着与肌力参数尚未逐肌校准。
* 皮肤、筋膜与肌肉骨骼的目标分层和验收见 [skin-tissue.md](skin-tissue.md)。当前 `skin` 仍是线性混合，最终表面以该文的载体姿势和滑动顺序为准。

## 全身碰撞检查与大幅动作复测

~~~powershell
cmake --build build/body-audit --config Release --target avatelier_motion_audit
& ./build/body-audit/Release/avatelier_motion_audit.exe > contact.csv
& $exe --audit abduct.L=-12 lift.R=75 --collision > before.obj
& $exe abduct.L=-12 lift.R=75 --collision > after.obj
~~~

MotionRequest.automatic 默认为 AutoContact::resolve。audit 模式记录但不修正自动发现的碰撞，off 跳过自动检查。显式 contacts 在三种模式下都生效。不同刚体的包围盒重叠时，检测双方顶点在对方静止空间内的有符号距离。缓存每块骨的三角网格距离场。相同刚体上的骨块直接跳过。两方向最大穿入深度相对静止时增加超过 0.1 毫米才触发回退。

同侧相邻肢段、同侧指趾组内、轴向骨架内部、肩带与躯干、髋与骨盆等归入关节邻域。这里的代理存在结构性重叠，默认只记录，可用显式 contacts 加入硬约束。contacts_before、contacts_after 分别记录请求和修正后的重叠。跨帧快速穿越、仅边面相交以及精细显示网格的额外穿插仍可能漏检。

附着规则沿用 geometry.cpp 中的关节标志和肌腱交接点。例子包括肩胛到肱骨的大圆肌、骨盆到股骨的梨状肌、髌骨到胫骨的髌韧带。它们重新指定运动归属，保留原始静止坐标。屈肘使用肱骨远端代理的中心高度，旋前围绕桡骨头至腕部的轴。踝部俯仰轴沿模板前移 10 毫米，为当前代理拟合值。肌腹按截面在横向平面内避让，最远尝试 18 毫米乘以身高比例。片状肌两层成对沿厚度方向移动。两种处理都保留端点。偏移量依据局部采样选择，仍可能有残余重叠。

CSV 中 before 和 after 表示自动回退前后，后缀 _joint 标识关节邻域。muscle 表示修正后肌肉顶点对骨面采样，未包含额外主动收缩。depth_mm 为最大采样深度，bind_mm 为同一配对静止值，added_mm 为两者之差。每个姿势还对标准肌腹运行无激活的四面体检查。测试不覆盖肌肉之间、皮肤或衣物碰撞。

## 肩部滑轮与骨面滑动

~~~powershell
cmake --build build/body-audit --config Release --target avatelier_motion avatelier_motion_audit
$bin = "build/body-audit/Release"
& "$bin/avatelier_motion.exe" --collision --anatomy lift.L=110 elbow.L=80 pronation.L=55 > cuff.obj
& "$bin/avatelier_motion_audit.exe" --shoulder-sweep > vertices.csv
& "$bin/avatelier_motion_audit.exe" --shoulder-faces > faces.csv
~~~

--anatomy 导出肌肉、肌腱和骨骼。--collision 选择用于求解的骨面。左、右肩均含冈上肌、冈下肌、小圆肌和肩胛下肌，远端肌腱由逐渐收窄的截面表示。肱二头肌长头从肩胛盂上缘出发，两头在 biceps_join 汇合，经 elbow_tendon 接至桡骨。参考 [Shoulder Anatomy and Normal Variants](https://pmc.ncbi.nlm.nih.gov/articles/PMC6251069/)，导向点及行程按项目几何拟合。

MotionRig 在肱骨局部坐标系中沿导轨搜索使两段路径总长最短的点。模板的肱二头肌导轨允许双向各 10 毫米，肩袖各 6 毫米。肌力力臂使用折线路径计算。肌腹横截面向导向点靠近，骨面距离场限制移动。斜方肌三束共享边界变换，初始贴骨阶段前后表面成对滑动。面内修正使用边中点与重心，优先保留顶点间隙和肌肉附着点。

两种检查都包含原来的六种姿势，以及左肩从 0° 到 150° 每 10° 取一次的组合姿势。右侧同时前伸、旋转和屈肘。--shoulder-sweep 检查顶点，目标区域相对静止值的新增深度超过 0.1 毫米会返回非零退出码。--shoulder-faces 还采样三角形中心和边中点，并检查双侧斜方肌和冈上肌相对静止值的新增深度是否超过 0.1 毫米。两个 CSV 的静止基线也用各自的采样方式计算。只比较同一文件内的 depth_mm 和 bind_mm。

### 肩部三角面接触

斜方肌三束在接缝共用节点。初始贴骨后按双侧 4608 个四面体求解，前后两层能独立变形。详见[全身肌肉与被动响应](studies/body-muscles.md)。冈上肌每圈 24 个点整体平移，两端固定。肩峰和肱骨头分别随肩胛和上臂运动，求解器根据上下骨面的距离差和法线，在截面内尝试居中和沿切线滑动。三角形沿候选方向扫过碰撞骨面，给出可退出的位置，再检查相邻面的交叉和采样深度。宽度不足时允许保留残余接触。检查程序比较双侧每圈 12 条对径，变化超过 0.002 毫米或冈上肌与肩峰、喙突、肩胛盂发生横穿时返回非零退出码。

表面接触球的模板半径为 2.5 毫米，普通三角面沿最长边按 4 毫米目标间距布点，检测到横穿时改为 1.625 毫米，细分上限从 24 段提高到 48 段。斜方肌实体阶段对横穿面进一步采样，保留最深接触和边中点、重心的支撑平面。每束另按参考体积加权抑制整体膨胀或收缩。末轮仍横穿肋骨时，沿胸廓后向扫过整面，并重新求解体积与接触。对于静止时精确重合的附着点，若写回单精度坐标使其落入骨内，则在目标坐标每轴相邻的浮点数中选取最近的骨外表示。检测仍使用实际输出坐标。

仅在 --shoulder-faces 模式下，斜方肌和冈上肌的 crossing_faces 和 bind_crossing_faces 分别记录当前和静止时横穿骨面的肌肉三角面数。每个肌肉面与每根骨骼在每组姿势中最多计一次。共面、仅边界相触和整面埋入不计为横穿。其余肌肉的这两列未检测。即使采样深度为零，仍保留有横穿的配对。added_mm 是一对肌肉和骨骼在两个姿势下各自最大采样深度之差，不能代表三角面交叉深度。上述检查使用简化碰撞骨骼和离散姿势，未覆盖姿势之间的连续运动或真实显示网格。

## Kimodo 原生 C++ 推理

Windows 下在项目根目录使用 PowerShell 7。目标 avatelier_kimodo 由 EVEngine 的 CMake 工程构建，需要已初始化的 EVEngine 子模块、VS C++20、CMake 及带 shaderc_combined 的 Vulkan SDK。引擎自身的源码配置阶段使用它的依赖包检查工具。生成的可执行文件不启动脚本解释器，不需要安装 NumPy、PyTorch、tokenizers 或 kimodo_gen。

先按仓库说明配置带 EVEngine 的 `build`。Kimodo 使用同一份模块缓存，单独打开宿主和字体模块，并把 `cmake/KimodoRuntime.cmake` 加进 EVEngine 工程。

~~~powershell
cmake -S . -B build
cmake -S third_party/EVEngine -B build/km-engine -C build/avatelier_engine-prefix/tmp/avatelier_engine-cache-Release.cmake -DEVENGINE_BUILD_HOST=ON -DEVENGINE_MODULE_font=ON "-DCMAKE_PROJECT_EVEngine_INCLUDE=$PWD/cmake/KimodoRuntime.cmake"
cmake --build build/km-engine --config Release --target avatelier_kimodo
$exe = "./build/km-engine/Release/avatelier_kimodo.exe"
& $exe --eve data/kimodo --out build/kimodo --duration 3 --steps 20
~~~

逐行输入 UTF-8 提示词，输入 /quit 或关闭标准输入释放显存。也可通过 --prompt "A person walks forward." 单次生成。--unconditional 跳过文本模型。--device R9700 检查引擎已选设备的名称，不能切换引擎设备。默认 90 帧、20 步，起始种子 42，每生成一段自动加一。C++ 的随机数序列和旧实验脚本不同。--noise 可读取固定的原始 float32 噪声，按帧排列，每帧 369 个数。

### 本地权重

将 [NVIDIA Kimodo-SOMA-RP-v1.2](https://huggingface.co/nvidia/Kimodo-SOMA-RP-v1.2) 的 model.safetensors 和 stats/motion 目录完整放在 --eve 指定的目录。body、global_root、local_root 各需要官方 mean.npy 和 std.npy。使用 [合并的 LLM2Vec FP16](https://huggingface.co/Aero-Ex/KIMODO-Meta3_llm2vec_FP16) 的 model.safetensors 和 tokenizer.json，默认放在 data/kimodo/text，也可以通过 --text-model 指定。遵守各自权重许可。

程序直接读取 Safetensors 和 NPY，使用词表及合并规则做字节级 BPE。文本编码仅针对该 32 层 LlamaBiModel 和 Llama 3 模板，包含模板最多 512 个 token。无条件输入可跳过约 15 GB 的文本权重。

### Vulkan 混合精度

设备支持所需 KHR 协作矩阵、半精度计算与存储时，使用 FP16 输入、FP32 累加。`cooperativeMatrixSubgroupSize()` 由 [EVEngine #865](https://github.com/EVEngine/EVEngine/pull/865) 在创建逻辑设备时探测并启用 16x16x16 的 FP16 输入、FP32 累加模式；当前 `third_party/EVEngine` 工作区已包含同一改动。权重在加载时分块，融合偏置、激活和半精度打包。满足共享内存和长度限制的动作注意力也使用协作矩阵。普通模式每批最多录制 20 步，批末等待栅栏。AVATELIER_KIMODO_PROFILE=1 开启可用的时间戳分析，每批只运行一步，不用于吞吐测试。

能力不足、嵌入时省略末尾的子组宽度参数或显式指定 --fp32 时，动作投影使用 Vulkan FP32。文本模型保留原有半精度权重。

### 嵌入引擎

[原生接口](https://github.com/EVEngine/Avatelier/blob/main/src/pose/kimodo/native.hpp) 的 Session 借用引擎设备。命令行通过 Graphics::create 和 initHeadless 启动一个无窗口引擎。在已有 Vulkan 渲染器中直接传入当前设备，无需再次初始化 Graphics。

~~~cpp
auto& d = backend.getDevice();
km::Device shared{d.physical_device.instance, d.instance,
                  d.getQueue(vkb::QueueType::graphics),
                  d.get_queue_index(vkb::QueueType::graphics),
                  backend.cooperativeMatrixSubgroupSize()};
km::Session session(shared, "data/kimodo", "data/kimodo/text");
auto clip = session.sample("A person walks forward.", 90, 20, 42);
~~~

每个设备长时间保留一个会话，销毁 Graphics 前先销毁 Session。在引擎队列所属线程、没有其他线程并发提交同一队列时调用。推理使用独立命令池、描述符池和栅栏，不销毁引擎的设备或队列。两套权重、完整词表和最近 16 个提示词的特征保存在 DEVICE_LOCAL 缓冲区。参数合计约 14.53 GiB（FP32 动作路径约 15.03 GiB），另需临时张量及驱动开销。物理显存驻留受操作系统调度影响。连续请求相同配置及提示词时重放命令缓冲，更新噪声和采样步数计数器。

Motion.joints 按帧排列，每帧 SOMA 30 个关节，位置单位米，世界旋转为行优先 3×3 矩阵。命令行保存 motion-NNNN.npz 和同名 CSV。NPZ 含 posed_joints 和 global_rot_mats。CSV 的 frame 从 0 开始，根位移相对首帧，单位毫米，角度单位度，列名对应 MotionRequest.pose。四肢使用父坐标系下的骨段方向和夹角近似映射，未转移手指和足接触标签，也未进行足锁定。每次生成返回独立完整片段，未实现逐帧流式输出和跨片段融合。

### 验证

~~~powershell
./tests/check_kimodo_native.ps1
~~~

测试在同一个进程中连续发出 15 个请求。检查进程是否加载 Python DLL，验证 NPZ 和 CSV 的帧数及数组大小，检查所有关节数据是否有限。total 计入推理、重定向和写盘，不含冷启动、绘制或播放。

#### R9700 优化前的原生版本实测

Windows Release，无窗口 EVEngine Vulkan，AMD Radeon AI PRO R9700，复用图形队列族 0。每种设置在一个新进程内运行 15 次，其中第 1 次单独计时，随后 4 次重复、5 次新提示词、5 次切回缓存提示词。下表为秒，后三列为中位数。

| 帧数 / 采样步数 | 启动含模型加载 | 首段 | 重复 | 新提示词 | 切回缓存 |
|---|---:|---:|---:|---:|---:|
| 90 / 20 | 15.8282 | 1.9278 | 0.6619 | 0.7223 | 0.6592 |
| 30 / 4 | 14.5288 | 0.7838 | 0.1895 | 0.2156 | 0.1464 |

第二组复测命令为 ./tests/check_kimodo_native.ps1 -Frames 30 -Steps 4。缩短到 4 步时没有验证动作质量与 20 步相当。两组都达到片段预生成吞吐要求。同步提交会等待计算完成，未测同队列渲染游戏时的帧时间。

单独使用固定噪声和提示词 A person walks forward. 对照迁移前的 90 帧 20 步 Vulkan 输出，两份 NPZ 的关节位置和全局旋转数组最大绝对差均为 0。该对照覆盖本地测试所用的模型、驱动和输入。

#### R9700 混合精度复测

沿用上述请求顺序。每格为两轮独立测试各自的 total 中位数，单位毫秒。每轮每配置 15 段，首段不参与中位数。Vulkan 使用 64 线程子组，启动 14.80–15.06 秒。PyTorch 2.9.1+ROCm 7.2.1 的本地对照使用 FP16 文本和 Transformer 层、FP32 输入输出投影与 DDIM，合批 CFG，计时前后同步，未使用 torch.compile。两组在同一个 PyTorch 进程中依次运行，加载 11.74–13.05 秒，不含导入。两端同权重、提示词、种子序列，随机数实现不同。仅对照程序使用 Python。

| 帧 / 步 | 后端 | 重复 | 新提示词 | 切回缓存 |
|---|---|---:|---:|---:|
| 90 / 20 | Vulkan | 143.0 / 155.7 | 160.6 / 160.4 | 119.7 / 119.7 |
| 90 / 20 | PyTorch | 170.1 / 214.2 | 229.0 / 222.4 | 183.8 / 161.5 |
| 30 / 4 | Vulkan | 25.1 / 25.3 | 83.4 / 82.4 | 38.0 / 38.1 |
| 30 / 4 | PyTorch | 35.9 / 36.2 | 88.0 / 84.9 | 43.9 / 42.9 |

短片段新提示词第二轮纯推理中位数分别为 80.5 和 82.9 毫秒，差距小于单次波动。连续生成结果不能外推至冷启动、其他长度或游戏渲染并发场景。

使用 ./tests/compare_kimodo_native.ps1 -Reference 旧版目录 -Candidate 新版目录 对照相同输入的原生 FP32 和第一轮混合精度结果。90 帧组 40500 个世界坐标关节样本的平均欧氏距离为 0.785 毫米，最大 7.946 毫米。30 帧组 13500 个样本平均 0.393 毫米，最大 5.271 毫米。该检查未评估足滑或感知质量。

#### 文本投影缓存与合并提交

相同帧数和步数的有条件请求共用动作命令缓冲。16 个缓存槽各保存根节点和身体模型的两份 1024 维投影，每次请求上传槽号。新提示词使用独立命令池和描述符池录制文本编码，与首批采样一起提交，批末栅栏完成后才释放文本临时缓冲。文本编码与动作之间通过计算屏障保证可见性。

沿用上述测试，依次运行 Vulkan、PyTorch FP16 和 Vulkan。每格为 total 中位数，单位毫秒。期间观察到后台 CPU 密集进程数量变化，无法据此估算相对上一版本的稳定加速比。

| 帧 / 步 | 后端 | 重复 | 新提示词 | 切回缓存 |
|---|---|---:|---:|---:|
| 90 / 20 | Vulkan 第一轮 | 157.6 | 350.7 | 141.6 |
| 90 / 20 | PyTorch | 238.6 | 271.9 | 241.9 |
| 90 / 20 | Vulkan 第二轮 | 98.0 | 126.0 | 89.3 |
| 30 / 4 | Vulkan 第一轮 | 44.4 | 185.1 | 50.1 |
| 30 / 4 | PyTorch | 116.6 | 245.3 | 116.1 |
| 30 / 4 | Vulkan 第二轮 | 49.4 | 196.0 | 63.6 |

两轮共 60 个 NPZ 的 SHA-256 均与上一版混合精度对应输出相同。在同设备、同驱动、同模型与相同请求顺序下，可在 check_kimodo_native.ps1 命令后加 -Reference 旧版对应配置的输出目录 进行逐文件检查。

#### 文本编码命令重放

在同一个动作配置下，文本编码器按 16 个词元向上取整，保留最近一个长度区间的命令缓冲、描述符和临时张量。新提示词只更新词元 ID、投影槽号、实际长度与池化系数。所有词表页保持绑定，只有匹配的页写入对应行。注意力与池化排除补齐行。换到不同长度区间会重录文本命令，切换动作配置也会清空临时缓冲。驻留权重仍约 14.53 GiB，临时张量另计。

在 R9700 上先运行上版再运行新版，沿用 15 个请求的 total 中位数，单位毫秒。表中两项依次为上版和新版。进程启动及重复请求耗时波动较大，结果只描述此次运行。

| 帧 / 步 | 重复 | 新提示词 | 切回缓存 |
|---|---:|---:|---:|
| 90 / 20 | 90.9 → 98.5 | 132.6 → 116.3 | 88.2 → 90.1 |
| 30 / 4 | 18.8 → 30.9 | 60.6 → 66.0 | 19.4 → 18.8 |
| 30 / 4 长短交替 | 74.6 → 35.3 | 230.7 → 96.9 | 15.0 → 22.8 |

~~~powershell
./tests/check_kimodo_native.ps1 -Frames 30 -Steps 4 -MixedLengths
./tests/check_kimodo_native.ps1 -Frames 30 -Steps 4 -Continuous
~~~

-MixedLengths 检查不同词元长度间切换。-Continuous 首次预热后连续生成 40 个不同的数字提示词，再回访第 1 和第 40 个，仅统计中间 40 次。两种模式均可用 -Reference 与同配置的旧版本输出进行逐字节比较。
连续 40 个新提示词的中位耗时为 86.9 → 142.1 毫秒，启动耗时为 30.1 → 57.6 秒。该轮持续吞吐下降，尚不能判断原因。上述四组共 88 个新版 NPZ 与上版逐字节一致。

#### R9700 矩阵内核预取与时间戳

文本投影一次预载 4 个相邻 K 块，动作投影一次预载 2 个。每块宽 16，保持原有 FP32 累加顺序。文本和动作分别使用独立的 Vulkan 时间戳区间，按队列有效位数处理回绕，按 timestampPeriod 换算为微秒。以下命令测量 4 个新提示词，剔除首个请求后取各项中位数。

~~~powershell
$env:AVATELIER_KIMODO_PROFILE='1'
try {
    @('A person takes 1 steps.','A person takes 2 steps.','A person takes 3 steps.','A person takes 4 steps.','/quit') |
        ./build/km-engine/Release/avatelier_kimodo.exe --duration 1 --steps 4 --out build/kimodo/gpu-profile
} finally {
    Remove-Item Env:AVATELIER_KIMODO_PROFILE
}
./tests/check_kimodo_native.ps1 -Frames 30 -Steps 4 -Continuous
~~~

| GPU 区间，毫秒 | 上版 | 预取 |
|---|---:|---:|
| 文本编码总计 | 28.515 | 26.327 |
| 文本 QKV | 4.972 | 3.687 |
| 文本门控和上投影 | 12.751 | 12.523 |
| 文本下投影 | 6.794 | 6.319 |
| 动作最后一个采样步 | 3.792 | 3.783 |
| 其中第二个前馈投影 | 0.930 | 0.913 |

时间戳覆盖 GPU 命令区间，含相邻屏障，未拆分 CPU 等待。分析模式每步提交，动作只读取最后一步。正式对比关闭分析模式。连续测试依次运行上版、新版、PyTorch、新版、上版。各 Vulkan 版本合并两轮共 80 个计时样本，PyTorch 一轮 40 个。P95 取排序后第 ceil(0.95 × 样本数) 项。单位为毫秒，含重定向和写盘。

| 版本 | 第一轮中位数 / P95 | 第二轮中位数 / P95 | 全部中位数 / P95 |
|---|---:|---:|---:|
| 上版 | 40.70 / 44.9 | 40.50 / 56.0 | 40.55 / 48.4 |
| 预取 | 38.80 / 51.3 | 40.55 / 43.2 | 39.00 / 45.7 |
| PyTorch FP16 | 69.65 / 76.55 | — | 69.65 / 76.55 |

上版在此次复测中也未出现之前 142.1 毫秒的中位延迟。无法归因于单一改动，第一轮新版 P95 仍高于旧版。两次新版连续测试各 43 个文件和标准测试 30 个文件均与上版对应 NPZ 逐字节相同。

| 标准测试，每格为 Vulkan / PyTorch FP16 中位毫秒 | 重复 | 新提示词 | 切回缓存 |
|---|---:|---:|---:|
| 90 帧 20 步 | 90.3 / 184.1 | 112.1 / 175.4 | 93.2 / 148.5 |
| 30 帧 4 步 | 32.9 / 35.9 | 41.4 / 70.1 | 13.4 / 28.7 |

PyTorch 使用上述本地 ROCm 对照实现，连续测试也限制为 16 个缓存槽。标准测试每配置各跑一轮。结果仅适用于该无窗口负载。

#### R9700 文本门控与上投影融合

协作矩阵路径在一次调度内计算 gate_proj、up_proj 和 SiLU 乘积。两个投影共用输入块，在工作组共享内存中保留 FP32 累加结果，最终只写一份 FP16 激活供 down_proj 使用。每层由三次调度减少到一次，32 层合计省去 64 次调度及对应屏障。补齐后词元数是 32 的倍数时，一个子组同时处理两块 16 行输入，复用相同的权重。其余长度保持单块。普通 Vulkan 路径仍分开计算。

在同一 R9700 上分别用 11 个短提示词和 11 个长提示词采集时间戳，每组跳过首条。以下为剩余 10 条的 GPU 中位耗时，单位毫秒。旧版将每个请求的 gate_up 与 silu 区间相加，新版读取 gate_up_silu。

| GPU 区间 | 上版 | 融合后 |
|---|---:|---:|
| 短提示词门控、上投影与激活 | 12.644 | 12.326 |
| 长提示词门控、上投影与激活 | 13.441 | 12.901 |
| 短提示词文本编码 | 26.156 | 25.543 |
| 长提示词文本编码 | 27.489 | 25.893 |

关闭时间戳，以下命令依次发送 41 个短提示词与 41 个长提示词。每组第一条用于预热，其余 40 条统计 total，含重定向和文件输出。可加 -Exe 指定旧程序或 -Reference 指定基准输出目录。

~~~powershell
./tests/check_kimodo_native.ps1 -Frames 30 -Steps 4 -GateBenchmark
~~~

两轮顺序为旧、新、新、旧。每个版本每类 80 条计时样本。单位为毫秒，合并中位数和 P95 由日志中逐条 total 计算。两轮新版共 164 个 NPZ 均与旧版对应文件逐字节一致。

| 工作负载 | 第一轮中位数 | 第二轮中位数 | 合并中位数 | 合并 P95 |
|---|---:|---:|---:|---:|
| 短提示词上版 | 39.2 | 38.9 | 38.95 | 50.0 |
| 短提示词融合后 | 38.7 | 38.7 | 38.70 | 44.1 |
| 长提示词上版 | 39.6 | 39.8 | 39.65 | 40.3 |
| 长提示词融合后 | 39.2 | 38.9 | 39.00 | 39.7 |

短提示词第二轮 P95 从 43.7 上升到 44.1 毫秒，尾延迟改善未在两轮中一致复现。测试使用 30 帧、4 步、无窗口模式，未测其他长度和并发渲染。
