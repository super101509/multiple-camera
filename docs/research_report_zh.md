# 多相机（全局相机 + 手眼相机）机器人视觉追踪：深度调研与选题设计

> 面向：与 Prof. Zhaozheng Yin（Stony Brook University）合作的多相机项目
> 调研时间：2026-12-12 ｜ 方法：两轮多智能体调研（5 个调研方向 + 逐条对抗式核查；3 个独立视角出题 + 新颖性审判 + 综合 + 批判）
> 证据原则：论文均来自本次实际检索到的 arXiv/期刊/项目页面并给出链接；核查未通过或无法核实的内容在第 10 节单列，**请勿在给 Yin 的材料中当作事实使用**。

---

## 0. 一页结论（TL;DR）

**推荐题目**：**Don't Pick the Twin：固定相机与腕部相机之间、基于机械臂运动学的"长得一样的果实"全局数据关联**
（Kinematically-Linked Global Data Association of Look-Alike Fruit between a Fixed Camera and a Wrist Camera）

**一句话**：固定（全局）RGB-D 相机维护整株植物上每个果实的身份台账。机械臂关节编码器、手眼变换及其不确定性，把这个台账"投影"到运动中的腕部相机里。用细胞追踪风格的全局数据关联，把选中果实的身份从全局视角**交接（handoff）**给腕部视角，并完成另外几件事：遮挡后**重新捕获**目标；为只有腕部能看到的果实**新建**轨迹；摘下后**注销**；把摘后的场景**回写**台账。配套发布第一个"全局 + 腕部同步、跨视角果实 ID 一致"的数据集 HandoffBench-Fruit，以及交接成功率、重捕获时延、错摘双胞胎率等新指标。

**为什么值得做（证据）**：
- 采摘机器人正在收敛到"全局 + 腕部"双相机配置。UIUC 的 Detect2Grasp 实验中，只用底座相机伸手抓取的成功率是 **0%**（n=15，误差 6.8 cm）；指间加一个小 RGB 相机后，实验室 **87.5%**、田间 **85.0%**（[arXiv 2501.19395](https://arxiv.org/abs/2501.19395)）。固定相机 + 腕部相机融合后，采摘点误差从 **24.02 mm 降到 4.40 mm**，成功率从 77.7% 升到 88.8%（[Beldek 2025](https://arxiv.org/abs/2502.12406)）。
- 单一全局相机看不全：蓝莓簇只有 **40.3%** 在全局相机视野内（[CLASP 2026](https://arxiv.org/abs/2609.18051)）。RGB-D 测量的果心误差在 30 cm 处是 3.13 mm，到 150 cm 涨到 24.72 mm（Liu 2025，经 CLASP 引用）。
- 规模最大的苹果田间系统（MSU 2026，1,738 次采摘，成功率 80.0%）只用一台固定 ToF 相机，并称手眼相机会带来模糊和深度劣化。但同一篇论文的讨论部分又写道："在末端执行器上或附近安装相机，可以在最后接近阶段进行视觉伺服，实时修正位置估计"（[arXiv 2606.14089](https://arxiv.org/abs/2606.14089)，已直接核对 PDF 原文）。
- **真正缺的不是第二个相机，而是"身份"**。现有系统的做法有三种：腕部重新检测后伺服到最居中的那个果实（Detect2Grasp）；沿用过期的全局坐标（Seol 2026、HarvestPoint-ACT）；或在共装于采摘头上的相机之间对**单个**目标做一次反投影（Robofruit）。没有找到经过评测的"静态相机 ↔ 运动腕部相机、多个外观相同实例"的身份交接方法、数据集或指标。

**为什么适合 Yin**：
- 方法上，这正是他博士以来"遮挡下跟踪 + 全局数据关联"主线的直接延伸：Yin & Collins CVPR 2007/2008；Bise, Yin & Kanade, ISBI 2011，细胞追踪的全局数据关联。
- 它也是他 ECCV 2026 两篇机器人论文的自然后续：
  - **Exo2EgoPolicy** 处理"外参未知、单个手-物对"的外视角/自我视角对齐，本项目处理"外参已知但有噪声、多个外观相同物体"。
  - **SplitDiffGrasp**（Fixed Reality, Diffused Possibility）的编码器本身就是 K=4 视角的跨视角对比预训练。
- 他的主要机器人/3D 学生 Hritam Basak 已于 2026 年 5 月毕业去了 Amazon Robotics，而他的主页正在招 Fall 2027 方向含 Robotics 的博士生。这个题目正好补上这条线。

**主场景**：设施农业中的草莓/樱桃番茄采摘（实验室全年可做，长岛有田间窗口）。迁移场景：蓝莓/葡萄等簇生作物、苹果果墙、温室/垂直农场监测、工厂人机协作、手术/实验室自动化。

**有没有比采摘更好的场景？没有。** 第三轮专门在采摘以外找了 18 个候选场景（手术、实验室、显微镜、工厂、医疗等），经过核查和盲评，没有一个明显更好（中等置信度）。最接近的是"手术缝针台账"，但前提条件更多。详见 4.1。

**第一步**：用 2 周做一个"判定实验"（go/no-go），量化纯几何方法（Robofruit 式反投影、HarvestPoint-ACT 式保守规则）在哪些条件下会错摘双胞胎。拿着这张"失效区域图"去见 Yin，而不是只拿一个想法。

---

## 1. Prof. Zhaozheng Yin 研究画像

### 1.1 已核实的基本信息

| 项目 | 内容 | 来源 |
|---|---|---|
| 职位 | SUNY Empire Innovation Associate Professor，Stony Brook 计算机系 + 生物医学信息学系；AI Innovation Institute (AI3) 成员 | [CS 主页](https://www.cs.stonybrook.edu/node/104147)、[个人主页](https://www3.cs.stonybrook.edu/~zyin/) |
| 教育/经历 | 清华自动化本科 → UW-Madison ECE 硕士 → Penn State CSE 博士（2009，导师 Robert Collins）→ CMU 机器人研究所博士后（2009–2011，与 Takeo Kanade、Mei Chen）→ Missouri S&T（2011–2019）→ 2019 年 9 月加入 Stony Brook（与 Haibin Ling、Michael Ryoo 同批 EIP 引进） | [Bio](https://www3.cs.stonybrook.edu/~zyin/Bio.html)、[SBU 新闻](https://www.cs.stonybrook.edu/about-us/News/three-suny-empire-innovation-program-professors-join-cs-and-ai-institute) |
| 荣誉 | NSF CAREER（2014，IIS-1351049，显微图像分析）；其**课题组**获 CVPR 2009 Best Doctoral Spotlight、MICCAI 2012 Young Scientist Award | [MS&T 新闻](https://news.mst.edu/2014/05/yin-receives-nsf-career-award/) |
| 学术服务 | MICCAI 2026、ECCV 2026 领域主席（AC）；此前任 ICCV 2025、MICCAI 多届、CVPR 2017、ECCV 2020、WACV 等 AC | 个人主页 |
| 招生 | 主页写明 Fall 2027 招收 CV、ML、生物医学图像分析、**Robotics** 方向博士生 | 个人主页（联系前请再看一次） |
| 当前资助（论文致谢中出现） | NSF CMMI-2246673、NSF CAIF-2331769、SUNY AI Platform Award；NSF RI: Small "Shape Configuration Learning and Its Applications"（2024–2027，与 Haibin Ling） | [arXiv 2610.39293](https://arxiv.org/abs/2610.39293)、Research Connect |

### 1.2 研究主线与"多相机"的接口

| 主线 | 代表工作 | 与本项目的接口 |
|---|---|---|
| **跟踪与数据关联**（起家主线） | Yin & Collins：机载/热成像视频中遮挡后的跟踪与重检测（CVPR 2007/2008）；Bise, Yin & Kanade："Reliable Cell Tracking by Global Data Association"（ISBI 2011，tracklet 的全局关联，MAP + 线性规划）；细胞追踪数据集（Sci Data 2018） | 果实 ≈ 细胞：大量小、外观相似、频繁遮挡的目标。腕部相机 ≈ 位姿已知的"移动显微镜" |
| **智能制造 / 人机协作**（与 Ming Leu） | NSF NRI "Intelligent Human-Robot Collaboration for Smart Factory"（Yin 为研究者之一）；工人活动识别（IMU + 相机，[1908.07519](https://arxiv.org/abs/1908.07519)）；搭建过顶部 + 侧面两台 C920 相机的实时装配识别系统（但识别只用了顶部相机，**并非多视角融合**） | 他有实际搭过多相机系统的经验，静态相机 + 机械臂的场景他熟悉 |
| **3D / 机器人 / 具身**（Hritam Basak，部分与 Amazon 合作） | ECCV 2026 *Fixed Reality, Diffused Possibility*（[SplitDiffGrasp](https://github.com/hritam-98/SplitDiffGrasp)：确定性/随机隐变量拆分的杂乱抓取，编码器为 K=4 视角对比预训练的 MultiViewEncoder）；ECCV 2026 *Exo2EgoPolicy: Pose-Aligned Cross-View Policy Learning*（外参未知下外视角到自我视角的 SE(3) 转换）；NeurIPS 2025 ViSPLA；IROS 2025 单图转 3D | **最直接的钩子**：跨视角 + 机器人抓取，且团队刚失去主力学生 |
| **手术场景重建** | MICCAI 2025 D4Recon；MICCAI 2026 PhysioSplat（物理先验的动态高斯泼溅） | 内窥镜 ≈ 位姿已知的"腕部相机"，手术室相机 ≈ 全局相机，可作迁移场景 |
| **标注高效学习** | CVPR 2023 半监督分割；MICCAI 2023/2024；ECCV 2024 *Forget More to Learn More*；CVPR 2025 SemiDAViL；MICCAI 2021 主动学习细胞计数；WACV/ECCV 2026 小样本分割 | 跨视角一致性可以作为"免费"伪标签，即本项目的标注高效章节 |
| 其他（2025–2026） | 红外小目标/伪装检测 CCDNet；多模态 LLM（MM-When2Speak、GLARE）；视觉生成（NeurIPS 2026）；CT/光学多普勒层析重建；可穿戴相机 + IMU 步态数据集 | CCDNet 的"在干扰物中找伪装小目标"≈ 在叶子和相似果实中找目标果实 |

### 1.3 他的"口味"与切入建议
- **发表风格**：方法驱动的深度学习论文（CVPR/ECCV/NeurIPS/MICCAI/WACV/IROS）。反复出现的主题是：解耦（确定/随机、位姿/外参）、不确定性、物理/几何先验、时序建模、标注效率，而且题目都很好记。
- **切入方式**：把它包装成**以采摘机器人为测试平台的 CV/ML 问题**，不要写成农业应用论文。他**没有任何农业论文**，只在 2019 年的报告 "Vision + X" 摘要里提到过 precision agriculture。
- **时机**：Basak 毕业后，机器人/3D 线目前没有在读主力学生；主页又在招 Robotics 方向。一个能接手 SplitDiffGrasp/Exo2Ego 代码线的多相机项目，正好填补这个空缺。

---

## 2. 学术研究背景

### 2.1 采摘机器人的相机配置（2019–2026）

| 配置 | 代表系统 | 要点 |
|---|---|---|
| 仅全局（eye-to-hand） | MSU 双臂苹果机器人：1 台固定 ToF，距工作区约 1 m（[2506.05714](https://arxiv.org/abs/2506.05714)、[2606.14089](https://arxiv.org/abs/2606.14089)）；MSU 2022 双固定相机融合（F1 90.5%→93.92%，[2203.00582](https://arxiv.org/abs/2203.00582)） | 视野稳定，但机械臂会遮挡全局相机，远距离深度不准 |
| 仅腕部（eye-in-hand） | SWEEPER 甜椒（RGB-D + 闪光灯）；Harvey 甜椒（单 SR300，先远景扫描再近景，[1810.11920](https://arxiv.org/abs/1810.11920)）；HarvestPoint-ACT（腕部 D405，[2608.18446](https://arxiv.org/abs/2608.18446)） | 近距离精确，但会丢失全局上下文，目标可能移出视野，相邻的相似果实会"抢走"目标 |
| 每臂一组立体相机 | 新西兰 4 臂猕猴桃机器人（采收率 51%，每果 5.5 s） | 成簇的果实对相机"不可见" |
| **全局→局部混合** | Detect2Grasp（D435i 云台 + 指间 RGB）；Beldek 2025（固定 + 腕部 D415 融合）；CLASP 蓝莓（ZED2 + D435）；黑莓软体臂（6 cm 内从全局切换到腕部，[2303.08947](https://arxiv.org/abs/2303.08947)）；Seol 2026（[2611.07293](https://arxiv.org/abs/2611.07293)）；A3N 苹果（Wang et al., COMPAG 2022） | **趋势所在**，但都没有做多实例的身份交接 |
| 专门的感知臂 | HortiBot（第三条臂携带 ZED2i + D405，在线数据关联，[2403.15306](https://arxiv.org/abs/2403.15306)） | 双倍硬件 |
| 末端相机阵列 | 3D Move To See（IROS 2019） | 主动寻找最佳视角 |

### 2.2 "全局 + 腕部"为什么有用：定量证据
- **只有全局相机行不通**：Detect2Grasp 仅用底座相机，成功率 0%、误差 6.8 cm；指间 RGB 伺服后为 87.5%（实验室）/ 85.0%（田间，10.98 s）；把 D405 装在夹爪附近只有 60%。
- **融合后误差大幅下降**：Beldek 2025 的单相机误差 24.02 mm，解析融合 14.25 mm，AdaBoost 融合 4.40 mm（真值来自动捕）。
- **全局视野不完整**：CLASP 全局相机只看到 29/72 簇；遮挡等级从无到重时，GDA-YOLO11 的采摘成功率从 92.59% 降到 22.22%，单视角补全被遮挡部分的方法只带来约 3.5 个点的提升（[2602.23953](https://arxiv.org/abs/2602.23953)）。
- **田间失败主要来自感知**：MSU 2025 分析了 130 段视频，遮挡 207 次、成簇 159 次，而吸盘类失败共 80 次。

### 2.3 反方观点（审稿人一定会提）
1. **MSU：固定相机更好，手眼相机会模糊、深度会劣化。** 但这只是断言，没有测量；同一篇论文又把末端相机伺服列为未来工作。→ 我们用实测的"腕部模糊/深度包络"来回应。
2. **Harvey 式单腕部相机主动换视角就够了。** 但需要额外扫描：Harvey 36.9 s 的周期里检测占约 4.3 s。→ 把它作为基线。
3. **UMI / 纯腕部数据范式。** 但多个外观相同的实例需要持久的全局身份。→ 作为对照讨论。
4. **"标定好了几何就够了"**：Robofruit 有反投影关联（[2301.03947](https://arxiv.org/abs/2301.03947)），MOT-DETR 对中等位姿噪声不敏感（[2311.15674](https://arxiv.org/abs/2311.15674)）。→ 这是**最核心的风险**，所以第一步先**测量**纯几何方法在什么条件下失效。

### 2.4 果实跟踪与数据关联现状
- 果实多目标跟踪（MOT）仍然偏弱：MinkSORT 的 HOTA 只有约 44.8%（[2307.05219](https://arxiv.org/abs/2307.05219)）；WUR 温室番茄多视角 3D MOT 计数误差 ≤5.08%，跟踪准确率最高 71.47%（[2211.02760](https://arxiv.org/abs/2211.02760)）；AgriSORT 因果实外观相同只用运动信息（[2309.13393](https://arxiv.org/abs/2309.13393)，数据来自腕部 D435i）；MOT-DETR 加合成数据后 HOTA 从 13.05 升到 59.63。
- 防重复计数依赖 3D 几何：SfM 校正、"果实星座"匹配（[2602.04722](https://arxiv.org/abs/2602.04722)）、3D 重识别（Fusaro et al., [2411.07799](https://arxiv.org/abs/2411.07799)）、4D LiDAR-RGB 关联（[2409.19786](https://arxiv.org/abs/2409.19786)）。
- **跨相机交接几乎是空白**。Robofruit 的相机都装在采摘头上，相互外参固定，只在初始位姿对单个目标反投影一次。CLASP 每次扫描都重新初始化跟踪。HortiBot 没有静态相机。

### 2.5 主动感知（Next-Best-View）
基本都是**单个腕部相机**：语义 NBV（真实温室中 7 个视角找到 82.7% 的目标部位，Biosystems Eng. 2024）、梯度 NBV（ICRA 2024）、几何感知 3D 场景图（3 次内找到遮挡 <20% 视角的果实占 96.9%，[2612.15420](https://arxiv.org/abs/2612.15420)）。**没有找到"用静态全局相机引导腕部相机下一个视角"的工作。**

### 2.6 通用机器人/视觉领域
- **腕部 + 第三人称相机已成为数据标准**：ALOHA（4 相机，含 2 个腕部）、DROID（2 台外部 ZED 2 + 腕部 ZED Mini，[2403.12945](https://arxiv.org/abs/2403.12945)）、π0（2–3 路图像，[2410.24164](https://arxiv.org/abs/2410.24164)）。Hsu et al.（ICLR 2022，[2203.12677](https://arxiv.org/abs/2203.12677)）发现：腕部视角看得够多时，样本效率和分布外泛化更好，否则需要第三人称视角。
- **多视角策略很脆弱**：相机平移 1.6 m 后 π0.5 掉到 13.3%（[CoRe-VLA](https://arxiv.org/abs/2609.37150)）；腕部扰动下 39.2%（[WARP-VLA](https://arxiv.org/abs/2610.11508)）；"视角坍缩"是对抗训练诱发的（[2609.33707](https://arxiv.org/abs/2609.33707)）。2026 年做 VLA 相机鲁棒性的论文很多，**不建议正面竞争**。
- **跨视角关联**：ego-exo 物体对应仍远未解决（VGGT-Segmentor 67.7/68.0 IoU，[2604.13596](https://arxiv.org/abs/2604.13596)）；DIVOTrack（[2302.07676](https://arxiv.org/abs/2302.07676)）面向移动相机下的行人；MVTracker（ICCV 2025，[2508.21060](https://arxiv.org/abs/2508.21060)）需要已知的**静态**相机位姿。**这些方法都没有利用机器人运动学**，而全局 + 腕部配置恰好免费提供这一信息。
- **手眼标定**：经典的 AX=XB；EasyHeC（[2305.01191](https://arxiv.org/abs/2305.01191)）；2026 年下半年出现腕部 + 固定相机一次性无标靶标定 AnchorHEC（[2611.02884](https://arxiv.org/abs/2611.02884)）、时空标定 SyncHeC（时延误差约 2.7 ms，[2611.02999](https://arxiv.org/abs/2611.02999)）、MEMS-HEC（[2612.06050](https://arxiv.org/abs/2612.06050)）。→ **标定不是本项目的主张**，只作为工具和基线。
- **3D 基础模型 / 基础跟踪器**：VGGT（CVPR 2025）、MASt3R、SAM 2/3、CoTracker3、FoundationPose，都可以直接拿来当组件。

### 2.7 研究空白汇总
1. 位姿已知的运动相机与静态相机之间、**多个外观相同实例**的身份一致关联与交接（含新生、消亡、遮挡间隙）。
2. 以可靠性/不确定性为依据的视角融合，取代按距离阈值的规则切换。
3. **没有**同步的"全局 + 腕部 + 关节状态 + 标定 + 跨视角果实 ID"公开数据集，交接/重捕获也没有标准指标。
4. "手眼相机会模糊"缺乏实测数据。
5. 野外的标定漂移、算力受限下的多流调度（中长期方向）。

---

## 3. 推荐 Idea 的详细设计："Don't Pick the Twin"

> 这个设计来自三个独立视角（方法优先、系统优先、可行性优先）提出的 6 个方案：经过 arXiv 对抗式新颖性审判，以"可行性优先"方案为主干，嫁接其他方案的优点，最后按批判者意见修正。

### 3.1 研究问题
- **RQ1（失效区域图）**：纯几何交接规则（B3 Robofruit 式反投影、B4 HarvestPoint-ACT 式保守规则、B5 运动学投影 + 匈牙利匹配）的错摘双胞胎率（WTR）和 ID 切换率，如何随以下因素变化：相邻果实间距/果径、全局深度不确定性（距离与冠层遮挡）、机械臂速度、**实测**的低成本臂正运动学误差和手眼误差、腕部有无深度、接近过程中叶片再遮挡？
- **RQ2（关联）**：在 RQ1 显示失效的区域里，带新生/消亡/间隙假设的滑窗全局数据关联，能否比逐帧匹配显著降低 WTR 和重捕获时延（RAL）？
- **RQ3（学习部分）**：学习得到的逐果实异方差不确定性，以及跨视角外观 + 星座嵌入，能否在几何有歧义时带来可测的增益？
- **RQ4（标注效率，W2G）**：近距离腕部相机能否"教会"固定相机，提升其对**部分可见**果实的完整轮廓、尺寸和成熟度判断？在相同人工标注预算下，能否超过 SAM 3 零样本？
- **RQ5（闭环）**：交接更好之后，连续采摘中的错摘次数和采收完整度是否更好？手眼相机在什么速度×距离组合下可靠（实测包络）？

### 3.2 系统架构

```mermaid
flowchart LR
  G[固定全局 RGB-D 相机 G] --> DET1[检测 + SAM2/3 掩码<br/>3D 高斯 + 学习不确定性]
  DET1 --> GATE[机械臂感知门控<br/>URDF 渲染遮挡]
  GATE --> L[(果实身份台账<br/>可见/臂遮挡/叶遮挡/腕部新生/已摘)]
  J[关节编码器 + URDF<br/>手眼 X, 时延 δ] --> P[运动学投影先验<br/>传播协方差]
  L --> P
  W[腕部相机 W<br/>D405 或指间 UVC] --> DET2[腕部跟踪<br/>正运动学消除自运动 + 模糊评分]
  P --> F[逐帧跨视角融合<br/>带空槽的匈牙利匹配]
  DET2 --> F
  F --> A[滑窗全局关联 LP/ILP<br/>进入/离开/延续/间隙/新生/消亡]
  A --> T[目标滤波 + 重捕获 → 伺服]
  T --> PICK[采摘事件] --> L
  W -. W2G 伪标签 + 主动标注队列 .-> DET1
```

**关键公式**：腕部相机在全局相机坐标系下的位姿为 `T_g←w(t) = T_g←base · FK(q_{t−δ}) · X`。投影协方差由全局深度、编码器、手眼和时延四个误差源一阶传播得到：`Σ_proj = J_μ Σ_k J_μᵀ + J_q Σ_q J_qᵀ + J_X Σ_X J_Xᵀ + σ_δ² (J_t v)(J_t v)ᵀ`，并用 NEES/NIS 检验协方差是否标定准确。

### 3.3 模块

| 模块 | 做什么 | 怎么做 | 与 Yin 的连接 |
|---|---|---|---|
| **M0 平台/同步/标定/包络** | 低成本可复现平台；实测正运动学误差图、手眼 X、时延 δ 及其分布；第 1 个月完成**腕部模糊/深度包络**实验（速度×距离×曝光×快门） | ChArUco + easy_handeye2；以 AnchorHEC / SyncHeC / MEMS-HEC 作对照；用 LED 闪烁或快速移动的标定板测**逐帧时间戳抖动**，而不只估一个常数偏移；USB3 控制器分开 | 延续他 Sci Data 2018 做跟踪基准的严谨传统；把 MSU 的断言变成实测数据 |
| **M1 固定相机果实台账** | 记录每个果实 ID 的 3D 状态、成熟度和状态机；机械臂经过时轨迹不删除 | YOLO-seg + SAM 2/3 → 3D 高斯；按关节状态渲染 URDF 生成臂掩码（Know Thyself 已有先例，**不作为贡献**） | 细胞追踪状态机：进入/离开/遮挡/消失；台账 ≈ 植株的"谱系表" |
| **M2 运动学投影先验** | 每个台账条目在腕部图像中的预测椭圆、深度和可见概率 | 上面的协方差传播公式 | 与 Exo2EgoPolicy 互补（他处理外参未知，这里处理外参已知但有噪声） |
| **M3 腕部跟踪** | 快速接近时保持稳定的腕部 tracklet | SAM 2 视频记忆 + 检测；用正运动学精确消除自运动；按 M0 的模糊评分降权；只有 RGB 时用连续帧 + 正运动学三角化 | Yin & Collins 在相机运动下的跟踪与重检测（CVPR 2007/2008），只是这里相机运动由运动学**已知** |
| **M4 学习部分（始终有用）** | ① **逐果实异方差不确定性**：从全局图像块和可见度预测深度/遮挡协方差，输入 M2/M5（无论 RQ1 结论如何都有用）；② 跨视角外观 + 星座嵌入，只在几何有歧义的区域启用 | ① 用 NEES 校准；② DINOv2 掩码池化特征 + Matos 星座描述子；**借鉴** SplitDiffGrasp 的跨视角对比预训练做实例级嵌入（未经实验前不宣称能直接复用其权重）；困难负样本取相邻的相似果实（AMiF 风格） | 不确定性/解耦（Fixed Reality）、对比 + 最优传输对齐（AMiF CVPR 2025）、干扰物中的伪装目标（CCDNet） |
| **M5 全局数据关联（核心）** | 跨 G/W 的全局一致 ID：腕部新生（例如 CLASP 中约 60% 的簇全局不可见）、摘下/掉落后消亡、跨臂/叶遮挡的间隙桥接 | **先融合再关联**：每个时刻用 M2/M4 代价和带"空槽"的匈牙利匹配，把 G、W 检测合并成联合 3D 假设；再在 1–2 s 滑窗上做 Bise 风格的**假设选择 LP/ILP**（进入/离开/延续/间隙/新生/消亡），加上"同一果实在两个相机中只能匹配一次"的互斥约束；给出明确的在线提交策略（伺服需要时立即提交目标 ID） | Bise, Yin & Kanade ISBI 2011 全局数据关联的跨视角版本 |
| **M6 目标滤波/重捕获/台账回写** | 腕部丢失目标时由全局相机维持；采摘后更新台账（注销已摘、重新关联被碰动的邻居、加入新露出的果实） | 信息滤波：约 30 cm 以内以腕部为主；基线对比 HarvestPoint-ACT 的"每次尝试后重排" | 遮挡跟踪 + 谱系簿记，做成任务级指标 |
| **M7 W2G 标注引擎** | 腕部近景帮固定相机学习部分可见果实的完整轮廓、尺寸和成熟度；**完全不可见**的果实只进台账的占据先验（指导腕部下一步看哪里），不作为检测器标签（否则会教检测器"幻觉"） | 伪标签按传播的不确定性软加权；跨视角不一致的实例进入主动标注队列；对比 SAM 3 零样本、MCSSL 式伪标签等 | SemiDAViL、Quest for Clone、主动学习细胞计数，是他最主要的标注高效主线 |
| M8（拓展）在线标定精修 | 注入漂移（相机被碰、腕部支架松动）下的鲁棒性实验 | EM 交替估计关联与 X/δ（参照 VIO 在线标定），如实报告可观测性限制 | NRI 工厂人机协作中长时间运行的现实问题 |

### 3.4 贡献（以及**不主张**的内容）
- **C1 HandoffBench-Fruit**：同步的固定 RGB-D + 腕部 RGB-D/RGB、关节状态、标定、实测时延、实测 3D 真值、跨视角一致的果实 ID 和事件标注（交接/遮挡/新生/采摘）。v1 约 240 条实验室接近序列，加小型田间子集，加约 2k 条 Helios/AgML 合成配对序列。以 LeRobotDataset + TrackEval 格式发布。
- **C2 新指标**（TrackEval 扩展）：HS@1/HS@k（交接成功率）、RAL（重捕获时延，中位数/P90/>2 s 失败率）、WTR（错摘双胞胎率，分**无害交换**与**有害交换**两类统计）、台账陈旧度、采收完整度，另加 CVIDF1/HOTA/AssA。
- **C3 失效区域图**：首次量化"纯几何交接什么时候够用、什么时候失效"。
- **C4 运动学关联的全局数据关联**：先融合再做滑窗 LP/ILP，包含新生、消亡、间隙和台账回写，再加上学习的异方差不确定性。
- **C5 W2G 标注效率章节**；**C6 实测腕部包络 + 闭环"摘对果实"评测**。
- **不主张**：臂掩码渲染、马氏距离门控、Sinkhorn/最优传输、手眼/时延标定、星座描述子本身、"跨视角伪标签"这一通用概念（MCSSL、Zeng 2017 等已有）。

### 3.5 与最接近工作的区别

| 工作 | 它做了什么 | 我们的区别 |
|---|---|---|
| Robofruit（JFR，[2301.03947](https://arxiv.org/abs/2301.03947)） | 所有相机都装在采摘头上，外参恒定；在初始位姿对**单个**目标反投影，运动中保持关联 | 静态 + 运动相机，多实例，新生/消亡/重捕获/连续采摘台账；它是必比基线 B3 |
| HarvestPoint-ACT（[2608.18446](https://arxiv.org/abs/2608.18446)） | 只有腕部相机；用保守的掩码重叠 + 3D 距离规则避免切换到相似邻居 | 没有固定相机保活，也没有跨视角身份；它是基线 B4 |
| Detect2Grasp（[2501.19395](https://arxiv.org/abs/2501.19395)） | 腕部伺服到最居中的检测；深度噪声大时会"接近附近的果实而不是目标"；未来工作提出底座和末端相机同时扫描 | 我们把它的未来工作做成带身份保证的方法 |
| CLASP（[2609.18051](https://arxiv.org/abs/2609.18051)） | 全局到腕部；每次扫描重新初始化跟踪 | 持久的跨视角 ID |
| HortiBot（[2403.15306](https://arxiv.org/abs/2403.15306)） | 观察臂 + 在线数据关联 | 没有静态相机，没有外观相同实例之间的交接 |
| Beldek 2025 / Azizkhani 2023 / Cuevas-Velasquez 2018（[1803.02285](https://arxiv.org/abs/1803.02285)）/ Zarei 2025（[2510.05536](https://arxiv.org/abs/2510.05536)）/ 经典协同视觉伺服（Flandin et al. ICRA 2000；Lippiello et al. 2005/2007） | 都是**单目标**的融合或切换 | 多实例身份推理 |
| MOT-DETR / MinkSORT / WUR 3D MOT | 单个臂载相机的多视角 3D 果实 MOT | 我们有两个同时工作、尺度相差 5–10 倍的相机 |
| Ego-exo 对应、DIVOTrack、MVTracker | 不使用机器人运动学；MVTracker 需要静态位姿 | 运动学先验是一等输入 |
| He et al. 2022 可见性最大化控制器（[2202.12557](https://arxiv.org/abs/2202.12557)） | 改变臂的运动以避免遮挡全局相机 | 保持任务最优轨迹，由腕部相机补全被臂挡住的部分 |

> 注意：Pauwels et al. IROS 2014（运动学约束、不精确标定的移动 RGB-D 多物体跟踪）只看到了摘要片段，见 Yin 前需要读全文；Velasquez et al.（[2612.04687](https://arxiv.org/abs/2612.04687)，2026-12）是同期工作，需每月复查 arXiv 防撞车。

### 3.6 实验设计
- **数据**：
  - HandoffBench v0（约 20–80 条）/ v1（约 240 条）。因子包括：3 种样机（人造台式草莓、樱桃番茄串、盆栽真草莓）× 间距/密度 × 叶遮挡 × 光照，再加**全局相机距离（0.6/1.0/1.5 m）和接近速度**（部分因子设计）；每条序列记录实测的正运动学误差。
  - 合成数据：Helios + AgML（固定相机 + 腕部轨迹配对渲染，ID 完美）。
  - 迁移：OrchardBench 苹果（[2607.06337](https://arxiv.org/abs/2607.06337)）。
  - 标定噪声的真实性参考：DROID / RH20T。
  - 检测预训练：Laboro Tomato、GHAI 草莓、MinneApple。
  - 腕部 MOT 基线数据：WUR 番茄、AgriSORT 葡萄。
- **真值协议（不能依赖正运动学，避免循环论证）**：每个人造果实带唯一标记（背面或果柄处的 fiducial，只有单独的真值相机可见），或在交接/重捕获窗口内人工标注 ID 并报告标注者一致性；**每次采摘后重新测量真值**。
- **基线**：
  - B1 腕部最居中检测（Detect2Grasp 式）
  - B2 过期全局坐标（Seol/HarvestPoint-ACT）
  - B3 Robofruit 式反投影
  - B4 HarvestPoint-ACT 保守规则 + 重排
  - B5 固定协方差运动学投影 + 匈牙利/Sinkhorn
  - B6 纯外观（DINOv2 掩码匹配、VGGT-Segmentor 零样本）
  - B7 纯腕部 3D MOT（MOT-DETR/MinkSORT/AgriSORT、SAM 2 + ByteTrack）
  - B8 按距离规则切换（Cuevas-Velasquez）
  - B9 双视角 EKF（Zarei）
  - B10 Harvey 式单腕部相机扫描
  - B12 投影提示的 SAM 2/3 跟踪
  - B13 神经/图网络关联求解器
  - 可选：同时输入 G + W、以目标为条件的多视角 ACT/Diffusion Policy
  - 上界：仔细标定 + 慢速 + 真值 ID
- **指标**：HS@1/HS@k、RAL、WTR（无害/有害）、台账陈旧度、采收完整度、CVIDF1/HOTA/AssA、接触时 3D 误差（mm）、闭环"摘对率"和周期、逐帧延迟。
- **统计**：分析单位是**交接事件**而不是序列；失效区域图用 logistic / 混合效应回归拟合连续因子，报告置信区间并做配对检验；真实场景的取值范围预先登记，取自实测的田间分布。
- **关键消融**：去掉运动学先验；传播协方差 vs 固定协方差；逐帧匹配 vs 滑窗 LP；去掉新生/间隙/消亡；去掉台账回写；去掉自运动消除；嵌入与困难负样本开/关；臂门控开/关；先测实际误差，再注入噪声（手眼 1–5°/5–20 mm，正运动学 ×0.5–2，失步 0–150 ms，仅作鲁棒性测试）；腕部 D405 vs UVC。
- **算力预算**：在线模块（YOLO-seg、投影、LP）目标 ≥15 Hz，单块 RTX GPU；离线模块（SAM 3 标注、DINOv2 特征、Helios 渲染、对比预训练）另计 GPU 时；首次见面时问清实验室的 GPU。

### 3.7 判定实验（go/no-go）
预先登记假设：间距大于约一个果径、全局深度误差小时，纯几何基线的 HS@1 接近上限；双胞胎间距在一个果径以内、全局深度不确定性约 25 mm（远距离或冠层遮挡）时，WTR 明显升高。**如果最好的几何基线在所有真实条件下 WTR 都低于预设阈值（例如 2–3%），就放弃 M4 的跨视角嵌入**，改为以基准 + 失效区域图 + LP 新生/消亡/回写 + 异方差不确定性 + W2G 为主线。

### 3.8 审稿人质疑与回答
- **"摘了另一个熟果有什么问题？"** 无害交换单独统计。有害后果包括：台账被悄悄污染，导致重复尝试或漏摘、完整度下降；双胞胎的成熟度或瑕疵只有近看才能分辨；轨迹和避碰是按选中目标规划的（关联到 MSU 的碰枝失败）；监测场景（S4）中身份本身就是任务。
- **"标定好就行了"**：同意它可能成立，所以先测量。即使几何足够，腕部新生、采摘事件、臂遮挡间隙仍然需要全局关联。
- **"时延已经解决了（SyncHeC 约 2.7 ms）"**：同意，所以时延不是主线；2.7 ms × 0.3 m/s 不到 1 mm。
- **"MSU 说手眼相机会模糊"**：用实测包络回答，关联模块按模糊评分门控。
- **"Harvey 单相机 / 观察臂就够了"**：都作为基线；静态相机便宜，能覆盖整株，还能跨次采摘维护台账。
- **"跨视角伪标签是老方法"**：已引用 MCSSL 等；我们只主张 W2G 这一具体切面，而且它是章节，不是主要创新点。
- **"数据集太小太人工"**：先投 workshop/RA-L；可控的双胞胎间距是田间数据做不到的；另加田间子集、合成数据和苹果迁移。

### 3.9 备选方向
| 方向 | 内容 | 何时选择 |
|---|---|---|
| **A1 Two Eyes, One Label** | 以 W2G 标注高效感知作为第一篇论文（纯 CV，大部分离线完成，几乎不依赖闭环） | Yin 更想要 CV 优先的论文、实验室暂时缺硬件，或判定实验显示几何已经饱和。现实上限是 WACV/RA-L |
| **A2 ArmPass（苹果果墙）** | 测量腕部包络，用本体感知门控让全局轨迹在机械臂经过时不断；腕部负责最后接近阶段的伺服。注意：MSU 已经靠提前接受机制回收了约 1 s/周期，剩下的等待时间没有量化，需要实测 | 有苹果园合作方（如 Cornell 果园机器人中心）时 |
| **A3 Glance, Peek, Pick** | 簇生作物：全局台账 + 生成式信念决定何时"瞄一眼"、何时摘 | 想延续 SplitDiffGrasp 生成式抓取线、学生擅长规划，作为第二年工作 |

> 审判中淘汰的方案：SplitSway（风/手推导致的果实运动预测）多相机的必要性弱、可行性最低；Never Blind 作为独立方案新颖性低，且依赖苹果园。

---

## 4. 具体使用场景（按优先级）

| # | 场景 | 全局相机负责 | 腕部相机负责 | 为什么必须多相机（证据） | 本地资源 | 优先级 |
|---|---|---|---|---|---|---|
| **S1** | **设施农业草莓 / 樱桃番茄串采摘** | 整株果实 ID 台账、选目标、看住机械臂、腕部丢失时保活、摘后回写 | 30 cm 以内精定位，区分双胞胎，新生被遮挡的果实，给全局相机提供近景标签 | 仅底座相机 0% vs 指间相机 85–87.5%；深度误差 30 cm 处 3.13 mm vs 150 cm 处 24.72 mm；Robofruit 自己写道"换视角后目标果可能在现实未变的情况下变了" | 实验室全年样机；长岛采摘园（草莓约 5 月底至 7 月初，需园主许可；**先确认是台式栽培还是地垄**） | **主线** |
| S2 | 簇生作物（蓝莓、鲜食/酿酒葡萄） | 植株/藤级簇台账 | 揭示全局看不到的簇（新生），分离单个浆果 | CLASP 全局只见 40.3%；隐藏番茄只能靠 NBV 找回（召回 82.8%，[2609.18738](https://arxiv.org/abs/2609.18738)） | North Fork AVA 葡萄园；LIHREC 研究葡萄园；AgriSORT 公开数据 | 次要（最能体现新生轨迹和 W2G） |
| S3 | 苹果果墙（MSU 式固定 ToF + 末端相机） | 果墙级台账，机械臂经过时保持轨迹 | 最后接近阶段的伺服、身份核验 | MSU 2026 80.0%/1,738 次；遮挡果心偏差 p95 27.6 mm（同一相机遮挡 vs 不遮挡，124 对）；论文自述需要末端相机伺服 | OrchardBench 仿真；Cornell 果园机器人中心（联系对象，不是资助方） | 迁移（审稿相关性高） |
| S4 | 温室/垂直农场长期监测 + W2G | 连续监测与跨天身份台账 | 定期近景访问，生成伪标签 | SBU 自己的垂直农场协作机器人只有腕部 D415（[Mahalingam et al. ICRA 2024](https://arxiv.org/abs/2310.15385)）；3D 标签传播把 105 个人工标签扩展到 28,191 个 | SBU 垂直农场团队（Ramakrishnan/Chakraborty + CubicAcres，未联系） | 次要（风险最低，与细胞谱系追踪最像） |
| S5 | 多臂共用一台固定相机 | 共享台账，给各臂分配 ID、防止重复 | 各臂交接确认 | **证据弱**：MSU 的两臂工作区基本不重叠 | 实验室两台 SO-101 | 探索性（推测） |
| S6 | 工厂人机协作 / 必须区分实例的零件 | 工位零件台账、追踪工人与机械臂 | 抓取定位，核验**已检测/已测量**的那个零件 | Yin 的 NRI 智能工厂项目；Assembly101（[2203.14712](https://arxiv.org/abs/2203.14712)）、HA-ViD（NeurIPS 2023 D&B）公开多视角数据 | 公开数据离线评测；Yin 以前的合作者 | 迁移（只在实例身份确实重要时成立） |
| S7 | 手术 / 实验室自动化 | 手术室或台面级器械/试管台账 | 内窥镜或夹爪相机近景确认 | 手术多视角 RGB-D（Hein et al. MedIA 2023，[2305.03535](https://arxiv.org/abs/2305.03535)）；内窥镜位姿常由机器人运动学给出 | 公开数据（Hein 脊柱数据、StereoMIS） | 迁移（贴合他的 BMI/MICCAI 线） |

**长岛背景（已核实）**：
- Suffolk 县 2022 年农产品销售约 3.64 亿美元，纽约州第 4；苗圃/温室/花卉/草皮销售纽约州第 1。
- Cornell 2026 年 11 月成立农业机器人与智能中心（总部在 Geneva，LIHREC 是三个田间站点之一）。
- Cornell 牵头 750 万美元的 USDA SCRI 果园机器人卓越中心（2026 年 9 月）。
- FY2025 H-2A 认证**岗位**数为 398,258 个。


### 4.1 有没有比采摘更好的场景？（第三轮对比，2026-12-13）

**结论：没有。** 找到的候选里，没有一个明显比采摘好（中等置信度）。只有"手术缝针台账"在纸面上接近：风险更高，也更贴合 MICCAI。但作为学生的第一个多相机**机器人**项目，它要同时满足三个还没被证明的前提，风险大得多。

**怎么比的**：
- **找候选**：4 个独立方向（Yin 的强项、真实需求、研究前沿、本地可行性）共提出 18 个候选场景，另外列出 70 多条考虑后放弃的场景（有重复）。放弃的包括仓储拣货、实验室试管、IVF 胚胎、线虫挑取、药房配药、回收分拣、喂食机器人、桥梁检测、多视角 VLA 鲁棒性等。
- **核查**：合并后留下 7 个，逐个做对抗式核查：有没有人已经做过、单相机是否就够、事实对不对、法规和成本。淘汰 2 个。
- **盲评**：剩下 5 个和采摘一起匿名交给 3 个评审（以 Yin 作为导师、顶会审稿人、学生执行风险三个角度）排名。
- **复核**：最后再查一遍是否偏向新奇、各候选的核查轮数是否不对等，以及评审之间的分歧。

| 名次 | 场景 | 相机配置 | 决定性理由 |
|---|---|---|---|
| **1** | **采摘（原方案）** | 固定 + 腕部 | 三位评审排名 1/2/1（Borda 14）。唯一有定量证据表明第二个相机必要；机器人内容最强，正好补上 Yin 机器人方向的空缺；全年可在实验室做，不需要 IRB 或外部合作方；核心假设失败时，退路仍然是多相机课题；被抢先的风险最低 |
| 2（并列） | 手术缝针台账 | 手术室相机 + 机器人持的内窥镜 | 排名 2/1/5（Borda 10），审稿人角度排第一（6.3 vs 6.0，在误差内）。**优点**：遗留缝针是严重不良事件，约 64% 的微创外科医生丢过针（[JSLS 2014 调查](https://pmc.ncbi.nlm.nih.gov/articles/PMC4254476)）；契合 MICCAI 和 PhysioSplat。**缺点**：几个相机视角不重叠，正运动学交接用不上；没有任何已发表结果说明手术室相机能看清缝针；需要外科合作者和 IRB；斯坦福已有一组"手术空间物品流监测"专利（相机跟踪持针器上的针、丢失时报警，例如 [US 11,666,409](https://patents.google.com/patent/US11666409)；权利要求只看到搜索摘要，**未核实**） |
| 2（并列） | 人机协作装配："哪颗螺丝拧好了" | 工人眼镜 + 固定 + 腕部 | 排名 3/3/2（Borda 10）。最贴 Yin 的老本行（NRI 智能工厂、PoseRAC 重复计数）。但核查认为多相机必要性只有约 4/10：三台固定相机已能检测未拧紧的螺丝（[2509.23815](https://arxiv.org/abs/2509.23815)）；单路视频已能追踪部件状态（[OCWM 2612.10137](https://arxiv.org/abs/2612.10137)）；[HEIR 2611.17238](https://arxiv.org/abs/2611.17238) 已把人的第一视角和机器人头部 + 腕部相机结合；电动工具本身就能记录拧紧状态 |
| 4 | 实验室样品追溯（工作台 / BNL 同步辐射线站） | 固定 + 腕部 | 本地资源最好（Brookhaven 国家实验室）。但贴标签或条码加上槽位记账已经解决身份问题：BNL 的机器人本身就用 ArUco + 条码 + 一台腕部相机（[2608.19280](https://arxiv.org/abs/2608.19280)），[GraphGit 2612.13192](https://arxiv.org/abs/2612.13192) 已用固定 + 腕部相机做物体记忆 |
| 5 | 消毒供应中心手术器械配盘 | 固定 + 腕部 | 有错误率数据（包装错误中"规格错"占 175/398）。但一台标定好的俯视相机已能区分很相似的器械（[2602.01679](https://arxiv.org/abs/2602.01679)），"抓起来展示给固定传感器"的方案也已有 |
| 6 | 皮肤痣：全身扫描 → 机器人持皮肤镜近拍 | 全局 + 机器人近拍 | 两种光学角色确实都必要，但 [iToBoS 2609.10169](https://arxiv.org/abs/2609.10169) 本来就按痣逐个规划近拍，对应关系天然成立；还需要病人 IRB，没有确认的皮肤科合作者 |
| 淘汰 | 显微镜"低倍全局 + 高倍局部"细胞交接（最贴 Yin 的细胞追踪） | 低倍 + 高倍 | 一台相机加电动载物台就能做（ZEISS Guided Acquisition 已商用）；[WormPicker](https://www.ncbi.nlm.nih.gov/pmc/articles/PMC10321491/) 已实现低倍 + 高倍 + 挑取；自动选择何时何处成像已有 [RMPMAB 2512.14930](https://arxiv.org/abs/2512.14930)。剩下的是单相机的细胞谱系追踪，不是多相机机器人问题 |
| 淘汰 | 脊柱手术防止开错节段 | 手术室相机 + 机器人近拍 | 配准误差约 2–3 mm，比椎间距小一个数量级，身份交接几乎没有难度；开错节段大多发生在透视定位这一步，相机系统只会把这个错误传下去；7D Surgical 等已有商用视觉导航 |

**什么情况下应该换场景**：
- 如果 Yin 明确不接受农业：用同一台机械臂和同一套台账代码，换到"一板外观相同的卡扣/图钉"的装配场景（上表人机协作装配的简化版）。
- 只有同时满足以下三条，才转到手术缝针台账：Yin 更想做 MICCAI；有外科医生或手术培训中心愿意合作；缝针场景自己的两周判定实验通过。判定标准有两条：手术室相机看到"送针/取针"事件的召回率 ≥ 80%；"内窥镜 + 人工计数"这个基线在人为制造的丢针里错判 ≥ 25–30%。

**从其他场景借来的改进（建议并入第 3 节的方案）**：
1. **让"摘错双胞胎"真的有代价**（借自皮肤痣、器械配盘）：
   - 让全局相机根据腕部近景算不出来的信息决定摘哪个，例如只有全局视角能看到的背面成熟度或病斑、"不要摘"的标记、避免碰掉邻果的采摘顺序。
   - 实验中故意放"有害双胞胎"（未熟或带标记的相似果），把错摘率拆成有害和无害两部分。有害的比例要实测，不能假设。
2. **不可逆动作之前先核验**（借自实验室样品、器械配盘）：剪切前，用全局关联的后验估计"摘错的概率"。只有当"摘错概率 × 代价"超过多看一眼的时间成本时，才多看一眼或放弃。报告风险–覆盖曲线（有害错摘率 vs 每次采摘耗时）。这样即使几何方法在大多数情况下够用，方法本身仍有贡献。
3. **数量守恒**（借自手术缝针）：每株植物满足"检测数 = 台账中 + 已摘 + 掉落"。夹爪和收集筐作为"出入口"节点：离开腕部视野的果实要么进筐，要么被全局相机标记为掉落。
4. **第二个测试平台**（借自人机协作装配）：判定实验通过后，用同一台机械臂和同一套代码，在一块 3D 打印的"相同卡扣/图钉板"上再做一组实验。目的是证明方法不限于农业，同时回应"农业不是 Yin 的发表方向"这个顾虑。第一篇论文投出去之前，这部分只做一张实验表，不要分散精力。

**本轮没有深入评估的**：仓储拣货。四个方向都否决了它：数据在 Amazon 内部，拿错同款商品无害，[ARMBench](https://arxiv.org/abs/2303.16382) 已存在。它更适合作为将来去 Amazon 实习时的切入点。

完整记录（候选、核查、评审打分、放弃理由）见 `research_notes/round3_scenario_tournament.md`。

---

## 5. 资源：数据、仿真、硬件、算力

**无硬件即可开始的离线研究**：
- DROID / RH20T：有标定的腕部 + 外部相机，用于跨视角关联和真实正运动学残差。
- WUR 番茄 MOT、AgriSORT：腕部 MOT。
- Fuji-SfM、FruitNeRF 合成场景、WGISD：多视角 3D。
- Helios + AgML HeliosDataGenerator：同一植株的全局 + 腕部配对渲染，ID 完美。

**最小硬件清单（除 SO-101 外价格均为估计，合计约 1.2–1.8k 美元，不含 GPU）**：

| 物品 | 用途 | 约价（USD） |
|---|---|---|
| SO-101 主从臂套件（[官方 BOM](https://github.com/TheRobotStudio/SO-ARM100)） | 低成本 6 自由度臂 + 遥操作 | 229.88（已核实，不含打印） |
| 3D 打印件（含官方 D405/UVC 腕部支架） | 臂与相机支架 | 50–100 |
| RealSense D405 | 腕部近距 RGB-D | ~270（RealSense 2025 年 7 月从 Intel 拆分，Cognex 2026 年 9 月宣布收购，需确认供货） |
| 小型 UVC RGB 模组 ×2 + **一个全局快门 USB 相机** | 指间相机方案 / 快门对比 | 20–40/个 + 全局快门相机另计 |
| D435i 或 Orbbec Gemini 336 | 固定全局 RGB-D | 230–400 |
| 独立控制器的 USB3 PCIe 卡、腕部线缆理线 | 防丢帧、减少线缆拖拽引入的正运动学误差 | 50–80 |
| 三脚架/型材框架、ChArUco 标定板 | 安装与标定/测真值 | 110–160 |
| **磁吸/卡扣式可拆人造果实** + 盆栽草莓 + 补光灯 | 可重复的"连续采摘"实验 | 100–200 |
| 主机 PC/笔记本 | 采集 | 实验室已有？ |
| 可选：UFactory Lite 6 | 更刚性的臂，用于真实摘离（Detect2Grasp 用的就是它） | 3.5–4k（估计） |

软件栈：ROS 2 + MoveIt 2、realsense-ros/OrbbecSDK、easy_handeye2/EasyHeC、Kalibr、LeRobot（录制与 ACT/SmolVLA 基线）、YOLO + SAM 2/3、ByteTrack/AgriSORT/MOT-DETR、TrackEval、Helios/AgML。

---

## 6. 时间线（按你的身份二选一）

> **今天（2026-12-12）请立刻核实 Stony Brook CS 的 Fall 2027 博士申请截止日期**（美国 CS 通常在 12 月中旬到 1 月中旬，未核实），并尽快给 Yin 发一封简短邮件，不要等 4 周试点做完再联系。

**A. 已在 SBU / 可做 RA**（每年聚焦 1 篇主论文）：
| 阶段 | 时间 | 交付物 | 目标 |
|---|---|---|---|
| P0 判定实验 | 2026-12 至 2027-01 | numpy 蒙特卡洛失效区域模拟器（果实星座 + Liu/MSU 深度噪声 + 正运动学/手眼噪声）；B3/B5 基线；DROID 约 50 条真实投影残差；如有 SO-101，做 20 次真实接近；一段 20 s 的"摘错双胞胎"视频 + 5 页幻灯片 | 内部 go/no-go |
| P1 平台与基准 v0 | 2027-01 至 03 | 同步与标定、腕部包络、台账、投影先验、v0 约 60–80 条序列、TrackEval 扩展 | 2027 年机器人/农业视觉 workshop |
| **2027 年 6 月低成本田间采集** | 2027-06 | 三脚架固定相机 + 手持/杆装"腕部"相机 + 标定板，不需要机器人；实测真实的双胞胎发生率、深度噪声和遮挡 | 非关键路径，但越早越好 |
| P2 关联方法 + v1 | 2027-04 至 09 | M5 全局关联、M4 不确定性、闭环"摘对果实"、v1 发布 | RA-L（可选 ICRA 2028 宣讲，截止日期待核实） |
| P3 W2G + 连续采摘 | 2027-07 至 12 | M7 标注引擎、台账回写、完整度 | WACV/RA-L，或结果很强时合并投 CVPR 2028 |
| P4 田间 + 迁移 + 期刊 | 2028 | 田间子集、苹果/HRC/手术迁移、数据集论文 | JFR/COMPAG + 数据集赛道 |

**B. 外部申请者**：录取前只做轻量的 P0（模拟器 + 公开数据 + 可能的 SO-101 小实验），其余从 2027 年 8 月入学后开始。

---

## 7. 资助渠道与合作对象
- **NSF Foundational Research in Robotics（FRR）**：2026-11-19 发布正式征集 [NSF 27-501](https://www.nsf.gov/funding/opportunities/frr-foundational-research-robotics/nsf27-501)，全年可投，没有截止日期。NRI 已于 2022 年停止（NSF 22-081），其方向并入 FRR。"每年 20–30 项"的说法只见于聚合网站。
- **NSF–USDA NIFA 联合 DCL**（[NSF 24-080](https://www.nsf.gov/pubs/2024/nsf24080/nsf24080.pdf)）：农业机器人项目经 FRR 投递，标题加 "NIFA:" 前缀。**是否适用于 27-501 尚未确认。**
- **USDA AFRI A1521**（正式名称 "Engineering for Agricultural Production and Processing"）：FY27 日期待定。**USDA SCRI** 适合以合作方身份加入大型多校项目。
- **合作而非资助**：Cornell 农业机器人与智能中心（Yu Jiang、Hadas Kress-Gazit）、Cornell SCRI 果园机器人中心（Manoj Karkee）、SBU 垂直农场协作机器人团队、Yin 以前 NRI 项目的合作者。
- **宏观风险**：FY2027 总统预算提议削减 NSF 约 54.7%，但**国会尚未通过**，截至 2026 年 12 月初 NSF 按临时拨款运行。项目要保持低成本，资金来源要多元化。

---

## 8. 如何与 Yin 沟通

**首封邮件（不超过 1 页）要点**：
1. 一句话问题 + 三个数字：0% vs 85%（Detect2Grasp）、40.3%（CLASP）、MSU 自述需要末端相机伺服。
2. 和他工作的连接：细胞追踪全局数据关联 → 双相机果实身份交接；Exo2EgoPolicy 的"外参已知、多实例"版本；SplitDiffGrasp 的跨视角对比思路。
3. 你已经做了什么：失效区域模拟器初步图 + 20 s 视频（如有）。
4. 诚实说明：Robofruit/MOT-DETR 显示几何可能就够用，所以第一步先测量。

**见面只问 4 个问题**：
1. 实验室现有哪些机器人、相机和 GPU？SplitDiffGrasp/Exo2EgoPolicy 的实验设置是否还在？
2. 第一篇论文您更倾向"基准 + 失效区域图"（RA-L/ICRA）还是方法论文（CVPR）？判定实验出现什么结果能说服您？
3. 您是否接受农业作为主测试平台，还是更希望以工厂人机协作或手术为主、农业作为应用之一？
4. 我的身份和时间线怎么安排（RA / Fall 2027 博士）？您希望我在什么时间之前交出什么？

---

## 9. 风险、伦理与数据发布
- **技术风险**：几何方法已经饱和（用判定实验应对）；难度被认为是"人为制造"的（主结果只用实测误差）；实验室样机缺乏真实感（盆栽真株 + 田间子集）；SO-101 回差过大（升级 Lite 6）；被同期工作抢先（每月查 arXiv）。
- **田间伦理与安全**：园主书面许可；在非开放时段采集，或对人脸做模糊处理；向 IRB 确认拍到路人是否需要审查；机械臂急停回撤规程；对损坏的农产品给予补偿。
- **数据发布**：HF Hub（LeRobotDataset）+ Zenodo DOI；自采数据用 CC BY 4.0 并附 datasheet；按植株布局划分数据，保留测试布局；同时发布 URDF、标定文件、合成生成器和 TrackEval 指标代码。注意：用 Laboro Tomato（CC BY-NC-SA）训练的权重会继承非商用条款。

---

## 10. 待核实 / 不要说的事实（给 Yin 的材料中避免）
- ❌ 不要说 Yin 是 CVPR/WACV/AAAI 2027 的 AC（没有找到证据）；也不要写 "AI3 core faculty"，应写 "AI3 成员"。
- ❌ CVPR 2009、MICCAI 2012 两个奖是**课题组**获奖，不要写成个人奖。
- ❌ NRI 智能工厂项目里 Yin 是"研究者之一"，是**已结束**的项目，不要写成 PI，也不要写成当前资助。
- ❌ 两台 C920 的系统**不是多视角融合**（识别只用了顶部相机）。
- ❌ Yin **没有**农业论文。
- ❌ 不要说"跨相机目标关联完全不存在"（Robofruit 已有单目标反投影）；不要说"没有机器人同时有固定相机和臂载相机"（PATHoBot 硬件两者都有）。
- ❌ 不要把时延当主线（SyncHeC 时延误差约 2.7 ms）；HECK（arXiv 2611.41721）已撤稿，不要引用。
- ❌ MSU 2025 的"曝光失败 101 次"已过时（2026 版已消除）；MSU 的约 1 s 是提前接受机制**已经回收**的时间，不是仍在等待的时间。
- ❌ Detect2Grasp 中"深度被破坏后的成功率"一项，论文表格和正文数字矛盾，不要引用。
- ❌ 以下内容未经核实：商业系统相机规格（BetterPick、Four Growers、Root AI）、SWEEPER 性能数字、Monash 62.8%/70.8%、Ringdahl +8%/+116%、Barth 2016 细节、除 SO-101 外的硬件价格、各会议截止日期、Empire AI 算力、长岛葡萄园面积（数据互相矛盾）。
- ⚠️ 中等置信度：Porikli & Yin "Temporally Static Region Detection in Multi-Camera Systems"（PETS 2007），不要作为依据；Bise, Yin & Kanade ISBI 2011 的具体建模形式需要读原文确认。
- ⚠️ 2026 年下半年的多篇 arXiv 工作（AnchorHEC、SyncHeC、MEMS-HEC、CLASP、HarvestPoint-ACT 等）尚未同行评审，引用时标注为 preprint。
- ⚠️ 本报告中 Yin 主页、NSF、Cornell 等页面的信息来自搜索引擎摘要（这些站点在本环境被代理屏蔽），发出邮件前请亲自打开原页面复核。

---

## 参考文献（核心，均附链接）

**Yin 相关**：
- [SplitDiffGrasp / Fixed Reality, Diffused Possibility（ECCV 2026）](https://github.com/hritam-98/SplitDiffGrasp)
- [Exo2EgoPolicy（ECCV 2026）](https://github.com/hritam-98/exo2egopolicy)
- [PhysioSplat（MICCAI 2026）](https://github.com/hritam-98/physiosplat)
- [D4Recon（MICCAI 2025）](https://papers.miccai.org/miccai-2025/0210-Paper1587.html)
- [ViSPLA（NeurIPS 2025）](https://github.com/hritam-98/VisPLA)
- [SemiDAViL（CVPR 2025）](https://arxiv.org/abs/2504.06389)
- [AMiF（CVPR 2025）](https://arxiv.org/abs/2510.08791)
- [CCDNet（2026）](https://arxiv.org/abs/2603.29228)
- [Multi-Modal Worker Activity（EAAI 2020）](https://arxiv.org/abs/1908.07519)
- [Reliable Cell Tracking by Global Data Association（ISBI 2011）](https://www.ri.cmu.edu/pub_files/2011/0/ISBI2011_BISE_Final.pdf)
- [Yin & Collins CVPR 2008](https://mlanthology.org/cvpr/2008/yin2008cvpr-object)
- [AM-Net 多流融合](https://arxiv.org/abs/2209.07922)
- [Real-Time Assembly Recognition（Procedia Mfg 2020）](https://par.nsf.gov/servlets/purl/10212185)

**采摘多相机**：
- [Detect2Grasp](https://arxiv.org/abs/2501.19395)
- [Beldek 2025](https://arxiv.org/abs/2502.12406)
- [CLASP](https://arxiv.org/abs/2609.18051)
- [MSU 2025](https://arxiv.org/abs/2506.05714)
- [MSU 2026](https://arxiv.org/abs/2606.14089)
- [MSU IROS 2022](https://arxiv.org/abs/2203.00582)
- [Robofruit](https://arxiv.org/abs/2301.03947)
- [HarvestPoint-ACT](https://arxiv.org/abs/2608.18446)
- [Seol 2026](https://arxiv.org/abs/2611.07293)
- [HortiBot](https://arxiv.org/abs/2403.15306)
- [Harvey](https://arxiv.org/abs/1810.11920)
- [Azizkhani 2023](https://arxiv.org/abs/2303.08947)
- [A3N](https://arxiv.org/abs/2112.04363)
- [3D Move To See](https://arxiv.org/abs/1809.07896)
- [GDA-YOLO11](https://arxiv.org/abs/2602.23953)
- [EPACT 双腕部相机草莓](https://arxiv.org/abs/2509.14530)
- [Velasquez 2026](https://arxiv.org/abs/2612.04687)
- [He et al. 2025 手眼协调综述（Engineering）](https://www.engineering.org.cn/engi/EN/10.1016/j.eng.2025.01.022)
- [Rajendran et al. 选择性采摘综述](https://arxiv.org/abs/2304.09617)

**果实跟踪 / NBV**：
- [WUR 番茄 3D MOT](https://arxiv.org/abs/2211.02760)
- [MinkSORT](https://arxiv.org/abs/2307.05219)
- [MOT-DETR](https://arxiv.org/abs/2311.15674)
- [AgriSORT](https://arxiv.org/abs/2309.13393)
- [果实星座](https://arxiv.org/abs/2602.04722)
- [Fusaro 3D 重识别](https://arxiv.org/abs/2411.07799)
- [语义 NBV](https://arxiv.org/abs/2306.09801)
- [3D 场景图遮挡推理](https://arxiv.org/abs/2612.15420)
- [隐藏番茄 NBV](https://arxiv.org/abs/2609.18738)
- [FruitNeRF](https://arxiv.org/abs/2408.06190)
- [AgriGS-SLAM](https://arxiv.org/abs/2510.26358)

**通用机器人/视觉**：
- [Hsu et al. ICLR 2022](https://arxiv.org/abs/2203.12677)
- [Look Closer](https://arxiv.org/abs/2201.07779)
- [DROID](https://arxiv.org/abs/2403.12945)
- [ALOHA](https://arxiv.org/abs/2304.13705)
- [π0](https://arxiv.org/abs/2410.24164)
- [CoRe-VLA](https://arxiv.org/abs/2609.37150)
- [WARP-VLA](https://arxiv.org/abs/2610.11508)
- [View collapse](https://arxiv.org/abs/2609.33707)
- [Cuevas-Velasquez 2018](https://arxiv.org/abs/1803.02285)
- [Zarei 2025](https://arxiv.org/abs/2510.05536)
- [AnchorHEC](https://arxiv.org/abs/2611.02884)
- [SyncHeC](https://arxiv.org/abs/2611.02999)
- [MEMS-HEC](https://arxiv.org/abs/2612.06050)
- [EasyHeC](https://arxiv.org/abs/2305.01191)
- [Ego-Exo4D](https://arxiv.org/abs/2311.18259)
- [VGGT-Segmentor](https://arxiv.org/abs/2604.13596)
- [DIVOTrack](https://arxiv.org/abs/2302.07676)
- [MVTracker](https://arxiv.org/abs/2508.21060)
- [VGGT](https://arxiv.org/abs/2503.11651)
- [SAM 2](https://arxiv.org/abs/2408.00714)
- [CoTracker3](https://arxiv.org/abs/2410.11831)
- [AV-ALOHA](https://arxiv.org/abs/2409.17435)
- [Know Thyself](https://arxiv.org/abs/2107.09047)
- [VMC（He et al.）](https://arxiv.org/abs/2202.12557)
- [MCSSL](https://arxiv.org/abs/2102.03442)

**数据/指标**：
- [HOTA](https://arxiv.org/abs/2009.07736)
- [IDF1/MTMC](https://arxiv.org/abs/1609.01775)
- [MinneApple](https://arxiv.org/abs/1909.06441)
- [PATHoBot](https://arxiv.org/abs/2010.16272)
- [OrchardBench](https://arxiv.org/abs/2607.06337)
- [RH20T](https://arxiv.org/abs/2307.00595)
- [Assembly101](https://arxiv.org/abs/2203.14712)
- [HA-ViD](https://arxiv.org/abs/2307.05721)
- [Hein et al. 手术多视角](https://arxiv.org/abs/2305.03535)
- [SBU 垂直农场协作机器人](https://arxiv.org/abs/2310.15385)

**背景/资助**：
- [NSF FRR 27-501](https://www.nsf.gov/funding/opportunities/frr-foundational-research-robotics/nsf27-501)
- [NSF 24-080](https://www.nsf.gov/pubs/2024/nsf24080/nsf24080.pdf)
- [Cornell 农业机器人中心](https://news.cornell.edu/stories/2026/11/new-cornell-center-farms-out-robots)
- [Cornell SCRI 果园机器人](https://news.cornell.edu/stories/2026/09/cornell-leads-project-putting-robots-work-us-orchards)
- [LIHREC](https://cals.cornell.edu/cornell-agritech/partners-institutes/long-island-horticultural-research-extension-center/research-lihrec)
- [纽约州审计长长岛农业报告](https://www.osc.ny.gov/press/releases/2024/11/dinapoli-agriculture-report-reveals-economic-growth-and-challenges-facing-new-york-farms-long-island)
- [RealSense（Wikipedia）](https://en.wikipedia.org/wiki/RealSense)
- [H-2A（AFBF）](https://www.fb.org/market-intel/h-2a-program-use-continues-to-soar)

> 完整的英文调研笔记（含每条论断的来源与核查结论）见 `docs/research_notes/`。
