# Don't Pick the Twin（别摘错孪生果）

[English](README.md) | 中文

> 本文为英文 README 的中文译本；两者不一致时以英文版为准。

以机械臂的正向运动学（forward kinematics）为概率先验（probabilistic prior），结合细胞跟踪式的全局数据关联（global data association），使固定相机的逐物体身份台账（identity ledger）与移动的腕部相机保持一致，让机器人在外观相似的实例（look-alikes）中对准预期目标，并在没有把握时能够自知。

**状态：** 设计阶段。目前只有不依赖硬件的 G0 代码，且只在合成数据或模拟设备上测试过（§12）；尚无数据、硬件搭建或结果；以下其余内容均为计划。本项目为独立提案，不隶属于任何机构，也未获任何机构背书。计划按 2027 年 1 月启动编排，仅供参考；所有日期随实际启动时间顺延。

| 项目 | 摘要 |
|---|---|
| 问题 | 机器人用固定相机观察植株，再用腕部相机接近它。相邻果实外观相似，所选果实的身份可能在两个视角之间丢失，机器人可能在毫无察觉的情况下摘错孪生果（twin）。 |
| 核心思路 | 固定相机 G 维护逐果身份台账。机械臂的正向运动学（FK）把该台账作为概率先验投影到移动的腕部相机 W 中。剩余的歧义由细胞跟踪式的全局数据关联消解，并由关联自身的不确定性决定是执行、再看一次（look again）还是放弃（abstain）。 |
| 平台 | 通过 LeRobot 驱动的低成本 SO-101 机械臂；RealSense D405 腕部相机；D435i 或 Orbbec Gemini 336 固定相机；桌面草莓与樱桃番茄模拟植株（mock-up）（计划中）。 |
| 交付物 | HandoffBench（真值（ground truth）不依赖 FK 的数据集）、作为 TrackEval 扩展的交接（handoff）指标、失效区域图（failure-region map）、关联代码与先验证后执行（verify-before-act）代码（均为计划）。 |
| 第一个里程碑（G0） | 为期两周的通过/不通过（go/no-go）试点（[§9](#9-first-two-weeks-the-g0-gono-go-pilot)）。它基于 SO-101 的实测误差，检验当孪生果彼此相距约一个果径以内、固定相机深度误差为 20-30 mm 时，仅靠精细的几何方法（反投影（back-projection），即基线 B3；或运动学投影加匈牙利匹配（Hungarian matching），即基线 B5）是否仍会在至少 2.5 % 的交接中摘错孪生果。若不会，则放弃学习式匹配器（M4b）。 |

目录：[TL;DR](#tldr) · [1 动机](#1-why-this-project) · [2 研究问题](#2-research-questions-and-hypotheses) · [3 贡献](#3-contributions-and-non-claims) · [4 系统](#4-system-overview) · [5 硬件](#5-hardware-calibration-and-synchronization-m0) · [6 方法](#6-method-m1-m8) · [7 HandoffBench](#7-handoffbench-dataset-and-ground-truth) · [8 评估](#8-evaluation-metrics-baselines-experiments-and-statistics) · [9 G0 试点](#9-first-two-weeks-the-g0-gono-go-pilot) · [10 路线图](#10-roadmap-gates-and-publication-plan) · [11 工作分解](#11-work-breakdown) · [12 仓库](#12-repository-layout-and-engineering-conventions) · [13 预算](#13-budget-and-bill-of-materials) · [14 风险](#14-risks-and-mitigations) · [15 转向](#15-alternatives-and-pivots) · [16 相关工作](#16-related-work-and-positioning) · [17 伦理](#17-ethics-safety-data-and-licensing) · [18 流程](#18-how-this-project-is-run) · [19 决策](#19-decision-log-and-open-questions) · [20 背景](#20-background-research) · [参考资料](#references)。两分钟速读路径：上表、TL;DR、§9、§10。

## TL;DR

- **问题。** 当固定相机把选定物体交接给移动的腕部相机、而其相邻物体外观相同时，机器人有多大概率对错误的那个执行动作？它能否在即将出错时察觉？
- **方法。** 固定相机中的逐果台账（M1）；带传播协方差（propagated covariance）的 FK 投影先验（M2）；腕部轨迹片段（tracklet）（M3）；学习得到的不确定性（M4）；两阶段“先融合后链接”（fuse-then-link）关联（M5）；以及经校准的执行 / 再看一次 / 放弃规则，配合计数守恒（count conservation）的台账回写（write-back）（M6）。
- **通俗地说。** 让固定相机和腕部相机认出它们看到的是同一颗果（尽管两者视角不同，果实在图像中的位置和表观尺寸也不同），正是 DPT 的核心步骤：M2 预测台账中每颗果应出现在腕部视角中的什么位置，M5 对所有果实（而不只是目标）做关联。外观相似的孪生果是这种关联中最难的情形；“别摘错孪生果”指的是建立在关联之上的决策（M6）及其度量（WTR）。这依赖两台相机之间的 FK 链接；本项目的计划只用一台固定相机和一台腕部相机（§3）。没有这种链接的相机（例如人戴的智能眼镜）只能改靠配准（registration）或外观，那是另一个问题，不在本项目范围内（§16）。
- **诚实关口（gate）。** 仅靠几何方法可能就已足够好。G0 在第 2 周用预注册（pre-registered）规则检验这一点。若确实足够，则放弃学习式嵌入（embeddings）（M4b），项目以“基准 + 失效区域图 + 台账簿记 + 先验证后执行 + 腕部到全局标注（wrist-to-global labels, W2G）”的形式继续。
- **产出（计划）。** HandoffBench；交接指标（handoff metrics）：交接成功率（handoff success, HS@k）、重捕获延迟（re-acquisition latency, RAL）、错认孪生率（wrong-twin rate, WTR_harm / WTR_benign）、台账陈旧度（ledger staleness, LS）、采收完整度（harvest completeness, HC）、风险-覆盖（risk-coverage, RC）；失效区域图；以 Apache-2.0 开源的代码和以 CC BY 4.0 发布的数据。
- **不作主张。** 同时配备两类相机的机器人（[PATHoBot](https://arxiv.org/abs/2010.16272) 两者都有）、跨相机果实关联本身（[Robofruit](https://arxiv.org/abs/2301.03947) 已针对单个目标实现）、机械臂掩膜（arm masking）、马氏距离门控（Mahalanobis gating）或手眼标定（hand-eye calibration）。

## <a name="1-why-this-project"></a>1. 为什么做这个项目

### 问题

配有固定（全局）相机 G 和腕部相机 W 的采摘机器人，从选定目标到剪切的全过程都必须回答一个问题：*哪一颗实物果实才是我们选中的那颗？* G 能看到整株植物，可以维护逐果台账（位置、成熟度、禁摘标记），但其深度在远距离时较粗糙，会漏掉藏在冠层中的果实，而且接近过程中视线会被机械臂遮挡。W 在近距离看得清晰，但一次只能看到少数几颗果实；这些果实外观相似，相机运动又快。机械臂的 FK 将两个视角联系起来：腕部位姿 $`{}^{G}T_{W}(t) = Y\,{}^{B}T_{E}\big(q(t-\delta_W)\big)\,X`$ 已知，仅含标定、编码器和延迟误差。DPT（计划中）把这一联系转化为概率先验，用全局数据关联消解剩余歧义，并把关联自身的不确定性转化为决策：执行、再看一次或放弃。

### 证据

只使用已与所引论文核对过的数字。

| 发现 | 数字 | 来源 |
|---|---|---|
| 仅靠基座相机无法在杂乱环境中够到小果实；手指间的小相机可以 | 0 %（n = 15，误差 6.8 cm）对比实验室 87.5 % / 田间 85.0 % | [Detect2Grasp](https://arxiv.org/abs/2501.19395) |
| 融合固定相机与腕部相机可改善采摘点定位 | 24.02 → 4.40 mm；成功率 77.7 → 88.8 %（单相机对比两者的学习式融合） | [Beldek 2025](https://arxiv.org/abs/2502.12406) |
| 全局相机会漏掉密集冠层中的大部分果实 | 40.3 % 的蓝莓果簇位于全局相机视野内 | [CLASP](https://arxiv.org/abs/2609.18051) |
| RGB-D 果心误差随距离增大 | 30 cm 处 3.13 mm，150 cm 处 24.72 mm（Liu 2025，转引自 CLASP） | [CLASP](https://arxiv.org/abs/2609.18051) |
| 一个强大的纯固定相机系统将末端执行器伺服（servoing）列为未来工作 | 使用一台固定在机架上的 ToF 相机，在 1,738 次机械臂循环中单次尝试成功率为 80.0 %；认为眼在手上（eye-in-hand）会带来模糊和深度退化 | [Zhu et al. 2026](https://arxiv.org/abs/2606.14089) |
| 接近错误目标的情况会发生，但未被量化 | 伺服选择最靠近图像中心的浆果；在深度噪声很大时，机械臂“会接近附近的果实，而非预期目标” | [Detect2Grasp](https://arxiv.org/abs/2501.19395) |
| 标定之后，延迟不是主要误差来源 | 延迟误差约 2.7 ms；2.7 ms × 0.3 m/s < 1 mm | [SyncHeC](https://arxiv.org/abs/2611.02999) |

这些证据表明：近处的第二台相机有助于够取和定位。它们未表明：身份交接是瓶颈。关于错误目标的证据是定性的，因此 DPT 先对其进行测量（G0，§9）。

### 空白：缺的是身份，而不是第二台相机

| 现有系统如何把目标从 G 传到 W | 示例 | 在相似实例中的局限 |
|---|---|---|
| 在 W 中重新检测，并伺服到最居中的检测 | [Detect2Grasp](https://arxiv.org/abs/2501.19395) | 身份是隐式的；靠近图像中心的孪生果可能“劫持”伺服 |
| 保留过时估计 | [HarvestPoint-ACT](https://arxiv.org/abs/2608.18446) 保留最后一个由腕部得到的点并标记为过时；[Seol 2026](https://arxiv.org/abs/2611.07293) 保留全局坐标 | 不重新关联；随距离变化的全局误差被一直带到接触 |
| 在共同安装的相机之间反投影单个目标 | [Robofruit](https://arxiv.org/abs/2301.03947) | 同一采摘头上的固定外参；单个目标；没有出生、消亡或多次采摘台账 |
| 在一次扫描内跟踪，每次扫描重新初始化 | [CLASP](https://arxiv.org/abs/2609.18051) | 没有跨扫描或跨采摘持续存在的身份 |

据我们所知（带日期的检索记录见 §16），尚无经过评估的方法、数据集或指标涵盖静态相机与由运动学确定位姿的移动相机之间、众多外观相似实例的身份交接，包括只有腕部能看到的果实、因采摘而移除的果实，以及机械臂遮挡固定视角期间的间隙（gap）。2026 年末的相邻工作在策略内部处理跨视角身份，并以任务成功率评判：[ConsisX](https://arxiv.org/abs/2611.30308) 在估计出的三维坐标系中关联环境视角与腕部视角中的实体，其关联模块只通过动作损失训练；[Sight](https://arxiv.org/abs/2611.39515) 在头部视角和腕部视角中监督目标区域。[Ren et al. 2026](https://arxiv.org/abs/2611.00978) 用门控关联检验把单个目标从固定相机绑定到腕部相机。我们不主张没有机器人同时搭载两类相机（[PATHoBot](https://arxiv.org/abs/2010.16272) 就有），也不主张跨相机果实关联不存在（Robofruit 针对单个目标实现了它）。

### 错认孪生果为何要紧，何时无妨

| 发生调换后的情形 | 是否有害？ | 机制 | 度量指标（计划） |
|---|---|---|---|
| 摘下的是成熟、无标记的孪生果，且台账得到一致更新 | 通常无害 | 另一颗果实同样可摘 | WTR_benign |
| 调换未被察觉 | 对台账有害 | 目标仍在植株上却被标为已摘；孪生果已在收集箱中却被标为在株；重复尝试、漏摘果实 | LS、LS_post、计数误差（count error）CE |
| 孪生果在某一近景无法重新判断的属性上不同（只有 G 能看到的未熟一侧、禁摘标签） | 有害 | 人为布置的有害孪生果 | WTR_harm |
| 接近路径是为所选果实规划的 | 可能有害 | 接近位姿和碰撞检查是针对另一位置计算的 | 附带损伤，计入 WTR_harm |
| 监测或表型分析，身份本身就是任务 | 按定义即有害 | 近景被写入错误的记录（[Matos et al. 2026](https://arxiv.org/abs/2602.04722)） | 逐果记录上的 CVIDF1 |

两点保留意见决定了计划的形态。**摘错一颗成熟的孪生果往往无害**，因此有害调换与无害调换始终分开报告，有害比例只靠测量，绝不假定。**仅靠几何可能就够了**：精细的反投影（B3）或运动学投影加匈牙利匹配（B5）可能已经足够好。G0 在第 2 周检验这一点。

**为什么要两台相机。** 纯腕部系统（先扫描后接近，或腕部策略）在近距离很精确，也不受机械臂遮挡，但不保存视锥（frustum）外果实的状态，每次采摘后都要重新扫描以重建台账，目标丢失时只剩过时估计（B4、B7、B10）。纯固定相机系统拥有稳定的整株视野且没有腕部模糊，但其深度误差随距离增大，会漏掉隐藏的果实，而且恰恰在接近过程中视线被机械臂遮挡（[Zhu et al. 2026](https://arxiv.org/abs/2606.14089) 只在机械臂离开视野后才触发感知）。固定 + 腕部（DPT）在多次采摘和机械臂遮挡间隙中维持整株台账，同时由腕部区分孪生果并发现隐藏果实，但它必须解决交接问题，并证明 W 在接近速度下可用（实测包络（envelope），RQ5）。

## <a name="2-research-questions-and-hypotheses"></a>2. 研究问题与假设

所有假设都是针对计划实验的预注册预测；目前没有任何结果。效应量（effect size）是最小关注效应（minimum effect of interest），而非预期结果。确切的阈值、样本量和检验以 §8 为准。每个比率都附带置信区间（confidence interval, CI）报告，有害调换与无害调换始终分开报告。

| RQ | 问题 | 主要测量 | 驱动的决策 |
|---|---|---|---|
| RQ1 | 纯几何交接在哪些条件下会摘错孪生果？ | WTR（有害 / 无害）和 HS@1 随六个因素的变化 | 针对 M4b 的 G0 GO / NO-GO；SO-101 还是 Lite 6 |
| RQ2 | 在该区域内，滑动窗口（sliding-window）全局关联是否优于逐帧匹配？ | WTR、RAL、LS、CVIDF1 | G2 |
| RQ3 | 学习得到的逐果不确定性（M4a）和跨视角嵌入（M4b）是否有帮助？ | NEES / NIS、WTR | M4a 默认开启；M4b 仅在 GO 之后 |
| RQ4 | 腕部近景能否教会全局检测器识别部分可见的果实（W2G）？ | 按可见度分箱的检测器召回率对比人工标注预算 | W2G 作为论文中的一章，或作为主论文（A1） |
| RQ5 | 腕部相机在什么条件下可靠？更好的交接能否带来更多正确采摘？ | 包络表；正确采摘率、循环时间（cycle time）、HC、LS | G3；接近速度上限；腕部相机选型 |
| RQ6 | 经校准的 $`p_{\mathrm{wrong}}`$ 配合再看一次 / 放弃，能否以有限的时间代价减少有害调换？ | RC、WTR_harm、每次采摘耗时（秒） | 先验证后执行作为 G3 的默认设置；C7 |

**G0 规则**（§9）。当且仅当在实测 SO-101 误差下，最佳几何基线在现实区域 $`\mathcal{R}`$（$`\rho \in [1, 2]`$，$`\sigma^{G}_{z}`$ 为 20-30 mm）中的出错频率仍足够高时，学习式关联分支判为 GO：$`W^{*} = \min_{B \in \{\mathrm{B3},\,\mathrm{B5}\}} \mathrm{WTR}_{\mathcal{R}}(B) \ge \tau = 2.5\,\%`$。否则嵌入判为 NO-GO，项目转为“基准 + 失效区域图 + ILP 出生、消亡与回写 + 先验证后执行 + W2G”。**RQ6** 检验 M6 规则（§6）。按章程形式（charter form）：当且仅当 $`p_{\mathrm{wrong}}(i^{\star})\,C_{\mathrm{harm}}(i^{\star}) \le c_{\mathrm{look}}`$ 时执行，其中 $`C_{\mathrm{harm}}`$ 以秒当量（seconds-equivalent）计，使两边单位一致；否则再看一次（最多 $`K_{\mathrm{look}}`$ 次）或放弃。部署形式（deployed form，ADR-066）仅在预期再看一次能带来收益时才再看，并把执行与放弃代价 $`C_{\mathrm{abs}}`$ 相权衡；章程形式是其特例，并作为一项消融（ablation）。

| ID | 假设（可证伪） | 预测方向与最小关注效应 | 检验 |
|---|---|---|---|
| H1.1 | 随着间距 $`\rho`$ 缩小、全局深度噪声 $`\sigma^{G}_{z}`$ 增大，B3 和 B5 的 P(摘错孪生果) 上升，且存在协同交互作用：RQ1 logit 模型中 $`\beta_{12} < 0`$（$`\rho`$ 越小，$`\sigma^{G}_{z}`$ 的效应越大） | 当 $`\rho \ge 2`$ 且 $`\sigma^{G}_{z} \le 5`$ mm 时 WTR ≤ 1 %；在 $`\mathcal{R}`$ 内 WTR ≥ τ；若 G0 为 NO-GO，则现实情形下该假设被推翻 | RQ1 图（混合效应模型（mixed-effects model）） |
| H1.2 | 在 $`\mathcal{R}`$ 中，全局深度项 $`J_{\mu}\Sigma_i J_{\mu}^{\top}`$ 主导 $`S_i`$；FK 和手眼误差次之；标定后残余延迟可忽略 | 全局深度项 > $`\operatorname{tr} S_i`$ 的 50 %；残余延迟 < 1 mm。若不补偿，87 ms 的延迟（SyncHeC 的参考值）在 0.3 m/s 下会使投影偏移约 26 mm。Lite 6 路径依据 §5 中基于 $`\eta_{FK}`$ 的触发条件（不含台账项），而非这一占比 | 误差项占比 |
| H1.3 | 失去腕部深度（仅 RGB，借助 FK 三角化）或接近过程中叶片再次遮挡，会扩大失效区域 | WTR = τ 等值线向更大的 $`\rho`$ 移动（仅方向） | RQ1 图 |
| H2.1 | 在 $`\mathcal{F}`$ 中，M5 的 WTR 低于 B3，也低于采用相同代价的逐帧匹配（B5p，§8） | 相对 B5p 降低 ≥ 30 %（最小效应；在 2.5 % 时功效（power）为 0.41，§8）；`lab_v1` 的功效按减半设计 | P1、P2 |
| H2.2 | 在叶片或机械臂遮挡后，间隙假设缩短重捕获时间 | P90 RAL 和 RAL 失败率（> 2 s）降低；中位数可能不变 | P3 |
| H2.3 | 即使 H2.1 不成立，出生与消亡对台账完整性也是必要的 | 去掉出生会在 G 漏检果实处提高 WTR；去掉消亡或门户（portal）会提高 LS 和 CE | 消融 |
| H3.1 | 与只依赖距离的协方差相比，M4a 给出校准更好的新息（innovation） | 在 ≥ 80 % 的可见度分箱中平均 NIS 落在其聚类稳健区间内（§6，M2）（同 P4），且没有任何分箱落在 0.05 / $`n_{\mathrm{bins}}`$ 的 Bonferroni 区间之外 | NEES / NIS 分箱 |
| H3.2 | 在 M2 / M5 中使用 M4a 协方差时，WTR 非劣效（non-inferior）且改善 $`p_{\mathrm{wrong}}`$ 的校准；更低的 WTR 作为次要结果报告 | 非劣效界值 0.5 个百分点 | P4 |
| H3.3 | 仅在 GO 之后：M4b 在 H3.2 的基础上进一步降低 $`\mathcal{F}`$ 内的 WTR，而区域外无变化 | 内部有增益，外部无 | M4b-A3 或终止规则（kill rule） |
| H4.1 | 在相同人工标注预算下，W2G 伪标签在部分可见果实上优于 SAM 3 零样本和纯人工标注 | 在 G 可见度 25-75 % 时召回率提升 ≥ 5 个百分点 | RQ4 判据 |
| H4.2 | 按传播得到的 M2 不确定性对伪标签加权，优于不加权的伪标签 | 增益随 $`\sigma^{G}_{z}`$ 增大 | 探索性 |
| H4.3 | 因跨视角不一致而被标记的实例中，全局检测器错误更为集中 | 队列精确率 ≥ 基础错误率的 2 倍 | 探索性 |
| H5.1 | 存在一个可测量的速度 × 距离 × 曝光区域，使腕部召回率和深度误差保持在容差内；全局快门（global shutter）可扩展该区域 | 各距离下的速度阈值（召回率 ≥ 0.9）；全局快门使其上移 | 包络研究 |
| H5.2 | 在相同布局上，M1-M6（关闭验证）的闭环正确采摘率高于 B3 / B5 中的最佳者以及 B1，且 WTR_harm 更低 | 正确采摘率提升 ≥ 5 个百分点（每组 200 个事件时功效为 0.48；闭环样本量按 +7 个百分点设计，§8）；循环时间增幅在 +10 % 以内 | P5 |
| H5.3 | 在连续采摘中，与 B4 的重排序相比，带计数守恒的回写降低 LS 和后续错误目标，并提高 HC | 仅方向 | 次要 |
| H6.1 | 来自 M5（+ M4a）的 $`p_{\mathrm{wrong}}`$ 在留出布局上是校准的，且优于 B5 的逐帧后验 | M6-A2 判据（校准斜率（calibration slope）、相对基础率的 Brier 技能分数（Brier skill）、总体校准（calibration-in-the-large）；在 1-5 % 的基础率下仅看 ECE 不够）；配对对数损失低于 B5，按布局聚类的自助法（bootstrap）CI 低于 0 | 可靠性图（reliability diagram）；M6-A2 |
| H6.2 | 在 RC 曲线上，该决策规则优于总是执行、固定多看一次、未校准裕度阈值、B5 后验阈值以及 B4 规则（以神谕（oracle）$`p_{\mathrm{wrong}}`$ 为上界） | 在验证集上按每次采摘 $`\bar T \le \bar T_0`$ + 1 s 选定的工作点（operating point）处，WTR_harm ≤ 总是执行时的 50 % | P6 |
| H6.3 | 即使 G0 为 NO-GO，该收益依然存在（残余的歧义尾部、人为布置的有害孪生果） | WTR_harm 低于总是执行；若事件过少，则给出上界及其 CI | 次要 |

若 H2.1 不成立而 H2.3 成立，则 C4 作为台账簿记报告，不主张孪生果消歧。只有在 G0 为 GO 或 GO-marginal、H3.3 成立且 M4b 通过终止规则（§9）后，M4b 才进入 PUB2。

## <a name="3-contributions-and-non-claims"></a>3. 贡献与非主张

所有贡献均为计划，目前都尚不存在。“据我们所知”是所用的最强新颖性措辞，且仅用于 C1-C3。

| ID | 计划贡献 | RQ | 模块 | 是否依赖 G0？ |
|---|---|---|---|---|
| C1 | **HandoffBench**：同步的固定 RGB-D 与腕部 RGB-D / RGB 数据流、关节状态、标定、实测延迟、不依赖 FK 的身份真值，以及交接 / 遮挡 / 出生 / 采摘 / 掉落事件；实验室模拟植株、合成数据对、可选的田间子集 | 全部 | M0、M1 | 否 |
| C2 | **交接指标**：HS@1 / HS@k、RAL、拆分为 WTR_harm 和 WTR_benign 的 WTR、LS、HC、RC，作为 TrackEval 扩展与 CVIDF1 / HOTA / AssA 一同发布 | 全部 | 评估代码 | 否 |
| C3 | **失效区域图**：据我们所知，首张在低成本机械臂实测误差下、刻画纯几何固定到腕部交接何时足够、何时失效的实测图 | RQ1 | M0、M2 | 否；它是 G0 的输入 |
| C4 | **运动学链接的全局关联**：经 NEES / NIS 检验的传播投影协方差、学习得到的逐果不确定性、包含出生、消亡、间隙和互斥性的先融合后链接 LP / ILP、计数守恒的回写 | RQ2、RQ3 | M2、M4a、M5、M6 | 部分依赖：簿记不依赖；孪生果消歧增益在 G2 检验；M4b 仅在 GO 之后 |
| C5 | **W2G 标注引擎**：用腕部近景教会全局检测器部分可见果实的范围、大小和成熟度；完全隐藏的果实只用于占据先验（occupancy prior） | RQ4 | M7 | 否；在 NO-GO 下可能成为一篇更早的独立论文（A1，§15） |
| C6 | 在低成本平台上的**实测腕部包络与闭环评估** | RQ5 | M0、M6 | 否 |
| C7 | **经校准的先验证后执行**：关联后验成为决策变量，以有害调换对每次采摘耗时（秒）的风险-覆盖曲线（risk-coverage curve）进行评估 | RQ6 | M5、M6 | 否；其价值取决于剩余歧义 |

在 GO 下，主要贡献为 C1-C4（含 M4b）、C6 和 C7，C5 作为一章。在 NO-GO 下，主要贡献为 C1-C3、不含 M4b 的 C4、C5、C6 和 C7。

### 非主张

以下内容作为组件或基线使用并加以引用，但不作为本项目的主张（non-claims）：

| 不作主张的内容 | DPT 中的用途 | 已有工作 |
|---|---|---|
| 从 URDF 渲染机械臂掩膜；机械臂遮挡门控（arm-occlusion gating） | M1 | [Know Thyself](https://arxiv.org/abs/2107.09047)（机器人自知感知（robot-aware perception）） |
| 基于 χ² 分位数的马氏距离门控；一阶协方差传播 | M2、M5 | 教科书式目标跟踪 |
| 带垃圾箱槽（dustbin）的最优传输匹配 | B5 变体、M5 第一阶段 | [SuperGlue](https://arxiv.org/abs/1911.11763) |
| 手眼标定与延迟标定 | M0 工具与对比 | [EasyHeC](https://arxiv.org/abs/2305.01191)、[AnchorHEC](https://arxiv.org/abs/2611.02884)、[SyncHeC](https://arxiv.org/abs/2611.02999)、[MEMS-HEC](https://arxiv.org/abs/2612.06050) |
| 带高斯位置和轨迹状态的持久物体记忆；对放入不透明容器的物体计数 | M1 台账；夹爪与收集箱门户 | [GraphGit](https://arxiv.org/abs/2612.13192)（固定 + 腕部相机） |
| 针对单个目标融合或切换固定相机与腕部相机 | 背景；B8、B9 | [Flandin et al. 2000](https://ieeexplore.ieee.org/document/846442)、[Lippiello et al. 2007](https://doi.org/10.1109/TRO.2006.886832)、[Cuevas-Velasquez 2018](https://arxiv.org/abs/1803.02285)、[Beldek 2025](https://arxiv.org/abs/2502.12406)、[Zarei 2025](https://arxiv.org/abs/2510.05536) |
| 通过标定或 FK 在视角之间投影选定目标 | B2a、B3 | [Robofruit](https://arxiv.org/abs/2301.03947)、[Seol 2026](https://arxiv.org/abs/2611.07293)、[Ren et al. 2026](https://arxiv.org/abs/2611.00978)（固定相机到腕部相机，门控关联检验） |
| 星座描述子（constellation descriptors）；跨视角伪标签；基础分割模型 | M4b、M7、M3 | [Matos et al. 2026](https://arxiv.org/abs/2602.04722)、[MCSSL](https://arxiv.org/abs/2102.03442)、[Zeng et al. 2017](https://arxiv.org/abs/1609.09475)、[SAM 2](https://arxiv.org/abs/2408.00714) |

剩下可主张的范围很窄：在静态相机与移动相机之间，对众多外观相似实例进行运动学链接、不确定性经校准的关联，并包含出生、消亡与回写（C4）；直接测量身份交接的基准、指标和图（C1-C3）；以及把关联不确定性转化为再看一次或放弃的规则（C7）。

### 范围

| 范围内（计划） | 范围外（及原因） |
|---|---|
| 一条机械臂、一台固定相机、一台腕部相机；选定果实的身份在遮挡、出生、消亡和采摘中得以保持 | 多条机械臂共享一个台账（涉及协调与安全工作，需求证据薄弱） |
| 主要测试台：全年可用的桌面草莓与樱桃番茄果穗模拟植株；用于可重复采摘的夹式或磁吸式人造果实，外加盆栽草莓 | 新型夹爪、脱离力学（果柄剪切、力控、碰伤）：与身份问题正交 |
| 闭环：在 SO-101 上够到正确的果实，并对人造果实进行抓取-拉拔式采摘（盆栽草莓以经验证的抓取为终点），同时记录循环时间；实验室阶段不使用刀片 | 田间自主（移动底盘、导航）；商业吞吐量或成本主张 |
| 可选田间子集：在当地一家自采农场进行短期当季采集（大约 5 月下旬至 7 月上旬），只采数据、不带机器人，并取得书面许可 | 以户外苹果或簇生作物为主线（受季节限制、依赖合作方；见 §15 中的 A2、A3） |
| 一张用于验证通用性的插板（plate）结果表，仅在 G0 为 GO 或 GO-marginal 且 PUB1 投稿之后（§15）；M8 在线标定作为延伸目标（stretch） | 以端到端视觉运动或 VLA 策略为主要方法（保留为可选基线）；临床数据 |

有待检验的工作假设：除采摘引起的位移（由回写处理）外，果实在接近过程中是准静态的；平台在每次实验会话开始时标定；实验室模拟植株覆盖真实植株的间距和深度噪声范围（由田间子集检验）。

## <a name="4-system-overview"></a>4. 系统概览

计划中的设计。目前只有不依赖硬件的 G0 代码（§12），且只在合成数据或模拟设备上测试过：SE(3) 与相机工具、M2 投影先验、M5 第一阶段、SO-101 运动学、联合 BA、采集层、旁路文件（sidecar）记录器和 G0 模拟器。尚未在硬件上运行过任何东西。

```mermaid
flowchart LR
  G["G 固定 RGB-D 相机，30 Hz"] --> M1["M1 台账：逐果 3D 高斯与状态"]
  J["关节状态 q，100 Hz 或更高"] --> TB["时间基准：q 样条与延迟"]
  W["W 腕部相机，30 Hz"] --> M3["M3 腕部轨迹片段"]
  TB --> M2["M2 带协方差的 FK 投影先验"]
  M1 --> M2
  M4["M4a 学习得到的不确定性，M4b 嵌入（GO 之后）"] -.-> M1
  M2 --> S1["M5 第一阶段：逐帧融合"]
  M3 --> S1
  S1 --> S2["M5 第二阶段：1-2 s 窗口上的全局关联"]
  S2 --> M6["M6 目标滤波、验证与伺服"]
  M6 -->|"再看一次"| W
  M6 -->|"执行"| PICK["采摘：抓取并拉拔"]
  PICK --> WB["M6 计数守恒回写"]
  WB --> M1
  M7["M7 W2G 标注"] -.-> M1
```

### 运行时与数据流

单主机 Python 运行时：每个设备一个进程，外加一个单线程、确定性的估计器 `core`，使同一套代码既能实时运行，也能在录制数据上运行（ADR-025）。

| 进程 | 作用 | 频率与预算（目标值） |
|---|---|---|
| `arm_io` | 独占舵机总线 | 关节读取 ≥ 100 Hz，并记录请求与响应时间；目标写入 50 Hz |
| `cam_global` | 通过 G 相机 SDK 写入共享内存环形缓冲区 | 30 Hz |
| `cam_wrist` | 通过 W 相机 SDK 写入共享内存环形缓冲区 | 30 Hz（仅在包络研究中使用 60 / 90 Hz） |
| `perc_G` | 在 GPU 上进行 G 检测和掩膜；URDF 机械臂掩膜光线投射（多线程 Open3D，≤ 5 ms）以及掩膜到高斯的转换；把高斯和机械臂掩膜发送给 `core` | 5 Hz 异步（仅当并发 GPU 冒烟测试通过时最高 15 Hz） |
| `perc_W` | 在 GPU 上进行 W 检测、掩膜和 SAM 2.1 记忆 | ≥ 15 Hz |
| `core` | 单个 CPU 线程，事件驱动：时间基准、M1 台账更新、M2、M3 轨迹片段逻辑、M5 第一阶段、M6 | 每次更新 ≤ 5 ms |
| M5 第二阶段求解器 | 独立进程 | 以 5-10 Hz 及在事件触发时重新求解；预算 50 ms；状态为 OPTIMAL、FEASIBLE 或 FALLBACK |
| `controller` | 关节目标（placo IK、速度规划、限位） | 50 Hz |
| `recorder` | 无损附属文件（sidecar）；每个回合（episode）结束后生成 LeRobot 副本 | 每回合 |
| `watchdog` | 等待心跳，漏收后令机械臂保持不动 | 10 Hz 心跳；漏收 200 ms 后保持 |

延迟目标：从曝光到关节指令的中位数 ≤ 75 ms，P90 ≤ 100 ms。每个 66 ms 的腕部周期中，GPU 预算不含 M4b 时约 49 ms，含 M4b 时约 57 ms（估计值：W 检测器 10，SAM 2.1 25，M2 3，M3 几何 3，5 Hz 的 G 检测器摊销后 7，M4a < 1）。这仅在 `perc_G` 运行于 5 Hz、且 G 掩膜的 SAM 2.1 细化离线进行（仅用于标注和 GT）时成立；WP1 中的并发 GPU 冒烟测试（M1-A7 与 M3-A6 同时运行）对此进行核查。果实在 B 中是静止的，因此延迟只会推迟对新证据的反应，不会使目标估计滞后；硬性要求是把图像帧与关节采样对齐（§5）。

### 记号与坐标系

本表为规范定义，各节均以此为准。

- 坐标系均为右手系；代码和文件使用 SI 单位（m、rad、s；时间戳为 int64 ns）；mm 仅出现在报告中。光学坐标系遵循 OpenCV 约定（x 向右、y 向下、z 向前）；检测结果已去畸变，因此投影是内参为 $`K`$ 的针孔模型。
- $`{}^{a}T_{b} \in SE(3)`$ 把点从坐标系 $`b`$ 映射到坐标系 $`a`$；代码中为 `T_a_b`（4x4 float64），因此变换链写作 `T_G_W = T_G_B @ T_B_E @ T_E_W`。`R_a_b` 始终表示旋转；检测噪声协方差记为 `R_det`。
- 位姿不确定性采用右扰动（right perturbation）$`T = \hat T\,\mathrm{Exp}(\boldsymbol\xi)`$，$`\boldsymbol\xi = [\boldsymbol\rho;\,\boldsymbol\theta]`$，平移在前（[Solà et al.](https://arxiv.org/abs/1812.01537)）；旋量（twist）和雅可比矩阵按 $`[\mathbf v;\,\boldsymbol\omega]`$ 排序。粗体 $`\boldsymbol\rho`$ 表示平移；常规字体 $`\rho`$ 表示孪生间距。
- 每条记录都带有 `t_ns`（主机 `CLOCK_REALTIME`）和 `t_mono_ns`；图像帧的时间戳取曝光中点（mid-exposure）。每台相机有各自的延迟 $`\delta_W`$ 和 $`\delta_G`$；不带下标的 $`\delta`$ 指 $`\delta_W`$。

| 类别 | 符号（代码） | 含义 |
|---|---|---|
| 坐标系 | $`B`$、$`E`$、$`W`$、$`G`$；$`V1`$、$`V2`$ | 机器人基座（`base_link`）；末端执行器 `gripper_frame_link`，它是承载腕部支架的 `gripper_link` 的固定子坐标系（ADR-032）；腕部和全局彩色光学坐标系；台账位于 $`G`$ 中。V1、V2：真值相机，从不作为方法输入 |
| 标定与 FK | $`X = {}^{E}T_{W}`$（`T_E_W`）、$`Y = {}^{G}T_{B}`$（`T_G_B`）、$`{}^{B}T_{E}(q)`$（`fk(q)`） | 手眼（眼在手上，eye-in-hand）、机器人-世界（眼在手外，eye-to-hand）、URDF 正向运动学 |
| 腕部位姿 | $`{}^{G}T_{W}(t) = Y\,{}^{B}T_{E}\big(q(t-\delta_W)\big)\,X`$ | 帧时刻 $`t`$ 的腕部相机位姿 |
| 关节 | $`q \in \mathbb{R}^{5}`$、$`\dot q`$、$`g`$；$`J_b(q)`$ | SO-101 机械臂关节角（URDF 弧度）、角速度、夹爪开度；$`E`$ 的 6 x 5 本体雅可比 |
| 内参 | $`K_G`$、$`K_W`$；$`\pi_W(\cdot)`$ | 去畸变后的针孔内参；到 W 的投影 |
| 变换链的不确定性 | $`\Sigma_X`$（在 $`W`$ 中）、$`\Sigma_Y`$（在 $`B`$ 中）、$`\Sigma_{XY}`$、$`\Sigma_q`$；$`\delta_W`$、$`\delta_G`$、$`\sigma_\delta`$；$`R`$（`R_det`） | 6 x 6 标定协方差及其 12 x 12 联合自助法协方差（含交叉块）；由 FK 误差图得到的等效关节噪声协方差；延迟及含抖动的延迟标准差；腕部检测噪声协方差 |
| 台账条目 $`i`$ | $`\mathrm{id}_i`$、$`\boldsymbol\mu_i`$、$`\Sigma_i`$（`mu_G`、`Sigma_G`）、$`r_i`$、$`s_i = (s^{\mathrm{life}}_i, s^{\mathrm{vis}}_i)`$、$`a_i`$、$`C_i`$、$`t_i`$ | 身份；$`G`$ 中果心的均值和 3 x 3 协方差；半径；生命周期和可见性状态；属性（成熟度、缺陷、禁摘、延后）；以秒计的伤害代价；最近更新时间 |
| 观测 | $`\mathbf u`$、$`z^{s}`$、$`r_{\mathrm{px}}`$、$`\kappa`$、$`\kappa_W`$；$`\mathbf p_G`$、$`\Sigma_{p_G}`$、$`A_{p_G}`$ | 检测到的中心（px）、稳健表面深度（m）、表观半径（px）、G 和 W 的表面到中心系数；$`G`$ 中仅由腕部得到的 3D 估计、其协方差、其共享误差雅可比 |
| 投影 | $`\hat{\mathbf u}_i(t)`$、$`\hat z^{s}_i`$、$`\boldsymbol\nu`$、$`S_i(t)`$；$`A_i`$、$`\Sigma_c`$、$`\hat{\mathbf c}_t`$；$`d^2_{ij}`$、$`\gamma_m`$；$`p^{\mathrm{vis}}_i`$、$`\beta`$ | W 中预测的中心和表面深度、新息及其协方差；$`(X, Y, q, \delta_W, s_G)`$ 的共享误差雅可比与协方差，以及逐帧公共校正（M5 第一阶段）；马氏距离平方和 $`\chi^2_m`$ 门限；可见概率；预测模糊（px） |
| 决策 | $`i^{\star}`$、$`p_{\mathrm{wrong}}`$、$`C_{\mathrm{harm}}`$、$`c_{\mathrm{look}}`$、$`C_{\mathrm{abs}}`$、$`K_{\mathrm{look}}`$、$`\lambda`$、$`s`$、$`T_{\mathrm{cyc}}`$ | 已锁定（committed）的目标；其为错误果实的后验概率；伤害代价（s）；多看一次的时间（s）；放弃代价（s）；最多观察次数；章程形式中每个事件的执行阈值 $`c_{\mathrm{look}}/C_{\mathrm{harm}}`$；RC 扫描中的观察代价缩放系数；平均循环时间 |
| 场景 | $`\rho`$、$`\bar d`$、$`d_{\min}`$、$`D`$、$`\sigma^{G}_{z}`$ | 孪生间距（中心距 / 平均直径）；平均和最小果径；G 到植株的距离；G 果心深度标准差 |
| 评估 | $`\mathcal{R}`$、$`\mathcal{F}`$、$`\tau`$、$`W^{*}`$；$`f^{\star}_e`$、$`\ell^{\star}_e`$、$`g_e`$、$`a_e`$、$`h_e`$、$`C_f`$；$`t_{0,e}`$、$`t_{1,e}`$、$`\nu_W`$、$`A_W`$ | 现实区域与失效区域、G0 阈值、最佳几何 WTR；每个事件：GT 目标、锁定的 ID、被执行动作的果实、执行标记、附带损伤标记、GT 伤害代价；交接帧与首次关联帧、W 中的 GT 可见比例和面积 |
| 指标 | HS@1、HS@k、RAL、WTR、WTR_harm、WTR_benign、MR、LS、CE、HC、RC、AURC_T、ECE、CVIDF1、HOTA、AssA、CVMA、NEES、NIS | 固定名称，定义见 §8（MR：落空率（miss rate）） |

### 台账状态

状态是一个二元组 $`s_i = (s^{\mathrm{life}}_i, s^{\mathrm{vis}}_i)`$：生命周期取值为 TENTATIVE、ACTIVE、TARGETED、PICKED、DROPPED、RETIRED；处于 ACTIVE 或 TARGETED 时，还有其在 G 中的可见性（VISIBLE、ARM_OCCLUDED、LEAF_OCCLUDED、WRIST_ONLY、MISSING）。被选为目标的果实在接近过程中通常被机械臂遮挡，因此两者无法合并为单一的扁平状态。“延后”（放弃之后）是一个标记，而不是状态（ADR-034）。

生命周期转移：TENTATIVE（未匹配的检测）在确认后 → ACTIVE，否则丢弃；ACTIVE（已确认、仍在植株上的果实；MISSING 表示视线无遮挡时漏检，或机械臂离开后未重新出现）在 M6 锁定时 → TARGETED，掉落时 → DROPPED，缺失超时后 → RETIRED（丢失）；TARGETED 在放弃或更换目标时 → ACTIVE，确认脱离时 → PICKED，目标在接近过程中掉落时 → DROPPED；PICKED（在夹爪中）到达收集箱时 → RETIRED（已采收），在到达收集箱前丢失时 → DROPPED；DROPPED 记录后 → RETIRED（已掉落）。

RETIRED 会记录原因：已采收、已掉落、丢失或撤销（retracted，即从来不是果实）。夹爪和收集箱是门户节点，计数守恒按植株 $`p`$ 成立，且“丢失”保持为零（每增加一个都会触发 FM7，§6）：

```math
N^{\mathrm{det}}_{p} = N^{\mathrm{ledger}}_{p} + N^{\mathrm{picked}}_{p} + N^{\mathrm{dropped}}_{p}
```

$`N^{\mathrm{det}}_{p}`$ 统计在植株 $`p`$ 上出生过的已确认 ID（G 出生和腕部出生，减去撤销）；$`N^{\mathrm{ledger}}_{p}`$ 统计仍在植株上的 ID（ACTIVE 或 TARGETED）；$`N^{\mathrm{picked}}_{p}`$ 统计处于 PICKED（在夹爪门户中）或以已采收原因 RETIRED 的 ID；$`N^{\mathrm{dropped}}_{p}`$ 统计经 G 确认的掉落。评分时，ACTIVE 和 TARGETED 映射为粗粒度状态 ON_PLANT；其他粗粒度状态为 PICKED、DROPPED 和 RETIRED。

## <a name="5-hardware-calibration-and-synchronization-m0"></a>5. 硬件、标定与同步（M0）

目前尚未购买、搭建或测量任何东西。标注为（未核实）的规格来自厂商页面或搜索摘要，到货后核查（M0.1）；价格见 §13。在 G0 之前，所有阈值均为暂定。

| 角色 | 相机 | 关键规格 | 计划模式 |
|---|---|---|---|
| W，主选 | 装在 [SO-101 官方腕部支架](https://github.com/TheRobotStudio/SO-ARM100/tree/main/Optional/Wrist_Cam_Mount_RealSense_D405)上的 RealSense D405 | 约 0.07-0.5 m，被动立体，全局快门，约 87 x 58 deg，约 60 g（均未核实） | RGB-D 848x480，30 Hz |
| W，快门对比 | 1 MP 彩色全局快门 UVC 模组（OV9782 级） | 仅 RGB；最高 100 Hz（未核实） | 1280x800 MJPG，仅用于包络研究 |
| W，备选 | 装在官方六角螺母支架上的 32x32 mm UVC 模组 | 仅 RGB，通常为卷帘快门（rolling shutter）；相机 + 支架 35 g（CAD 值） | 640x480，30 Hz |
| G，主选 | 装在三脚架或 4040 型材框架上的 RealSense D435i，D = 0.6 / 1.0 / 1.5 m | 深度为全局快门，RGB 为卷帘快门；约 0.3-3 m（未核实） | RGB 1920x1080 和深度 848x480，30 Hz |
| G，替代 | Orbbec Gemini 336 | 335 系列最佳工作距离 0.26-3 m（未核实） | 在 M0.2 中确定 |

- G 是静止的，因此其卷帘快门 RGB 可以接受；W 会运动，因此除非包络研究另有结论，W 应采用全局快门。一颗 30 mm 的果实在 0.15 m 处于 W 中约占 89 px，在 0.6 / 1.0 / 1.5 m 处于 G 中约占 69 / 42 / 28 px（根据未核实的视场角计算）。
- 布置：植株位于基座前方 0.25-0.30 m（一项[第三方测试](https://github.com/roboninecom/SO-ARM-102/blob/main/docs/specifications.md)报告的水平可达距离为 441 mm）；G 向下俯仰 20-35 deg，并置于 W 接近路径的一侧，使交接时 W 的视线与 G 光轴之间的 3D 夹角约为 40-80 deg（在 G0 时于平台上实测，也是 §7 和 §9 使用的唯一角度定义），因为正是这种视角差异使孪生果难以区分；此时 G 偏离 W 接近方向的方位角约为 40-110 deg（模拟场景的 P5-P95，估计）；锚定 ChArUco 标定板固定在桌面上，G 可见且 W 可达。
- 负载（未核实）：同一第三方来源给出 SO-ARM 101 的负载为 150 g；D405 + 支架 + 线缆拖拽约 75-90 g（估计）。M0.1 负载测试使用完整的腕部负载（D405、支架、线缆、V2 标记板 P、最重的人造果实）：10 个位姿，包括完全伸展。下垂量相对于指令值和编码器 FK 报告。若在加入第 1 层重力项后，每个位姿下编码器 FK 与标定板 PnP 之间的腕部位置残差均 ≤ 2 mm，且在 30 分钟工作周期内没有发生过载、电压或温度保护事件，则测试通过；否则依次改用更轻的支架、UVC 备选方案、12 V 舵机，最后走 Lite 6 路径（ADR-029）。
- 计算：Ubuntu 24.04，显存 ≥ 12 GB 的 RTX 级 GPU（待确认），8 核以上，32-64 GB 内存，≥ 4 TB NVMe 存放工作数据，另配一块独立的 ≥ 8 TB 备份盘，每晚复制并按回合的 sha256 清单（manifest）校验；每台深度相机接在 PCIe USB 3 扩展卡的独立控制器上，不用集线器，关闭 USB 自动挂起。

### M0 工作分解

- **M0.1** 平台搭建与负载测试；用测力计测量机械臂在采摘位姿下能提供的拉力（它限定了夹子或磁铁的脱离力上限，§17）；在平台上检查每个布局位置都存在一个 IK 可行、且目标位于 W 视场内的预位姿（pre-pose）（§9），否则移动植株。
- **M0.2** 内参与深度噪声（G 和 W 的 $`\sigma_z(Z) = a + bZ^2`$）。
- **M0.3** $`X`$、$`Y`$ 及其联合协方差。
- **M0.4** 延迟与抖动。
- **M0.5** FK 链误差。
- **M0.6** 腕部模糊与深度包络。
- **M0.7** 录制器。
- **M0.8** 安全。

*G0-lite*（G0 第 8 天前完成）：

- 组装好 SO-101，装上 D405，并完成 10 分钟负载检查。
- 检查 D405 和 G 相机的 USB 3 枚举及逐帧元数据。
- 出厂内参，并用留出数据检查。
- 用 ≥ 20 个 W 视图和 ≥ 12 个 G 旗标板视图做光束法平差（bundle adjustment, BA），$`n_{\mathrm{boot}}`$ = 200。
- 用运动相关法测量 W 的延迟（M0.4-a）。
- G 在 0.6 m 和 1.5 m 处的果实质心深度 σ。
- 由 40-60 个位姿得到第 0 层 FK 模型。
- 3 种速度 x 2 种距离的 D405 包络。
- 20 次 G0 接近的附属文件（LeRobot 副本在 WP1 中生成）。
- 首次运动前的急停、限位和检查清单。

*Full*（在 `lab_v0` 之前，关口 G1）：

- 30 分钟工作周期、下垂检查和 `rig_v001.yaml`。
- 是否重新标定的决定。
- 25-40 个 W 视图和 15-25 个 G 视图，$`n_{\mathrm{boot}}`$ ≥ 500，并满足全部验收标准。
- 在所有相机上进行计时实验 a-f（包括 M0.4-d 的 LED 盒），并做漂移测试。
- 约 200 个 FK 位姿，完成层级选择和 Lite 6 检查。
- 覆盖 3 台相机的部分因子设计包络。
- 完整性与转换测试，并附数据集卡片。
- 完整的安全检查清单与评审（§17）。

除台账项外，M0 提供投影协方差 $`S_i`$（§6，M2）的全部输入：$`\Sigma_X`$、$`\Sigma_Y`$ 及其交叉块（M0.3），$`\Sigma_q`$ 或末端执行器协方差场（M0.5），$`\delta`$ 和 $`\sigma_\delta`$（M0.4），像素噪声 $`R`$ 和深度噪声（M0.2），以及供 M3 和控制器使用的模糊包络（M0.6）。

### 标定

- **内参。** 默认使用出厂内参；若出厂内参在留出数据上的 RMS 超过 0.5 px，或重新标定可将其降低 > 20 %，则用 30-50 张 ChArUco 图像（留出 20 %）重新标定。深度单位从每台设备读取：librealsense 默认 D405 的单位为 0.1 mm（[d400-device.cpp](https://github.com/realsenseai/librealsense/blob/master/src/ds/d400/d400-device.cpp)），因此从不假定单位为 mm（ADR-031）。
- **将手眼标定作为一个联合问题。** W 对锚定板的视图给出 $`X`$ 以及标定板在 $`B`$ 中的位姿；G 对夹爪上旗标板的视图给出 $`Y`$ 以及旗标板在 $`E`$ 中的位姿；G 对锚定板的视图使回路闭合。OpenCV 的闭式求解器（`calibrateHandEye`、`calibrateRobotWorldHandEye`）为覆盖全部观测的一次 Huber 稳健光束法平差（BA）提供初值（ADR-028）。无标定物方法（[AnchorHEC](https://arxiv.org/abs/2611.02884)、[SyncHeC](https://arxiv.org/abs/2611.02999)、[MEMS-HEC](https://arxiv.org/abs/2612.06050)）仅作对比。
- **用自助法估计协方差。** 按机器人位姿对视图进行有放回重采样（同一位姿的所有视图一起抽取，因为它们共享该位姿的 FK 误差；G 对锚定板的静态视图按角点抽取）并重新运行 BA，得到 $`\Sigma_X = \tfrac{1}{n_{\mathrm{boot}}-1}\sum_b (\boldsymbol\xi^{(b)} - \bar{\boldsymbol\xi})(\boldsymbol\xi^{(b)} - \bar{\boldsymbol\xi})^{\top}`$，其中 $`\boldsymbol\xi^{(b)} = \mathrm{Log}(\hat X^{-1}\hat X^{(b)})`$；$`\Sigma_Y`$ 同理。堆叠向量 $`[\boldsymbol\xi_X;\,\boldsymbol\xi_Y;\,\Delta q]`$ 来自同一批重采样，因此其联合协方差 $`\Sigma_{XY\Delta}`$（含 X-Y 交叉块）存入 `calib.json`（仅当 BA 拟合 $`\Delta q`$ 时才包含它）。交叉核查：用约化 χ² 缩放的高斯-牛顿协方差；平移块和旋转块分别比较，若任一迹比 $`\operatorname{tr}\Sigma_{\mathrm{GN}}/\operatorname{tr}\Sigma_{\mathrm{boot}}`$ 超出 0.5-2，则将自助法协方差乘以较大的比值，但乘数从不小于 1。随后执行两项默认开启的保护措施（`gn_floor`、`small_sample`；ADR-071）：在协方差小于该高斯-牛顿协方差的每个方向上，把它提升到高斯-牛顿协方差（Loewner 序下的最大值）；它超出高斯-牛顿协方差的部分再乘以 $`(n_u - 1)/(n_u - 8)`$，上限为 4，其中 $`n_u`$ 取有 W 视图的位姿数与有 G 旗标板视图的位姿数中的较小者。理由（合成数据研究，每种设置 20 次重新标定，估计）：在 G0-lite 的规模下（60 % 训练集中约 21 个位姿），仅用自助法时 $`X`$ 的平均 NEES 为 8.9-15.0，$`Y`$ 为 7.4-8.9，而 95 % 区间为 [4.58, 7.61]，迹交叉核查却未能发现这一问题（各块的迹相差在 10-15 % 以内）；加上这些保护措施后为 4.9-7.1，只有单个静态 G 帧的设置中 $`X`$ 为 9.3。$`\Sigma_X`$ 和 $`\Sigma_Y`$ 通过 ≥ 10 次独立重新标定（新的标定板摆放和位姿）相对所得协方差的 NEES 进行验证。

<details>
<summary>联合 BA 目标函数、验收标准与每次会话检查</summary>

记标定板角点为 $`p_k`$、检测到的像素为 $`u`$、Huber 损失为 $`\psi`$（内参固定；$`\Delta q`$ 中只有三个俯仰关节偏置是可选的，若能将留出误差降低 ≥ 10 % 则保留）：

$`\displaystyle \begin{aligned} \min_{X,\,Y,\,{}^{B}T_{\mathrm{brd}},\,{}^{E}T_{\mathrm{flag}},\,\Delta q}\; & \sum_{i,k} \psi\Big( \big\lVert u^{W}_{ik} - \pi_W\big( X^{-1}\,{}^{B}T_{E}(q_i+\Delta q)^{-1}\,{}^{B}T_{\mathrm{brd}}\,p_k \big) \big\rVert^2_{R_W^{-1}} \Big) \\ + & \sum_{j,k} \psi\Big( \big\lVert u^{G}_{jk} - \pi_G\big( Y\,{}^{B}T_{E}(q_j+\Delta q)\,{}^{E}T_{\mathrm{flag}}\,p_k \big) \big\rVert^2_{R_G^{-1}} \Big) + \sum_{k} \psi\Big( \big\lVert u^{G,0}_{k} - \pi_G\big( Y\,{}^{B}T_{\mathrm{brd}}\,p_k \big) \big\rVert^2_{R_G^{-1}} \Big) \end{aligned}`$

验收标准（暂定）：内参的留出重投影 RMS ≤ 0.5 px（D405、D435i、Gemini）或 ≤ 0.7 px（UVC）；经 G 锚定板、不经 FK 的闭环 ≤ 0.5 px；留出 / 训练 RMS 比 ≤ 1.2；Tsai、Park、Daniilidis、Shah、Li 方法与 BA 的结果相差在 0.5 deg 和 3 mm 以内；自助法 95 % 半宽：$`X`$ ≤ 2 mm 和 0.3 deg，$`Y`$ ≤ 3 mm 和 0.2 deg；报告经变换链对 W 中留出锚定板角点的预测（中位数、P95；以 FK 误差为主）。每次会话：在锚定板上采集 10 个 W 位姿（变换链残差中位数偏移 > 2σ 时重新运行 M0.3），G 锚定位姿偏移 > 1 mm 或 0.1 deg 时更新 $`Y`$，检查见证标记，并在开始和结束时各做一次运动相关测量（漂移 > 2 ms 时标记）。

</details>

### 时间同步

- 公共时间轴：主机 `CLOCK_REALTIME`，单位为 int64 ns，因为 librealsense 的全局时间把设备时钟映射到 `system_clock`，而 Orbbec 默认使用 `REALTIME`；同时记录 `CLOCK_MONOTONIC`，会话期间 chrony 只做渐进校时（slew-only），任何超过 1 ms 的 `REALTIME - MONOTONIC` 跳变都会标记该时间窗（ADR-027）。
- 图像帧使用 SDK 由设备时钟导出的全局时间戳，并换算到曝光中点（[rs_frame.h](https://github.com/realsenseai/librealsense/blob/master/include/librealsense2/h/rs_frame.h)、[Orbbec 时间戳指南](https://github.com/orbbec/OrbbecSDK_v2/blob/main/docs/tutorial/timestamp.md)）；主机到达时间会被记录，但只要有设备时间戳就从不使用。G0 第 5 天在原装 Ubuntu 24.04 内核上核查 D405 和 G 相机的逐帧元数据（传感器时间戳、实际曝光、帧计数器）；若缺失，则使用 librealsense 内核补丁或 RSUSB 后端构建，没有元数据的帧会被标记，并不用于对时间敏感的场合。关节采样带有请求和响应时间；采样时刻取两者的中点。UVC 模组只有主机时间戳。
- $`q(\cdot)`$ 是穿过关节采样点的三次样条，在 $`t - \delta_W`$ 处求值。$`\delta_W`$ 和 $`\delta_G`$ 按相机和曝光设置做端到端估计，因此时间戳语义上的恒定误差都被吸收进 $`\delta`$；抖动通过 $`\sigma_\delta^2 (J_t v)(J_t v)^{\top}`$ 进入 $`S_i`$。
- 不使用硬件触发（ADR-027）：librealsense 中 D405 不支持相机间同步，舵机无法被触发，而且实验室场景是静态的。在 $`f \approx 447`$ px、Z = 0.15 m 时，0.3 m/s 下 2 ms 的误差为 0.6 mm 或 1.8 px，相对于 89 px 的果实很小。若硬件打时间戳的相机上 $`\sigma_\delta`$ > 2 ms（UVC 上 > 5 ms），或面对运动的田间场景，则重新考虑。

<details>
<summary>计时实验 M0.4-a 至 M0.4-f 及阈值</summary>

**M0.4-a** 正弦关节激励（0.2-2 Hz，峰值约 0.3 m/s），W 对准锚定板、G 对准旗标板；在 [-50, 150] ms 范围内以 1 ms 为网格比较逐帧 PnP 与变换链预测，再经黄金分割细化和移动块自助法（moving-block bootstrap）CI，得到 $`\delta_W`$ 和 $`\delta_G`$。**M0.4-b** ≥ 50 次陡峭的单关节阶跃（编码器起始时刻对比图像运动起始时刻）交叉核查 $`\delta_W`$。**M0.4-c** 由沿图像速度方向的残差得到逐帧偏移，从而给出 $`\sigma_\delta = 1.4826\,\mathrm{MAD}`$（上界）。**M0.4-d** 遮光盒中的 LED（≤ 2 Hz，主机记录指令时间）给出相机侧延迟，并核查曝光中点时间戳。**M0.4-e**（可选）用快速图案得到 UVC 卷帘快门的行时间。**M0.4-f** 10 分钟的关节读取给出往返时间和可达到的读取频率。

硬件打时间戳的相机的阈值（括号内为主机打时间戳的 UVC 模组）：偏移量 95 % CI 半宽 ≤ 2 (5) ms；$`\sigma_\delta`$ ≤ 2 (5) ms；30 分钟内漂移 ≤ 2 (5) ms；计数器缺口 < 0.1 %；0.3 m/s 下由计时引起的 W 图像误差 ≤ 2 (5) px；关节往返 P99 ≤ 5 ms。若抖动较大：始终使用样条插值，在 $`S_i`$ 中如实使用 $`\sigma_\delta`$，拒绝来自意外时间戳域的帧，在目标附近减速，修正 USB 拓扑，提高读取频率，或把 W 换回硬件打时间戳的相机。

</details>

### FK 链误差与 Lite 6 触发条件

M0.5 测量的是 M2 实际使用的变换链误差，而不仅仅是关节误差。实测腕部位姿写作 FK 变换链乘以残差，$`{}^{G}\hat T_{W,i} = Y\,{}^{B}T_{E}(q_i)\,X\,\mathrm{Exp}(\boldsymbol\varepsilon_i)`$，即 $`\boldsymbol\varepsilon_i = \mathrm{Log}\big((Y\,{}^{B}T_{E}(q_i)\,X)^{-1}\,{}^{G}\hat T_{W,i}\big)`$（与 §7 中 $`\mathbf e(t)`$ 的约定相同）；腕部位姿通过由内向外（W 和 G 观察锚定板）和由外向内（G 观察旗标板）两种方式测量，覆盖约 200 个位姿，每个关节都从两个方向到达（ADR-029）。由于 $`\boldsymbol\varepsilon_i`$ 还包含 Y 误差和 $`{}^{G}\hat T_{W,i}`$ 的 PnP 噪声，FK 层级参数在 M0.3 的 BA 中与 $`X`$ 和 $`Y`$ 联合拟合（用留出位姿选择层级）。若未这样做，则取 $`\Sigma_{FK} = \operatorname{Cov}(\boldsymbol\varepsilon) - \tfrac{1}{n-1}\sum_i (\mathrm{Ad}_i - \overline{\mathrm{Ad}})\,\Sigma_Y\,(\mathrm{Ad}_i - \overline{\mathrm{Ad}})^{\top} - \Sigma_{\mathrm{meas}}`$（ADR-071），其中 $`\mathrm{Ad}_i`$ 把位姿 $`i`$ 处的 Y 扰动映射到 W 中，$`\overline{\mathrm{Ad}}`$ 是它们在 $`n`$ 个位姿上的均值，$`\Sigma_{\mathrm{meas}}`$ 由 PnP 协方差传播得到并检查其半正定性。在一次会话内，Y 误差只是一次抽样，因此其恒定部分改变的是 $`\boldsymbol\varepsilon`$ 的均值，只有其中心化部分进入样本协方差；所有位姿共享的静态锚定板 PnP 误差在 $`\Sigma_{\mathrm{meas}}`$ 中也同样处理。$`\boldsymbol\varepsilon`$ 的均值由第 1 层偏置吸收，而不是由 $`\Sigma_{FK}`$ 吸收。G0 仿真器在其 X 和 Y 抽样之上只额外抽取这些 FK 残差（ADR-063）。先验：一项[第三方测试](https://github.com/roboninecom/SO-ARM-102/blob/main/docs/specifications.md)报告，基座回差（backlash）导致的末端误差计算值为 ±2.96 mm，完全伸展时末端承载 300 g 时仅机架的挠度为 7.5 mm（在关节 2-4 中使用打印的舵机假体测量，因此不含舵机柔度）；一个 12 位编码器计数为 0.088 deg，在 0.44 m 处约为 0.7 mm（计算值）。

三个模型层级：(0) 恒定的 6 x 6 末端执行器协方差 $`\Sigma_{EE}`$；(1) 每个俯仰关节有偏置、按最近一次运动方向的回差、重力柔度和噪声，$`q^{\mathrm{true}}_j = q_j + o_j + b_j\,\mathrm{sgn}_j + k_j\,\tau_{g,j}(q) + n_j`$，由此得到校正量和 $`\Sigma_q = \mathrm{diag}(\sigma_j^2)`$；(2) 仅当第 1 层失败时，使用覆盖工作空间的协方差场 $`\Sigma_{EE}(q)`$。

选择留出平均 NEES 能通过聚类稳健一致性规则（§6，M2）的最简单层级（第 1 层还需要比第 0 层的 RMS 低 ≥ 20 %）。机器人侧误差中的 FK 占比只定义一次，在 Z = 0.15 m 处的 2 x 2 像素块上，定义为 $`\eta_{FK} = \operatorname{tr}(J_q\Sigma_q J_q^{\top}) / \operatorname{tr}(S^{\mathrm{rob}}_{uv})`$，其中 $`S^{\mathrm{rob}}_{uv}`$ 只包含 FK、手眼、机器人-世界和延迟项，因此 $`\eta_{FK}`$ 与 G 的距离无关（§9、R3 和 H1.2 使用此定义）。在采取缓解措施（调参、线缆卸载、一致的最终接近方向、UVC 负载、12 V 舵机）之后，若满足 (A) $`\eta_{FK} \ge 0.5`$ 且 W 处的 FK r95 ≥ $`0.4\,d_{\min}`$（20 mm 果实对应 8 mm），或 (B) 在使用神谕身份的试点中接触时的 3D 误差中位数超过 10 mm，则评估 UFactory Lite 6（估计 3.0-4.4k USD；厂商规格未核实）。

### 腕部模糊与深度包络（M0.6）

模糊长度 $`\beta \approx f\,t_{\mathrm{exp}}\,(\lVert v_\perp \rVert / Z + \lVert \omega_\perp \rVert)`$：在 0.1 m/s、Z = 0.15 m、4 ms 时为 1.2 px；在 0.3 m/s、16 ms 时为 14.3 px；在 Z = 0.07 m 时为 30.6 px（按 $`f \approx 447`$ px 计算）。实验设计交叉组合相机（D405、OV9782 模组、32x32 UVC）、速度（0-0.30 m/s）、距离（0.07-0.40 m）和曝光（1-16 ms 及自动），每台相机约 70 个单元，选取时使模糊在 0 到 40 px 之间均匀覆盖，每个单元双向各运行 3 次，并设静态参考停顿。检测采用以 $`\log(1+\hat\beta)`$ 和 $`\log Z`$ 为自变量的混合效应 logistic 模型；用似然比检验判断速度和曝光在预测模糊之外是否提供额外信息。`envelope.yaml` 按相机和曝光存储 $`\beta_{\max}(Z)`$（召回率 ≥ 静态时的 0.95，深度有效率 ≥ 0.8，深度误差 ≤ 2 mm）、`p_detect(β, Z)`、$`v_{\max}(Z) = \beta_{\max}(Z)\,Z/(f\,t_{\mathrm{exp}})`$、`z_min` 和 `depth_ok(β, Z)`。验收标准：计划的速度曲线（远离植株时 ≤ 0.3 m/s，距植株 0.1 m 以内时 ≤ 0.1 m/s）位于包络之内，否则减速或更换相机。

### 录制格式

- **两份副本（ADR-030）。** 一份是 30 Hz 网格上的 LeRobotDataset v3.0 副本，用于互操作，在每个回合结束后离线生成；另一份是作为权威数据源的无损附属文件（全速率关节数据及请求和响应时间、逐帧设备和主机时间戳及元数据、以无损 PNG 存储的彩色帧、带协方差的标定）。任何需要毫秒级计时的处理都读取附属文件。
- **深度（ADR-031，提议中）。** 规范深度为设备单位的原始 uint16，加上每台设备的 `depth_scale_m`，以 16 位 PNG 无损存储在附属文件中。LeRobot 副本存放以米为单位的 float32，在 0.05-2.5 m 范围内线性量化（步长约 0.6 mm），仅用于互操作和浏览。LeRobot 把整数深度当作 mm（[文档](https://github.com/huggingface/lerobot/blob/main/docs/source/video_encoding_parameters.mdx)），因此若把 D405 原始单位作为整数传入，会产生一个无声的 10 倍误差；其默认对数量化在 0.3-1.5 m 处的步长约为 1.2-1.6 mm（计算值），与待测误差相当。
- **回合。** 一个回合是在一个布局上的一段连续录制（一个包含多个目标事件的 HandoffBench 序列），对应一个 LeRobot 回合索引和一个附属文件夹；每个目标事件是其中的一个时间窗，列于 `events.parquet`，并在 `sequences.csv` 中建立索引。每个网格时刻取各相机在 1/60 s 内最近的、经偏移校正的曝光中点帧，否则重复上一帧并标记。每个回合结束后进行完整性检查：D405 枚举为 USB 3.x、时间戳单调、计数器缺口 < 0.1 %、时间戳域符合预期、无 > 1 ms 的时钟跳变、关节往返 P99 ≤ 5 ms、LeRobot 深度往返误差在一个量化步长以内、每个文件都有 sha256。两路深度流同时录制时，存储量约为每分钟 1-2 GB，加上 1080p 彩色流时每分钟还要多出数 GB（估计；合成噪声比真实图像更难压缩）；G 的彩色帧是否以全分辨率存储，在 G0 第 5 天根据实测的编码速率决定，"计算"一项中的磁盘容量（按深度估算）也随这一决定修订。

原始数据存放在本地 `dpt-data/` 根目录，从不放入 git：`lerobot/`（30 Hz 副本）和 `sidecar/`，后者包含平台 YAML 和固定版本的 URDF、每次会话的标定（`K`、畸变、$`X`$、$`Y`$、它们的协方差、`depth_scale_m`、深度噪声、计时）、FK 误差图与模型、`envelope.yaml`，以及每个回合一个文件夹（`manifest.json`，内含平台、标定、FK 模型和包络的 ID、代码提交及 sha256 校验和；`joints.parquet`；`frames_global.parquet` 和 `frames_wrist.parquet`；`depth_global/`、`depth_wrist/`、`color_global/` 和 `color_wrist/` 中的 PNG；`events.parquet`）。发布目录结构见 §7。

## <a name="6-method-m1-m8"></a>6. 方法（M1-M8）

本节内容均为计划，§12 中不依赖硬件的 G0 代码除外（一阶 M2 和 M5 第一阶段，只在合成数据或模拟设备上测试过）；尚未训练或测量任何东西。数值为计划中的默认值，在 `lab_v0` 上调参并在 G2 之前冻结；标注“估计”（est.）的数字是设计阶段的估计；M5 求解器耗时和 LP 整数性观察来自一个未发布的小型示例脚本，在 M5-A5 实测之前仅供参考。

| ID | 模块 | 作用 | 启用时机 |
|---|---|---|---|
| M0 | 平台 | 平台搭建、时间同步、标定、实测 FK 误差图、腕部模糊与深度包络、录制器、安全（§5） | 先 G0-lite，G1 前完成 Full |
| M1 | 固定相机台账 | G 中每颗果实一个 3D 高斯和状态；机械臂遮挡门控 | 始终 |
| M2 | 运动学投影先验 | 台账 → 腕部图像，附一阶不确定性；NEES / NIS 检验 | 始终 |
| M3 | 腕部跟踪 | 经自运动补偿的腕部轨迹片段、模糊评分、仅腕部 3D | 始终 |
| M4 | 学习组件 | M4a 逐果异方差（heteroscedastic）不确定性（始终开启）；M4b 跨视角外观 + 星座嵌入 | M4b 仅在 GO 或 GO-marginal 之后 |
| M5 | 全局数据关联 | 先融合后链接：带垃圾箱槽的逐帧匈牙利匹配，然后是 1-2 s 滑动窗口 ILP | 始终 |
| M6 | 决策与回写 | 目标滤波、重捕获、先验证后执行、计数守恒回写 | 始终 |
| M7 | W2G 标注引擎 | 用腕部近景为 G 标注部分可见的果实；隐藏果实用于占据先验 | G3 之后（NO-GO 下为 G1 之后） |
| M8 | 在线标定 | 在注入漂移下进行细化 | 延伸目标 |

### M1 固定相机台账

M1 在坐标系 $`G`$ 中为整株植物的每颗果实维护一个条目，并在机械臂穿过全局视野时保持条目存活。默认检测器：[RF-DETR-Seg](https://github.com/roboflow/rf-detr)（Apache-2.0 许可的 Seg 尺寸），[SAM 2.1](https://github.com/facebookresearch/sam2) 仅用于离线的框提示掩膜细化（标注和 GT；在线 GPU 预算容不下它，§4）；[Detectron2](https://github.com/facebookresearch/detectron2) Mask R-CNN 作为备选；AGPL 和自定义许可的模型仅作可选对比（ADR-033，§17）。默认权重使用 [GHAI 草莓](https://github.com/AxisAg/GHAIDatasets)数据（CC BY 4.0）、自有平台图像帧和 [Helios](https://github.com/PlantSimulationLab/Helios) 渲染图。在 1920x1080 的 G 数据流中，一颗 25 mm 的果实在 1.5-0.6 m 处约占 23-58 px（在 1280x720 下约 16-39 px；根据未核实的视场角计算），因此对 G 图像帧进行裁剪或分块；模型尺寸由召回率测试 M1-A1 决定。

对每个 G 检测：腐蚀掩膜，并去除膨胀后机械臂掩膜内的像素（正如 [Zhu et al. 2026](https://arxiv.org/abs/2606.14089) 所报告的，运动的机械臂会破坏其附近的固定相机深度）；保留与中位数相差在 3 × 1.4826 MAD 以内的深度；表面深度 $`z^{s}`$ 取它们的中位数；中心像素取掩膜质心，对部分掩膜则用圆拟合；半径 $`r_i = z^{s} r_{\mathrm{px}} / f`$ 与按类别的先验融合；中心深度 $`z_c = z^{s} + \kappa r_i`$（对球体约为 0.71 r，按类别标定）。然后：

```math
\boldsymbol\mu = z_c\,K_G^{-1}\begin{bmatrix}u_c\\ v_c\\ 1\end{bmatrix},\qquad
\Sigma = J_{bp}\,\operatorname{diag}\!\left(\sigma_u^2,\ \sigma_v^2,\ \sigma_{z_c}^2\right)J_{bp}^{\top} + \Sigma_{\mathrm{occ}},\qquad
\sigma_{z_c}^2 = \sigma_{z,G}^2(z^{s}) + \kappa^2\sigma_r^2 + \frac{\pi}{2}\,\frac{(1.4826\,\mathrm{MAD})^2}{n_{\mathrm{eff}}}
```

$`J_{bp}`$ 是反投影雅可比，因此大部分不确定性沿 G 的视线方向分布：$`\Sigma_i`$ 是一个细长的椭球，投影到 W 中为细长的椭圆（RQ1 的假设：主要沿 G 视线方向分开的孪生果是最难的情形）。静态相机的立体误差在帧间大体重复，因此融合时保留一个下限项和一个陈旧项，$`\Sigma_i(t) = \Sigma_{\mathrm{floor}}(z) + \big(\sum_k \Sigma_{i,k}^{-1}\big)^{-1} + (t - t_i)\,Q_f`$。M4a 一旦通过其测试，就取代解析的 $`\Sigma`$。

**机械臂遮挡门控**（不主张为新颖）。在 `perc_G` 中以 CPU 光线投射（Open3D，半分辨率，≤ 5 ms）把 SO-101 的 URDF（[so101_new_calib.urdf](https://github.com/TheRobotStudio/SO-ARM100/blob/main/Simulation/SO101/so101_new_calib.urdf)）按 $`q(t-\delta_G)`$ 渲染到 G 中，并按 FK 和 $`Y`$ 误差投影后的 3σ 膨胀掩膜。若某条目的预测圆盘与渲染出的机械臂后方的膨胀掩膜重叠，该条目变为 ARM_OCCLUDED 并被冻结（不更新，只有 $`Q_f`$ 增长）。掩膜内的检测从不创建条目，因此夹爪或被夹持的果实不会成为新的台账果实。

参数：腐蚀 2-3 px，≥ 15 个有效深度像素；$`\kappa`$、半径先验、$`a, b`$、$`\Sigma_{\mathrm{floor}}`$ 在平台上拟合；遮挡物裕量 $`r_i`$；机械臂重叠阈值 0.5。每个 G 帧的运行时间（单块 RTX GPU，计划值）：检测器 ≤ 20 ms，5 Hz 异步（仅当并发 GPU 冒烟测试通过时最高 15 Hz）；100 颗果实的掩膜到高斯转换 ≤ 2 ms，光线投射 ≤ 5 ms（CPU，均在 `perc_G` 中）；台账更新 ≤ 1 ms（在 `core` 中）。

### M2 运动学投影先验

对每个台账条目，M2 预测其在当前腕部图像帧中的中心、椭圆、表面深度、表观尺寸和可见性，并给出来自台账、编码器、两项标定和延迟的一阶不确定性。记 $`\mathbf p_W = (x, y, z)^{\top} = X^{-1}\,{}^{E}T_{B}\,Y^{-1}\boldsymbol\mu_i`$，$`\hat{\mathbf u}_i = \pi_W(\mathbf p_W)`$：

```math
S_i(t) = J_\mu\Sigma_i(t)J_\mu^{\top} + J_q\Sigma_qJ_q^{\top} + J_X\Sigma_XJ_X^{\top} + J_Y\Sigma_YJ_Y^{\top} + \sigma_\delta^2\,(J_tv)(J_tv)^{\top} + R
```

其中 $`\sigma_\delta^2 = \sigma_{\mathrm{offset}}^2 + \sigma_{\mathrm{jitter}}^2`$，$`R = R(\beta, r_{\mathrm{px}})`$ 来自 M3；若 M0 表明 FK 误差无法用关节噪声解释，则加入随构型变化的法兰项 $`J_E\Sigma_{EE}(q)J_E^{\top}`$。有腕部深度时，新息是三维的：预测表面深度为 $`\hat z^{s}_i = \mathbf e_3^{\top}\mathbf p_W - \kappa_W r_i`$。

对这一章程形式的细化（ADR-063）：$`X`$ 和 $`Y`$ 来自同一次联合 BA，因此其两项以 $`[J_X\ J_Y]\,\Sigma_{XY}\,[J_X\ J_Y]^{\top}`$ 联合计算，交叉块来自同一次自助法（上式是交叉块为零的特例）；每次会话的 G 深度尺度误差 $`s_G`$ 为相邻果实所共享，通过 $`\partial\hat{\mathbf u}_i/\partial s_G = J_{\mu,i}\boldsymbol\mu_i`$ 进入（此时 $`\Sigma_i`$ 只包含果实特有的深度误差）；对卷帘快门的 W，FK 在每一行的采集时刻 $`t + (v_{\mathrm{px}} - v_c)\,t_{\mathrm{line}}`$ 处求值，$`t_{\mathrm{line}}`$ 来自 M0.4-e；$`K_W`$ 的留出重投影 RMS 为 $`R`$ 增加一个各向同性项。

<details>
<summary>雅可比矩阵与推导（一阶）</summary>

$`R_{WG}`$、$`R_{WE}`$、$`R_{WB}`$ 分别是 $`{}^{W}T_{G}`$、$`X^{-1}`$ 和 $`X^{-1}\,{}^{E}T_{B}`$ 的旋转部分；$`[\mathbf a]_\times`$ 是反对称矩阵；$`J_\pi = \partial\pi_W/\partial\mathbf p_W = \begin{bmatrix} f_x/z & 0 & -f_x x/z^2\\ 0 & f_y/z & -f_y y/z^2\end{bmatrix}`$。

$`\displaystyle J_\mu = J_\pi R_{WG},\quad J_X = J_\pi\begin{bmatrix}-I_3 & [\mathbf p_W]_\times\end{bmatrix},\quad J_E = J_\pi R_{WE}\begin{bmatrix}-I_3 & [\mathbf p_E]_\times\end{bmatrix},\quad J_q = J_E J_b(q),\quad J_Y = J_\pi R_{WB}\begin{bmatrix}-I_3 & [\mathbf p_B]_\times\end{bmatrix},\quad J_t v = -J_E J_b(q)\,\dot q`$

由 $`\mathrm{Exp}(-\boldsymbol\xi)\,\mathbf p \approx \mathbf p - \boldsymbol\rho + [\mathbf p]_\times\boldsymbol\theta`$，对 $`X`$、$`{}^{B}T_{E}`$ 或 $`Y`$ 的右扰动使 $`\mathbf p_W`$、$`\mathbf p_E`$ 或 $`\mathbf p_B`$ 移动 $`-\boldsymbol\rho + [\mathbf p]_\times\boldsymbol\theta`$，再经上述旋转传到 W。延迟误差 $`\mathrm d\delta`$ 给出 $`{}^{B}T_{E}(q(t-\delta_W-\mathrm d\delta)) \approx {}^{B}T_{E}(q(t-\delta_W))\,\mathrm{Exp}(-J_b\dot q\,\mathrm d\delta)`$。有腕部深度时，$`J_\pi`$ 替换为 $`H = [J_\pi;\ \mathbf e_3^{\top}]`$，深度项增加 $`\kappa_W^2\sigma_{r,i}^2 + \sigma_{z,W}^2(\hat z)`$。设计阶段已用中心有限差分核对这些表达式；同样的核对即测试 M2-A1。

</details>

**共享误差（ADR-037、ADR-063）。** 标定、编码器、延迟和 G 深度尺度误差为同一帧中所有条目所共有。堆叠 $`\mathbf c = [\boldsymbol\xi_X;\,\boldsymbol\xi_Y;\,\delta q;\,\mathrm d\delta;\,s_G]`$（使用第 1 层 $`\delta q`$ 时为 19 个值，改用第 0 层法兰旋量时为 20 个值）、$`A_i = [J_X\ J_Y\ J_q\ J_tv\ J_{\mu,i}\boldsymbol\mu_i]`$ 和 $`\Sigma_c = \operatorname{blkdiag}(\Sigma_{XYq}, \sigma_\delta^2, \sigma_s^2)`$，其中 $`[\boldsymbol\xi_X;\,\boldsymbol\xi_Y;\,\delta q]`$ 的协方差 $`\Sigma_{XYq}`$ 等于 M0.3 的联合自助法协方差 $`\Sigma_{XY\Delta}`$（BA 未拟合 $`\Delta q`$ 时其对应行为零）在关节块上加上 $`\Sigma_q`$：

```math
\operatorname{Cov}(\hat{\mathbf u}_i - \hat{\mathbf u}_j) = J_{\mu,i}\Sigma_iJ_{\mu,i}^{\top} + J_{\mu,j}\Sigma_jJ_{\mu,j}^{\top} + (A_i - A_j)\,\Sigma_c\,(A_i - A_j)^{\top}
```

对相邻的孪生果有 $`A_i \approx A_j`$，因此共享误差在它们的相对偏移中几乎相互抵消，而逐对门控（B5）却把它当作独立误差。因此 M2 导出 $`A_i`$ 和 $`\Sigma_c`$，M5 第一阶段则本着联合兼容性（joint compatibility，[JCBB](https://en.wikipedia.org/wiki/Joint_compatibility_branch_and_bound)）的思路，从所有匹配对中估计逐帧公共校正（§6，M5）。

**门控、代价与可见性。** $`d^2_{ij} = \boldsymbol\nu_{ij}^{\top}S_{ij}^{-1}\boldsymbol\nu_{ij} \le \gamma_m = \chi^2_m(1-\alpha)`$，其中 $`S_{ij}`$ 的定义见 M5 第一阶段，$`m`$ = 2（RGB）或 3（RGB-D）；跨视角默认取 $`\alpha`$ = 0.003（$`\gamma_2`$ = 11.62，$`\gamma_3`$ = 13.93）。配对代价为负对数似然，因此较大的 $`S_i`$ 不会默认胜出。可见概率为 $`p^{\mathrm{vis}}_i = P^{\mathrm{fov}}_i P^{\mathrm{rng}}_i (1 - P^{\mathrm{grip}}_i)(1 - P^{\mathrm{leaf}}_i) P^{\mathrm{det}}(\beta, \hat z_i)`$：依次对应视场、传感器量程、在 W 中渲染的夹爪钳口、穿过 M1 占据栅格的光线投射，以及来自 M0 包络的召回率。

**一致性与线性化。** 若均值的 95 % 聚类自助法（cluster bootstrap）CI（聚类：标定会话 x 布局，每个事件取一个样本）包含 $`m`$ 且半宽 ≤ $`0.25\,m`$（$`m`$ = 自由度），则该分箱通过 NIS / NEES 检验。同一会话内的样本共享同一次标定、FK、延迟偏移和 G 深度偏差的抽样，因此 χ² 区间 $`[\chi^2_{Nm}(0.025)/N,\ \chi^2_{Nm}(0.975)/N]`$（N = 100 时，$`m`$ = 2 为 [1.63, 2.41]，$`m`$ = 3 为 [2.54, 3.50]）仅用于各次抽样相互独立的合成数据。同一规则适用于 M0.5、M1-A3、M2-A2、M4a 和 G0 膨胀检查（ADR-064）。静止机械臂的帧可在会话内分离台账项和编码器项（每次会话只有一次标定误差抽样）；速度扫描用于分离延迟；距离扫描用于分离 $`\Sigma_i(z)`$。若某分箱未通过，则用最大似然为每个误差源拟合一个标量（$`\sigma`$ 缩放，[Laves et al.](https://arxiv.org/abs/2104.12376)），并报告两个版本。当 $`\eta_i = \sigma_{z,i}/\hat z_i > 0.1`$（例如从 15 cm 处看沿 G 视线 25 mm 的误差，$`\eta \approx`$ 0.17，估计）或靠近图像边缘时，用[无迹变换](https://en.wikipedia.org/wiki/Unscented_transform)（unscented transform）取代一阶近似（使用第 1 层 $`\delta q`$ 时为 3 + 19 = 22 个输入和 45 个 sigma 点；使用第 0 层法兰旋量时为 23 个和 47 个）；以 ≥ 256 个样本的蒙特卡洛作为离线参考。实现（计划）：PyTorch float64，FK 来自 [pytorch_kinematics](https://github.com/UM-ARM-Lab/pytorch_kinematics)，以 [Pinocchio](https://github.com/stack-of-tasks/pinocchio) 作为 CPU 参考；100 个条目时每个腕部帧 ≤ 2 ms（估计）。`dpt.prior` 中不依赖硬件的版本为 NumPy float64，且只有一阶（UT 切换属于 WP2.8），FK 来自固定版本的 URDF（`dpt.core.urdf`，已与 ikpy 交叉核对）。

### M3 腕部跟踪

M3 把从交接到接触的腕部视频转换为短的、经自运动补偿的轨迹片段。它不分配台账身份；身份由 M5 分配。方法渊源：大幅相机运动下的跟踪与重检测（[Yin and Collins, CVPR 2008](https://doi.org/10.1109/CVPR.2008.4587542)）；在这里，相机运动由 FK 已知，仅含 M2 所建模的误差。每个腕部帧的处理（计划）：

1. 由 FK 得到位姿和旋量：$`\mathbf V_W = \operatorname{Ad}_{X^{-1}}J_b(q)\,\dot q`$。用在 W 图像上微调的 RF-DETR-Seg 进行检测；与渲染出的钳口接触的检测标记为 GRIPPER。
2. 用每个存活轨迹片段的最佳 3D 估计（D405、三角化、关联的台账条目或尺寸线索）进行预测，否则用纯旋转变换 $`K_W\,{}^{k}R_{k-1}K_W^{-1}`$（帧间腕部旋转来自 FK）并膨胀协方差。基于 $`\tfrac12 d^2`$ 加掩膜 IoU 进行帧间匈牙利匹配，门限为 $`\chi^2_2(0.99)`$；轨迹片段最多外推 5 帧；长间隙留给 M5 处理。
3. 视频记忆：SAM 2.1 只为目标及其 2 个果径范围内至多 2 个相似果传播掩膜，并由通过门控的检测重新初始化。SAM 2 掩膜只是一次测量，绝不是身份决策：若其中心未通过自运动门限，该记录被标记为 POSSIBLE_SWAP 并丢弃（ADR-039）。这正是与 B11 的区别：在 B11 中，分割器的轨迹就是身份。
4. 模糊与噪声：由点交互矩阵（[Chaumette and Hutchinson, 2006](https://hal.archives-ouvertes.fr/inria-00350283)）得到预测模糊 $`\beta = \lVert\dot{\mathbf u}\rVert\,t_{\mathrm{exp}}`$；采用曝光中点时间戳时，模糊后的质心是无偏的，因此沿模糊方向 $`\mathbf n_\beta`$ 有 $`R = \sigma_0^2(r_{\mathrm{px}})\,I_2 + c_\beta\,(\beta^2/12)\,\mathbf n_\beta\mathbf n_\beta^{\top}`$。$`\beta > \beta_{\max}`$ 的帧只用于 2D 门控。
5. 3D：有有效的 D405 深度时，使用 M1 的表面到中心模型，并经 $`{}^{G}T_{W}(t)`$ 映射到 G。没有深度时，在 ≤ 1 s 内使用多帧中心与尺寸估计器，利用 FK 基线和尺度变化（在光轴上，深度 ≈ $`v\,r_{\mathrm{px}}/\dot r_{\mathrm{px}}`$），并导出 $`\Sigma_{p_G}`$ 和 $`A_{p_G}`$，以免共享误差被重复计算。这里从不使用台账先验（ADR-040）。近距离中心偏差 $`\Delta u_c`$（对偏离光轴 27° 的 25 mm 果实，10 cm 处约 5 px，6 cm 处约 14 px，估计）会被减去。

每个腕部帧的预算：检测器 ≤ 10 ms，≤ 3 个目标的 SAM 2.1-tiny ≤ 25 ms，几何 ≤ 3 ms；始终处理最新帧。回退方案：SAM 2 只跟踪目标，然后改用 [EdgeTAM](https://github.com/facebookresearch/EdgeTAM)，最后仅用检测器。官方 SAM 2 视频预测器需要一个流式封装（待定问题，§19）。

### M4 学习组件

| 部分 | 设计（计划） | 启用时机 |
|---|---|---|
| M4a 异方差不确定性 | 64 x 64、按尺度归一化的 6 通道裁剪图（RGB、掩膜、归一化深度、深度有效标记）加上标量（表面深度、表观半径、可见比例、机械臂重叠、视线角、叶片遮挡先验）；4 块 CNN + MLP（约 1M 参数，估计）；输出头给出均值校正以及 G 视线坐标系中的 Cholesky 因子 $`L`$：$`\Sigma_{i,k} = R_{\mathrm{ray}}(\bar r^{2}LL^{\top})R_{\mathrm{ray}}^{\top} + \epsilon I_3`$。真值从不来自 FK、$`X`$ 或 $`Y`$。阶段 A：对均值使用 Huber 损失；阶段 B：使用 $`\Sigma_k + \Sigma^{\mathrm{GT}}_k`$ 的高斯 NLL；β-NLL 加权作为消融（[Kendall and Gal](https://arxiv.org/abs/1703.04977)、[β-NLL](https://arxiv.org/abs/2203.09168)）；在校准划分上做单标量 $`\sigma`$ 缩放；超出训练范围的输入回退到解析模型 | 始终在范围内；仅在通过 M4a-A1 和 M4a-A2 后才取代解析的 $`\Sigma`$ |
| M4b 跨视角嵌入 | 冻结的 [DINOv2](https://github.com/facebookresearch/dinov2) ViT-S/14 经掩膜池化的外观特征 → 128 维；最近 6 颗果实的星座编码（B 中的偏移除以 $`\bar r`$，邻居 dropout 0.3）；在同一植株的果实上使用温度为 $`T_{\mathrm{nce}}`$ 的对称 InfoNCE，以 2 个果径内的相似果和人为布置的有害孪生果作为难负样本；把 Platt 校准的对数似然比 $`\Lambda_{ij} = a_P\,\mathrm{sim}_{ij} + b_P - \log\frac{\pi_{\mathrm{cal}}}{1-\pi_{\mathrm{cal}}}`$ 加入 M5 代价；在留出配对上检验几何与外观的条件独立性（否则使用双特征 logistic 模型）。方法渊源：[果实星座](https://arxiv.org/abs/2602.04722)；跨视角对比预训练参照 [SplitDiffGrasp](https://github.com/hritam-98/SplitDiffGrasp)（不复用其代码或权重） | 仅在 G0 为 GO 或 GO-marginal 之后；NO-GO 下不训练 |

预算（估计）：M4a 训练 ≤ 2 GPU-h，每个 G 帧 ≤ 2 ms；M4b ≤ 4 GPU-h，8 个腕部裁剪图 ≤ 5 ms，G 侧缓存以 ≤ 2 Hz 刷新。

### M5 全局数据关联（先融合后链接）

M5 在 G、W 和时间维度上为每颗实物果实保持一个身份：交接（在 G 中选定的目标在最先看到它的腕部帧中获得其台账 ID）、间隙桥接（叶片、机械臂遮挡或离开视野）、出生（只有 W 看到的果实，状态为 WRIST_ONLY）和消亡（已采摘、已掉落、从来不是果实、杂波）。链接阶段沿用 [Bise, Yin and Kanade, ISBI 2011](https://doi.org/10.1109/ISBI.2011.5872571) 的轨迹片段级全局关联：先构建可靠的轨迹片段，再通过以线性规划求解的 MAP 推断选出全局一致的假设集合。下文的跨视角假设和约束是本项目的扩展，而非对原始假设集的复现。

**为什么不用最小费用流（ADR-044）。** 一个单位的流对应一个身份，但被 G 和 W 同时看到的果实会产生两个必须共享该身份的同时检测；耦合路径、每台相机的互斥性和每株植物的门户计数使问题成为多商品流问题，此时 LP 一般会失去整数性（[幺模矩阵](https://en.wikipedia.org/wiki/Unimodular_matrix)；一种多视角建模需要分支定价，[Leal-Taixé et al., CVPR 2012](https://is.mpg.de/publications/lealponscvpr2012)），而联合匹配台账、G 检测和 W 检测则是三维匹配问题（[NP 完全](https://en.wikipedia.org/wiki/3-dimensional_matching)）。设计对策：先**融合**（M1 把 G 检测关联到台账条目上，使逐帧跨视角问题成为二分匹配，匈牙利算法可精确求解），再**链接**（在 1-2 s 窗口上建立一个小型假设选择 ILP，以线性约束保持互斥性、守恒性和锁定约束）。

**第一阶段，逐腕部帧。** 将条目 $`i`$ 与检测 $`j`$ 配对的代价，是“$`i`$ 产生了 $`j`$”相对于“$`i`$ 被漏检且 $`j`$ 是新果实或杂波”的负对数似然比：

```math
c_t(i,j) = \tfrac{1}{2} d_{ij}^2 + \tfrac{1}{2}\ln\det\left(2\pi S_{ij}\right) - \ln\frac{p^{\mathrm{vis}}_i\,P_D(\hat\beta_i)}{1 - p^{\mathrm{vis}}_i\,P_D(\hat\beta_i)} + \ln\lambda_{\mathrm{clut}} - \ln L^{z}_{ij} - \ln L^{a}_{ij}
```

$`c_t`$ 定义在二维像素块上：$`d^2_{ij}`$ 和 $`S_{ij}`$（取 $`R = R_j(\beta_j)`$ 的 $`S_i`$）都是二维的，$`\lambda_{\mathrm{clut}}`$ 是每 px² 中无法解释的腕部检测的密度。$`P_D(\hat\beta_i)`$ 是条目 $`i`$ 在 M2 预测模糊 $`\hat\beta_i`$ 下的检测概率，因此不依赖于任何一个候选检测。有腕部深度时，$`L^{z}_{ij} = \mathcal N(z^{s}_j;\ \hat z^{s}_{i|u},\ s^2_{z|u}) / f_{\mathrm{clut}}(z^{s}_j)`$：分子是以像素新息为条件的深度密度（三维 $`S_{ij}`$ 的 Schur 补），$`f_{\mathrm{clut}}`$ 在 D405 有效量程上均匀分布；没有腕部深度时 $`L^{z}_{ij}`$ = 1，三维 $`d^2`$ 只用于门控（$`\gamma_3`$ = 13.93）。$`L^{a}_{ij} = e^{\Lambda_{ij}}`$ 是 M4b 的外观似然比（除非开启 M4b，否则为 1）。每个条目都有一个“漏检”槽，每个检测都有一个“新果实或杂波”槽，代价均为 0（垃圾箱槽，同 [SuperGlue](https://arxiv.org/abs/1911.11763)）；被门控排除的配对代价为 $`+\infty`$，且只保留 $`c_t < 0`$ 的配对。匈牙利算法（`scipy.optimize.linear_sum_assignment`）求解增广矩阵远低于 1 ms（估计）；在 [Altendorfer and Wirkert](https://arxiv.org/abs/1508.04124) 的蒙特卡洛测试中，似然比代价比单纯的马氏距离更常给出正确结果。第一阶段还输出经门控的候选列表，以便第二阶段对其进行修正。

**公共校正（ADR-063、ADR-071）。** 在每个腕部帧中，第一阶段迭代 2-3 次：(i) 用 $`\boldsymbol\nu_{ij} - A_i\hat{\mathbf c}_t`$ 构建 $`c_t`$，并以 $`S^{\mathrm{ind}}_{ij} = J_{\mu,i}\Sigma_iJ_{\mu,i}^{\top} + R_j + A_i\Sigma_{c|t}A_i^{\top}`$ 代替 $`S_{ij}`$，求解匈牙利匹配；(ii) 在匹配对 $`k`$ 上对公共校正做广义最小二乘更新，每一对按其独立部分 $`E_k = J_{\mu,k}\Sigma_kJ_{\mu,k}^{\top} + R_k`$（有腕部深度时，再加上 M2 中深度项的各项）的逆加权，而不是按 $`S^{\mathrm{ind}}_k`$ 的逆加权，因为后者还包含 $`A_k\Sigma_{c|t}A_k^{\top}`$，会把共享误差计入两次。更新从传播得到的先验 $`(\bar{\mathbf c}_t, P_t)`$ 出发，第一帧时为 $`(\mathbf 0, \Sigma_c)`$：

```math
\Sigma_{c|t} = \Big(P_t^{-1} + \sum_k A_k^{\top}E_k^{-1}A_k\Big)^{-1}, \qquad \hat{\mathbf c}_t = \Sigma_{c|t}\Big(P_t^{-1}\bar{\mathbf c}_t + \sum_k A_k^{\top}E_k^{-1}\boldsymbol\nu_k\Big)
```

$`S^{\mathrm{ind}}`$ 仍是分配步骤 (i) 所用的协方差。跨帧时，$`\hat{\mathbf c}`$ 作为一个缓变状态传递，其传播后的后验给出下一帧的先验 $`(\bar{\mathbf c}_{t+1}, P_{t+1})`$；在计算 $`m(\ell)`$（M6）时，它在每个强制标签下重新估计。已知局限（G0 保留，ADR-071）：从第二次迭代起，匹配对自身的新息已包含在 $`\hat{\mathbf c}_t`$ 中，因此用 $`S^{\mathrm{ind}}`$ 为其残差评分会高估其协方差（正确的协方差是 $`E_k - A_k\Sigma_{c|t}A_k^{\top}`$）；这会放宽门限并偏向上一次的分配，留一法（leave-one-out）更新作为 WP5 的一项消融。若用完整的 $`S_{ij}`$ 对逐对代价求和，共享误差会在每一对中各计一次（即 ADR-037 指出的 B5 的缺陷）；该变体保留为一项消融。

**轨迹片段。** W 轨迹片段来自 M3，G 轨迹片段来自 M1，已冻结的历史作为带入锚点（carry-in anchor）进入。轨迹片段的切分偏保守（模糊超出包络、一个门限内有两个条目、孪生果掩膜重叠、间隙 > 3 帧、第一阶段标签变化），以保证每段都是纯净的；由第二阶段重新连接这些片段。

**第二阶段，滑动窗口 ILP。** 窗口 $`T_{\mathrm{win}}`$ = 1.5 s（1-2 s），以 5-10 Hz 及在事件触发时重新求解。每个被选中的带标签轨迹片段 $`\varphi`$ 的起点和终点都必须恰好被解释一次：

| 假设 | 解释的对象 | 含义 | 代价来源 |
|---|---|---|---|
| 标签 $`(\varphi,\ell)`$ | $`\varphi`$ 的身份 | 轨迹片段观测的是果实 $`\ell`$ | 第一阶段代价的折扣和 |
| 平移 / 间隙 $`(a \to b, \ell)`$ | a 的终点、b 的起点 | 同一相机，下一帧 / 隐藏至多 $`K_{\mathrm{gap}}`$ = 1 s | 3D 运动 NLL（间隙使用碰撞噪声）、间隙先验 |
| 进入 / 离开 | 起点 / 终点 | 台账果实进入或离开某台相机的视野（在 W 中，进入即交接） | M2 可见性转移、URDF 机械臂掩膜 |
| 出生 | 起点 | 台账中没有的新果实，WRIST_ONLY | 每条新生链计一次 $`-\ln(\lambda_{\mathrm{new}}/\lambda_{\mathrm{clut}})`$，$`\lambda_{\mathrm{new}}`$ 来自 M7 占据先验 |
| 消亡-采摘 / 消亡-掉落 | 终点 | 果实进入夹爪门户 / 掉落（须经 G 确认） | 夹爪信号 / G 证据 |
| fp；消亡-fp（撤销） | 整个轨迹片段；一个台账 ID | 杂波；一个从来不是果实的条目 | 每个 fp 轨迹片段计一次 $`-\ln(\lambda_{\mathrm{fp}}/\lambda_{\mathrm{clut}})`$，$`\lambda_{\mathrm{fp}}`$ 来自检测器得分统计；预期出现却缺失的腕部视图 |
| 带入、带出 | 窗口边界 | 从冻结部分延续而来或延续进冻结部分 | 0 |

<details>
<summary>ILP 建模、约束 AC1-AC6 与代价项</summary>

变量：$`u_{\varphi\ell} \in \{0,1\}`$（标签），$`x_h \in \{0,1\}`$（事件与链接假设），$`x^{\mathrm{ret}}_\ell \in \{0,1\}`$（台账 ID 被撤销），$`x^{\mathrm{reopen}}_\ell \in \{0,1\}`$（重新打开 $`\ell`$ 已锁定的消亡，代价 $`c_{\mathrm{reopen}}`$ 在验证集上用人为布置的错误锁定序列调参），$`\zeta^{\pm}_p \ge 0`$（门户松弛量，以较大的 $`c_{\mathrm{slack}}`$ 惩罚，并作为标记上报）。标签 $`\ell \in \mathcal L(\varphi)`$：通过门控的台账 ID、新生占位符 $`\mathrm{new}_1, \dots, \mathrm{new}_{K_{\mathrm{new}}}`$ 以及 fp。

$`\displaystyle \min\ \sum_{\varphi}\sum_{\ell\in\mathcal L(\varphi)} c_{\varphi\ell}\,u_{\varphi\ell} + \sum_{h} c_h\,x_h + \sum_{\ell} c^{\mathrm{ret}}_{\ell}\,x^{\mathrm{ret}}_\ell + c_{\mathrm{reopen}}\sum_{\ell} x^{\mathrm{reopen}}_\ell + c_{\mathrm{slack}}\sum_{p}\left(\zeta_p^{+}+\zeta_p^{-}\right)`$

$`\displaystyle \begin{aligned} &\textstyle\sum_{\ell} u_{\varphi\ell} = 1 && \text{AC1 one label per tracklet}\\ &\textstyle\sum_{h\in\mathcal H^{\mathrm{start}}(\varphi,\ell)} x_h = u_{\varphi\ell} = \sum_{h\in\mathcal H^{\mathrm{end}}(\varphi,\ell)} x_h \quad (\ell\neq\mathrm{fp}) && \text{AC2 start and end explained once}\\ &\textstyle\sum_{\varphi\in\mathcal T_c(t)} u_{\varphi\ell} \le 1 \quad \forall\,c\in\{G,W\},\ t,\ \ell\neq\mathrm{fp} && \text{AC3 once per camera per time}\\ &\textstyle\sum_{(\varphi,\ell)\in p} x_{\mathrm{pick}(\varphi,\ell)} - n^{\mathrm{grip}}_p = \zeta_p^{+} - \zeta_p^{-} && \text{AC4 gripper portal}\\ &\textstyle x^{\mathrm{ret}}_\ell + \sum_{\varphi}\left(x_{\mathrm{pick}(\varphi,\ell)} + x_{\mathrm{drop}(\varphi,\ell)}\right) \le 1,\quad x^{\mathrm{ret}}_\ell + u_{\varphi\ell} \le 1\ \ \forall\,\varphi && \text{AC5 one death}\\ &x_h + u_{\varphi'\ell} \le 1 \quad \forall\,h\in\mathcal D(\ell),\ \varphi' : t^{\mathrm{start}}_{\varphi'} > t_h + \epsilon_p && \text{AC5 nothing after death}\\ &u_{\varphi\ell} = \bar u_{\varphi\ell},\ x_h = \bar x_h,\ x^{\mathrm{ret}}_\ell = \bar x^{\mathrm{ret}}_\ell \quad \text{for committed decisions, except those released below} && \text{AC6 commitments} \end{aligned}`$

AC3 允许一个 G 轨迹片段和一个 W 轨迹片段同时共享一个标签（同一颗果实、两台相机），但禁止同一相机的两个轨迹片段对应同一颗果实。出生使用占位 ID $`\mathrm{new}_1, \dots, \mathrm{new}_{K_{\mathrm{new}}}`$（$`K_{\mathrm{new}}`$ = 窗口中无法解释的轨迹片段起点数；用排序约束打破对称性），因此 AC3 适用于每个新生身份；fp 是唯一不受 AC3 约束的类别，同样的占位符也出现在用于 $`p_{\mathrm{wrong}}`$ 的 $`\mathcal L(\varphi^{\star})`$ 中。$`\mathcal D(\ell)`$ 包含 $`\ell`$ 在时刻 $`t_h`$ 的消亡假设（采摘、掉落）。$`x^{\mathrm{reopen}}_\ell = 1`$ 使 $`\ell`$ 已锁定的消亡及其被采摘轨迹片段的已锁定标签脱离 AC6（对这些变量，等式变为 $`x_h \ge \bar x_h - x^{\mathrm{reopen}}_\ell`$ 和 $`u_{\varphi\ell} \ge \bar u_{\varphi\ell} - x^{\mathrm{reopen}}_\ell`$）。有了重新打开变量，AC5 会把错误锁定转化为可见的重新标注：若“已采摘”的果实仍在植株上被看到，求解器要么重新打开 $`\ell`$ 并重新标注被采摘的轨迹片段（作为带来源记录（provenance）的 FM5 事件记录），要么把这次观测解释为一次出生，取代价较低者。目标孪生簇中的标签在验证关卡之前不锁定（见下文锁定策略）。

**代价项（计划）。** 第二阶段的每一项都是相对于第一阶段参照（密度为 $`\lambda_{\mathrm{clut}}`$ 的“漏检，且为新果实或杂波”）的对数似然比。$`\lambda_{\mathrm{clut}} = \lambda_{\mathrm{new}} + \lambda_{\mathrm{fp}}`$（均以每 px² 计）：$`\lambda_{\mathrm{new}}`$ 是投影到 W 中的 M7 占据先验，$`\lambda_{\mathrm{fp}}`$ 来自检测器的误检统计。new 和 fp 的逐帧标签代价为 0；每条新生链在出生时支付一次 $`-\ln(\lambda_{\mathrm{new}}/\lambda_{\mathrm{clut}})`$，每个 fp 轨迹片段支付一次 $`-\ln(\lambda_{\mathrm{fp}}/\lambda_{\mathrm{clut}})`$，因此“新果实或杂波”先验不会被重复计算。*相关性折扣：* 标签代价乘以 $`w_\varphi = N_{\mathrm{eff}}/\lvert\varphi\rvert`$，其中 $`N_{\mathrm{eff}}(n) = n/\big(1+2\sum_{k=1}^{n-1}(1-k/n)\,a_k\big)`$，$`a_k`$ 是归一化投影残差的滞后 k 自相关：标定、FK 和深度误差具有持续性，若按独立求和，会使 $`p_{\mathrm{wrong}}`$ 过于自信。*门限外的帧：* 使用有上限的惩罚而非 $`+\infty`$，使单个坏帧不会否决一个标签。*运动 NLL：* G 中轨迹片段端点之间的残差，协方差为 $`\Sigma_a + \Sigma_b + k\,Q_{\mathrm{bump}}`$，外加植株体积归一化项。*间隙先验：* 几何分布 $`P_{\mathrm{gap}}(k) = (1-q_{\mathrm{gap}})\,q_{\mathrm{gap}}^{k-1}`$，按 M1 的遮挡时长拟合。*进入 / 离开：* $`P_{\mathrm{enter}} = \epsilon + p^{\mathrm{vis}}(t_s)\big(1 - p^{\mathrm{vis}}(t_s - 1)\big)`$ 及其镜像形式，在 M2 预测视野变化处代价低，在视野中部代价高。*默认值：* 窗口 1.5 s；重新求解 5-10 Hz；锁定延迟 $`L_c`$ = 0.4 s；出生确认 $`L_{\mathrm{birth}}`$ = 0.5 s；$`K_{\mathrm{gap}}`$ = 1.0 s；门限 $`\chi^2_m(0.997)`$，$`m`$ = 2（RGB）或 3（RGB-D）；切换迟滞 $`c_{\mathrm{sw}}`$ = 2 nats；门户容差 $`\epsilon_p`$ = 0.5 s；预算 50 ms。

</details>

**求解器（ADR-047）。** 门控后每个轨迹片段剩 1-4 个标签，因此一个窗口有 $`10^2`$-$`10^3`$ 个二元变量。[HiGHS](https://github.com/ERGO-Code/HiGHS) 先求解 LP 松弛（若解为整数，求解在根节点结束）；带提示的 OR-Tools CP-SAT 为替代方案。在窗口重叠部分热启动，按孪生簇分解（先处理目标所在分量），并设 50 ms 异步预算：逐帧循环从不等待。超时则使用当前最优可行解（incumbent）（状态 FEASIBLE），否则使用贪心回退（FALLBACK）；M6 只在 OPTIMAL 解上执行不可逆动作。规模估计（估计值，来自一个未发布的小型示例脚本，在 M5-A5 之前仅供参考）：30 个条目、30-60 帧的窗口产生 0.6k-0.9k 个二元变量，HiGHS 在单个 2.1 GHz vCPU 上的中位耗时约为 16-27 ms，且所有抽样窗口的 LP 松弛均为整数解。

**在线锁定策略（ADR-048）。** 两次求解之间由第一阶段标签驱动伺服。窗口决策在早于 $`L_c`$ 或离开窗口时锁定；新的 WRIST_ONLY ID 在 $`L_{\mathrm{birth}}`$ 之后生成；目标标签在夹爪闭合时、通过 M6 验证关卡之后锁定；消亡-采摘需要夹爪事件，并需要腕部看到果实离开植株；撤销需要 W 已经看过该条目本应可见的位置。把目标标签移到另一个轨迹片段，必须使窗口代价降低超过 $`c_{\mathrm{sw}}`$（不在孪生果之间来回切换；每次切换都记录）。FALLBACK 求解不锁定任何新内容。其门控标签集与 $`\mathcal L(\varphi^{\star})`$（目标的孪生簇）相交的轨迹片段（包括 $`\varphi^{\star}`$ 本身）的标签，在 M6 验证关卡之前不锁定，且用于 $`p_{\mathrm{wrong}}`$ 的最小边际（min-marginals）$`m(\ell)`$ 在对该簇放松 AC6 的条件下计算；否则竞争者已锁定的标签会使调换假设不可行，把 $`p_{\mathrm{wrong}}`$ 压向 0。RAL 和 HS@1 对伺服在每一时刻实际使用的结果评分；锁定后的输出用 CVIDF1、HOTA 和 AssA 评分（§8）。

### M6 目标滤波、先验证后执行、回写

**(a) 目标滤波与重捕获。** 目标的 3D 位置以信息形式融合 G 和 W，并带有一个应对碰撞的随机游走项。一旦腕部项携带的信息更多（根据 §1 中深度随距离变化的数据，预计在约 30 cm 以内；在 M0 中实测），它就占主导，因此无需手动调节的距离切换（B8 是切换式基线，B9 是双视角 EKF）。最终接近在坐标系 $`E`$ 中表示，此时腕部测量只经过 $`X`$ 传入，因此对接近接触时起作用的项而言，FK 和 $`Y`$ 的偏差相互抵消。持续存在的标定、FK 和深度偏差作为协方差下限保留，因此重复的 G 帧不会使估计过度收紧。当目标的腕部轨迹片段结束时，伺服减速并保持接近轴；在 $`T_{\mathrm{reacq}}`$ = 2 s（RAL 失败阈值）之后，M6 触发一次观察，计入 $`K_{\mathrm{look}}`$。

**(b) 由最小边际得到 $`p_{\mathrm{wrong}}`$（ADR-049）。** 对正在伺服的轨迹片段 $`\varphi^{\star}`$，M5 在强制每个候选标签的条件下重新求解窗口：

```math
m(\ell) = \min J \ \ \text{s.t. AC1-AC6},\ u_{\varphi^{\star}\ell} = 1, \qquad
p_{\mathrm{wrong}} = \frac{\sum_{\ell\neq i^{\star}} e^{-(m(\ell)-b_0)/T_c}}{e^{-m(i^{\star})/T_c} + \sum_{\ell\neq i^{\star}} e^{-(m(\ell)-b_0)/T_c}}
```

其中 $`\ell`$ 取遍 $`\mathcal L(\varphi^{\star})`$（台账 ID、新生占位符、fp），并对目标的孪生簇放松 AC6（M5 锁定策略）。只有两个标签时，上式化为 $`p_{\mathrm{wrong}} = 1/\big(1+e^{(\Delta-b_0)/T_c}\big)`$，$`\Delta = \min_{\ell\neq i^{\star}} m(\ell) - m(i^{\star})`$。对两颗孪生果，一次重新求解（禁止当前分配）就足够；在示例脚本中，热启动的 LP 重新求解约耗时 1 ms（估计）。若 LP 松弛为整数解，则备选标签的 LP 最小边际是下界，因此 $`\Delta`$ 只会变小、$`p_{\mathrm{wrong}}`$ 只会变大（偏向安全一侧）；$`T_c`$ 和 $`b_0`$ 的拟合与部署使用相同的（LP 或 ILP）最小边际。方法渊源：把最小边际作为不确定性（[Kohli and Torr](https://ora.ox.ac.uk/objects/uuid:26452a16-6478-4191-a1db-3aeed392488e)），并通过最大似然训练将其转化为校准的边际（[Tarlow and Adams, CVPR 2012](https://lips.cs.princeton.edu/bibliography/tarlow2012revisiting/)）。$`T_c`$ 和 $`b_0`$ 通过 NLL（[Guo et al. 2017](https://arxiv.org/abs/1706.04599)）拟合，按布局做交叉拟合（cross-fitting）（§7），所用校准集按与评估总体相同的方式分层（或按重要性加权到评估总体），因为 $`b_0`$ 起着先验对数几率的作用；可靠性在 $`\mathcal{F}`$ 内外分别报告。真实的错误目标事件很少（在 1-3 % 的 WTR 下，整个 `lab_v1` 中只有几十个，估计），因此跨折合并并附 CI 报告；`synthetic_v1` 以及注入标定漂移的真实回放可以补充事件，并如实标注（ADR-065）。基线为逐帧 Murty k-best（[Murty 1968](https://doi.org/10.1287/opre.16.3.682)）、Sinkhorn 边际、未校准的 $`\Delta`$ 以及单独的 M4a。

**(c) 在不可逆动作之前验证（ADR-050、ADR-051、ADR-066）。** 章程形式：当且仅当 $`p_{\mathrm{wrong}}(i^{\star})\,C_{\mathrm{harm}}(i^{\star}) \le c_{\mathrm{look}}`$ 时执行；否则再看一次（最多 $`K_{\mathrm{look}}`$ = 2 次）或放弃。部署形式（仍为短视（myopic）决策）：记 $`p = p_{\mathrm{wrong}}(i^{\star})`$、放弃代价 $`C_{\mathrm{abs}}`$（一次延后的秒当量，与伤害表一同预注册），以及 $`P(p' \mid p)`$，即由录制的再看一次片段测得的下一次观察的 $`p_{\mathrm{wrong}}`$ 分布；当且仅当 $`c_{\mathrm{look}} + \mathrm E[\min(p'C_{\mathrm{harm}}, C_{\mathrm{abs}}) \mid p] < \min(p\,C_{\mathrm{harm}}, C_{\mathrm{abs}})`$ 时再看一次；否则（以及在 $`K_{\mathrm{look}}`$ 次观察之后一律如此），当且仅当 $`p\,C_{\mathrm{harm}} \le C_{\mathrm{abs}}`$ 时执行，否则放弃。章程形式是“观察总能消解身份、在 $`K_{\mathrm{look}}`$ 之前 $`C_{\mathrm{abs}} = \infty`$、在 $`K_{\mathrm{look}}`$ 时 $`C_{\mathrm{abs}} = c_{\mathrm{look}}`$”这一特例；它保留为一项消融。两种形式都只在最近一次求解为 OPTIMAL 且没有告警时才评估。错误动作的伤害由实际会被剪下的那颗果实决定，因此

```math
C_{\mathrm{harm}}(i^{\star}) = c_{\mathrm{ledger}} + \sum_{k\neq i^{\star}} w_k\, C_k, \qquad w_k = \frac{e^{-m(k)/T_c}}{\sum_{\ell\neq i^{\star}} e^{-m(\ell)/T_c}}
```

按实际被剪下果实的属性计划的 $`C_k`$（在 G2 之前预注册）：成熟、可摘、无标记的果实为 0（无害调换）；未成熟果实，或只有从 G 才能看到的缺陷或病害，为 $`3\,T_{\mathrm{cyc}}`$；带禁摘或表型分析标签、或路径受阻（有碰撞或碰落邻果的风险）的为 $`10\,T_{\mathrm{cyc}}`$；新生或 fp 标签（不是已知果实）为 $`5\,T_{\mathrm{cyc}}`$；所有非零类别都属于有害调换。$`c_{\mathrm{ledger}}`$ 是一次额外的 G 重新扫描（估计 1-2 s），$`c_{\mathrm{look}}`$ 是多看一次的实测平均耗时（在 SO-101 上估计 1-3 s）。观察位姿从距目标 15-25 cm、IK 可行的 10-20 个候选腕部位姿中选取，这些位姿在机械臂可达集上采样：沿机械臂竖直平面内圆弧的不同仰角，加上用于小幅方位角变化的偏心取景（目标偏离光轴最多约 30 deg）（按 IK、碰撞和模糊包络过滤）。在这些候选中，选择使目标与其最强竞争者的预测腕部测量之间、按可见性加权的 Bhattacharyya 距离减去时间惩罚后最大的那个。在 5 自由度的 SO-101 上，接近轴始终位于经过基座的竖直平面内，因此再看一次无法到达 G 的视线方向；RQ6 在这一限制下评估。被放弃的果实以延后标记留在台账中，在其他采摘之后重试（摘掉一个邻果可能消除歧义）。方法渊源：[选择性预测](https://arxiv.org/abs/1705.08500)（selective prediction）的风险-覆盖权衡。

**(d) 带计数守恒的回写（ADR-054）。** 基线是 HarvestPoint-ACT 在每次尝试后的重排序（B4）。

| 步骤 | 触发条件 | 动作 | 检查 |
|---|---|---|---|
| WB1 退役 | 夹爪抓获，且 W 看到果实离开植株 | TARGETED → PICKED，收集箱门户登记后再 → RETIRED | 收集箱计数在 $`T_{\mathrm{bin}}`$ 内增加，否则进入 WB5 |
| WB2 重新关联 | 机械臂离开 G 的视野（URDF 掩膜） | 对 2 个果径内的果实重新运行窗口 ILP，膨胀协方差，并加入跨越本次采摘的间隙假设 | 邻果的 NIS 在 χ² 界限内 |
| WB3 新露出的果实 | WB2 之后仍未匹配的 G 检测 | 以 G 出生，或在 G 看到后升级 WRIST_ONLY 条目 | 出生在 $`L_{\mathrm{birth}}`$ 之后确认 |
| WB4 守恒 | WB1-WB3 之后 | 计算 $`N^{\mathrm{det}}_{p} = N^{\mathrm{ledger}}_{p} + N^{\mathrm{picked}}_{p} + N^{\mathrm{dropped}}_{p}`$ | 不一致则触发 FM7 |
| WB5 差异处理 | FM7 | G 搜索目标下方、桌面和收集箱；找到 → DROPPED；否则把该植株台账标为陈旧并重新扫描 | 标记被清除或升级处理 |

### M7 W2G 标注引擎

通过脚本化的机械臂扫视，让腕部相机标注 G 只能部分看到的果实的完整范围、大小和成熟度；标注按传播得到的 M2 不确定性加权，跨视角不一致之处进入主动标注队列（RQ4）。完全隐藏的果实从不作为检测器标签；它们只用于 M5 计算出生代价的占据先验。对比方法：SAM 3 零样本（许可允许时）、SAM 3 + 几何、多视角伪标签自训练（[MCSSL](https://arxiv.org/abs/2102.03442) 式）、全监督。M7 在 G3 之后开始；在 NO-GO 下则在 G1 之后开始，届时它可能成为一篇更早的独立论文（A1，§15）。

### M8 在线标定（延伸目标）

在注入漂移（手眼 1-5 deg 和 5-20 mm，延迟 0-150 ms）下，对关联以及 $`X`$、$`\delta_W`$ 做 EM，无需 ChArUco 标定会话即可从 FM1 中恢复。最接近的对比方法是 [MEMS-HEC](https://arxiv.org/abs/2612.06050)。在 could 优先级的基线之后，它是最先被削减的（§11）。

### 失效模式与保护措施

各信号逐帧计算；FM 编号表示运行时失效模式（项目风险使用 R 编号，§14）。

| ID | 失效模式 | 检测信号 | 自动响应 | 升级处理 |
|---|---|---|---|---|
| FM1 | 标定漂移（G 被碰动、腕部支架松动） | 窗口内 NIS 超过 χ² 界限；所有已匹配果实存在共模残差 | 膨胀 $`\Sigma_X`$、$`\Sigma_Y`$，放宽门限；禁止不可逆动作 | 重新进行 ChArUco 标定；M8 |
| FM2 | 延迟尖峰或丢帧 | 时间戳间隔 > 标称值的 2 倍；偏移超出实测 $`\delta`$ 分布；NIS 随速度增大 | 降低帧权重（膨胀 $`\sigma_\delta`$）；减速；间隔 > 200 ms 时保持不动 | 检查 USB；重新测量 $`\delta`$ |
| FM3 | 两颗孪生果都被遮挡 | 目标和竞争者在两台相机中的 $`p^{\mathrm{vis}}`$ 都很低 | 以不断增大的协方差进行预测；不锁定任何内容；寻找能区分两者的视角 | 在 $`K_{\mathrm{look}}`$ 次观察或 $`T_{\mathrm{reacq}}`$ 之后放弃 |
| FM4 | 腕部模糊 | 模糊评分超出包络 | 降低 $`P_D`$，膨胀 $`R_j`$，切分轨迹片段，减速 | 记录对应的包络单元 |
| FM5 | 错误锁定 | 采摘后预期果实仍在植株上（带重新打开变量的 AC5 会重新标注它），或夹爪近景与台账矛盾 | 附来源记录重新标注，绝不静默进行；记录一个带伤害类别的 WTR 事件 | 收紧门限；复查该窗口 |
| FM6 | 求解超时或窗口不可行 | 实际耗时 > 50 ms；状态非 OPTIMAL；使用了门户松弛量 | 采用 FEASIBLE 的当前最优可行解或 FALLBACK；验证关卡转为一次观察或放弃 | 缩短窗口；保留该实例 |
| FM7 | 守恒被破坏 | 松弛量 ≠ 0；回写后计数等式不成立；收集箱计数不符 | 差异标记；G 搜索掉落果实（WB5） | 完整重新扫描；把该植株台账标为陈旧 |
| FM8 | 检测器误检或漏检 | 大量仅出现在 W 中的短轨迹片段；未确认的出生 | 仅在 $`L_{\mathrm{birth}}`$ 之后生成 ID；fp 退役 | 把相关帧送入 M7 主动标注队列 |
| FM9 | 邻果被碰动 | 多个 G 条目一起移动；NIS 出现尖峰 | 使用带碰撞协方差的间隙假设；WB2 | 重新扫描该果簇 |
| FM10 | 目标在孪生果之间来回切换 | 每秒 > 2 次目标标签切换 | 迟滞 $`c_{\mathrm{sw}}`$；触发一次观察 | 放弃 |
| FM11 | FK 误差尖峰（回差、堵转、线缆拖拽） | 指令关节角与实测关节角的误差；残差与关节运动相关 | 膨胀 $`\Sigma_q`$；减速 | 重新测量 FK 误差图；Lite 6 路径 |

**不变量**（在代码中强制执行，由 M5-A3 和 M6-A3 测试）：除非最近一次求解为 OPTIMAL，否则不执行不可逆动作；FM1 或 FM2 处于激活状态、或该植株存在未解决的守恒差异时，也不执行；已锁定的决策绝不被静默改写（更正作为带来源记录的新事件）；已消亡的 ID 绝不会静默地重新出现（重新打开是带来源记录的 FM5 事件）；每个离开植株的 ID 要么经过一个门户，要么触发 FM7；感知绝不凌驾于停止并回撤的安全层之上（§17）。故障注入（计划）：在序列中途把 $`X`$ 旋转 2 deg 或把 $`Y`$ 平移 10 mm（1 s 内触发 FM1，恢复之前没有不可逆动作）；丢帧 150 ms（不基于这些帧锁定任何内容）；强制求解预算为 1 ms（回退解满足 AC1-AC6，不可逆动作为零）；在到达收集箱前从夹爪中取走果实（≥ 95 % 的情况下在 $`T_{\mathrm{bin}}`$ 内触发 FM7）；用叶片同时遮住两颗孪生果（遮挡期间不锁定）。

<details>
<summary>模块验收测试（M1-M6 的完成定义（definition of done）；均为计划）</summary>

| 模块 | 测试与通过标准 |
|---|---|
| M1 | **A1** 留出布局上按距离和可见比例统计的检测召回率：可见比例 ≥ 0.5 时在 1.0 m 处 ≥ 0.90，报告所有分箱；**A2** 相对不依赖 FK 的 GT 的 3D 中心误差，按距离报告中位数和 P90；**A3** 台账条目的平均 NEES（≥ 100 颗留出果实；NEES 使用 $`\Sigma_i + \Sigma^{\mathrm{gt}}`$，§8）通过 M2 的聚类稳健规则（CI 包含 3，半宽 ≤ 0.75）；**A4** 脚本化机械臂扫视：没有条目被删除，≥ 99 % 的条目保持其 ID；**A5** 在 ≥ 100 次扫视中，由机械臂、夹爪或被夹持果实引起的虚假出生为 0；**A6** 每次脚本化采摘后计数守恒成立或触发告警，静默违反为 0；**A7** 运行时间在预算内 |
| M2 | **A1** 解析雅可比与自动微分及中心差分相比，相对误差 ≤ 1e-6；**A2** 留出事件上的平均 NIS（$`\chi^2_m`$，$`m`$ = 2 或 3）通过聚类稳健规则，静止机械臂和运动机械臂子集分别检验；**A3** 在 ≥ 1,000 个真实配对（按每个事件和阶段只取一个进行稀疏化）上，$`\alpha`$ = 0.05 时真实配对被门限拒绝的比率介于 $`0.5\alpha`$ 和 $`2\alpha`$ 之间；同时报告 $`\alpha`$ = 0.003 时的比率；**A4** $`p^{\mathrm{vis}}`$ 的可靠性，ECE ≤ 0.05；**A5** 对 $`\eta > \eta_{\max}`$ 的条目：UT 落在 NIS 区间内，同时报告一阶结果；**A6** 运行时间 |
| M3 | **A1** 静态植株上的自运动预测：包络内每个速度分箱的平均 NIS 落在区间内；**A2** 在相同片段上，腕部 ID 切换少于 B7（5 % 水平的配对检验），且 ≥ 95 % 的接近中没有目标切换；**A3** ≥ 95 % 的帧中有目标掩膜；**A4** 按距离报告 D405 和仅 RGB 的仅腕部 3D 误差，95 % 椭球覆盖率偏差在 5 个百分点以内；**A5** 在渲染图上，6-30 cm 处的近距离中心偏差 ≤ 1 px；**A6** 运行时间 |
| M4a、M4b | **M4a-A1** 留出 NLL 低于解析协方差（配对自助法 CI 不含 0）；**M4a-A2** σ 缩放后，平均 NEES 通过 M2 的聚类稳健规则，且 0.5 / 0.9 / 0.99 处的覆盖率偏差在 5 个百分点以内；**M4a-A3** 使用学习得到的 Σ 时 M2-A2 仍然通过；**M4b-A1** AUROC 以及 FAR = 1 % 时的 TAR 高于 B6；**M4b-A2** Platt 后验 $`\sigma(a_P\,\mathrm{sim}_{ij} + b_P)`$ 在留出配对上的 ECE（自适应分箱）≤ 0.05，且校准斜率在 [0.8, 1.25] 内；**M4b-A3** 在 RQ1 失效区域中的 WTR 低于单纯几何方法（对配对接近做 McNemar 检验） |
| M5 | **A1** 在 1,000 个随机小窗口上 ILP 与穷举结果一致；**A2** 事件代价为零的单帧窗口返回第一阶段的分配；**A3** 每个解（包括回退解）都满足 AC1-AC6；**A4** 在简单的合成场景中 ≥ 99 % 的 W 轨迹片段标注正确，且在任何单元中都不比单独的第一阶段低 0.5 个百分点以上；**A5** 在 40 个条目、15 个在视野内、60 帧窗口、单核条件下：第一阶段 P95 < 1 ms，第二阶段 P95 < 50 ms，非 OPTIMAL < 1 %；**A6** 确定性回放给出完全相同的锁定 ID |
| M6 | **A1** 在合成接近数据上，目标滤波器的 NEES 落在 95 % 区间内；**A2** $`p_{\mathrm{wrong}}`$ 校准：$`T_c`$ 和 $`b_0`$ 在 `synthetic_v1` 加上经交叉拟合的真实事件（验证前的锁定和录制的再看一次片段都算作事件）上拟合，并按与评估总体相同的方式分层；在合成数据上 ECE（自适应分箱）≤ 0.03 且校准斜率在 [0.8, 1.25] 内；在真实留出事件上，相对基础率预测器的 Brier 技能分数 > 0 且 CI 不含 0，校准斜率的 95 % CI 包含 1，且 $`p_{\mathrm{wrong}} \ge \lambda`$ 的事件中观测到的错误率落在其预测的 95 % 区间内；AUROC（最低值在 `prereg/v1-analysis` 预注册）、自适应分箱 ECE（每箱 ≥ 10 个正例）以及错误目标事件数均附 CI 报告；斜率界限 [0.8, 1.25] 以及“平均 $`p_{\mathrm{wrong}}`$ 与观测率之差的绝对值 ≤ 0.25 × 观测率”这两项，只有在真实错误目标事件 ≥ 100 个时才作为真实数据上的关口判据；**A3** 提高任何 $`C_k`$ 都不会使执行变得更可能，最多 $`K_{\mathrm{look}}`$ 次观察，在非 OPTIMAL 求解或有告警时不执行不可逆动作（100 %）；**A4** 在 100 % 的脚本化序列中守恒成立或触发标记，人为布置的掉落（包括在接近过程中被碰落的目标，TARGETED → DROPPED）在 ≥ 95 % 的情况下于 $`T_{\mathrm{bin}}`$ 内被标记；**A5** M5 + M6 的开销 P95 ≤ 每帧 15 ms，验证关卡 P95 ≤ 100 ms；**A6** 在 ≥ 95 % 的模拟观察中，所选观察位姿提高了易混淆配对的可区分度；**A7** 在 1 s 后发生的脚本化孪生果调换中，$`p_{\mathrm{wrong}}`$ 保持在不考虑锁定约束时算出的值或以上 |

在关口和工作包中，这些编号写作 M1-A3、M5-A1 等。

</details>

## <a name="7-handoffbench-dataset-and-ground-truth"></a>7. HandoffBench：数据集与真值

状态：计划中。尚未录制任何数据；下文所有规模都是设计目标，而非实际计数。HandoffBench 回答两个问题：当外观相似的果实紧挨在一起时，G 为一颗果实保持的身份能否在交接给 W 之后保留下来？采摘之后台账是否仍然正确？真值（GT）从不使用关节读数、FK、$`X`$、$`Y`$、$`\delta`$ 或任何方法的输出；否则运动学先验就会与由同一运动学构建的标签对比评分。

| 版本 | 内容 | 计划规模 | 用途 |
|---|---|---|---|
| `v0_pilot` | 带基准标记的人造孪生果，仅接近 | 20 次接近 | G0 真实数据检查 |
| `lab_v0` | 模拟植株 AS、AT 及少量 RS；D = 0.6 / 1.0 / 1.5 m；2 个叶片遮挡水平；1 种光照 | 约 60 个序列，约 400 个目标事件 | G1：GT 验证、标注者一致性、NEES 与 NIS 校准、冻结重点单元 |
| `lab_v1` | 下文的裂区设计（split-plot design） | 约 240 个序列 x 每个序列 8-10 个目标事件（若需要在 $`\mathcal{F}`$ 中达到 ≥ 1,400 个配对评分事件，最多约 300 个序列，§8） | G2、G3；RQ1-RQ6 |
| `field_v1` | 一个生长季，30-40 株植株，手持接近片段，C 级 GT | 约 100 个片段 | 分布外测试；田间分布 |
| `synthetic_v1` | 通过 [PyHelios](https://github.com/PlantSimulationLab/PyHelios) 使用 [Helios](https://github.com/PlantSimulationLab/Helios)：一个固定的 G，每帧一个设定位姿的 W，仅接近 | 约 2,000 个配对序列 | 规模化的 RQ1 图、预训练、消融 |
| `plate_v1` | 第二个测试平台，仅在 GO 或 GO-marginal 之后且 PUB1 投稿之后进行 | 约 40 个序列 x 8 个事件 | G3 通用性表 |

模拟植株：AS 是用夹子或磁铁固定的人造草莓（可重复采收），AT 是人造樱桃番茄果穗，RS 是盆栽真草莓。*序列*（sequence）是在一个布局上的一段连续录制（一个 LeRobot 回合）；*目标事件*（target event）是其中针对一个目标的一次尝试：选择、交接，然后执行或放弃。“约 240 个序列”指 240 个回合，因为 240 个单独事件远低于功效分析所需的数量（§8）。选用 Helios 是因为它有草莓和番茄植株生成器、可重新设定位姿的相机、深度输出以及逐对象标签图，可给出精确的跨视角 ID；[AgML](https://github.com/Project-AgML/AgML) 是备用前端，标签一致性和渲染时间在第 1 周检查。

| `lab_v1` 因子 | 水平（计划） | 小区 |
|---|---|---|
| 模拟植株 x G 距离 $`D`$ x 叶片遮挡 x 光照 | AS、AT、RS x 0.6、1.0、1.5 m（决定 $`\sigma^{G}_{z}`$） x 低、高 x 漫射、定向 | 主区（36 个单元） |
| 腕部传感器 | 全部使用 D405 RGB-D；在每个重点序列上丢弃 D405 深度来模拟仅 RGB（配对）；32x32 UVC 只用于约 20 % 重点序列构成的区组子集，每次换装都重新做一次 $`X`$ 标定，从不同时安装 | 主区（子集） |
| 孪生果间距 $`\rho`$；有害邻果 | 约 1.0、1.25、1.5、2.0、3.0；存在或不存在（人为设置的“禁止采摘”属性，$`C_f > 0`$） | 副区 |
| 接近速度；接近角（交接时 W 视线与 G 光轴之间的 3D 夹角，§5） | 0.05、0.10、0.20 m/s（最终取值在 M0.6 之后确定）；40-80 deg，记录 | 副区 |
| 密度 | 每个布局和每个果簇的果实数，记录 | 布局 |

分配：36 个主区单元各至少分到 2 个序列（约 72 个）；其余约 168 个分给*重点单元*（focus cells），它们在 G1 依据 `lab_v0` 和 RQ1 图冻结：实测 $`\sigma^{G}_{z}`$ 为 20-30 mm 的单元（$`\mathcal{R}`$），或该图预测在某个 $`\rho \le 2`$ 下最佳几何方法的 WTR ≥ τ 的单元（$`\mathcal{F}`$）。$`\mathcal{F}`$ 本身按事件定义（§8）。约十分之九的重点事件满足 $`\rho \le 2`$。目标是在 $`\mathcal{F}`$ 中至少有 1,400 个配对评分事件（折外（out of fold）、验证集之外、来自 ≥ 20 个布局；§8）；由于验证集事件不评分，且并非每个重点事件都落在 $`\mathcal{F}`$ 中，若根据 `lab_v0` 和 `lab_v1` 最初几周的推算不足，则在开设任何新单元之前先给重点单元增加序列（总数最多约 300 个序列，估计）。录制的接近瞄准的是仅基于 G 的台账估计，而非 GT，因此腕部视角承载着真实的全局误差；每种方法都在相同的录制数据上回放，因此比较是配对的。

<details>
<summary>发布目录结构与预测格式（计划）</summary>

发布数据的时间轴是 §5 中 30 Hz 的 W 帧网格（G 帧按经偏移校正后最近的时间戳挂接，$`q`$ 经插值得到）。规范深度是以设备原始单位存储的附属 PNG 文件（ADR-031）。

```text
handoffbench/                     one Hugging Face dataset repo: README (datasheet), splits.json, sequences.csv
  lab_v0/  lab_v1/  field_v1/  synthetic_v1/  plate_v1/     each a LeRobotDataset v3.0 root
    meta/  data/  videos/         q, action, timestamps; G and W RGB as MP4; float32 depth for browsing
    handoff/episode-000000/       sidecar per sequence:
      depth_global/  depth_wrist/ 16-bit PNG, raw device units
      calib.json  timing.parquet  K, distortion, X, Y, covariances, delta, sigma_delta, depth_scale_m, URDF sha256
      gt_fruit.parquet  gt_wrist_pose.parquet  gt_vis.parquet   frame G, metres; V2 pose; visible fraction per camera
      gt/global.txt  gt/wrist.txt  masks/    MOTChallenge rows (id = fruit_id) and RLE masks
      gt_cams/                    V1 and V2 video, train and val only, never a method input
      fruit_attrs.json  events.json  leak_masks/  annot_qc.json
predictions/<method>/<split>/<sequence>/
  wrist_tracks.txt  global_tracks.txt      MOTChallenge rows, id = ledger id
  ledger.parquet  target.parquet           1 Hz ledger (state, mu, Sigma); per W frame committed_id, x_hat, p_wrong, decision
  runtime.json                             hardware, latency P50 / P95 / P99, code hash, causal flag, schema_version
```

</details>

**数据划分**（按布局，ADR-015）。训练集和验证集：约 60 个物理布局中的约 60 % 和 15 %，按模拟植株和 $`D`$ 分层；对每种方法而言，验证集都是唯一用于调参的数据。测试集：约 25 % 的布局，至少包含 3 个未见过的真实盆栽和一批物理上独立的人造果实；GT 在 PUB1 被接收之前保密，预测文件由维护者评分。确证性检验（confirmatory tests）P1-P6 只对来自从未用于训练或调节任何被比较组件的布局的事件评分（ADR-060）：学习型组件（检测器、M4a、M4b、$`T_c`$ 和 $`b_0`$）在训练划分内按布局做 4 折交叉拟合，测试布局由在整个训练划分上训练的组件评分，非学习型设置在 `lab_v0` 和验证集上冻结。因此，验证集之外的每个 `lab_v1` 重点事件都是折外评分的，测试 GT 只用于评分，且评分集合必须包含来自 ≥ 20 个布局、位于 $`\mathcal{F}`$ 中的 ≥ 1,400 个配对评分事件。若只在测试集上评分，约需 4 倍的重点事件。`field_v1` 和 `synthetic_v1`（有自己的划分）只作分布外测试；合成数据从不进入真实测试集。

### 真值

两台静态 GT 相机，用同一块共享的 ChArUco 标定板标定到坐标系 G，标定过程不涉及机器人运动：**V1** 位于植株后方，朝向植株的背面（光轴大致与 G 的相反），**V2** 位于上方。

| GT 量 | 来源 | 验收目标 |
|---|---|---|
| 果实身份 | 每颗果实背面的唯一标记，由 V1 读取 | 每次勘测的解码率 ≥ 99 % |
| 果实 3D 中心 | V1 标记位姿加上每种果实模型固定的标记到中心偏移 | 在 3D 打印夹具上 ≤ 2 mm RMS；端到端 $`\Sigma^{\mathrm{gt}}`$ 经实测得到（把夹具果实放入工作空间，通过 V1 和 $`{}^{G}T_{V1}`$ 勘测，并与独立参考对比），从不假定 |
| 腕部位姿 | V2（全局快门，0.6 m 以内）跟踪腕部支架上的多标签标记板 P；在静态位姿下用标定板 PnP 交叉核对；$`{}^{G}T_{V2}`$ 由未用于 M0.3 BA 的标定板摆放求得 | ≤ 0.7 mm 且 ≤ 0.1 deg（$`X`$ 半宽的三分之一）；若未达到，则在静态位姿下对照标定板 PnP 测量 $`\Sigma_{\mathrm{GT}}`$，并报告 $`\operatorname{Cov}(\mathbf e) - \Sigma_{\mathrm{GT}}`$ |
| 时间对齐 | V1 和 V2 与 G、W 一样，在曝光中点按主机时钟打时间戳；V2 帧率 ≥ 60 Hz、曝光 ≤ 2 ms；V2 的偏移通过其标记板 P 轨迹与 W 锚定标定板 PnP 的运动相关性拟合（不依赖 FK）；M0.4-d 的 LED 盒作为粗略检查 | G、W 和 V2 ≤ 2 ms（95 % CI 半宽）；V1 ≤ 1 帧（仅用于静态果实和事件时间）；速度 × 计时 σ > 0.5 mm 的帧，对依赖位姿的 GT 标为 `gt_uncertain` |
| 掩膜、跨视角 ID、事件 | 按 GT 位姿渲染 GT 模型、SAM 2 掩膜、匈牙利匹配、人工核验；V1 勘测（夹爪日志仅用于审计） | ID 的 Cohen's κ ≥ 0.90；掩膜 IoU 中位数 ≥ 0.85 |

```math
{}^{G}T_{W}^{\mathrm{gt}}(t) = {}^{G}T_{V2}\,{}^{V2}T_{P}(t)\,{}^{P}T_{W}, \qquad \mathbf x^{\mathrm{gt}}_{f} = {}^{G}T_{V1}\,{}^{V1}T_{\mathrm{tag}(f)}\,\mathbf o_{m(f)}, \qquad \mathbf e(t) = \log\!\Big(\big(Y\,{}^{B}T_{E}\big(q(t-\delta_W)\big)\,X\big)^{-1}\,{}^{G}T_{W}^{\mathrm{gt}}(t)\Big)^{\vee}
```

$`{}^{P}T_{W}`$ 在机械臂静止时标定一次（W 和 V2 同时看到一块静态标定板，在 ≥ 10 个位姿上取平均），$`\mathbf o_m`$ 是果实模型 $`m`$ 的标记到中心偏移，在夹具上测量。V1 在 ≤ 0.5 m 处需要约 1080p，才能让 8-10 mm 的标签覆盖 ≥ 20 px（估计）；若 V2 达不到目标，则增加第二台顶部相机。残差 $`\mathbf e(t)`$（其中 $`{}^{G}T_{W}^{\mathrm{gt}} = Y\,{}^{B}T_{E}\,X\,\mathrm{Exp}(\mathbf e)`$，即 M0.5 的约定）是实测的端到端投影误差，从 G1 起用于交叉核对 M0.5 的误差图（G0 使用静态标定板 PnP 残差）；运动中机械臂的残差只在计时误差 × 腕部速度 < 0.5 mm 时使用，否则 $`\mathbf e(t)`$ 取自静态停顿；若 V2 无法达到 2 ms，则腕部位姿 GT 和 $`\mathbf e(t)`$ 仅使用静态数据。$`X`$ 和 $`Y`$ 在 60 % 的标定位姿上拟合，残差在其余 40 % 上报告。

<details>
<summary>标注流程、泄漏控制与 GT 等级</summary>

**流程。** V1 在每次接近前和每次采摘后进行勘测（在 v0 中还以 30 Hz 跟踪）。采摘后，移动 > 3 mm 的果实标为“被移位”；> 10 mm 或掉落则计为 WTR_harm 中的附带损伤；从首次接触到下一次勘测之间的位姿标为 `gt_uncertain`（不计入 3D 指标，但仍标注 ID）。每颗果实的非模态（amodal）椭球通过 GT 位姿投影，并与深度和其他果实做 z 缓冲，得到可见掩膜和可见比例 $`\nu`$；投影框作为 SAM 2 的种子，掩膜按 IoU 做匈牙利分配匹配，IoU < 0.5 或存在冲突的交给人工处理。交接窗口 $`[t_0 - 0.5\,\mathrm{s},\ t_0 + 1.0\,\mathrm{s}]`$ 和重捕获窗口中的每一帧都经过核验，另外随机核验其他帧中的 5 %；标注者从不看到方法输出；15 % 的窗口由两人标注，并由第三名标注者裁决。由于 GT 掩膜来自 SAM 2，而 M3 和 B11 也使用它，因此 15 % 的 GT 掩膜会用人工多边形重新标注，并按方法类别报告 IoU 偏差。事件只来自 GT：交接和遮挡来自 $`\nu`$ 阈值（§8）；出生是 G 看不到的果实在 W 中首次可见的时刻；采摘是标记离开其夹子 > 20 mm 的时刻（由 V1 或 V2 在夹爪或收集箱中看到该果实来确认；夹爪日志仅用于审计）；盆栽草莓上的已核验抓取是 V1 看到目标被闭合的夹爪握住的时刻；掉落是标记丢失的时刻（通过检查地面和收集箱确认）。

**泄漏控制。** v0（已选定）：在背面贴一个打印的 ArUco 4x4 或小型 AprilTag，在 V1 中 ≥ 20 px；W 在斜向接近时可能看到标签，因此在 G 和 W 中对标签做图像修复（inpainting），并发布修复掩膜；审计：标签检测器在发布的帧中解码出 0 个标签，且一个从修复区域预测 ID 的探测 CNN 的表现不超过随机水平 + 2 SE。v1（仅当 UV 关口通过时）：采用 [LUV](https://arxiv.org/abs/2203.04566) 风格的透明 UV 荧光编码，在静态 UV 勘测中读取；其泄漏途径是 RGB 中可见的涂料或深度偏移，由一个区分涂过与未涂的分类器审计（AUC ≤ 0.55）。

UV 关口在 `lab_v1` 之前预注册；以下条件必须全部满足，否则 v1 沿用 v0 协议：可见光裁剪图上 AUC ≤ 0.55，UV 勘测中解码率 ≥ 99 %，深度偏差 < 0.5 mm，并有 UV-A 安全预案。不计划在 RGB 帧之间频闪 UV（这需要 LED 与曝光同步；0.3 m/s 下 33 ms 的一帧会拖影约 10 mm；交错采集会使 RGB 帧率减半）。GT 等级：**A** 实验室模拟植株（标记 ID、V1 3D、全部指标）；**B** 盆栽草莓（从人工种子做 SAM 2 传播，3D 由 ≥ 2 个静态 GT 视角三角化，从不使用 G 的深度，仅 ID 指标）；**C** 田间片段（交接窗口内由两名标注者标注，无 3D，分布外 ID 指标）；**S** 合成数据（精确）。

</details>

**托管与文档。** 一个 Hugging Face 数据集仓库（估计 1.2-4.2 TB：计划中的 `lab_v0`、`lab_v1` 和 `plate_v1` 录制约 20-35 h，约每分钟 1-2 GB，主要来自两路无损深度流），以及一个带 DOI 的 Zenodo 记录，用于存放标注、标定、GT、事件、指标代码快照、校验和、固定 Hub 修订版本的清单以及一个迷你子集（≤ 50 GB；单条记录的容量上限未核实）。在 `lab_v0` 之前检查 Hub 是否保留无损深度帧。数据集卡片遵循 [Datasheets for Datasets](https://arxiv.org/abs/1803.09010)：这是一个不隶属于任何实验室或大学的独立基准；不涉及人员；不确定的 GT 会被标记；田间片段仅在获得农场主书面许可后使用，未经许可不公开农场名称；它不是产量估计，也不是安全认证；CC BY 4.0；按版本发布并附勘误文件。许可证见 §17。

## <a name="8-evaluation-metrics-baselines-experiments-and-statistics"></a>8. 评估：指标、基线、实验与统计

本节内容均为计划；成功标准是预注册的目标，而非结果。**约定。** 分析单位是目标事件 $`e`$，从目标选择 $`t_{\mathrm{sel}}`$ 开始，到执行、放弃或 10 s 超时为止；事件嵌套在序列和布局之中，序列从不作为分析单位。默认采用在线（因果）赛道：指标读取方法在时刻 $`t`$ 基于截至 $`t`$ 的数据所发布的结果，之后被滑动窗口修订的帧不重新评分。非因果输出在单独的离线表格中报告，且仅用于跟踪指标。2D 匹配要求掩膜 IoU ≥ 0.5（按帧和相机做匈牙利匹配）；3D 匹配要求距离 ≤ $`0.5\,\bar d`$。单位为 mm 和 s，3D 量位于坐标系 G；逐事件的符号见符号表（§4）。

| 指标 | 回答的问题 | 简要定义 | 报告形式 |
|---|---|---|---|
| HS@k | 交接时锁定的 ID 是否落在正确的果实上？ | 在 GT 交接时刻 $`t_0`$ 起的 $`k`$ 个 W 帧内正确挂接（$`k`$ = 1、5、15 帧 = 33、167、500 ms），且该窗口内从未挂到错误的果实上 | 比率及 CI；失败类型：错误、过迟、遗漏；变体 HS_inst@k（所有进入 W 的果实）、HS_birth@k（G 从未看到的果实） |
| RAL | 遮挡之后多快能重新捕获目标？ | 从一个遮挡段结束到连续 3 帧正确所用的时间；若 ID 先落到错误的果实上则为 ∞ | Kaplan-Meier 中位数、P90 和 $`\hat S(2\,\mathrm s)`$ |
| WTR = WTR_harm + WTR_benign | 对错误果实执行动作的频率有多高？ | 按每次已执行的采摘计；若被执行的果实 $`C_f > 0`$，或这次采摘造成附带损伤（移动 > 10 mm 或掉落），则为有害 | 两部分始终分开报告；落空（没有任何 GT 果实被认定为执行对象）作为单独的落空率 MR 报告 |
| LS、LS_post、CE | 台账是否仍然真实？ | 在 1 Hz 采样上错误或缺失条目的比例；LS_post 在每次采摘后 2 s 计算；计数误差 CE | 均值及 CI |
| HC | 采收了多少成熟果实？ | 已采摘的可摘果实数除以回合开始时位于预注册工作空间框内的可摘果实数 | 与有害采摘和重复尝试一同报告 |
| RC、AURC_T | 安全要付出多少时间代价？ | 有害调换率与每次已执行采摘所用秒数之间的关系，扫描观察代价尺度 $`s`$ 和 $`K_{\mathrm{look}}`$ | 曲线、AURC_T、经典 AURC |
| ECE、Brier | $`p_{\mathrm{wrong}}`$ 是否校准？ | 自适应分箱（每箱 ≥ 10 个正例），另加校准斜率、Brier 技能分数和 AUROC | 数值及 CI |
| CVIDF1、CVMA、HOTA、AssA | 跨视角及单相机的跟踪质量 | 基于 TrackEval，见下文 | 按相机及联合 |
| NEES、NIS | $`\Sigma_i`$ 和 $`S_i`$ 是否如实？ | 每个分箱的聚类稳健一致性（χ² 区间仅用于合成数据） | 每个分箱通过或不通过 |
| 任务 | 机器人是否采摘正确且足够快？ | 接触时的 3D 误差、正确采摘率、循环时间、每帧延迟（P50/P95/P99，吞吐量 ≥ 15 Hz）、附带损伤率 | 中位数、P90、比率 |

<details>
<summary>指标的精确定义</summary>

**交接与重捕获。** $`t_{1,e}`$ 是在 $`t_{0,e}`$ 当帧或之后、锁定 ID $`\ell^{\star}_e`$ 挂接到某个 W 检测上的第一帧，$`m_e(t)`$ 是与该检测匹配的 GT 果实（若无则为 $`\varnothing`$），$`N_{\mathrm h}`$ 统计每个存在 GT 交接的事件，包括从未被检测到的目标。遮挡段 $`j`$ 是 $`\nu_W(f^{\star}, t) < 0.25`$ 持续 ≥ 0.2 s 的一段时间，结束于 $`t^{\mathrm{end}}_j`$；RAL 使用已锁定目标的输出流，并在执行时刻、接近结束或新的遮挡处右删失（right-censored）。

$`\displaystyle \begin{aligned} t_{0,e} &= \min\{\, t > t_{\mathrm{sel},e} : \nu_W(f^{\star}_e, t) \ge 0.25,\ A_W(f^{\star}_e, t) \ge 1024\ \mathrm{px} \,\}, \qquad \mathrm{RAL}_j = \min\{\, t \ge t^{\mathrm{end}}_j : m(t') = f^{\star}\ \forall t' \in \{t, t+1, t+2\} \,\} - t^{\mathrm{end}}_j \\ \mathrm{HS@}k &= \frac{1}{N_{\mathrm h}} \sum_e \mathbb 1\Big[ t_{1,e} \le t_{0,e} + k - 1,\ m_e(t_{1,e}) = f^{\star}_e,\ m_e(t) \in \{f^{\star}_e, \varnothing\}\ \forall t \in [t_{1,e},\, t_{0,e} + k - 1] \Big] \end{aligned}`$

若锁定的 ID 先挂接到另一颗果实上（在 $`t^{\mathrm{end}}_j`$ 与取得最小值的 $`t`$ 之间存在某个 $`t''`$ 使 $`m(t'') \notin \{f^{\star}, \varnothing\}`$），则 $`\mathrm{RAL}_j = \infty`$；这样的遮挡段一直留在风险集中直到被删失，且从不计为事件。

**错认孪生果与台账。** 若方法执行了动作则 $`a_e = 1`$，$`g_e`$ 是被执行的果实，若另一颗果实掉落或移动 > 10 mm 则 $`h_e = 1`$（闭环，依据采摘后的勘测）。$`g_e`$ 基于身份确定。在闭环中，它是经 V1 或 V2 识别、实际被摘下或被闭合夹爪握住的果实；否则是夹爪闭合时离工具中心点最近的 GT 果实，工具中心点通过 V2 观察到的枢轴或触碰流程标定到标记板 P，而不经过 $`X`$。在仅接近模式和离线回放中，$`g_e = m_e(t_{\mathrm{act}})`$：即其不依赖 FK 的 GT 掩膜与携带锁定 ID 的 W 检测相匹配（IoU ≥ 0.5）的 GT 果实，该检测取自执行帧（仅接近模式下为最后一帧），或取自其最后一次挂接帧（若该帧在 0.5 s 以内）；否则该次执行记为落空，$`g_e = \varnothing`$。离锁定的 $`\hat{\mathbf x}_e`$ 最近的 GT 果实只用于一个次要的定位指标。G0 模拟器和 `v0_pilot` 采用同样的评分方式。良性调换仍会破坏台账，这由 LS、LS_post、CE 和 FM5 来评分。对于 LS，$`\mathcal T`$ 是 1 Hz 采样的集合，每个条目映射到它出生时对应的 GT 果实，且从不重新匹配；若条目的粗粒度状态与 GT 不同（ON_PLANT = ACTIVE 或 TARGETED，§4），或 $`(\mathbf x^{\mathrm{gt}} - \boldsymbol\mu_i)^{\top}(\Sigma_i + \Sigma^{\mathrm{gt}})^{-1}(\mathbf x^{\mathrm{gt}} - \boldsymbol\mu_i) > \chi^2_3(0.997)`$，或在该度量下另一颗 GT 果实更近，或它与同一颗果实上的一个存活条目重复（计后出现的那个），或它是虚假条目（其中 $`\lVert\boldsymbol\mu_i - \mathbf x^{\mathrm{gt}}\rVert > 0.5\,\bar d`$ 的比例单独报告），则该条目是错误的；$`n^{\mathrm{miss}}_t`$ 统计植株上没有存活条目的 GT 果实。

$`\displaystyle \begin{aligned} \mathrm{WTR} &= \frac{\sum_e a_e\,\mathbb 1[g_e \notin \{f^{\star}_e, \varnothing\}]}{\sum_e a_e}, \qquad \mathrm{WTR}_{\mathrm{harm}} = \frac{\sum_e a_e\,\mathbb 1[g_e \notin \{f^{\star}_e, \varnothing\}]\,\mathbb 1[C_{g_e} > 0 \lor h_e = 1]}{\sum_e a_e}, \qquad \mathrm{MR} = \frac{\sum_e a_e\,\mathbb 1[g_e = \varnothing]}{\sum_e a_e} \\ \mathrm{LS} &= \frac{1}{\lvert\mathcal T\rvert} \sum_{t \in \mathcal T} \frac{n^{\mathrm{wrong}}_t + n^{\mathrm{miss}}_t}{n^{\mathrm{live}}_t + n^{\mathrm{miss}}_t}, \qquad \mathrm{CE}_t = n^{\mathrm{ledger}}_{\mathrm{on\,plant}}(t) - n^{\mathrm{gt}}_{\mathrm{on\,plant}}(t), \qquad \mathrm{HC} = \frac{\#\{f : C_f = 0,\ \text{picked}\}}{\#\{f : C_f = 0,\ \text{in the workspace box at start}\}} \end{aligned}`$

在已执行的采摘上，WTR + MR + 正确执行率 = 1；MR 与 WTR 并列报告（G0 备忘录中也是如此），而 $`W^{*}`$ 只使用 WTR。

**风险与校准。** 设 $`\lambda = c_{\mathrm{look}} / C_{\mathrm{harm}}`$，M6 规则的章程形式为“当且仅当 $`p_{\mathrm{wrong}} \le \lambda`$ 时执行”，否则再看一次（最多 $`K_{\mathrm{look}}`$ 次），然后放弃；部署形式加入了 $`C_{\mathrm{abs}}`$（§6，M6）。扫描时把 $`c_{\mathrm{look}}`$ 乘以一个观察代价尺度 $`s`$（在 $`[10^{-2}, 10^{2}]`$ 上取对数网格），且 $`K_{\mathrm{look}} \in \{0, 1, 2\}`$，在每次 `lab_v1` 接近之后录制的脚本化再看一次片段上离线进行；每个对比方法在相同数量的工作点上扫描自己的阈值。P6 的工作点是在验证集上满足 $`\bar T \le \bar T_0 + 1\,\mathrm s`$ 的工作点中 WTR_harm 最低的那个，在测试评分之前固定；测试扫描上的包络和 AURC_T 仅作描述性报告。$`T_e`$ 包括观察时间以及花在被放弃事件上的时间，$`\bar T_0`$ 是始终执行时每次采摘的时间，$`r_{\mathrm{harm}}(T)`$ 是满足 $`\bar T \le T`$ 的工作点中最低的 WTR_harm，$`y_e = \mathbb 1[m_e(t_{\mathrm{act}}) \ne f^{\star}_e]`$ 是执行时刻锁定 ID 的身份错误，也就是 $`p_{\mathrm{wrong}}`$ 所预测的量。同时报告经典的风险-覆盖曲线及其 AURC（[Geifman et al.](https://arxiv.org/abs/1805.08206)，源自[选择性分类（selective classification）](https://arxiv.org/abs/1705.08500)）。ECE 使用 $`B`$ 个自适应（等质量）分箱，每箱至少 10 个正例。

$`\displaystyle \bar T(s, K_{\mathrm{look}}) = \frac{\sum_e T_e(s, K_{\mathrm{look}})}{\sum_e a_e(s, K_{\mathrm{look}})}, \quad \mathrm{AURC}_T = \frac{1}{3\,\mathrm s} \int_{\bar T_0}^{\bar T_0 + 3\,\mathrm s} r_{\mathrm{harm}}(T)\,\mathrm dT, \quad \mathrm{ECE} = \sum_{b=1}^{B} \frac{n_b}{N} \bigl\lvert \bar y_b - \bar p_b \bigr\rvert, \quad \mathrm{Brier} = \frac{1}{N} \sum_e (p_{\mathrm{wrong},e} - y_e)^2`$

**跟踪与一致性。** [TrackEval](https://github.com/JonathonLuiten/TrackEval) 按相机计算 HOTA、AssA、DetA 和 IDF1（MOTChallenge 格式，`--DO_PREPROC False`）；联合 HOTA、AssA 和 CVIDF1 在一个先 G 后 W 交错排列的虚拟序列上计算，使同一个 GT 到 ID 的映射跨越两台相机（已在手工计算的玩具算例上核对）；CVMA 实现为一个新的 `_BaseMetric` 子类；台账轨迹上的 3D HOTA 通过一个 `_BaseDataset` 子类计算，采用欧氏相似度且 `zero_distance` = $`\bar d`$。CVIDF1（跨视角 ID 精确率与召回率的调和平均）和 CVMA 遵循 [DIVOTrack](https://arxiv.org/abs/2302.07676)（$`m_t`$、$`fp_t`$、$`mme_t`$、$`gt_t`$ 分别是对各视角求和的漏检数、误检数、错配对数和 GT 目标数）。NEES 和 NIS 对每个事件和阶段只取一个样本（在 $`t_{0,e}`$ 和执行时刻）；NEES 使用 $`\Sigma_i + \Sigma^{\mathrm{gt}}`$，使用 RGB-D 时 NIS 中的 $`\mathbf u`$ 包含深度（$`m`$ = 3）。一个分箱（按 $`D`$、速度、遮挡划分）按 M2 的聚类稳健规则判定通过（均值的 95 % 聚类自助法 CI 包含 $`m`$，半宽 ≤ $`0.25\,m`$）；χ² 区间以及落在 95 % 椭圆内的比例（以 0.95 为中心的二项 95 % 区间）仅用于独立抽样的合成数据。任务指标：正确目标事件上接触时的 3D 误差；所有事件上的正确采摘率，放弃不算正确（人造果实：目标被摘下并落入收集箱且 $`h_e = 0`$；盆栽草莓：经 V1 确认的对目标的已核验抓取，且 $`h_e = 0`$）；从 $`t_{\mathrm{sel}}`$ 到释放或放弃的循环时间；从 W 采集到发布目标输出的延迟。

$`\displaystyle \mathrm{CVMA} = 1 - \frac{\sum_t (m_t + fp_t + 2\,mme_t)}{\sum_t gt_t}, \qquad \mathrm{NEES} = (\mathbf x^{\mathrm{gt}} - \boldsymbol\mu_i)^{\top} (\Sigma_i + \Sigma^{\mathrm{gt}})^{-1} (\mathbf x^{\mathrm{gt}} - \boldsymbol\mu_i) \sim \chi^2_3, \qquad \mathrm{NIS} = (\mathbf u - \hat{\mathbf u}_i)^{\top} S_i^{-1} (\mathbf u - \hat{\mathbf u}_i) \sim \chi^2_m`$

</details>

### 基线

所有基线均为计划。“重新实现”表示检查时（2026 年 12 月）未找到公开代码。

| ID | 检验内容 | 输入 | 来源 | 实现 |
|---|---|---|---|---|
| B1 | 是否需要全局先验？腕部最居中的检测 | W（G 仅用于预定位） | Detect2Grasp，[arXiv 2501.19395](https://arxiv.org/abs/2501.19395) | 重新实现 |
| B2a | 目标选择时的过时 G 坐标 | G、FK | [arXiv 2611.07293](https://arxiv.org/abs/2611.07293) | 重新实现 |
| B2b | 来自最后一次腕部估计的过时坐标 | W、FK | HarvestPoint-ACT，[arXiv 2608.18446](https://arxiv.org/abs/2608.18446) | 重新实现 |
| B3 | 单目标反投影，取像平面误差最小者，由 2D 跟踪保持 | G、W、FK | Robofruit，[arXiv 2301.03947](https://arxiv.org/abs/2301.03947) | 重新实现；主要几何基线 |
| B4 | 保守的掩膜重叠加 3D 距离规则，每次尝试后重新排序 | W、FK | HarvestPoint-ACT | 重新实现 |
| B5 | 固定各向同性协方差投影，带垃圾箱槽、经 χ² 门限的匈牙利或 Sinkhorn | G、W、FK | 本项目 | 关闭传播和窗口的 M2 + M5；主要几何基线 |
| B5p | 使用我们代价的逐帧匹配：传播得到的 $`S_{ij}`$、公共校正、带垃圾箱槽且经 χ² 门限的匈牙利匹配 | G、W、FK | 本项目 | 仅 M5 第一阶段（关闭窗口、出生、间隙和消亡）；用于隔离窗口作用的 P2 对比方法 |
| B6 | 仅外观 | G、W、App | [O-MaMa](https://arxiv.org/abs/2506.06026) 风格的 DINOv2 掩膜匹配；[VGGT-Segmentor](https://arxiv.org/abs/2604.13596) 零样本 | [dinov2](https://github.com/facebookresearch/dinov2) Apache-2.0；[O-MaMa](https://github.com/Maria-SanVil/O-MaMa) AGPL-3.0；[VGGT-S](https://github.com/buaa-colalab/VGGT-S) Apache-2.0 |
| B7 | 仅腕部的 3D MOT（借助 W 深度和 FK 将 2D 跟踪器提升到 3D），目标由 B3 初始化 | W、FK、App | [MOT-DETR](https://arxiv.org/abs/2311.15674)、[MinkSORT](https://arxiv.org/abs/2307.05219)、[AgriSORT](https://arxiv.org/abs/2309.13393)、SAM 2 + [ByteTrack](https://arxiv.org/abs/2110.06864) | [mot-detr](https://github.com/drapado/mot-detr) AGPL-3.0；MinkSORT 重新实现或舍弃；[AgriSORT](https://github.com/Lio320/AgriSORT) 未找到许可证文件；[ByteTrack](https://github.com/ifzhang/ByteTrack) MIT |
| B8 | 按距离规则切换相机 | G、W、FK | [Cuevas-Velasquez et al., IROS 2018](https://arxiv.org/abs/1803.02285) | 重新实现 |
| B9 | 双视角 EKF，固定协方差，最近邻门限 | G、W、FK | [Zarei et al.](https://arxiv.org/abs/2510.05536) | 重新实现 |
| B10 | 单个腕部相机加扫描位姿，无 G | W、FK | [甜椒采收机器人](https://arxiv.org/abs/1810.11920) | 重新实现 |
| B11 | 以投影作为提示的 SAM 2 或 3；由视频记忆保持 ID | G、W、FK、App | [SAM 2](https://arxiv.org/abs/2408.00714)、[SAM 3](https://arxiv.org/abs/2511.16719) | [sam2](https://github.com/facebookresearch/sam2) Apache-2.0；[sam3](https://github.com/facebookresearch/sam3) SAM License |
| B12 | 在联合 G+W 图上的学习型图求解器 | G、W、FK、App | [MPN](https://arxiv.org/abs/1912.07515)、[GNN 跨相机关联](https://arxiv.org/abs/2201.06311) | [mot_neural_solver](https://github.com/dvl-tum/mot_neural_solver) MIT；[GNN-CCA](https://github.com/elun15/GNN-Cross-Camera-Association) 未找到许可证文件 |
| 可选 | 以目标为条件的多视角策略 | G、W、$`q`$ | ACT、Diffusion Policy、SmolVLA | 通过 [LeRobot](https://github.com/huggingface/lerobot)（Apache-2.0） |
| 神谕 | 精细标定，≤ 0.05 m/s，交接时使用 GT ID | G、W、FK、GT | 上界 | 我们的代码 |

**公平性。** 除 B6 和 B11（其前端即方法本身）外，所有方法共用一个前端（检测、掩膜、标定缓存）；只在验证集布局上调参，且预算相同（≤ 50 种配置，估计）；离线比较在相同事件上回放每种方法；运行时间在同一块 GPU 上测量。AGPL 代码在单独的进程中运行，从不链接进 Apache-2.0 代码；没有许可证文件的代码从不复制，若作者无法确认许可证，则依据论文重新实现。

### 实验

$`\mathcal{F}`$（失效区域）按事件定义，并在 G1 冻结（`prereg/v1-design`）：若基于 `lab_v0` 和 G0 模拟器拟合的 RQ1 图对某事件所在的子单元（主区单元 × $`\rho`$ 水平 × 有害邻果水平）预测 $`\min_{B \in \{\mathrm{B3},\mathrm{B5}\}} \mathrm{WTR}(B) \ge \tau`$，则该事件属于 $`\mathcal{F}`$。$`\mathcal{R}`$ 在 §9 中定义。

| RQ | 数据 | 对比方法 | 指标 | 预注册的成功标准 | 关口 |
|---|---|---|---|---|---|
| RQ1 失效图 | G0 模拟器、`synthetic_v1`、`lab_v0` 和 `lab_v1` 中的真实检查点 | B3、B5（主要）；B1、B2a/b、B4、B7、B11 | WTR（真实数据上分有害/良性）、HS@1、ID 切换 | 带 95 % CI 的图；在 ≥ 80 % 的真实单元中，真实检查点落在模拟器的 90 % 预测区间内，否则重新校准并在图上注明 | G0、G1 |
| RQ2 窗口与逐帧对比 | `lab_v1` 中位于 $`\mathcal{F}`$ 的评分事件（配对回放，折外）、`synthetic_v1` | B3、B5p（主要）；B5（次要）；B9、B11、B12 | WTR、MR、HS@k、RAL、CVIDF1、HOTA、AssA | P1、P2：在 $`\mathcal{F}`$ 中 WTR(ours) 分别低于 B3 和 B5p，每项差值的聚类自助法 CI 都低于 0，且精确 McNemar p < 0.05（交并检验（intersection-union test））；P3：RAL；我们的方法与 B5 的比较为次要；$`\mathcal{F} \cap \mathcal{R}`$ 以及 $`\mathcal{F}`$ 之外的重点事件单独报告 | G2 |
| RQ3 M4a、M4b | `lab_v1`、`synthetic_v1` | 固定协方差；仅传播；关闭嵌入 | NEES、NIS、WTR | P4：M4a 在 ≥ 80 % 的分箱中通过 NEES 和 NIS，且 WTR 相对固定协方差非劣效（界值 0.5 个百分点）；M4b 仅在 GO 之后进行，并适用终止规则（§9） | G1、G2 |
| RQ4 W2G 标签 | `lab_v1`、RS、`field_v1`；预算 50 / 100 / 200 / 400 张图像 | SAM 3 零样本、SAM 3 + 几何、多视角自训练、全监督 | AP50、按 G 可见度分箱的召回率 | 在相同预算下，G 可见度 25-75 % 区间内召回率提升 ≥ 5 个百分点，CI 不含 0（探索性，不是 G3 的退出标准） | G3 |
| RQ5 闭环与包络 | 在 $`\mathcal{F}`$ 中的测试布局上进行闭环运行；M0.6 扫描 | B1、B2a/b、B3、B5、B10、可选策略、神谕 | 正确采摘率、分项 WTR、HC、LS、循环时间、接触时的 3D 误差 | P5：正确采摘率高于 B3/B5 中的最佳者（最小效应 +5 个百分点），CI 不含 0；循环时间增幅在 +10 % 以内 | G3 |
| RQ6 校准后的风险 | 在 `lab_v1` 上离线回放再看一次（观察仅限于机械臂可达的视角，不包括 G 的观察方向，§6 M6）；闭环确认 | 始终执行；固定多看一次；未校准的裕度阈值；对 B5 后验设阈值；B4 规则；神谕 $`p_{\mathrm{wrong}}`$（上界） | RC、AURC_T、覆盖率、ECE、Brier、校准斜率 | P6：在验证集上选定、每次采摘满足 $`\bar T \le \bar T_0`$ + 1 s 的工作点上，WTR_harm ≤ 始终执行时的 50 %（比值的 CI 低于 1）；校准按 M6-A2 判定；AURC_T 与未校准曲线对比，仅作描述 | G3 |

闭环样本量（估计）：我们的方法和 B3/B5 中的最佳者各约 200 个事件（对 90 % 与 97 % 的正确采摘率，功效约 0.8，基于非配对正态近似；对 +5 个百分点的最小效应，即 90 % 与 95 %，功效为 0.48）；其他每个对比方法 60-100 个事件，只报告 CI；RQ6 的确认在一个预注册工作点上使用约 100 个事件。

**消融**（误差优先采用在 SO-101 上的实测值；注入噪声仅作为稳健性检查）：无运动学先验（外观加仅 W 跟踪；WTR、HS@1）；传播协方差与固定协方差（NIS、WTR）；逐帧与 0.5、1、2 s 窗口对比，以整序列离线 LP 作为非因果参考（WTR、RAL、AssA）；无出生、间隙或消亡假设（HS_birth、LS、RAL）；无回写，以及 HarvestPoint-ACT 式的重新排序（LS、LS_post、HC、重复尝试）；M3 中无自运动补偿（HS@k、RAL）；开启或关闭 M4b，仅在 GO 之后（$`\mathcal{F}`$ 中的 WTR）；关闭机械臂遮挡门控（LS、虚假消亡）；注入 1-5 deg 和 5-20 mm 的手眼误差、x0.5-2 的 FK 误差以及 0-150 ms 的延迟（WTR、NIS）；D405 RGB-D 与仅 RGB（丢弃深度，配对）以及与 32x32 UVC（区组子集）对比（HS@1、WTR、接触时的 3D 误差）；M5 第一阶段中开启或关闭公共校正（WTR、NIS）。

### 统计与预注册

事件嵌套在序列和布局之中，每项分析都对这种聚类结构建模。RQ1 图是一个混合效应 logistic 回归（以 [lme4](https://github.com/lme4/lme4) 的 `glmer` 为主，以 statsmodels 的 `BinomialBayesMixedGLM` 作交叉核对），以 $`(\rho, \sigma^{G}_{z})`$ 网格上总体平均的 WTR 报告，并附按布局聚类的自助法 CI。配对的方法比较在不一致配对上使用精确 McNemar 检验，再加上按布局聚类的自助法（2,000 次重采样）；RAL 使用 Kaplan-Meier，并以按布局分层的对数秩（log-rank）检验做敏感性分析；闭环使用混合效应 logistic 回归（布局和目标的随机截距）；单个比例使用按布局聚类的自助法区间（Wilson 区间仅用于无聚类的模拟单元）。

```math
\operatorname{logit}\Pr(y_e = 1) = \beta_0 + s_1(\rho_e) + s_2(\sigma^{G}_{z,e}) + \beta_{12}\,\rho_e\,\sigma^{G}_{z,e} + \boldsymbol\beta^{\top}\mathbf z_e + u_{L(e)} + u_{S(e)}, \qquad u_L \sim \mathcal N(0, \omega_L^2),\ u_S \sim \mathcal N(0, \omega_S^2)
```

$`s_1, s_2`$ 是自然三次样条（3 个自由度）；$`\mathbf z_e`$ 包含速度、FK 误差尺度、腕部传感器、叶片遮挡水平和接近角；$`u_L, u_S`$ 分别是布局和序列的截距。

**主要检验族**（串行守门（serial gatekeeping），族错误率 0.05：先以交并检验检验 H2.1，P1 和 P2 各在 α = 0.05 下检验，二者都必须拒绝原假设；之后才以 α = 0.05 的 Holm 法检验 P3-P6。“B3/B5 中的最佳者”在验证集上选出；次要检验（包括我们的方法与 B5 的比较）使用 q = 0.10 的 Benjamini-Hochberg 法，并标为探索性）：

| 检验 | 假设 | 比较 | 方法 |
|---|---|---|---|
| P1 | H2.1 | $`\mathcal{F}`$ 中的 WTR：我们的方法 vs B3 | 精确 McNemar；聚类自助法 CI |
| P2 | H2.1 | $`\mathcal{F}`$ 中的 WTR：我们的方法 vs B5p（代价相同） | 同上 |
| P3 | H2.2 | $`\mathcal{F}`$ 中的 RAL：我们的方法 vs B3/B5 中的最佳者 | 分层对数秩检验；中位数差的自助法 CI |
| P4 | H3.2 | M4a vs 固定协方差，WTR 非劣效，界值 0.5 个百分点 | 单侧聚类自助法 CI |
| P5 | H5.2 | 闭环正确采摘率：我们的方法 vs B3/B5 中的最佳者 | 混合效应 logistic；聚类自助法 CI |
| P6 | H6.2 | 在验证集上选定、满足 $`\bar T \le \bar T_0`$ + 1 s 的工作点上的 WTR_harm vs 始终执行 | 比值的聚类自助法 CI |

**功效**（对设计的模拟，并非结果：精确双侧 McNemar，α = 0.05，$`\mathcal{F}`$ 中 n = 1,400 个配对评分事件，设计效应（design effect）1.3，20,000 次重复；重叠度 = 我们的错误中基线也会犯的比例）。在基线 WTR 为 1.5 / 2.0 / 2.5 / 3.0 % 时，检测出 WTR 减半的单项检验功效在重叠度 0.75 下为 0.56 / 0.73 / 0.84 / 0.90，在重叠度 0.5 下为 0.44 / 0.57 / 0.69 / 0.78。H2.1 需要 P1 和 P2 都拒绝原假设：若两个基线的 WTR 相同，且在给定我们的错误时它们的错误相互独立，则 2.5 % 时的联合功效在重叠度 0.75 下为 0.71，在重叠度 0.5 下为 0.51；若两个基线在相同事件上失败，单项功效 0.84 就是上界；只有在基线接近 3 % 时联合功效才达到 0.8（0.83）。若采用六项检验的 Holm 族，第一个假设将在 α/6 下检验，2.5 % 时功效为 0.62，这正是采用守门顺序的原因。在 2.5 % 和重叠度 0.75 下，n = 1,200 时单项功效为 0.77，n = 1,500 时为 0.87。本设计的功效并非针对所述的最小效应：30 % 的相对降低（H2.1）在 2.5 % 时功效为 0.41（重叠度 0.75）；25 % 的降低只有在基线 WTR 接近 8 % 时才达到约 0.8（2.5 % 时为 0.29，5 % 时为 0.59），这就是 M4b 终止规则可能退回到合成数据的原因；闭环对 H5.2 的 +5 个百分点最小效应的功效为 0.48。

**加权。** 对于 `lab_v1`，预注册的是流程而不是数值：现实范围取 `field_v1` 中实测的孪生果间距（有邻果位于 $`\rho \le 3`$ 的目标）、G 中目标可见度和全局深度 σ 的第 10 至第 90 百分位数，再加上有害邻果的出现率。结果按设计加权（各单元均匀）和按田间加权分别报告，$`\widehat{\mathrm{WTR}}_{\mathrm{field}} = \sum_c w_c\,\widehat{\mathrm{WTR}}_c`$，其中 $`w_c`$ 是单元 $`c`$ 在田间的占比。

**预注册**使用三个标签：`prereg/g0` 在 G0 第 0 天、任何真实接近之前打上（τ、$`\mathcal{R}`$、模拟器规格、决策表、改判规则（override rule）、次要统计量 $`W^{*}_{\mathrm{prop}}`$、分析脚本哈希）；`prereg/v1-design` 在 G1 打上（重点单元和 $`\mathcal{F}`$、分配、样本量、GT 验收目标、指标代码版本）；`prereg/v1-analysis` 在任何 `lab_v1` 测试评分之前打上（主要检验族、模型、界值、排除规则、田间范围与加权流程）。标签是带日期的 git 附注标签（若配置了密钥则签名；[OSF](https://osf.io) 镜像可选）；每项偏离都连同日期和原因记入 `DEVIATIONS.md`。**盲法：** 标注者从不看到方法输出。测试 GT 由标注流水线写入一个加密归档，其密钥由第二个人（一名标注者）保管，直到所有测试预测文件都已计算哈希并提交；评分脚本只打印汇总指标，任何对测试 GT 的访问都记入 `DEVIATIONS.md`。训练划分上的折外评分使用在 `prereg/v1-analysis` 冻结的配方。**排除**仅允许基于预注册的理由，须在揭盲之前依据 GT 和硬件日志决定，并按方法报告数量：GT 失败（评分窗口内 V1 标记或 V2 标记板丢失 > 0.5 s）、硬件故障（丢帧 > 10 % 或时间戳间隔 > 100 ms），或与方法无关的安全停止。

## <a name="9-first-two-weeks-the-g0-gono-go-pilot"></a>9. 最初两周：G0 通过/不通过试点

**问题。** 在这台机器人*实测*的误差下，仅靠几何是否已模糊到足以证明有必要引入学习得到的跨视角嵌入（M4b）？G0 为计划中的工作，历时 14 个日历日，无需进入实验室，零件到货后即开始（估计需在第 1 天之前 2-3 周下单）。规则与 §2 相同：当且仅当 $`W^{*} = \min_{B \in \{\mathrm{B3},\mathrm{B5}\}} \mathrm{WTR}_{\mathcal{R}}(B) \ge \tau`$ 时判定 GO，其中 τ = 2.5 %，敏感性区间为 2.0-3.0 %。有害调换和良性调换分开报告；在 G0，有害部分只来自人为布置的真实接近，模拟器报告总 WTR 和落空率 MR。一个预注册的次要统计量 $`W^{*}_{\mathrm{prop}} = \mathrm{WTR}_{\mathcal{R}}(\mathrm{B5p})`$，即使用传播得到的各向异性 $`S_{ij}`$ 的逐帧匹配的 WTR，与 $`W^{*}`$ 并列报告，因为 M4b 将建立在传播协方差匹配之上；$`W^{*}_{\mathrm{prop}} < 2.0\,\%`$ 是否应把结论封顶为 GO-marginal，是一个待定的章程问题（§19）。规则本身保持不变。

**为什么 τ = 2.5 %。** τ 与 P1 和 P2 的功效挂钩，它们检验的是窗口，而不是 M4b：低于该值时，`lab_v1`（$`\mathcal{F}`$ 中 ≥ 1,400 个配对评分事件）无法可靠地显示 WTR 减半；模拟的单项检验功效在重叠度 0.75 下为 0.84（2.5 %）对 0.73（2.0 %），在重叠度 0.5 下为 0.69 对 0.57（§8）。M4b 自身的证据依赖下文的终止规则及其合成数据退路。实际意义上，$`1 - 0.975^{10}`$ = 22 % 的植株会在 10 次采摘中遇到至少一次未被察觉的调换。相对于已报道系统的总失败预算（[Beldek 2025](https://arxiv.org/abs/2502.12406) 为 11.2 %，成功率 88.8 %；[Detect2Grasp](https://arxiv.org/abs/2501.19395) 为 12.5-15 %；[Zhu et al. 2026](https://arxiv.org/abs/2606.14089) 为 20 %，成功率 80.0 %），2.5 个百分点占全部失败的 12-22 %（跨不同任务的估计）。它也是章程范围 2-3 % 的中点。

| 现实区域 $`\mathcal{R}`$ | 定义 | 依据 |
|---|---|---|
| 孪生果间距 $`\rho`$ | 1.0-2.0（边缘间隙至多一个直径） | 章程中的“约一个果实直径以内”，理解为间隙，因为刚性果实不可能有 $`\rho < 1`$ |
| 全局深度 $`\sigma^{G}_{z}`$ | 20-30 mm | 150 cm 处 24.72 mm 的质心误差（Liu 2025，转引自 [CLASP](https://arxiv.org/abs/2609.18051)） |
| FK、手眼和延迟误差 | 在 SO-101 上实测（第 5-8 天），并做自助法重采样 | 测量 |
| 接近速度；腕部传感器 | 0.05、0.10、0.20 m/s；RGB-D（主要）；仅 RGB 作为单独的图和稳健性变体 | M0.6 之前为假设 |
| 接近角；G 中目标可见度 | 交接时 W 视线与 G 光轴之间的夹角在 40-80 deg 内均匀分布（与 §5 一致；在 G0 时于实验台上测量）；≥ 50 % | §5 的布置；可见度为假设 |

```math
\mathrm{WTR}_{\mathcal{R}}(B) = \frac{1}{\lvert\mathcal C\rvert} \sum_{c \in \mathcal C} \widehat{\mathrm{WTR}}_c(B), \qquad \mathcal C = \{1.0, 1.25, 1.5, 1.75, 2.0\}_{\rho} \times \{20, 25, 30\}_{\sigma^{G}_{z}\,[\mathrm{mm}]} \times \{0.05, 0.10, 0.20\}_{v\,[\mathrm{m/s}]}
```

该网格有 45 个单元（RGB-D 腕部），每个单元模拟 20,000 次交接（在 2.5 % 处 Wilson 半宽约 ±0.22 个百分点），因此剩余的不确定性来自误差模型，而非蒙特卡洛噪声。深度模型经过两个已发表的点，即 0.3 m 处 3.13 mm 和 1.5 m 处 24.72 mm，并把所报告的质心 RMSE 当作沿轴向的 σ（这一假设将由 `lab_v0` 取代）；结果为 $`\sigma_z(D) \approx 2.2 + 10.0\,D^{2}`$ mm（$`D`$ 以 m 计），在 0.6、1.0 和 1.5 m 处分别给出 5.8、12.2 和 24.7 mm。

若每个变体都落在 τ 的同一侧，则该决策是*稳健*的：机器人侧误差 x0.75 和 x1.25；$`\rho`$ 范围 1.0-1.5 和 1.0-2.5；σ 范围 15-35 mm；接近角在 0-90 deg 内均匀分布；高斯误差与 Student-t（4 个自由度）误差；仅 RGB 的腕部。$`W^{*}`$ 还按接近角区间报告。

<details>
<summary>模拟器规格（第 1-4 天，numpy）</summary>

果实为椭球，$`\bar d`$ 在 25-35 mm 内均匀分布（估计）：一个目标，以及沿球面上均匀分布的方向、相距 $`\rho\bar d`$ 的一颗孪生果（要求 G 可见度 ≥ 50 %），另加 0-3 颗 $`\rho \ge 1`$ 的额外果实。全局测量为真实中心加上 G 光学坐标系中的高斯噪声，轴向 σ 取自 $`\sigma_z(D)`$，横向 σ 取自 2 px 的掩膜质心噪声（估计）。腕部从一个 IK 可行、目标位于 W 视场内的预位姿出发，移动到相距 0.15 m 的停靠点，瞄准 G 的估计。预位姿从 [so101_new_calib.urdf](https://github.com/TheRobotStudio/SO-ARM100/blob/main/Simulation/SO101/so101_new_calib.urdf) 的可达集中采样，并采用真实支架的偏移和倾角；在名义支架下、植株位于 0.25-0.30 m 处时，预位姿距果实 0.17-0.32 m（估计；95 % 在 0.25 m 以内），大多来自上方（约 88 % 的可达视角向下看，估计），交接距离作为一个因子记录。机器人误差按回合抽取：$`X`$ 和 $`Y`$ 从实测的自助法样本中联合抽取，FK 残差取扣除 $`X`$、$`Y`$ 和测量噪声之后的部分（M0.5）；延迟偏移按回合抽取，$`\delta_0 \sim \mathcal N(\hat\delta, \hat\sigma_{\mathrm{offset}}^2)`$，抖动按帧抽取，$`\delta = \delta_0 + \mathcal N(0, \hat\sigma_{\mathrm{jitter}}^2)`$。腕部检测是投影得到的可见中心加 2 px 噪声（估计），被检测到的概率取决于可见比例；RGB-D 腕部另加类似 D405 的深度噪声（估计）。B3 在回合中第一个有至少一个有效 W 检测的帧上，锁定与目标的 G 估计投影之间像平面误差最小的检测（不设门限，不用深度），并用 2D IoU 跟踪保持它（SORT 式：IoU ≥ 0.3，外推 ≤ 5 帧，不重捕获）；B5 是逐帧、经 χ² 门限的匈牙利匹配，使用固定各向同性协方差、一个垃圾箱槽，以及在有 W 深度时的 3D 门限，其 σ 在留出模拟回合上按 $`\sigma^{G}_{z}`$ 水平、速度和腕部传感器各调一次，跨 $`\rho`$ 合并，因为部署的 B5 知道自己的 G 距离和速度，却不知道局部的孪生果间距（逐单元选择会过于乐观，并使 $`W^{*}`$ 偏向 NO-GO，因此只作为诊断报告）；B5p 是仅 M5 第一阶段，使用传播得到的 $`S_{ij}`$ 和公共校正（§8；用于 $`W^{*}_{\mathrm{prop}}`$），在 G0 中使用一阶 M2（UT 切换属于 WP2.8，因此 $`W^{*}_{\mathrm{prop}}`$ 是一阶的）和 3 次公共校正迭代，其中静态共享项（$`X`$、$`Y`$、法兰旋量、$`s_G`$）跨帧传递，延迟项每帧重置。评分如 §8 所述基于身份（落空即 $`g_e = \varnothing`$）。每个单元的输出：n、错认孪生果次数、落空次数、HS@1 及 Wilson CI，另加 $`\mathrm{WTR}_{\mathcal{R}}`$、$`W^{*}_{\mathrm{prop}}`$ 以及每个误差项在 $`\operatorname{tr} S`$ 中的占比。健全性测试：零噪声时 B5 和 B5p 的 WTR = 0；B3 不设门限，零噪声下只在目标于其锁定帧未被检测到或被部分遮挡时出错（在模拟器中于零噪声下测得，即在 $`\mathcal{R}`$ 之外，各 1,000 个回合：$`\rho`$ = 1.0 时为 5.3 %，$`\rho`$ = 1.5 时为 1.5 %，从未发生在目标完全可见时，也从未由后来的跟踪切换引起），而较弱的 B3 无法抬高 $`W^{*}`$，即 B3 与 B5 中的最小值；孪生果在深度方向上分开且轴向噪声极大时，WTR 趋向 50 %。本规格未规定的实现选择在 `sim/g0/SPEC.md` 和 ADR-070 中确定。

</details>

| 天 | 工作（计划） | 产出 |
|---|---|---|
| -21 至 0 | 零件运输期间：模拟器骨架、带元数据检查的采集层、带自助法的联合 BA（在有录制数据之前用合成会话测试）、仅输出附属文件的录制器 | 硬件到货前代码就绪 |
| 0 | 打标签 `prereg/g0`：τ、$`\mathcal{R}`$、模拟器规格、决策表、改判规则、$`W^{*}_{\mathrm{prop}}`$ | 标签 |
| 1-4 | 含 B3、B5 和 B5p 的 numpy 蒙特卡洛模拟器；同时组装打印好的 SO-101 零件 | 先验误差模型下的图 |
| 5-7 | 用 LeRobot 完成 SO-101 的启动调试；D405 装在官方腕部支架上，G 装在三脚架上并置于 0.6 m 和 1.5 m 处，验证采集（USB 3、逐帧元数据）；检查内参；用准备好的联合 BA 求手眼 $`X`$ 和机器人-世界 $`Y`$（在 60 % 的位姿上拟合，在 40 % 上计算残差）；W 的运动相关性延迟（LED 盒移到 WP1）；0.6 m 和 1.5 m 处 G 的果实质心深度 σ；对照不依赖 FK 的标定板 PnP，从约 50 个静态位姿得到 FK 误差 | 实测的 $`\Sigma_q`$、$`\Sigma_X`$、$`\Sigma_Y`$、$`\delta`$、$`\sigma_\delta`$、G 深度 σ |
| 8 | [DROID](https://arxiv.org/abs/2403.12945) 检查，限时一天：把在外部视角中点选的点投影到腕部视角，得到约 50 个投影残差；只用于尾部形状，从不用于幅度（Franka 的 FK 无法说明 SO-101 的 FK）；DROID（CC BY 4.0）在 Franka Panda 上有两个外部视角和一个腕部视角，是否发布了逐帧腕部外参未核实，若缺失则取消这一天的工作 | 确定 Student-t 变体 |
| 9 | 4 个由带基准标记的人造果实构成的孪生果布局；人为布置有害孪生果（在朝向 G 的一面画上缺陷，或加“禁止采摘”标志）；V1 勘测；布局后方的 ChArUco 标定板通过 PnP 给出 GT 腕部位姿（B3 和 B5 从不使用它） | 布局与 GT |
| 10-11 | 20 次真实接近，仅接近，停在预抓取位置，2 种速度：16 次在 $`\mathcal{R}`$ 中（G 位于第 5-7 天实测果实质心深度 σ 为 20-30 mm 的距离，预计为 1.5 m；$`\rho \le 2`$），其中 8 次紧邻人为布置的有害孪生果；4 次对照（G 位于 0.6 m，$`\rho \ge 3`$）。若 1.5 m 处的 σ 低于 20 mm，则在 G0 和 `lab_v1` 的 D 水平中增加 D = 2.0 m | `v0_pilot` |
| 12 | 从 $`t_0`$ 前 0.5 s 到后 1.0 s 的每一帧中，人工在 W 和 G 中点选果实中心，并用 SAM 2.1 掩膜细化，作为 B3、B5 和 B5p 回放的检测输入（与模拟器中神谕检测加 2 px 噪声相对应）；人工 ID 标签；真实残差相对模拟器 $`S`$ 的 NIS；膨胀规则 | 真实计数、校准后的模拟器 |
| 13-14 | 实测误差下的最终图、所有稳健性变体、决策表；一段 20 s 的错认孪生果事件视频（或最接近的险情），5 页幻灯片，打上 `g0/decision` 标签的备忘录 | 决策 |

**真实数据检查。** *改判：* 若 B3/B5 中的最佳者在 $`\mathcal{R}`$ 中的 16 次真实接近里犯了 ≥ 3 次错认孪生果错误，则无论模拟器结果如何，结论至少为 GO-marginal（在真实 WTR 为 2.5 % 时，P(16 次中 ≥ 3 次) = 0.0069）；改判只能上调结论。*零错误说明不了什么：* 在 2.5 % 时，16 次中 0 次错误的概率为 0.67，因此这种情况交由模拟器判断。*对照：* 4 次对照中出现任何错认孪生果都意味着流水线有缺陷，应首先调查。*膨胀：* 20 个 NIS 样本（2 个自由度）共享同一次标定，因此其均值的 95 % χ² 区间 [1.22, 2.97] 只是一个筛查（§6，M2）。若超出该区间，先根据真实台账残差（第 9 天 V1 勘测得到的 $`\boldsymbol\mu - \mathbf x^{\mathrm{gt}}`$）沿视线方向的分量重新缩放 $`\sigma_z(D)`$，再用一个公共因子重新缩放机器人误差协方差，该因子只取自 4 次近距离对照以及台账项 ≤ $`\operatorname{tr} S`$ 的 20 % 的静止机械臂帧；然后重新运行各图，并报告两个因子和两个版本的图。

**交付物。** 标签 `prereg/g0` 和 `g0/decision`；模拟器代码和配置；SO-101 实测误差报告（FK 误差图、$`\Sigma_X`$、$`\Sigma_Y`$、$`\delta`$、$`\sigma_\delta`$、留出标定残差）；按速度和腕部传感器划分、含所有变体的 B3 和 B5 失效区域图，按接近角区间的 $`W^{*}`$，$`W^{*}_{\mathrm{prop}}`$，落空次数以及各误差项在 $`\operatorname{tr} S`$ 中的占比；实测的 G 果实质心深度 σ；含原始、有害、良性和落空计数的 `v0_pilot`；视频、幻灯片和备忘录。

| 结论 | 条件 | 后果 |
|---|---|---|
| GO | $`W^{*}`$ ≥ 3.0 %，或 ≥ 2.5 % 且稳健 | 构建 M4b；RQ3 包含嵌入；PUB1 投稿后解锁第二个测试平台 |
| GO-marginal | 2.5 % ≤ $`W^{*}`$ < 3.0 % 且不稳健，或改判被触发 | M4b 限时 ≤ 4 周；第二个测试平台与 GO 相同。**G2 的终止规则：** 仅当 M4b 相对无嵌入版本使 $`\mathcal{F}`$ 中的 WTR 降低 ≥ 25 % 且 CI 不含 0 时才保留它；若对比方法在 $`\mathcal{F}`$ 中的 WTR ≥ 8 %，则在真实事件上判定，否则在 `synthetic_v1` 上判定，且要求真实点估计 > 0 |
| NO-GO-marginal | 2.0 % ≤ $`W^{*}`$ < 2.5 % | 暂不使用嵌入；在 G1 重新决策一次，届时模拟器在 `lab_v0` 上重新校准，并以其真实计数作为核对 |
| NO-GO | $`W^{*}`$ < 2.0 % | 项目转为“基准 + 失效区域图 + ILP 出生、消亡与回写 + 先验证后执行 + W2G”；保留 M4a；不做第二个测试平台，除非修改章程使其成为主平台 |
| 硬件分支（独立） | §5 的 Lite 6 触发条件 (A) 或 (B)，基于 G0 的测量评估 | 评估升级到 Lite 6（§5） |
| 临时（独立） | 到第 8 天仍未测得 SO-101 误差 | 基于先验误差模型决策，标为临时结论，测得后重新决策 |

## <a name="10-roadmap-gates-and-publication-plan"></a>10. 路线图、关口与发表计划

本节内容均为计划：尚未举行任何关口评审，没有任何数据，也没有撰写任何论文。日期是以 2027-01-04（星期一）开始为前提的参考日期（“如果项目在 2027 年 1 月开始”），会随实际开始时间同步平移。只有 G0 可以在获得实验室场地之前进行。它需要 G0 套件：SO-101 从动臂和主动臂、装在支架上的 D405、装在三脚架上的 G 相机、V1 GT 相机、锚定板、旗标板和 GT ChArUco 标定板、4 个由带基准标记的人造果实构成的布局、一台带 USB 3 的笔记本电脑，以及首次运动时在场的第二个人（§17）。它不需要 GPU 工作站，因为 `v0_pilot` 的检测由人工点选。之后的每个甘特条都假定从 2027-01-18 起有实验台空间、V2 和 GPU 工作站。零件在第 1 天之前 2-3 周下单（估计）。人力约为一名全职研究者加上兼职标注者（估计）；每项任务都带有优先级（must：下一个关口所需；should：论文所需；could：最先被削减）。关口评审在星期一举行，并在 2 个工作日内形成书面备忘录。验收测试编号（M1-A3、M5-A1……）在 §6 中定义。

| 关口 | 参考日期 | 问题 | 退出标准（证据） | 失败路径 |
|---|---|---|---|---|
| G0 | 第 14 天 = 2027-01-17；评审 2027-01-18 | 仅靠几何是否已模糊到足以证明有必要引入 M4b？ | 应用预注册决策表的备忘录（§9）；SO-101 误差报告；含变体的 B3/B5 图；`v0_pilot`；标签 `g0/decision` | 按预注册判定 GO、GO-marginal、NO-GO-marginal 或 NO-GO；硬件分支；若到第 8 天仍未测得误差则做临时决策 |
| G1 | 2027-04-05 | 平台是否已完成测量、GT 是否可信、传播协方差是否已校准？ | M0 Full 验收；在 `lab_v0` 上达到 GT 目标（§7）；M1-A3、M2-A1、M2-A2、M3-A1 通过；冻结重点单元和 $`\mathcal{F}`$；标签 `prereg/v1-design`；记录 Lite 6 决策；对 NO-GO-marginal 重新决策 | GT 未达标：在 `lab_v1` 之前修复（最多 4 周，之后由 ADR 重新规划）；NIS 未达标：采用协方差膨胀规则，然后重新测试 |
| G2 | 2027-09-13 | 在 $`\mathcal{F}`$ 内，滑动窗口关联是否优于 B3 以及使用相同代价的逐帧匹配（B5p）？ | `lab_v1` 完成标注；M5-A1 至 M5-A6 通过；在测试评分之前打上 `prereg/v1-analysis`；P1 和 P2 按预注册执行（H2.1 为守门检验），报告 P3；M3-A2；M4a-A1 至 M4a-A3 以及 P4；M4b 终止规则（GO-marginal）或 M4b-A3（GO） | PUB2 的范围调整为诊断、ILP 簿记和 RQ6（ADR） |
| G3 | 2027-11-01 | 在有界的时间代价下，闭环是否更常摘到预期的实例？代码能否迁移到插板平台？ | M6-A1 至 M6-A7 在回放上通过；闭环安全评审；RQ5（P5）和 RQ6（P6、M6-A2 校准）的标准；守恒（M1-A6、M6-A4）；若已解锁则给出一张插板结果表；报告 RQ4 状态，但不构成阻塞 | 放弃闭环相关主张；保留离线 RQ6 |
| G4.1-G4.3 | ≈ 2027-08-31（PUB1），默认 2028 年 3 月初或作为延伸目标 ≈ 2027-11-12（PUB2），≈ 2028-04-03（PUB3） | 该投稿是否有证据支撑、可复现且合规？ | 论文的证据关口已通过；主张审计（每个数字都可追溯到一个打了标签的提交和一个数据集修订版本）；`DEVIATIONS.md` 完整；许可证和隐私扫描；数据表与模型卡片；匿名性与一稿多投检查；标签 `g4.N/submitted` | 发表计划表中的下一个会议或期刊 |

由于 PUB1 的截止日期早于 G3，G4 针对每篇论文各举行一次。

**按 G0 结论调整计划。** GO：按图执行，M4b 安排在 2027 年 5-6 月（最多 8 周），第二个测试平台在 PUB1 投稿后进行。GO-marginal：M4b 限时 ≤ 4 周，并在 G2 适用终止规则；第二个测试平台按图执行。NO-GO-marginal：暂不做 M4b；在 G1 用在 `lab_v0` 上重新校准的模拟器重新决策，若届时为 GO，则 M4b 于 2027-05-03 开始。NO-GO：不做 M4b，也不做第二个测试平台；PUB1 增加 ILP 出生、消亡与回写以及先验证后执行；W2G 在 G1 之后开始，并可能作为 A1 成为主线（§15）。硬件分支：在 WP1 内评估 Lite 6（估计 3.0-4.4k USD）；WP1 延长 2-4 周（估计），之后的每个甘特条随之平移。

```mermaid
gantt
  title DPT indicative plan for a start on 2027-01-04, all dates shift with the actual start
  dateFormat YYYY-MM-DD
  axisFormat %Y-%m
  section Platform and data
  订购零件 :p0, 2026-12-13, 22d
  WP0 G0 试点，无需实验室 :w0, 2027-01-04, 14d
  WP1 至 WP3 平台、台账、先验、腕部跟踪 :w1, 2027-01-18, 10w
  WP4 lab_v0 录制与 GT 验证 :w4a, 2027-03-01, 5w
  WP4 lab_v1 录制与标注 :w4c, 2027-04-12, 16w
  section Methods and papers
  WP5 M5 关联 :w5, 2027-03-01, 28w
  WP7 M4a，GO 之后做 M4b :w7a, 2027-04-05, 12w
  WP6 M6 回放，然后闭环 :w6, 2027-06-01, 22w
  WP8 PUB1 之后做插板平台，M8 延伸目标 :w8, 2027-09-06, 21w
  WP7 M7 W2G :w7c, 2027-11-01, 17w
  section Gates
  G0 :milestone, g0, 2027-01-18, 0d
  G1 :milestone, g1, 2027-04-05, 0d
  G4.1 PUB1 :milestone, g41, 2027-08-31, 0d
  G2 :milestone, g2, 2027-09-13, 0d
  G3 :milestone, g3, 2027-11-01, 0d
  G4.2 PUB2 默认 :milestone, g42, 2028-03-01, 0d
  G4.3 PUB3 :milestone, g43, 2028-04-03, 0d
```

关键路径（计划）：零件、G0、M0 Full 与 GT 装置、`lab_v0`、G1、`lab_v1` 录制与标注、`prereg/v1-analysis`、PUB1 与 G2、闭环、G3、PUB2。这条路径上没有余量。因此计划默认如下：PUB2 以 2028 年 3 月初截稿的会议为目标，2027 年 11 月的日期是延伸目标，仅在 G2 按时通过时采用；WS1 和 WS2 仅在对应关口按期通过后才撰写；在 G1 和 PUB1 之前各预留 2 周缓冲；任何关口延误超过 2 周，都会在下一个星期一的计划中触发削减顺序（§11）。最紧张的资源是 `lab_v1` 的机器人时间（估计 120-180 h，若增加到约 300 个序列则约 150-225 h）和标注（估计 100-150 h，两名标注者）。

### 发表计划

状态截至 2026-12-13。下文所有截止日期均未确认：标为“推断”的日期由上一届外推得到，每个截止日期都会在每次关口评审时到官方网站核实，然后再据此倒排计划。

| ID | 产出（计划） | 贡献 | 证据关口 | 目标会议/期刊 | 参考投稿时间 | 备选 |
|---|---|---|---|---|---|---|
| PUB1 | HandoffBench 与失效区域图 | C1、C2、C3；含 B1-B5 的 RQ1（在 NO-GO 下还包括 ILP 簿记和先验证后执行） | G1 以及已评分的 `lab_v1` 基线；G4.1 | RA-L，可选择在 ICRA 2028 上宣讲；RA-L 全年接收投稿，录用论文可在 270 天内于某个 RAS 会议上宣讲（据报道，待核实） | ≈ 2027-08-31 | 270 天窗口内的另一个 RAS 会议（待核实） |
| PUB2 | 方法 | C4、C6、C7；RQ2、RQ3、RQ5、RQ6；插板结果表 | G2，闭环主张另需 G3；G4.2 | 默认 ECCV 2028，延伸目标为 CVPR 2028；若闭环结果是重点则投 CoRL 2028 | 默认 2028 年 3 月初（ECCV，推断）；仅当 G2 按时通过时为 ≈ 2027-11-12（CVPR，推断） | 另外两个会议；RA-L |
| PUB3 | W2G 论文 | C5；RQ4 | RQ4 判据；G4.3 | RA-L 或 WACV 2029（第 1 轮 ≈ 2028 年 6 月下旬至 7 月，推断） | ≈ 2028-04-03 | WACV 2029；在 NO-GO 下，A1 可以投 WACV 2028 第 2 轮（≈ 2027 年 8 月下旬至 9 月，推断） |
| WS1 | 研讨会：G0 图与 SO-101 实测误差 | C3 的预览 | G0 | ICRA 2027 研讨会（待核实） | ≈ 2027 年 3-4 月 | RSS 2027 研讨会（待核实） |
| WS2 | 研讨会：HandoffBench v0 与该图 | C1、C3 的预览 | G1 | CVPR 2027 上的农业视觉研讨会（若举办；待核实） | ≈ 2027 年 4 月 | IROS 或 ICCV 2027 研讨会（待核实） |
| PUB4 | 可选期刊论文：田间迁移与插板平台通用性 | C1、C3、C6 的扩展 | PUB2 之后 | 一本农业工程期刊 | 2028 年或之后 | 无 |

规则：2027 年最多两篇研讨会论文，尽可能选择非存档形式，每篇都基于已通过关口的证据，并在核查主要会议的一稿多投规则之后提交；双盲投稿不提及也不链接本仓库；基准测试集 GT 在 PUB1 被接收之前保持保密。

## <a name="11-work-breakdown"></a>11. 工作分解

所有工作包均为计划，尚未开始。下面的每项任务都将对应一个 GitHub issue。

| WP | 名称 | 模块与数据 | 关口 | 依赖 | 时间窗口（参考） |
|---|---|---|---|---|---|
| WP0 | G0 试点 | 模拟器、B3、B5、B5p、M0 G0-lite、`v0_pilot` | G0 | 零件 | 2027-01-03 至 01-18 |
| WP1 | 实验台与平台 | M0.1-M0.8 Full、GT 装置 | G1 | WP0、实验室场地 | 2027-01-18 至 02-28 |
| WP2 | 台账与投影先验 | M1、M2、`dpt.core` | G1 | WP1 | 2027-01-25 至 03-21 |
| WP3 | 腕部跟踪 | M3、B7、B11 | G1、G2 | WP1、WP2 | 2027-02-08 至 03-28 |
| WP4 | HandoffBench 与 GT | `lab_v0`、`lab_v1`、`synthetic_v1`、`field_v1`、指标、基线回放 | G1、G2、G4.1 | WP0、WP1 | 2027-02-01 至 08-02 |
| WP5 | 全局关联 | M5、B5、B9、B12 | G2 | WP2-WP4 | 2027-03-01 至 09-13 |
| WP6 | 决策与闭环 | M6、回写、RQ5、RQ6 | G3 | WP1、WP4、WP5 | 2027-06-01 至 11-01 |
| WP7 | 学习型组件与 W2G | M4a、M4b（GO 或 GO-marginal 之后）、M7 | G2、G4.3 | WP2-WP4、G0 结论 | 2027-04-05 至 2028-02-27 |
| WP8 | 第二个测试平台、在线标定 | 插板、`plate_v1`、M8（延伸目标） | G3 | GO 或 GO-marginal、PUB1 已投稿 | 2027-09-06 至 2028-01-31 |
| WP9 | 论文、发布、抢发检查（scoop checks） | PUB1-PUB3、WS1-WS2、发布 | G4 | G0-G3 | 整个项目期间 |

**Issue 约定。** 每个 WP 一个跟踪 issue（`WPn: <title>`），每个条目一个任务 issue（`[WPn.m] <task>`）。标签：`wp:n`、`module:Mx`、`gate:Gy`、`type:`（task、experiment、data、adr、bug、docs、safety）、`priority:must`、`priority:should`、`priority:could`、`status:blocked`。每个关口一个里程碑（G0、G1、G2、G3、G4.1、G4.2、G4.3）。WP 完成定义中的验收测试以复选框形式复制到 issue 中；issue 只能通过已合并的 PR 或关口备忘录关闭。时间紧张时的削减顺序：could 优先级的基线（B6、B8-B10、B12），然后是 M8，然后是田间采集。

<details>
<summary>各工作包的任务与完成定义</summary>

| WP | 任务（优先级） | 完成定义 |
|---|---|---|
| WP0 | WP0.1 订购 SO-101 套件、相机（G、W 和 V1 GT 相机）、ChArUco 标定板、PCIe USB 3 卡、人造果实（must）；WP0.2 打标签 `prereg/g0`（must）；WP0.3 含 B3、B5、B5p 及健全性测试的模拟器；使用真实支架时每个布局位置的 IK 可行预位姿，以及腕部视角可达的方位角和仰角分布范围（must）；WP0.4 组装 SO-101，首次运动前完成 M0.8 lite 检查清单（must）；WP0.5 M0.1-M0.5 G0-lite（must）；WP0.6 M0.7 lite 录制器，仅输出附属文件；LeRobot 副本在 WP1 中生成（must）；WP0.7 M0.6 lite 包络，可推迟到 WP1（should）；WP0.8 DROID 检查（could）；WP0.9 布局与 V1 勘测（must）；WP0.10 20 次接近（must）；WP0.11 回放、NIS 与膨胀、最终图（must）；WP0.12 备忘录 `docs/gates/G0.md`、视频、幻灯片、标签 `g0/decision`（must） | 备忘录写明结论、稳健性判断和硬件分支检查；模拟器健全性测试在 CI 中通过；与 `prereg/g0` 的偏离记入 `DEVIATIONS.md` |
| WP1 | WP1.1 搭建实验台、30 分钟工作周期负载测试、下垂检查、实验台 YAML（must）；WP1.2 内参决策、深度噪声模型（must）；WP1.3 带 ≥ 500 次自助法重采样的联合 BA（must）；WP1.4 计时实验 a-f、漂移（must）；WP1.5 由约 200 个位姿得到 FK 误差、层级选择、Lite 6 ADR（must）；WP1.6 包络（should）；WP1.7 录制器与数据集卡片草稿（must）；WP1.8 完整安全评审、急停和看门狗测试（must）；WP1.9 含 V1、V2、标记板 P 的 GT 装置（must）；WP1.10 MuJoCo 空跑测试框架（should）；WP1.11 并发 GPU 冒烟测试，M1-A7 和 M3-A6 同时运行（must） | M0 Full 一栏全部通过；G、W 和 V2 的 GT 时间 ≤ 2 ms（95 % CI 半宽）；腕部 GT 位姿与交叉核对的差异在 0.7 mm 和 0.1 deg 以内，或已测量并报告 $`\Sigma_{\mathrm{GT}}`$（§7）；10 个测试回合上的录制完整性；记录 Lite 6 触发情况；GPU 冒烟测试在 §4 的预算内 |
| WP2 | WP2.1 `dpt.core` 的 SE(3)、坐标系、记录、时间基准（must）；WP2.2 M1 检测器、掩膜、掩膜到高斯的转换（must）；WP2.3 带状态转移测试的状态机（must）；WP2.4 基于 CPU 光线投射的机械臂遮挡门控（must）；WP2.5 守恒计数器（should）；WP2.6 M2 投影与 $`S_i`$，雅可比在 CI 中检查（must）；WP2.7 门限、$`p^{\mathrm{vis}}`$、代价（must）；WP2.8 UT 切换（should）；WP2.9 NEES 与 NIS 脚本（must） | M1-A1 至 M1-A7 和 M2-A1 至 M2-A6 已运行并报告；M1-A3、M2-A1、M2-A2 在 G1 通过 |
| WP3 | WP3.1 W 检测器加门控的 SAM 2.1（must）；WP3.2 基于 FK 的自运动预测（must）；WP3.3 轨迹片段切分规则（must）；WP3.4 `predict_blur()` 和 `parallax()`（should）；WP3.5 仅腕部 3D、近距离校正（should）；WP3.6 运行时间与回退阶梯（must，在 WP6.8 之前）；WP3.7 B7 和 B11（could） | G1 需要 M3-A1；G2 需要 M3-A2 至 M3-A6 |
| WP4 | WP4.1 带基准标记的果实与夹具偏移（must）；WP4.2 GT 流水线（must）；WP4.3 标注协议、双重标注（must）；WP4.4 `lab_v0`（must）；WP4.5 GT 验证、UV 关口决策（must）；WP4.6 冻结 $`\mathcal{F}`$，打标签 `prereg/v1-design`（must）；WP4.7 `lab_v1`（must）；WP4.8 `synthetic_v1`（should）；WP4.9 获得许可并经隐私过滤的 `field_v1`（could）；WP4.10 TrackEval 中的指标、评分 CLI、校验器（must）；WP4.11 基线回放：B3、B5、B5p（must），B1、B2a、B2b、B4（should），其余（could）；WP4.12 打标签 `prereg/v1-analysis`（must）；WP4.13 数据表、数据划分、保留测试 GT（must） | 达到 §7 的 GT 目标；每个回合都通过模式校验；来自 ≥ 20 个布局、位于 $`\mathcal{F}`$ 中的 ≥ 1,400 个配对评分事件；指标单元测试在玩具算例和 TrackEval 参考输出上通过 |
| WP5 | WP5.1 第一阶段（must）；WP5.2 带 AC1-AC6 和撤销的第二阶段 ILP（must）；WP5.3 求解器封装，先用 HiGHS，CP-SAT 作备选（must）；WP5.4 锁定策略、确定性回放（must）；WP5.5 用于 $`p_{\mathrm{wrong}}`$ 的最小边际（must）；WP5.6 B5 和 B5p（must），B9（should），B12（could）；WP5.7 工况测试、仅用验证集调参（must） | M5-A1 至 M5-A6 通过；P1 和 P2 严格按预注册评估 |
| WP6 | WP6.1 目标滤波器、重捕获（must）；WP6.2 按 M6-A2 在 `synthetic_v1` 加上合并的交叉拟合真实事件上校准 $`p_{\mathrm{wrong}}`$（must）；WP6.3 $`C_{\mathrm{harm}}`$ 与实测的 $`c_{\mathrm{look}}`$（must）；WP6.4 观察位姿选择（should）；WP6.5 回写 WB1-WB5（must）；WP6.6 以单元测试实现安全不变量（must）；WP6.7 离线 RC 回放（must）；WP6.8 闭环运行（must） | M6-A1 至 M6-A7 通过；RQ5 和 RQ6 的标准按预注册评估；报告 M1-A6 和 M6-A4 |
| WP7 | WP7.1 带 σ 缩放的 M4a，估计 ≤ 2 GPU 小时（must）；WP7.2 M4a-A1 至 M4a-A3 以及 P4（must）；WP7.3 GO 或 GO-marginal 之后的 M4b，估计 ≤ 4 GPU 小时（should）；WP7.4 终止规则（should）；WP7.5 M7 扫描（should）；WP7.6 RQ4 预算（should）；WP7.7 按许可证分离的检查点（must） | G2 时 M4a-A1 至 M4a-A3；若构建了 M4b，则 M4b-A1 至 M4b-A3；RQ4 判据 |
| WP8 | WP8.1 插板设计，仅在 GO 或 GO-marginal 之后（should）；WP8.2 G0 检查的插板版本（should）；WP8.3 PUB1 投稿后的 `plate_v1`（should）；WP8.4 一张表（should）；WP8.5 M8（could） | `plate_v1` 达到 `lab_v1` 的 GT 目标；G3 时恰好一张插板结果表，PUB1 投稿前没有 |
| WP9 | WP9.1 最多两篇研讨会论文（could）；WP9.2 PUB1（must）；WP9.3 带 DOI、数据表和校验和的基准发布（must）；WP9.4 PUB2（must）；WP9.5 PUB3（should）；WP9.6 带 `CITATION.cff`、模型卡片和复现脚本的代码发布（must）；WP9.7 每月在 `docs/scoop-log.md` 中做抢发检查（must）；WP9.8 PUB1 被接收后发布测试 GT（should）；WP9.9 每次推送到公开分支前的推送前检查：任何被跟踪的文件都不得提及论文作者以外的个人或实验室，也不得包含个人数据；不合规的文件先删除或修改，但本 README 之前已推送的文件交由所有者处理；是否重写历史由所有者决定（ADR-007）（must） | 每篇论文都通过 G4 检查清单 |

</details>

## <a name="12-repository-layout-and-engineering-conventions"></a>12. 仓库结构与工程约定

以下内容大部分仍为计划。截至 2026-12-15 已存在、不依赖硬件、只在合成数据或模拟设备上测试过的有：`pyproject.toml` 和 `uv.lock`；`CHANGELOG.md` 和 `DEVIATIONS.md`；`dpt/core/`（SE(3)、相机、统计、URDF 正向运动学）；`dpt/prior/`（M2，一阶）；`dpt/assoc/`（M5 第一阶段）；`dpt/platform/`（SO-101 运动学与可达性研究、联合 BA、采集层、旁路文件记录器）；`dpt/cli/`（`python -m dpt.cli.record`）；`sim/g0/`；`tests/`；`hardware/so101/`（锁定版本的 URDF、名义 D405 支架）和 `hardware/bom_g0.csv`；以及 `docs/gates/`、`docs/prereg/`、`docs/safety/`。目前还没有 LICENSE、CI 或 `.github/`。录制的数据从不放入 git：原始录制存放在本地的 `dpt-data/` 根目录（§5），发布版本存放在 Hugging Face Hub 和 Zenodo（§7）。

```text
multiple-camera/   README.md, LICENSE (Apache-2.0, proposed), LICENSE-DATA.md (CC BY 4.0, proposed), CITATION.cff,
                   CHANGELOG.md, CONTRIBUTING.md, DEVIATIONS.md, pyproject.toml, uv.lock, .github/ (CI, issue and PR templates)
  dpt/             core/ platform/ (M0) ledger/ (M1) prior/ (M2) wrist/ (M3) learned/ (M4) assoc/ (M5) decision/ (M6)
                   w2g/ (M7) online_calib/ (M8) runtime/ (one module per process) cli/ (dpt-record, dpt-replay, dpt-eval)
  sim/             g0/ (numpy G0 simulator), helios/ (synthetic_v1), mujoco/ (SO-101 dry runs)
  bench/           handoffbench/ (loaders, validators, manifests), metrics/ (TrackEval extension), baselines/ (b01 to b12), scoring/
  experiments/     conf/ (Hydra configs per RQ and ablation), rq1/ ... rq6/ (outputs not committed)
  hardware/ tests/ tools/ docs/    bom.csv, CAD, rig and board files; unit, property, synthetic_e2e, manual hardware tests;
                   scoop, licence and privacy checks; adr/, gates/, prereg/, datasheet/, model_cards/, safety/, scoop-log.md
```

<details>
<summary>工程约定（运行时、技术栈、风格、配置、坐标系、数据版本管理、提交）</summary>

| 主题 | 约定（计划） |
|---|---|
| 运行时（ADR-025） | Python 3.12 或更新版本（LeRobot 0.7.x 的要求，见 [pyproject](https://github.com/huggingface/lerobot/blob/main/pyproject.toml)）；v0 不使用 ROS 2，若规划需要禁入框之外的碰撞检查、实验台变为多主机，或必须复用某个 ROS 2 技术栈，则重新考虑；`core` 始终是与 ROS 无关的库 |
| 技术栈 | [LeRobot](https://github.com/huggingface/lerobot)（固定提交）仅用于机械臂 I/O、遥操作和数据集写入；基于 pyrealsense2 和 pyorbbecsdk2 自建采集层，因为 LeRobot 的 RealSense 类在后处理之后才用 `perf_counter()` 给帧打时间戳，且不读取 SDK 元数据或深度尺度（[源码](https://github.com/huggingface/lerobot/blob/main/src/lerobot/cameras/realsense/camera_realsense.py)）；UVC 使用 V4L2；[placo](https://github.com/Rhoban/placo) 负责 IK，[ikpy](https://github.com/Phylliade/ikpy) 用作 FK 交叉核对；OpenCV calib3d 加上基于 `scipy.optimize.least_squares` 的自研 BA；共享内存环形缓冲区和 pyzmq；MuJoCo 空跑；rerun 可视化 |
| 环境与风格 | 使用 [uv](https://github.com/astral-sh/uv) 并提交锁文件；可选依赖组 `realsense`、`orbbec`、`gpu`、`sim`、`agpl`（从不包含在默认安装中）；通过 [pre-commit](https://github.com/pre-commit/pre-commit) 运行 [ruff](https://github.com/astral-sh/ruff)；对 `core`、`prior`、`assoc`、`decision` 启用 [pyright](https://github.com/microsoft/pyright) 严格模式 |
| 配置与实验跟踪 | [Hydra](https://github.com/facebookresearch/hydra) dataclass 模式；[MLflow](https://github.com/mlflow/mlflow) 文件存储，记录提交、锁文件哈希、解析后的配置、数据集修订版本和随机种子；`core` 可确定性回放 |
| 坐标系与单位 | `T_a_b` 把坐标系 b 映射到坐标系 a；变量 `T_G_W`、`Sigma_X`；SI 单位（m、rad、s；int64 ns）；位姿用 4x4 行主序 float64 表示，文件中不使用欧拉角；深度为 16 位设备原始单位加上 `depth_scale_m`（ADR-031） |
| 数据版本管理 | Hub 数据集修订版本加上已提交的 sha256 清单；仅当本地原始录制需要时才使用 [DVC](https://github.com/iterative/dvc) |
| 提交与 PR | 按模块或 WP 划定作用域的 [Conventional Commits](https://www.conventionalcommits.org/en/v1.0.0/)（`feat(m5): add retraction variable`）；分支 `wpN/short-topic`；PR 列出对应 issue、涉及的验收测试、测试证据、对数据或许可证的影响以及 ADR 链接；合并需要 CI 全绿和一次评审（单人维护时使用检查清单加 24 h 冷静期） |

</details>

**测试。** 在 CI 中：数学单元测试（M2-A1 雅可比、SE(3) 往返变换、χ² 区间表、协方差传播与蒙特卡洛的对比）、逻辑测试（M1 状态转移、M5-A1、M5-A2、M6-A3、守恒计数器）、基于性质的不变量测试（随机窗口上的 AC1-AC6；回写从不静默丢失果实）、一个贯穿 M1-M6 和各指标、期望数值固定的合成端到端回合、G0 模拟器健全性测试，以及对照手工计算的玩具算例和 TrackEval 参考输出的指标检查。在工作站上：GPU 冒烟测试和运行时间预算（M1-A7、M2-A6、M3-A6、M5-A5、M6-A5，日志附在 PR 上），以及记录在 `docs/safety/` 中的人工硬件检查。

**CI。** 每个 PR 都运行 GitHub Actions，仅用 CPU（`lint`、`types`、`unit`、`synthetic-e2e`），耗时 10 分钟以内。本公开仓库不使用自托管运行器，这遵循 GitHub 的[指南](https://github.com/github/docs/blob/main/data/reusables/actions/self-hosted-runner-security.md)：fork 可以通过拉取请求在其上运行代码。每月一个定时任务运行许可证检查，并开启抢发检查 issue。

**版本。** 代码：SemVer 标签 `vX.Y.Z`，PUB1 之前为 0.x。HandoffBench：`hb-vMAJOR.MINOR.PATCH`，同步为 Hub 修订版本（测试 GT、数据划分或指标定义变化时升 MAJOR；增加序列时升 MINOR；不改变分数的勘误升 PATCH）；每个分数都注明基准和指标代码的版本。预测文件带有 `schema_version`。预注册标签从不移动；关口标签为 `gN/decision` 和 `g4.N/submitted`。

## <a name="13-budget-and-bill-of-materials"></a>13. 预算与物料清单

尚未购买任何物品。只有 SO-101 零件总价经过核实，来自[官方物料清单（BOM）](https://github.com/TheRobotStudio/SO-ARM100)；其他所有价格均为估计值（标为“估计”），来自供应商商品页或搜索摘要，并且会变化。

| 最低配置项目 | 数量 | USD | 状态 |
|---|---|---|---|
| SO-101 从动臂和主动臂零件（12 个 STS3215 舵机、2 块驱动板、线缆、2 个电源、夹钳、螺丝刀）；仅从动臂：121.94 | 1 套 | 229.88 | 已核实 |
| 3D 打印（耗材或打印服务） | 1 | 50-100 | 估计 |
| RealSense D405（W） | 1 | 约 270 | 估计 |
| RealSense D435i 或 Orbbec Gemini 336（G） | 1 | 230-400 | 估计 |
| 32x32 UVC 模组（W 备选）和 1 MP 全局快门 UVC 模组，OV9782 级别（快门对比） | 2 | 108-140 | 估计 |
| 带独立控制器的 PCIe USB 3 卡；≤ 2 m 的高柔性 USB-C 3.x 腕部线缆（或有源线缆），在每个关节处留出维护余量环，并配应力消除件和线夹 | 1 套 | 70-120 | 估计 |
| G 用的三脚架或 4040 型材框架；3 块刚性 ChArUco 标定板（锚定板、旗标板、GT 标定板） | 1 套 | 110-230 | 估计 |
| 模拟植株和盆栽草莓；无频闪 LED 面板 | 1 套 | 140-280 | 估计 |
| 急停按钮、接触器或继电器、微控制器和 LED | 1 套 | 30-60 | 估计 |
| GT 相机 V1（1080p）和 V2（顶部，优先全局快门）、支架、标记板 P | 2 | 150-450 | 估计 |
| 2 个备用 STS3215 7.4 V 舵机 | 2 | 27.78 | 估计（2 x 13.89，官方 BOM 中的单价） |
| 备份盘 ≥ 8 TB | 1 | 150-250 | 估计 |
| GPU 工作站 | 1 | 不计入 | 假定已有（型号待确认） |
| **合计** | | **约 1,570-2,560** | 估计 |

加上 GT 相机、备件和备份后，最低配置超出了 1.8k USD 的指导额度；G 相机、V2 的快门类型和标定板基材是主要的调节手段。标注（100-150 h，估计，§10）不包括在内；是否付费是一个待定问题（§19）。

**升级配置**（均为估计）：UFactory Lite 6，3,000-4,400，仅当 Lite 6 触发条件满足时购买（§5，ADR-029；供应商和经销商报价未核实）；6 x STS3215 12 V 舵机和一个 12 V 5 A 电源，100-150，用于负载或下垂测试失败的情况；一个备用 D405，约 270；第二台静态或 GT 相机，230-400；精密 ChArUco 标定板（玻璃或铝复合材料），150-300，用于标定因标定板平整度而失败的情况；一套田间套件（三脚架、杆式支架、电池、耐用标定板、收纳箱），100-200，用于可选的田间子集。

供货说明：RealSense 于 2025 年 7 月从 Intel 分拆，2026 年 9 月宣布被 Cognex 收购（[Wikipedia](https://en.wikipedia.org/wiki/RealSense)），因此尽早购买 D405，并保留 Gemini 336 作为 G 的替代（ADR-026）。librealsense 现在位于 [realsenseai 组织](https://github.com/realsenseai/librealsense)之下；SDK 版本在锁文件中固定。

## <a name="14-risks-and-mitigations"></a>14. 风险与缓解措施

可能性（L）和影响（I）分为低、中、高（估计）。风险登记表每月以及在每个关口复审；触发条件被触发的风险须在一周内开一个 `type:adr` issue。运行时失效模式另列为 FM1-FM11（§6）。

| ID | 风险 | L / I | 早期信号或触发条件 | 缓解措施 | WP |
|---|---|---|---|---|---|
| R1 | 几何已饱和：B3/B5 近乎完美，不存在值得引入学习型匹配器的失效区域 | 中 / 高 | G0 时 $`W^{*}`$ < 2.0 %；16 次真实接近中 0 次错认孪生果，且 NIS 在区间内 | 预注册的 NO-GO 路径保留可发表的核心：基准、失效图（C3）、ILP 簿记、先验证后执行、W2G | WP0、WP9 |
| R2 | 有害孪生果占比太低，使 RQ6 意义不大 | 中 / 中 | G0 时很少有人为布置的有害邻果被混淆；`field_v1` 中出现率低 | 测量而非假定；WTR_harm 与 WTR_benign 始终分开；按田间加权报告；台账损坏仍然评分 | WP4、WP6 |
| R3 | SO-101 的 FK 误差或回差过大 | 中 / 高 | §5 的 Lite 6 触发条件：(A) $`\eta_{FK} \ge 0.5`$ 且 FK r95 ≥ $`0.4\,d_{\min}`$，或 (B) 使用神谕 ID 时接触误差 > 10 mm | 先采取缓解措施，采用分层 FK 模型，然后经 ADR 决定换用 Lite 6（估计 3.0-4.4k USD） | WP1 |
| R4 | D405 供货或 SDK 支持发生变化 | 中 / 中 | 交货期 > 3 周、下架、SDK 发布停滞 | 尽早下单；自建采集层并封装在统一接口之后；固定 SDK 版本；Gemini 336（G）和 UVC（W）作为备选 | WP0、WP1 |
| R5 | 腕部模糊与近距离深度缺失 | 高 / 中 | 召回率或掩膜 IoU 随速度下降；D405 在最小量程附近出现空洞 | 由实测包络确定速度规划；模糊评分对 M3 做门控；全局快门对比；缓慢的最终接近 | WP1、WP3 |
| R6 | GT 泄漏，或 GT 依赖 FK | 中 / 高 | 标记被修复后准确率下降；GT 位姿误差与 FK 残差相关 | 来自 V1 和 V2、不依赖 FK 的 GT；图像修复并发布修复掩膜；UV 关口；泄漏审计 | WP4 |
| R7 | 人造果实不够逼真 | 中 / 中 | 在模拟植株上训练的检测器在盆栽植株上失效；NIS 因模拟植株而异 | `lab_v1` 中包含盆栽草莓；`field_v1` 作为分布外（OOD）测试；按模拟植株类型报告结果 | WP4 |
| R8 | 被同期工作抢先发表 | 中 / 高 | 月度检查发现带运动学先验的固定相机到腕部相机交接，或有害调换风险指标 | 发现任何重叠后一周内写 ADR；在基准、不依赖 FK 的 GT 和有害调换风险上形成差异；提前发表研讨会版本 | WP9 |
| R9 | 农业不被接受为主要测试平台（章程变更） | 中 / 中 | 章程决定 | 插板平台成为主平台，使用相同的实验台和代码；外科手术变体仅在 §15 所述条件下进行 | WP8 |
| R10 | 算力不足 | 中 / 中 | 腕部周期 > 66 ms；渲染缓慢；求解器 P95 > 50 ms | 带回退阶梯的 GPU 预算；为求解器预留 CPU；缩小 `synthetic_v1`；训练限时 | WP3、WP5、WP7 |
| R11 | 预算紧张 | 中 / 中 | 报价高于最低配置 | 最低配置约 1.6-2.6k USD（估计，§13），超出 1.8k USD 的指导额度；G 相机、V2 和标定板基材是调节手段；没有任何步骤依赖资助；分阶段采购；Lite 6 只在触发时购买 | WP0、WP1 |
| R12 | 田间准入与季节性 | 中 / 低 | 到 2027 年 4 月仍未获得书面许可 | 田间子集为可选且不在关键路径上；模拟植株全年可用；`field_v1` 可推迟到 2028 年 | WP4 |
| R13 | 精力不足，被第二个测试平台分散 | 高 / 高 | 连续两周落后于计划；PUB1 之前就开展插板工作 | 插板仅在 GO 或 GO-marginal 之后且 PUB1 之后进行，只出一张表；按 must / should / could 顺序削减；B6-B12 可推迟到 PUB2 | 全部 |
| R14 | 标注能力 | 中 / 中 | `lab_v0` 上 κ < 0.90；积压 > 2 周 | 渲染掩膜提议；在 `lab_v1` 之前加入第二名标注者；双重标注的任何削减都记入 `DEVIATIONS.md` | WP4 |
| R15 | `lab_v1` 功效不足 | 中 / 高 | 预计 $`\mathcal{F}`$ 中配对评分事件 < 1,400；每个序列的事件少于计划；$`\mathcal{F}`$ 中的 WTR < 2.5 % | 先增加重点序列（总数最多约 300 个序列，估计）；终止规则的合成数据退路；报告 CI 和联合功效，而不只是 p 值 | WP4 |
| R16 | 默认配置受许可证污染 | 低 / 高 | 扫描发现 AGPL 导入，或默认检查点中含非商用数据 | 宽松许可的默认技术栈；AGPL 仅在单独进程中运行；非商用检查点单独存放；每次 G4 都扫描 | WP7、WP9 |
| R17 | 公开仓库卫生 | 高 / 中 | 文件树或其历史中存在个人数据或不合规文档 | 每次推送前进行推送前检查（WP9.9）；修改或删除不合规文件；对于本 README 之前已推送的文件，是否删除以及是否重写历史由所有者决定（ADR-007） | WP9 |
| R18 | 安全事故：夹伤、碰撞或损坏 | 低 / 高 | 险情日志条目；看门狗触发 | 速度限制、急停接触器、200 ms 看门狗、MuJoCo 空跑、首次运行时两人在场（§17） | WP1、WP6 |
| R19 | 零件到货延迟，G0 推迟 | 中 / 中 | 到第 1 天零件仍未送达 | 尽早下单；G0 整体平移；临时决策规则 | WP0 |
| R20 | 数据集托管的限制或成本 | 低 / 中 | Hub 或 Zenodo 对 1.2-4.2 TB（估计）的限制 | 在 `lab_v0` 之前检查限制；Zenodo 存放标注、标定以及固定到某个 Hub 修订版本的清单 | WP9 |
| R21 | 数据丢失或磁盘写满 | 低 / 高 | 剩余空间 < 20 %；最近一次经验证的备份早于 24 h 前 | 每晚做经验证的备份；剩余空间低于 200 GB 时录制器拒绝启动 | WP1、WP4 |

## <a name="15-alternatives-and-pivots"></a>15. 备选方案与转向

一项内部的、AI 辅助的场景比较（2026 年 12 月；由 LLM 智能体提出方案、对抗性验证者核查，并采用三个 LLM 评判视角；并非外部评审或人工评审）考察了是否有其他应用比果实采收更适合这一思路。结论：采收仍是主线（中等置信度）。

<details>
<summary>场景比较表</summary>

| 场景 | 相机 | 结论 | 主要理由 |
|---|---|---|---|
| 果实采收（草莓、成串番茄） | 固定 + 腕部 | **选定** | 唯一有定量证据表明近距离第二台相机确有作用的候选；本身就是机器人问题；可在模拟植株上全年进行，关键路径上不依赖合作方或伦理审批；被抢发风险最低。注意：现有证据表明的是第二台相机有助于到达目标，而不是身份问题构成瓶颈 |
| 手术缝针台账 | 手术室相机 + 机器人持握的内窥镜 | 有条件的转向 | 利害更高，但视角不重叠，因此 FK 交接无法迁移；用手术室相机检测缝针尚未得到验证；需要外科合作方和伦理审批；一个关于基于相机监测手术中物品流转的专利族削弱了新颖性（仅在搜索摘要中见到，未核实） |
| 装配：“哪颗螺丝已拧好” | 第一人称 + 固定 + 腕部 | 第二个测试平台或转向 | 多相机必要性评为低：一个三视角模块在检测未正确紧固的螺丝方面已优于单视角检测（[2509.23815](https://arxiv.org/abs/2509.23815)）；装配状态已可从视频建模（[OCWM](https://arxiv.org/abs/2612.10137)） |
| 实验室样本保管；消毒供应器械托盘；皮肤科近距离成像 | 固定 + 腕部；全身成像 + 机器人 | 未选 | 标签和槽位簿记已经解决了样本身份问题，且已有固定 + 腕部的物体记忆系统（[GraphGit](https://arxiv.org/abs/2612.13192)）；一个机器人托盘系统已报告很高的感知准确率（[2602.01679](https://arxiv.org/abs/2602.01679)）；一个多机器人扫描仪已能为每颗痣规划相机（[2609.10169](https://arxiv.org/abs/2609.10169)），且患者数据需要伦理审批 |
| 显微成像；脊柱手术节段错误；仓库拣选 | 多种 | 放弃或未深入评估 | 显微成像已使用一台装在电动载物台上的显微镜，其开放问题是何时、何处成像（[2512.14930](https://arxiv.org/abs/2512.14930)），而不是跨视角身份；脊柱手术节段错误未深入评估（没有经核实的错误数据）；相同物品的调换通常无害，且 [ARMBench](https://arxiv.org/abs/2303.16382) 已涵盖识别问题 |

</details>

**转向规则。**

- **主测试平台不再是农业**（章程决定）：3D 打印的夹子或图钉插板成为主平台，使用相同的实验台和代码，并在其上重新运行 G0 逻辑（间距扮演孪生果间距的角色，$`D`$ 决定全局深度噪声）。
- **手术缝针台账变体**：只有在以下三点同时成立时才进行：项目改投医学影像类会议或期刊；有外科合作方承诺参与；其自身的 2 周试点通过（端口视角下的缝针事件召回率 ≥ 80 %，且内窥镜 + 人工计数基线对人为设置的遗失误判 ≥ 25-30 %）。不建议并行开展：那是一个不同的跟踪问题。
- **第二个测试平台**：仅在 GO 或 GO-marginal 之后；其目的是证明通用性，而不是提供动机；PUB1 投稿前不出插板结果表，到 G3 时恰好一张。
- **G0 NO-GO**：项目以“基准 + 失效区域图 + ILP 簿记 + 先验证后执行 + W2G”的形式继续；若选择以计算机视觉为主的论文，A1 自然成为第一篇论文。

**插板测试平台（计划）。** 在一块竖直的 3D 打印洞洞板（估计）上安放 20-40 个相同的夹子或图钉，间距为头部直径的 1.0、1.5 和 2.0 倍；隐藏属性为 SEATED、UNSEATED 或 LOCKED，由一条指示带显示，G 以其倾斜视角能看到该指示带，而腕部只能看到完全相同的头部（将由一次试点验证）；伤害是对处于 SEATED 或 LOCKED 状态的插钉执行动作，或碰掉邻近插钉；事件包括拔出、插入、按压和被碰松。插板后方的 V1 读取孔位索引标记（身份即孔位，因此重新插入的插钉是一个新实例）以及插钉的突出量；CAD 孔位加上插板框架上的一块标定板给出 3D；预计不存在标记泄漏。实验台、代码（M0-M6）、指标、数据模式和统计方法保持不变。唯一计划的表：`plate_v1`，约 40 个序列 x 8 个事件，覆盖间距（3）x $`D`$（0.6、1.5 m）x 速度（2）= 12 个单元；B3、B5、B11、我们的方法和神谕；HS@1、分项 WTR、RAL、LS；估计值附按插板配置聚类的 CI，不引入新的确证性假设。

<details>
<summary>早期备选方案 A1-A3</summary>

| ID | 早期备选方案 | 核心思路 | 何时选择 | 主要风险 |
|---|---|---|---|---|
| A1 | “Two Eyes, One Label” | 以 W2G 为主的计算机视觉论文：机械臂扫视让腕部相机为固定相机标注部分可见的果实，并附带传播的不确定性和主动标注队列 | 选择以计算机视觉为主的标注效率论文、机器人硬件受限，或 G0 = NO-GO | 新颖性一般（跨视角伪标签已是成熟方法）；上限为研讨会论文或快报级别 |
| A2 | “ArmPass” | 带固定相机的苹果结果墙：实测的腕部包络、机械臂经过时保持固定相机轨迹存活、最终接近阶段的腕部视觉伺服 | 有果园合作方并能接触到苹果，或希望写一篇带循环时间数据的系统论文 | 机械臂掩膜已有先例；任何循环时间节省都必须实测；受季节和合作方制约 |
| A3 | “Glance, Peek, Pick” | 成簇作物：台账加上对隐藏果实的生成式信念，决定腕部在采摘前应往哪里窥视 | HandoffBench 建成后的第 2 年工作 | 第 1 年可行性低；收益可能有限 |

</details>

早先已否决：预测风或接触作用下的果实运动（对多相机的需求弱），以及作为独立系统、用于连续苹果采收的运动学门控固定 + 腕部融合（新颖性低；其可测量的部分保留在 A2 中）。

## <a name="16-related-work-and-positioning"></a>16. 相关工作与定位

| 工作 | 做了什么 | 与 DPT 的区别 | 在本项目中的角色 |
|---|---|---|---|
| [Robofruit](https://arxiv.org/abs/2301.03947) | 带共同安装相机的草莓采摘头；把选定目标投影到其他相机中，并在运动过程中保持这一单一关联 | DPT 有一台静态相机和一台由运动学确定位姿的移动相机、大量外观相似的实例、出生、消亡、重捕获以及多次采摘的台账 | B3 |
| [HarvestPoint-ACT](https://arxiv.org/abs/2608.18446)（2026） | 仅腕部 D405 加 ACT 策略；保守的掩膜重叠 + 3D 距离规则；保留最后一个采收点作为过时坐标；每次尝试后重新排序 | 无固定相机，无跨视角身份 | B4、B2b |
| [Detect2Grasp](https://arxiv.org/abs/2501.19395)（2025） | 云台上的全局 D435i 加上 Lite 6 手指之间的小型相机；伺服到最居中的检测 | 身份是隐式的；其所述的未来工作（基座与末端相机结合）正是 DPT 的设定 | B1；动机 |
| [Seol 2026](https://arxiv.org/abs/2611.07293) | 全局 RGB-D 用于确定采收顺序，末端执行器相机用于近距离；全程保留全局坐标 | 视角之间没有重新关联 | B2a |
| [CLASP](https://arxiv.org/abs/2609.18051)（2026） | 蓝莓果簇：眼在手外的全局相机 + 眼在手上的 D435；每次扫描重新初始化果簇 | DPT 在多次扫描和采摘之间保持持久的跨视角身份 | 动机（深度与距离的关系） |
| [Zhu et al. 2026](https://arxiv.org/abs/2606.14089) | 带一台固定在机架上的 ToF 相机的双臂苹果采摘机器人（1,738 次机械臂循环中每次尝试成功率 80.0 %）；认为眼在手上会带来模糊和深度退化 | DPT 实测腕部包络，而不是假定它 | 反方论点；RQ5 |
| 单目标融合或切换：[Beldek 2025](https://arxiv.org/abs/2502.12406)、[Cuevas-Velasquez 2018](https://arxiv.org/abs/1803.02285)、[Zarei 2025](https://arxiv.org/abs/2510.05536)、[Flandin et al. 2000](https://ieeexplore.ieee.org/document/846442)、[Lippiello et al. 2007](https://doi.org/10.1109/TRO.2006.886832) | 针对单个目标融合或切换固定视角与腕部视角 | 不在外观相似的实例之间进行身份推理；没有出生或消亡 | B8、B9；证据 |
| 农业 MOT：[MOT-DETR](https://arxiv.org/abs/2311.15674)、[MinkSORT](https://arxiv.org/abs/2307.05219)、[Rapado-Rincon et al. 2022](https://arxiv.org/abs/2211.02760)（3D）；[AgriSORT](https://arxiv.org/abs/2309.13393)（2D，带相机运动补偿） | 用一台装在机器人上的移动相机跟踪果实 | 一台移动相机，没有跨视角交接 | B7 |
| 跨视角 MOT、多视角实例关联与第一/第三人称（ego-exo）对应：[DIVOTrack](https://arxiv.org/abs/2302.07676)、[MessyTable](https://arxiv.org/abs/2007.14878)、[Ego-Exo4D](https://arxiv.org/abs/2311.18259)、[O-MaMa](https://arxiv.org/abs/2506.06026)、[VGGT-Segmentor](https://arxiv.org/abs/2604.13596) | 在移动视角间保持身份；在多个视角之间关联可能完全相同、堆叠或被遮挡的实例（MessyTable）；第一/第三人称掩膜对应 | 没有连接各视角的运动学链；第一/第三人称方法回答的大多是单个查询 | B6；CVIDF1 和 CVMA |
| [MVTracker](https://arxiv.org/abs/2508.21060)、[He et al. 2022](https://arxiv.org/abs/2202.12557)、[HortiBot](https://arxiv.org/abs/2403.15306)、[Active Observation](https://arxiv.org/abs/2611.30658) | 已知位姿下的多视角点跟踪；重塑运动以避免自遮挡；额外的机械臂作为主动感知头或观察者 | 跟踪的是点而非身份；硬件策略不同 | 可能的 M3 组件；替代设计 |
| [GraphGit](https://arxiv.org/abs/2612.13192)（2026 年 12 月） | 固定 D435i + 腕部鱼眼相机；带高斯位置和轨迹状态的版本化场景图；对不透明箱中的物体计数 | 没有在密集的外观相似实例之间做运动学关联，没有传播的标定不确定性，没有交接指标 | 2026 年在记忆方面最接近的工作；收窄了非主张 |
| [MaskHarness-WAM](https://arxiv.org/abs/2609.19974)（2026） | 按顺序操作外观完全相同的物体；经验证的全局视角掩膜锚定身份，腕部视角补充几何信息 | 身份由策略层面的约束框架保持，而不是通过带运动学先验的跨视角关联 | 可选策略基线最接近的例子 |
| [ConsisX](https://arxiv.org/abs/2611.30308)（2026 年 11 月） | 使用环境相机和腕部相机的视觉-语言-动作（VLA）策略；把两个视角中的实体放进由预训练三维模型（VGGT-Ω）估计的共享三维坐标系，以减少跨视角错误关联 | 关联是策略内部的显式模块（先做软性的跨视角匹配，再做一对一的实体配对），但只通过动作损失训练，也只以任务成功率评判；几何由图像估计，而不是由 FK 给出；没有台账、出生、消亡或交接指标 | 同期工作；2026 年在关联方面最接近的工作 |
| [Sight](https://arxiv.org/abs/2611.39515)（2026 年 11 月） | 一种后训练（post-training）方法，在干扰物中确定由哪只手臂操作哪个目标；头部视角和执行手臂的腕部视角为目标区域和末端执行器区域提供监督 | 语言条件指明执行的手臂和一个可区分的目标，目标以区域先验和注意力监督的形式进入策略，而不是显式的跨视角关联 | 同期工作；相邻 |
| [Ren et al. 2026](https://arxiv.org/abs/2611.00978) | 固定相机选定目标，并预测腕部相机应观察到的支撑点；腕部检测通过门控关联检验与之绑定，腕部位姿取曝光时刻的值 | 只有单个目标；未报告外观相似场景的评估，也未报告由关联不确定性驱动的决策（其语言层会在指令有歧义时提出澄清问题） | B3 类的单目标先例；非主张 |
| [RayWrist](https://arxiv.org/abs/2612.14342)（2026 年 12 月）、[EyeRobot 2.0](https://arxiv.org/abs/2610.03710)（2026） | RayWrist 在机器人-相机几何的引导下，利用保留的相机视角为冻结的策略补全缺失的腕部视角特征；EyeRobot 2.0 用一台固定的双目相机取代腕部相机，并通过图像变换合成注视 | 处理的是特征或视角控制，而不是身份 | 替代设计 |
| [MV-RoboBench](https://arxiv.org/abs/2510.19400)（2025） | 评估视觉-语言模型在机器人场景中多视角空间推理能力的基准 | 是基于多个视角的选择题，而不是身份跟踪；在其跨视角匹配任务上，最好的模型（Gemini-2.5-pro）准确率为 39.50 %，人类为 95.02 % | 证据：通用模型没有解决跨视角身份问题 |
| [Ledger](https://arxiv.org/abs/2609.34554)（2026 年 9 月） | 面向视觉-语言-动作策略的外部物体记忆（“the ledger”），由跟踪器和描述生成器构建，由规划器读取 | 同名且思路相关：它的 ledger 是一份显式的逐物体记录（图像轨迹，以及物体被遮盖等事件），由仿真中的一台固定相机建立，没有协方差，也没有跨视角关联；DPT 的台账（ledger）是由固定相机维护、带协方差的逐果几何状态 | 重名；在记忆方面相邻 |
| 通过注视、指点或第一人称视角进行的人类指认：[Shafti et al. 2018](https://arxiv.org/abs/1809.08095)、[FAM-HRI](https://arxiv.org/abs/2503.16492)、[GAMMA](https://arxiv.org/abs/2601.05336)、[Gaze2Act](https://arxiv.org/abs/2605.30282)、[EDITH](https://arxiv.org/abs/2606.10276)、[HABIT](https://arxiv.org/abs/2606.31682)、[MIGU](https://arxiv.org/abs/2609.24995)、[IAE](https://arxiv.org/abs/2610.12157)、[HEIR](https://arxiv.org/abs/2611.17238)；在共享自主（shared autonomy）中记录的注视和第一人称视频：[HARMONIC](https://arxiv.org/abs/1807.11154)；有歧义或不确定时反问或请求帮助：[Sibirtseva et al. 2018](https://arxiv.org/abs/1801.08760)（借助可视化消除口头请求的歧义）、[KnowNo](https://arxiv.org/abs/2307.01928) | 人通过注视、指点、说话或佩戴相机指出目标（其中几项使用智能眼镜），机器人据此确定目标；有的在没把握时反问，有的要区分相似或相同的候选物 | 线索来自人，而不是来自运动学链接的相机；使用佩戴式相机时，身份要靠配准、跨视角匹配或外观 | 不在范围内（§3 只涵盖一台固定相机和一台腕部相机）；为将来可能的指认扩展提供已有工作参考 |
| [Velasquez et al. 2026](https://arxiv.org/abs/2612.04687) | 基于示教、使用手上相机和 ToF 的苹果采摘 | 没有静态相机台账 | 同期工作；每月复查 |
| [PATHoBot](https://arxiv.org/abs/2010.16272) | 带相机阵列和机械臂的温室推车 | 两类相机都有；未找到已发布的跨视角果实身份标签 | 先例（非主张） |
| [Pauwels et al. 2014](https://doi.org/10.1109/IROS.2014.6942936) | 用标定不精确的移动 RGB-D 相机实时跟踪多个物体的位姿 | 仅读过摘要（未核实）；撰写任何论文前需阅读全文 | 先例 |
| [Exo2EgoPolicy](https://github.com/hritam-98/exo2egopolicy)（仓库标题 “Geometry-Aware Policy Transfer from Exocentric Human Demonstrations”；发表场合未核实） | 在外参未知的情况下，对单个手-物体对进行第三人称到第一人称的位姿转换 | DPT 的外参已知但带噪声（FK、手眼、延迟），且有大量外观相似的实例 | 相关工作 |

**方法渊源。** 仅作为相关工作和方法渊源引用；不意味着任何隶属或背书关系。

| 工作 | DPT 所借鉴的思路 | DPT 中的改变 |
|---|---|---|
| [Yin & Collins, CVPR 2008](https://doi.org/10.1109/CVPR.2008.4587542) | 在相机大幅运动的航拍视频中进行跟踪及遮挡后的重新检测：先局部寻找模态，跟踪失败时再全局搜索 | 腕部相机的运动可由 FK 得知（误差为经校准的噪声），因此重新检测由运动学先验引导（M3） |
| [Bise, Yin & Kanade, ISBI 2011](https://doi.org/10.1109/ISBI.2011.5872571) | 用于细胞跟踪的全局数据关联：通过选择全局一致的假设集来链接轨迹片段，表述为 MAP 问题并用线性规划求解 | 假设同时跨越一个静态视角和一个移动视角，带有排他性约束、仅腕部出生和门户消亡（M5）；不采用最小费用流，因为同时存在的多个视角会破坏流结构 |
| [Leal-Taixé et al., CVPR 2012](https://is.mpg.de/publications/lealponscvpr2012) | 把多视角多目标跟踪表述为一个全局优化，用分支定价法求解 | 先逐帧融合各视角（M1 台账、M5 第一阶段的二分匹配），因此只剩下一个小窗口 ILP（M5 第二阶段） |
| [Kohli and Torr](https://ora.ox.ac.uk/objects/uuid:26452a16-6478-4191-a1db-3aeed392488e) | 以 MAP 标注的最小边际作为不确定性度量 | 窗口 ILP 的最小边际为先验证后执行给出 $`p_{\mathrm{wrong}}`$（M6） |
| [SuperGlue](https://arxiv.org/abs/1911.11763) | 为未匹配点设置垃圾箱槽的分配 | 第一阶段匹配为漏检条目和新检测设置垃圾箱槽（M5） |
| [SplitDiffGrasp](https://github.com/hritam-98/SplitDiffGrasp)（“Fixed Reality, Diffused Possibility”，据其仓库为 ECCV 2026） | 在深度视图上用跨视角对比对齐预训练的多视角编码器 | M4b 可能把该方法改造用于实例级果实嵌入；不主张复用其权重 |

**定位。** DPT 把三条一直彼此独立的研究路线结合起来。全局 + 腕部的采收系统表明，近距离的第二台相机有助于到达目标，但它们靠重新检测、过时坐标或单目标反投影来传递目标。跨视角跟踪和第一/第三人称对应处理跨视角的身份，却忽略了把腕部相机与固定相机联系起来的运动学链。源自细胞跟踪的全局数据关联为大量外观相似的实例提供了出生、消亡和间隙，但它是为单台相机设计的。DPT 的主张很窄：在外观相似的实例之间，对一台静态相机和一台移动相机进行经校准、由运动学连接的关联；直接测量身份交接的基准、指标和失效区域图；以及依据关联自身的不确定性采取行动的决策规则。即使 G0 表明几何已经足够，基准、失效图、台账簿记和经校准的验证策略依然成立。

<details>
<summary>组件、工具与数据集</summary>

[Harvey](https://arxiv.org/abs/1810.11920)（仅眼在手上：先远距离场景视图，再近距离视图；B10）；一个[机器人苹果采收系统](https://arxiv.org/abs/2203.00582)（2022），通过外参变换融合两台装在平台上的 D435i 相机（静态多相机先例）；一项面向温室机器人的 [3D 跟踪比较](https://arxiv.org/abs/2404.12963)（B7 类）；[Brasó and Leal-Taixé 2020](https://arxiv.org/abs/1912.07515) 和 [Luna et al. 2022](https://arxiv.org/abs/2201.06311) 的学习型关联求解器（B12）；[SAM 2](https://arxiv.org/abs/2408.00714)（M3、B7、B11）和 [SuperGlue](https://arxiv.org/abs/1911.11763)（垃圾箱槽匹配，B5 变体）；[Look Closer](https://arxiv.org/abs/2201.07779) 和 [Hsu et al. 2022](https://arxiv.org/abs/2203.12677) 中的腕部 + 第三人称策略学习（特征融合，而非身份）；[EasyHeC](https://arxiv.org/abs/2305.01191)、[AnchorHEC](https://arxiv.org/abs/2611.02884)、[SyncHeC](https://arxiv.org/abs/2611.02999) 和 [MEMS-HEC](https://arxiv.org/abs/2612.06050) 中的手眼与延迟标定（M0 工具，非主张）；[Know Thyself](https://arxiv.org/abs/2107.09047) 中的机器人自知感知，以及 [MCSSL](https://arxiv.org/abs/2102.03442) 和 [Zeng et al. 2017](https://arxiv.org/abs/1609.09475) 中的跨相机自监督标签（非主张，W2G 先例）；[Matos et al. 2026](https://arxiv.org/abs/2602.04722) 和 [Fusaro et al.](https://arxiv.org/abs/2411.07799) 中跨日期的同一果实匹配（M4b 星座特征）；[DARP](https://arxiv.org/abs/2608.31002)（2026），一个带关节状态的双眼在手上 RGB-D-IR 数据集（C1 的相邻数据集，无静态相机）；[OrchardBench](https://arxiv.org/abs/2607.06337)，一个果园模拟器（A2 可选）。

</details>

<details>
<summary>同期工作检查（2026-12-13 运行，2026-12-14 更新；每月重复）</summary>

查询在 arXiv（按最新排序）和网络搜索上运行。*Eye-in-hand eye-to-hand fruit or camera; eye-in-hand harvesting; wrist camera fruit*：CLASP、一个眼在手上的光谱感知草莓系统（[2606.28555](https://arxiv.org/abs/2606.28555)）、AnchorHEC、SyncHeC、MEMS-HEC、Active Observation、DARP、Velasquez et al.、一个果园修剪策略（[2609.24906](https://arxiv.org/abs/2609.24906)）以及 OrchardBench；结论：无威胁，DARP 是相邻数据集。*Identical or look-alike objects, robot manipulation, identity*：MaskHarness-WAM、一个面向 VLA 的事件关联记忆（[2612.08651](https://arxiv.org/abs/2612.08651)）、一个带外观相似干扰物的记忆基准（[2611.30047](https://arxiv.org/abs/2611.30047)）以及 GraphGit（已读全文）；结论：相邻，因为 2026 年在策略和记忆层面上，相同物体之间的身份问题很活跃，这收窄了非主张。*Wrist camera identity handoff; cross-view association robot wrist camera; global camera wrist camera harvesting; fixed + wrist instance association with a kinematic prior*：未发现匹配的工作（已于 2026-12-14 更正，见下）。

**2026-12-14 更新。** 在检查与腕部相机配对的相机能否从固定相机换成机器人头部相机或人戴的智能眼镜时，又做了一轮检索，发现了上次检查遗漏的工作。*相邻*：[ConsisX](https://arxiv.org/abs/2611.30308) 和 [Sight](https://arxiv.org/abs/2611.39515) 在策略内部处理环境或头部视角与腕部视角之间外观相似或带干扰物的目标。*重叠（仅单个目标）*：[Ren et al. 2026](https://arxiv.org/abs/2611.00978) 用门控关联检验把单个目标从固定相机绑定到腕部相机。*其他新发现*：[RayWrist](https://arxiv.org/abs/2612.14342) 和 [EyeRobot 2.0](https://arxiv.org/abs/2610.03710)（替代设计）、[MV-RoboBench](https://arxiv.org/abs/2510.19400)（证据）、[Ledger](https://arxiv.org/abs/2609.34554)（重名；在记忆方面相邻），以及通过人的注视、指点或第一人称视角进行的指认，本文引用的已有工作从 2018 年延续到 2026 年 11 月（见上表；另有 2026 年 12 月的 [GazeWAM](https://arxiv.org/abs/2612.06653) 从第一人称注视预测意图）。结论：ConsisX 和 Sight 为相邻；Ren et al. 2026 为重叠，但仅限单个目标，按 §18 触发 ADR-069。DPT 的窄主张（§3）依然成立；从固定相机到腕部相机的单目标绑定已列入非主张。

</details>

## <a name="17-ethics-safety-data-and-licensing"></a>17. 伦理、安全、数据与许可

**田间工作**（可选，计划中；不会把机器人带到农场）：任何采集之前都须获得农场主的书面许可，写明日期、区域、设备（三脚架相机、手持或杆装的腕部相机、标定板）、录制和发布哪些内容，以及能否公开农场名称；未经许可从不公开农场及其所在地区的名称，并去除 GPS 和其他位置元数据；尽可能在营业时间以外采集，除非获得许可，否则不采摘、不损伤植株，损坏的农产品照价赔偿；在第一个生长季之前，向承办机构的伦理办公室咨询附带拍到旁观者是否需要审查。

**隐私。** 原则上四个相机视角的画面中都不出现人。每一帧在上传前都要经过自动人员检测器；含有人的帧被丢弃或模糊处理，模糊效果由人工检查。不录制音频；去除 EXIF 和位置元数据。标注者只以化名 ID 出现。除引用中的论文作者外，本 README 不提及任何个人。

**机器人与实验室安全。** 这些控制措施计划在首次通电运动（M0.8）之前到位；当地实验室规定和必修培训优先。速度 ≤ 0.3 m/s，在植株 0.1 m 范围内 ≤ 0.1 m/s，任何新轨迹类别的最初几次运行 ≤ 0.05 m/s。自锁式急停会断开舵机电源上的接触器（机械臂随即瘫软，因此掉落区域保持清空并铺有软垫）；`core` 或 `controller` 心跳缺失 > 200 ms 时控制器停止，舵机总线超时 > 100 ms 后不再发送任何目标。新动作先用官方 SO-101 模型在 MuJoCo 中空跑，然后在移走植株、两人在场且其中一人守在急停旁的情况下在硬件上运行。在 G0（M0.8 lite）阶段、MuJoCo 空跑测试框架（WP1.10）建成之前，空跑是运动学的：在固定版本的 URDF 上按同样的关节限位、禁入框和最低高度检查计划的关节轨迹（计划写在 `dpt.platform.safety` 中，基于 `dpt.platform.so101` 的运动学，不在模拟器代码哈希之内）；脚本化运动要等心跳看门狗就绪后才进行，在此之前机械臂只通过主动臂遥操作移动，并有人守在急停旁。除非最近一次关联求解为 OPTIMAL 且没有告警，否则不执行不可逆动作（M6 不变量，在 CI 中测试）。末端执行器：只对用夹子或磁铁固定的果实执行“抓取并拉拽”，其脱离力设为 1-1.5 N（估计），每批用测力计检查，且低于机械臂在采摘位姿下能施加的力（在 M0.1 中测量）。对盆栽草莓，闭环在对预期果实的已核验抓取（夹爪已闭合于该果实，并由 V1 确认）处结束，不摘下果实。实验室阶段不使用刀片。每一次停止、险情或损坏都记入 `docs/safety/`，并在下一次周会上复查。

<details>
<summary>工作空间限制、停止响应、夹伤点与光学安全</summary>

机器人区域：用胶带标出的半径约 1 m 的区域，自主运行期间任何人不得入内。末端执行器边界：植株区域周围、位于 G 视线以下的一个框，以及由我们的禁入框和控制器强制执行的每 20 ms 周期 ≤ 6 mm，因为 [LeRobot](https://github.com/huggingface/lerobot) 默认的末端执行器步长（0.05 m）宽松得多；关节步长约为每周期 2 deg（LeRobot 从动臂默认不做截断），URDF 限位减去 5 deg，`wrist_roll` 受线缆布线限制。出现过载或保护标志时：停止，缓慢移动到静止位姿，关闭扭矩；反复触发边界截断则中止该回合；正常关机时先移动到静止位姿，因为 LeRobot 默认在断开连接时关闭扭矩。会话前检查清单：急停测试、线缆和支架的见证标记、工作空间清空、限位已加载、看门狗运行。夹伤点：运动期间手远离；负载测试和首次运行时佩戴护目镜；磁铁远离植入式医疗器械，并在取用和归还时清点。光学：遵循供应商对 D435i 和 Gemini 336 红外投射器的激光安全说明（分类需从数据手册中读取，未核实），不需要时关闭投射器；计时 LED 在遮光盒中以 ≤ 2 Hz 闪烁，测试前告知实验室成员；LED 面板加装漫射板；UV-A 仅在 v1 UV 安全预案下使用（§7）。若采用 Lite 6：开启供应商的碰撞检测，降低速度和力限制，并在首次使用前完成书面风险评估。

</details>

| 本项目的产出 | 许可证（拟定） | 理由 |
|---|---|---|
| 代码 | Apache-2.0 | 宽松许可，带明确的专利授权和专利报复终止条款，对发布的估计与决策代码而言优于 MIT（[许可证元数据](https://github.com/github/choosealicense.com/tree/gh-pages/_licenses)）；与默认技术栈一致 |
| 录制数据、标注、GT、标定、CAD、图表 | CC BY 4.0 | 注明出处即可自由复用，包括商业基准评测 |
| 仅在宽松许可数据上训练的权重 | Apache-2.0，并附列出训练数据许可证的模型卡片 | 与代码条款相同 |
| 使用 CC BY-NC-SA 数据训练的权重 | 以 CC BY-NC-SA 4.0 单独发布的检查点，或不发布 | 对相同方式共享和非商业条款采取保守处理 |

| 第三方组件 | 许可证 | 规则（计划） |
|---|---|---|
| [LeRobot](https://github.com/huggingface/lerobot)、[SAM 2](https://github.com/facebookresearch/sam2)、[RF-DETR](https://github.com/roboflow/rf-detr) Seg 模型、[AgML](https://github.com/Project-AgML/AgML) | Apache-2.0（部分仅检测的 RF-DETR 尺寸为 PML 1.0） | 默认技术栈；仅使用 RF-DETR Seg 模型 |
| [TrackEval](https://github.com/JonathonLuiten/TrackEval)、[ByteTrack](https://github.com/ifzhang/ByteTrack)、[mot_neural_solver](https://github.com/dvl-tum/mot_neural_solver)、[MADR](https://github.com/adr/madr) 模板 | MIT（MADR：MIT 或 CC0-1.0） | 允许 |
| [Ultralytics](https://github.com/ultralytics/ultralytics)、mot-detr、O-MaMa 代码 | AGPL-3.0 | 仅作为可选的 `agpl` 依赖组，在单独进程中运行，从不被 `dpt` 导入 |
| [SAM 3](https://github.com/facebookresearch/sam3) | SAM License（自定义） | 仅离线使用（标注辅助、B11、RQ4）；其输出须经条款检查后才发布 |
| [Helios](https://github.com/PlantSimulationLab/Helios) / [PyHelios](https://github.com/PlantSimulationLab/PyHelios) | LGPL-2.1-or-later / MIT | 仅作为工具，不再分发；发布渲染结果前检查随附素材的许可证 |
| [Laboro Tomato](https://github.com/laboroai/LaboroTomato) | CC BY-NC-SA 4.0 | 仅可选地用于单独的非商用检查点的预训练；从不进入 HandoffBench |
| [GHAI 数据集](https://github.com/AxisAg/GHAIDatasets)；[DROID](https://arxiv.org/abs/2403.12945) | CC BY 4.0 | 注明出处后用于检测器预训练；DROID 仅用于 G0 的形状检查，帧不再分发，点选标注注明出处后发布 |
| DIVOTrack 数据；[DINOv3](https://github.com/facebookresearch/dinov3)；[nvdiffrast](https://github.com/NVlabs/nvdiffrast) | 仅限研究的协议；自定义；仅限 NVIDIA 研究或评估用途 | 不使用（重新实现 DIVOTrack 的指标定义；机械臂掩膜来自 CPU 光线投射） |
| 没有许可证文件的仓库（AgriSORT、GNN-CCA 代码） | 无 | 不复制任何内容；依据论文重新实现 |

**负责任的发布。** HandoffBench 随附数据表（[Datasheets for Datasets](https://arxiv.org/abs/1803.09010)），每个检查点随附模型卡片（[Model Cards](https://arxiv.org/abs/1810.03993)），内容涵盖预期用途、训练数据许可证、按模拟植株、距离和可见度分箱的指标、校准（ECE、NEES）、失效模式 FM1-FM11 以及不适用的用途；代码随附 `CITATION.cff`、`CHANGELOG.md` 和复现脚本。每次发布之前（属于 G4 的一部分）：许可证扫描（`tools/licence_check.py`，也每月在 CI 中运行）、隐私扫描、更新数据表或模型卡片、固定校验和清单和 Hub 修订版本、生成 Zenodo DOI，勘误通过本仓库的 issue 跟踪器处理（不提供个人联系方式）。所有发布都不适用于：产量估计、任何机器人的安全认证，以及在人员附近的无监督运行。

## <a name="18-how-this-project-is-run"></a>18. 项目运行方式

**事实来源。** 本 README 记录当前设计（范围、模块、接口、计划），并与改变计划的已接受 ADR 或关口备忘录在同一个 PR 中修改；`docs/adr/` 记录每项设计决策及其背景、备选方案和后果；`docs/gates/` 为每个关口和每次投稿各存一份通过/不通过备忘录；`DEVIATIONS.md` 记录与预注册的每一处偏离，注明日期和原因，并在任何使用它的分析之前写好；issue 和里程碑为每个 WP 任务各设一个 issue、为每个关口各设一个里程碑；`docs/scoop-log.md` 记录每月的同期工作检查（每月第一个星期一）。

若 README 与代码不一致，发现者开一个 issue，并在一周内通过修正 README 或写 ADR 解决。**节奏：** 星期一 15 分钟计划会（当前关口里程碑中的 issue、受阻事项）；星期五 15 分钟演示（每个活跃 WP 展示一张图、一个数字或一段 20 s 视频）；基于 CI 和 MLflow 的每周仪表板（测试和验收测试的通过情况、已录制事件数与目标的对比、GT κ、求解器和 GPU 耗时、未关闭的风险）；每月第一个星期一进行抢发检查和风险复审。

**关口评审。** 证据清单（标签、运行、数据集修订版本）在关口前一周冻结。备忘录写明预注册的问题和标准、证据、结论、偏离、风险更新以及计划变更（以 ADR 形式）；结论遵循预注册的决策表，主观判断如实标明为主观判断。备忘录在 2 个工作日内提交并打标签（G0 的备忘录在第 14 天写成，由评审确认）。未达到的标准触发关口表中的失败路径，绝不静默地延长关口。

**设计变更。** 开一个说明问题的 `type:adr` issue；在 PR 中使用 [MADR](https://github.com/adr/madr) 风格的模板（状态、日期、背景、决策、备选方案、后果、链接）起草 `docs/adr/ADR-###-short-title.md`（状态为“proposed”）；在周会上或 PR 中讨论；由项目负责人接受或拒绝，已接受的 ADR 在同一个 PR 中更新本 README。编号从不复用；被取代的 ADR 保留，并标注“superseded by ADR-###”。

**抢发检查。** 每月一次，并在每次 G4 之前的一周进行：按最新排序浏览 arXiv 列表并做网络搜索，使用同期工作检查（§16）中的查询，记录日期、查询、命中结果和结论（无、相邻、重叠）。任何借助运动学先验把身份从固定相机交接给移动相机的工作，或对有害与良性调换分别评分的工作，都会在一周内触发一个 ADR（形成差异、提前发表研讨会版本或调整范围）。**任务：** 通过给自己指派 issue 并填写预计完成日期来认领；每人同时最多进行两项；两周没有更新的 issue 在星期一计划会上取消指派；PR 在勾选验收复选框并链接证据后关闭对应的 issue。

**角色。** 项目负责人（“项目大脑”）维护本 README、ADR 日志、关口备忘录、风险登记表和抢发日志，并对设计变更做最终决定；贡献者认领 issue、编写代码和测试、运行实验并录制数据；标注者以化名 ID 标注和核验 GT；评审者在有空时评审 PR 并复读关口备忘录。除引用中的论文作者外，本 README 不提及任何个人或实验室。“承办实验室”指以后承办本项目的任何实验室（如有）；这是一项独立提案，不隶属于任何实验室或大学，也未获其背书。

## <a name="19-decision-log-and-open-questions"></a>19. 决策日志与待定问题

每一行将成为一个 `docs/adr/ADR-###-short-title.md`（§18）。“提议中”表示该决策已在本 README 中采用，但仍需签字确认或章程变更。

<details>
<summary>决策日志：ADR-001 至 ADR-071</summary>

| ADR | 决策 | 状态 | 理由 | 被否决的备选方案 |
|---|---|---|---|---|
| ADR-001 | 把 DPT 定位为外观相似实例之间的身份交接；说明现有证据只表明对到达目标有益；“据我们所知”以带日期的检索日志为依据 | 已接受 | 避免过度主张；G0 是诚实的检验；2026 年的相邻工作使更强的措辞有风险 | “第二台相机能改进采收”（已被证明）；没有日志支撑的“首个”主张 |
| ADR-002 | 在非主张列表中增加四项已有先例的内容（§3） | 提议中（章程变更） | 主张已有先例的内容容易招致拒稿；剩下的主张更窄但站得住 | 只保留原有的非主张 |
| ADR-003 | 最接近工作表带角色列；单独的方法渊源表附无隶属关系声明；渊源只按已核实的情况描述 | 已接受 | 表格便于浏览；渊源必须保持中立且可核实 | 散文式综述；引用未经核实的假设列表 |
| ADR-004 | 假设写明方向以及关注的最小效应；主要检验族 P1-P6，以串行守门方式检验（ADR-061） | 已接受（经 ADR-061 修订） | 在正确的分析单位上进行可证伪的检验，功效按减半设计 | 只写方向；逐单元检验 |
| ADR-005 | 每个 RQ 都驱动一个关口或一项设计决策（§2） | 已接受 | 保持计划精简 | 与关口无关的 RQ |
| ADR-006 | 闭环成功 = 正确的果实，加上对夹子或磁铁固定果实可重复的“抓取并拉拽”（脱离力 1-1.5 N，估计，低于 M0.1 中测得的机械臂拉力），或对预期盆栽草莓的已核验抓取且不摘下；不使用刀片；只有在求解为 OPTIMAL 且无告警时才执行不可逆动作 | 已接受 | 将身份与摘离分开；拉拽真实草莓可能超出机械臂的力；全年可做实验；受伤风险更低 | 在真实植株上真正摘下果实；带切割功能的末端执行器 |
| ADR-007 | 公开仓库内容政策：除引用中的论文作者外不提及任何人；“承办实验室”为泛称；田间地点称为“当地一家自助采摘农场”；不合规文件在推送前修改或删除（WP9.9）；对于本 README 之前已推送的文件，是否删除以及是否重写历史由所有者决定 | 已接受（田间措辞是一项提议的章程变更） | 不暗示任何隶属关系，不含个人数据 | 自动重写历史 |
| ADR-008 | 严格按论文的定义引用外部数字 | 已接受 | 避免审稿人质疑 | 四舍五入或不加限定的数字 |
| ADR-009 | 以仓库标题引用 Exo2EgoPolicy，发表场合标为未核实，作为相关工作（§16），而非方法渊源 | 提议中 | 公开 README 不应包含未经核实的发表场合 | 保留未经核实的标题和发表场合 |
| ADR-010 | G0 规则：在实测误差下，当且仅当 B3、B5 在 $`\mathcal{R}`$ 中的 WTR 最小值 ≥ τ = 2.5 %（区间 2.0-3.0 %）时判定 GO；真实数据改判只能上调结论；在解锁方面 GO-marginal 视同 GO | 已接受 | 接近 `lab_v1` 能以单项检验功效 ≥ 0.8 检测出减半的最小 τ（2.5 % 时为 0.84；P1-P2 联合功效 0.71，ADR-061）；$`W^{*}_{\mathrm{prop}}`$ 作为次要统计量报告（ADR-067） | τ = 2.0 % 或 3.0 %；最小值中包括 B4；HS@1；注入误差 |
| ADR-011 | $`\mathcal{R}`$：$`\rho \in [1, 2]`$，$`\sigma^{G}_{z}`$ 20-30 mm，实测机器人误差，速度 0.05-0.20 m/s，RGB-D 腕部（仅 RGB 作为单独的图），交接时 W 视线与 G 光轴的夹角 40-80 deg，G 可见度 ≥ 50 % | 已接受 | “一个直径以内”理解为间隙；该区间涵盖已发表的 1.5 m 处 24.72 mm；角度范围遵循 §5 的布置，RGB-D 是计划使用的腕部传感器 | 中心距离 ≤ 一个直径（退化情形）；腕部图像中的间距；RGB-D 与仅 RGB 等权重；0-60 deg |
| ADR-012 | WTR_harm 统计调换到 $`C > 0`$ 果实上或造成附带损伤的情况；台账损坏由 LS、LS_post、CE 和 FM5 评分；有害占比靠测量，绝不假定 | 已接受 | 不重复计数；使“摘错一颗成熟孪生果无害”可被测量 | 所有调换都算有害；把台账损坏算作伤害；假定的占比 |
| ADR-013 | 一个 `lab_v1` 序列是一个包含 8-10 个目标事件的回合，采用带重点单元的裂区设计 | 已接受 | 需要来自 ≥ 20 个布局、位于 $`\mathcal{F}`$ 中的 ≥ 1,400 个配对评分事件（最多约 300 个序列，估计）；事件集中在几何失效之处 | 240 个单次接近序列；平衡的全因子设计 |
| ADR-014 | GT 从不使用 FK：V1 标记和 V2 由外向内测得的腕部位姿；v0 使用打印标记并做图像修复和审计；v1 的 UV 编码仅在通过关口后使用 | 已接受 | 消除循环论证；FK 与 GT 之间的残差同时可作为实测误差 | 经由 FK 的 GT；仅 W 的 PnP；频闪 UV |
| ADR-015 | 按布局划分（60/15/25 %），并使用单独一批果实；训练划分的事件也做折外评分（ADR-060）；训练集和验证集在 PUB1 投稿时发布，测试 GT 在 PUB1 被接收后发布 | 已接受 | 防止记忆和针对测试集调参，同时允许尽早检查 | 按帧或按序列随机划分；立即发布测试 GT |
| ADR-016 | 因果在线评分，另设离线赛道；跨视角指标在 TrackEval 内实现 | 已接受 | 机器人依据因果输出行动；统一的 MIT 许可 Python 后端 | 对平滑后的输出评分；MATLAB 开发工具包 |
| ADR-017 | 事件级混合效应模型以及配对 McNemar 加聚类自助法；预注册采用三个 git 标签，田间范围以流程形式预注册 | 已接受 | 正确的分析单位；公开的时间戳与代码放在一起 | 序列级 t 检验；仅用 OSF；固定的田间数值 |
| ADR-018 | G0 的真实接近仅为接近，并瞄准 G 的估计；DROID 只用于误差形状，限一天 | 已接受 | 启动调试时间短；配对回放；Franka 的 FK 无法说明 SO-101 的误差幅度 | 第 2 周就做闭环采摘；使用 DROID 的误差幅度 |
| ADR-019 | 用每次接近录制的 $`K_{\mathrm{look}}`$ = 2 个再看一次片段离线计算风险-覆盖，并以一次小规模闭环运行确认 | 已接受 | 以较少的机器人时间得到配对、可重复的曲线 | 仅闭环的 RC；模拟的观察 |
| ADR-020 | G2 时适用 M4b 终止规则，并以合成数据为退路 | 已接受 | 在真实数据上，WTR 为 2.5 % 时检测 25 % 降低的功效只有 0.29 | 只看真实数据上的显著性；不设终止规则 |
| ADR-021 | G2 在 G1 冻结的 $`\mathcal{F}`$ 内评估（按事件，ADR-060）；$`\mathcal{F} \cap \mathcal{R}`$ 以及 $`\mathcal{F}`$ 之外的重点事件单独报告 | 已接受 | 与关口问题一致，且在 NO-GO 之后仍可检验 | 仅 $`\mathcal{R}`$；整个数据集 |
| ADR-022 | 合成数据通过 PyHelios 由 Helios 生成，AgML 作为备选 | 已接受 | 作物生成器、深度和标签图可给出精确的跨视角 ID | 使用手工构建素材的通用渲染器 |
| ADR-023 | 单独校准 $`p_{\mathrm{wrong}}`$（可靠性图、斜率、Brier 技能分数；ADR-065） | 已接受（经 ADR-065 修订） | 校准的 $`S_i`$ 并不意味着关联后验也是校准的 | 仅用 NEES 和 NIS |
| ADR-024 | RQ4（W2G）在 G3 报告，但只作为 PUB3 的关口条件 | 已接受 | 避免与 2027 年秋季的 PUB1、闭环和插板工作冲突 | 把 RQ4 作为 G3 的退出标准 |
| ADR-025 | 单主机 Python 运行时，v0 不使用 ROS 2；自建采集层；LeRobot 负责机械臂 I/O、遥操作和数据集写入；placo IK 加笛卡尔空间接近，不使用 MoveIt | 已接受 | LeRobot 支持 SO-101；计时需要 LeRobot 相机类不读取的设备元数据 | ROS 2 + MoveIt 2 + rosbag2；LeRobot 相机类 |
| ADR-026 | D405 为主 W（UVC 模组用于对比和备选）；D435i 为主 G，Gemini 336 为替代 | 已接受 | 通过同一个 SDK 获得近距离深度和设备时间戳；对冲供货风险 | 仅 UVC 的腕部；腕部用 D435i；以 Gemini 为主 |
| ADR-027 | 主机 `CLOCK_REALTIME` 加单调时钟，chrony 仅做平滑调整（slew）；不使用硬件触发；逐相机估计 $`\delta`$ 和抖动；曝光中点时间戳 | 已接受 | 各 SDK 映射到 REALTIME；D405 没有相机间同步；G 是静态的 | 以 MONOTONIC 为主；硬件同步；单一全局 $`\delta`$ |
| ADR-028 | 用一次联合光束法平差求 $`X`$ 和 $`Y`$，并给出自助法协方差 | 已接受 | 通过共享的锚定板得到一致的 $`X`$ 和 $`Y`$；M2 需要协方差 | 分别标定；以无标定物方法为主 |
| ADR-029 | FK 误差按链误差测量，采用分层模型；只有在采取缓解措施后满足定量触发条件才换用 Lite 6 | 已接受 | M2 使用整条链；把 3.0-4.4k USD（估计）的支出与真正重要的量挂钩 | 仅编码器模型；一开始就购买 Lite 6；仅凭厂商规格 |
| ADR-030 | LeRobotDataset v3.0 副本加上作为事实来源的无损附属文件 | 已接受 | LeRobot 需要固定的时间网格，并丢弃亚帧计时 | 仅 LeRobot；rosbag2 或 MCAP；自定义 HDF5 |
| ADR-031 | 规范深度为设备原始 uint16 单位加 `depth_scale_m`，以无损 16 位 PNG 存放在附属文件中；LeRobot 副本存放线性量化的 float32 米制数值 | 提议中（需系统和评估负责人签字确认） | 明确的单位可避免无声的 10 倍误差，并保留 D405 的 0.1 mm 单位；LeRobot 默认的对数量化每级约 1.2-1.6 mm | 以 mm 为单位的 16 位 TIFF；把原始整数直接写入 LeRobot；默认量化 |
| ADR-032 | E = 固定版本 URDF 的 `gripper_frame_link`，B = 其 `base_link`；右扰动，平移在前；`T_a_b` 命名 | 已接受 | 与 LeRobot 的运动学目标坐标系一致；$`X`$ 吸收相机偏移 | E = `gripper_link`；左扰动；旋转在前 |
| ADR-033 | 宽松许可的默认感知技术栈（RF-DETR-Seg、SAM 2.1） | 已接受 | 可在 Apache-2.0 下发布，无 copyleft 约束 | 以 AGPL 检测器为默认；在线使用 SAM 3 |
| ADR-034 | 台账状态为生命周期 x 可见性，包含 TENTATIVE 和 MISSING；“deferred”是一个标志 | 已接受 | 被选为目标的果实通常被机械臂遮挡，因此单一扁平状态无法同时表达两者 | 扁平状态列表；设一个 DEFERRED 状态 |
| ADR-035 | 由掩膜和深度稳健地得到 3D 高斯，并加上表面到中心的偏移；机械臂掩膜通过对 URDF 做 CPU 光线投射得到 | 已接受 | 对边缘像素和机械臂深度稳健；无需 GL 上下文；GPU 留给神经网络 | 平均深度；球体拟合；许可证限制较严的 GPU 光栅化器 |
| ADR-036 | 代码用 Apache-2.0，数据用 CC BY 4.0，使用 NC-SA 数据训练的检查点单独以非商用方式发布 | 已接受 | 使默认权重不受 NC-SA 条款约束 | 所有内容用同一许可证；MIT；CC BY-NC |
| ADR-037 | M2 导出共享误差结构；当 $`\eta > 0.1`$ 或靠近图像边界时使用无迹变换 | 已接受 | 共享误差在孪生果的相对偏移中相互抵消；一阶近似在近距离失效 | 独立的逐对门限；始终使用 UT |
| ADR-038 | M4a 校准的协方差网络；G1 检查解析协方差，M4a-A2 移到 G2 | 已接受 | 误差以视线方向为主且相互关联；`lab_v0` 对 M4a-A2 来说可能太小 | 对角方差；仅用集成；在 G1 做 M4a-A2 |
| ADR-039 | SAM 2 记忆只用于目标和最多 2 个最近的相似果，并由经门限的检测重新播种 | 已接受 | 出于运行时间考虑，且视频分割器会漂移到相似果上 | 为所有果实保留记忆；在线使用 SAM 3 |
| ADR-040 | 仅腕部的 3D 估计不使用台账先验 | 已接受 | 避免在 M5 中重复计入台账 | 在 M3 内部融合先验 |
| ADR-041 | M4b 仅在 GO 或 GO-marginal 之后进行，以校准的对数似然比形式融合 | 已接受 | 控制范围；概率融合需要校准的似然比 | 始终训练；在代价中直接使用余弦相似度；复用其他权重 |
| ADR-042 | 负对数似然比代价，带时间相关性折扣 | 已接受 | 代价在不同事件之间可比；持续性误差不被当作独立误差累计 | 仅马氏距离；独立求和 |
| ADR-043 | 带标签轨迹片段的 ILP，含逐相机排他性、撤销变量和“消亡后不再出现” | 已接受 | 排他性和守恒变为线性约束；不会出现幽灵条目或重复消亡 | 无标签的集合划分；MHT；学习型求解器 |
| ADR-044 | 用“先融合后链接”代替最小费用流；G 的检测先在 M1 中挂接到台账条目上 | 已接受 | 同时存在的多个视角会破坏流的整数性；避免三维匹配 | 最小费用流；三集合分配 |
| ADR-045 | 信息形式的目标滤波器，不按距离切换 | 已接受 | 无需手工调节的阈值；不会因有偏的 G 帧而过度收紧 | B8 式切换；B9 式 EKF；仅腕部伺服 |
| ADR-046 | 按易混淆配对的期望可区分度选择观察位姿 | 已接受 | 针对阻碍决策的那一处歧义 | 固定的观察模式；可见度最大化 |
| ADR-047 | HiGHS 优先求解 LP，CP-SAT 作备选，50 ms 异步预算，贪心回退 | 已接受 | 设计阶段的一个玩具模型（小型、未发布的脚本）在单个 vCPU 上、LP 松弛解为整数时，30 个条目的 P95 约为 24-42 ms（40 个条目约 45 ms）（估计；M5-A5 之前仅作参考） | 以 CP-SAT 为主；商业 MIP；仅贪心 |
| ADR-048 | 带锁定延迟和迟滞的在线锁定策略 | 已接受 | 伺服需要即时的 ID；RAL 据此定义 | 仅离线；立即锁定 |
| ADR-049 | $`p_{\mathrm{wrong}}`$ 由窗口最小边际得出，并显式校准 | 已接受 | 与决策使用相同的模型和约束；热启动重新求解代价低 | k-best 分配；Sinkhorn；采样；学习型分类器 |
| ADR-050 | 对竞争标签求和得到 $`C_{\mathrm{harm}}(i^{\star}) = c_{\mathrm{ledger}} + \sum_k w_k C_k`$，以秒当量计；RC 阈值 $`\lambda = c_{\mathrm{look}} / C_{\mathrm{harm}}`$ | 已接受（经 ADR-066 修订） | 伤害由实际被剪下的果实决定；统一的单位使规则易于解释 | 把伤害作为 $`i^{\star}`$ 的属性；单一常数；无量纲代价 |
| ADR-051 | 短视的验证规则，最多 $`K_{\mathrm{look}}`$ = 2 次观察，然后放弃，仅在 OPTIMAL 求解上评估 | 已接受（经 ADR-066 修订） | 简单且可审计；一个乘子即可扫出 RC 曲线 | 信息价值规划；基于 FEASIBLE 解执行 |
| ADR-052 | 以 2027-01-04 开始为前提的参考日程，所有日期随实际开始时间平移 | 已接受 | 遵循依赖链；`lab_v1` 需要约 11 周录制 | 背景报告中较早的阶段计划 |
| ADR-053 | 每篇论文一个 G4；PUB1 于 ≈ 2027-08-31 投 RA-L，不依赖 G2；PUB2 默认投 2028 年 3 月初截稿的会议，仅当 G2 按时通过时以 2027 年 11 月为延伸目标（最终会议在 G2 备忘录中确定）；2027 年最多两篇研讨会论文，每篇仅在对应关口按期通过时撰写 | 已接受 | 基准论文不应依赖方法；尚无任何 2028 年截止日期公布 | 只在最后设一个 G4；直接投 ICRA 2028；现在就确定一个会议 |
| ADR-054 | 计数守恒作为带惩罚松弛量的硬性门户约束，加上采摘后检查和专门的指标（CE） | 已接受 | 排除不一致的解释，并把感知失败转化为告警 | 软惩罚；事后计数；仅重新排序 |
| ADR-055 | 第二个测试平台仅在 GO 或 GO-marginal 之后且 PUB1 投稿之后进行；到 G3 时恰好一张表 | 已接受 | 保护精力（R13） | G0 之后立即做插板；仅 GO 时解锁 |
| ADR-056 | 工程技术栈、CI 和版本管理如 §12 所述；不使用自托管运行器 | 已接受 | 用最少的工具保证可复现性；分数必须能跨版本比较 | conda；mypy；托管的实验跟踪服务；基于日期的版本号 |
| ADR-057 | 运行模式（§18），采用 must / should / could 优先级和固定的削减顺序 | 已接受 | 一份当前设计、一条可审计的记录；事先约定的削减保护关口 | wiki 或看板；不设优先级 |
| ADR-058 | 关口失败路径事先确定（§10） | 已接受 | 防止范围悄然蔓延 | 在评审时再决定 |
| ADR-059 | 基于身份的评分：在闭环中，$`g_e`$ 是由 V1 或 V2 识别的被摘下或被握住的果实；在仅接近模式、回放和 G0 模拟器中，是执行时刻锁定 ID 所对应的 GT 果实（不依赖 FK 的掩膜）；落空（$`g_e = \varnothing`$）作为 MR 报告；WTR 和 $`W^{*}`$ 只统计错误身份 | 已接受 | 落空源于定位而非身份；把它们算作错认孪生果会惩罚定位较差的方法，并把 $`W^{*}`$ 推向 GO | 离工具中心点或 $`\hat{\mathbf x}_e`$ 最近的 GT 果实；把落空计入 WTR |
| ADR-060 | 折外评分和事件级 $`\mathcal{F}`$：学习型组件在训练划分内按布局做 4 折交叉拟合，测试布局由仅在训练集上训练的组件评分，非学习型设置在 `lab_v0` 和验证集上冻结；若某事件的子单元（主区单元 × $`\rho`$ 水平 × 有害邻果水平）预测的最佳几何方法 WTR ≥ τ，则该事件属于 $`\mathcal{F}`$ | 已接受 | P1-P6 从不对用于训练或调参的事件评分，测试 GT 保持盲态，而只在测试集上评分约需 4 倍的重点事件 | 只在测试集上评分；样本内评分；单元级 $`\mathcal{F}`$ |
| ADR-061 | B5p（仅 M5 第一阶段，代价相同）是 P2 的对比方法；串行守门：H2.1 作为 P1 和 P2 的交并检验，各在 α = 0.05 下检验，然后对 P3-P6 用 Holm 法；我们的方法与 B5 的比较为次要 | 已接受 | 隔离出 RQ2 所关心的窗口效应；在 2.5 %（重叠度 0.75）时单项功效 0.84、联合功效 0.71，而六项检验的 Holm 族中单项功效为 0.62 | P2 与 B5 比较（同时改变协方差和窗口）；对全部六项检验用 Holm 法；约 2,000 个事件 |
| ADR-062 | ILP 改进：除 fp 外的每个标签都适用 AC3，并为新生身份设置新生占位符；AC5 在消亡假设和后续轨迹片段上线性化；引入代价为 $`c_{\mathrm{reopen}}`$ 的重新打开变量；验证之前不在目标的孪生果簇中锁定；第二阶段代价是相对第一阶段参考的对数似然比，其中 $`\lambda_{\mathrm{clut}} = \lambda_{\mathrm{new}} + \lambda_{\mathrm{fp}}`$ | 已接受 | 新生身份保持排他，错误锁定变得可恢复且可见（FM5），$`p_{\mathrm{wrong}}`$ 不会因过早锁定而被压低，各代价使用同一尺度 | AC3 豁免所有出生；不带重新打开的硬性 AC6；过早锁定目标果簇；尺度混杂的代价 |
| ADR-063 | 共享误差包括 G 深度尺度和 $`X`$-$`Y`$ 联合自助法协方差；M5 第一阶段用 GLS 估计逐帧公共校正；FK 残差遵循右扰动链约定，并去除 $`X`$、$`Y`$ 和测量噪声；$`S_i`$ 加入卷帘快门行时间和 $`K_W`$ 重投影误差 | 已接受 | 主要误差为一帧内所有条目所共有，并在孪生果偏移中大部分相互抵消；统一的约定使模拟器和 M2 基于同一误差 | 独立的逐对门限；$`X`$ 和 $`Y`$ 分别的协方差；把 $`X`$ 和 $`Y`$ 重复计入的原始 FK 残差 |
| ADR-064 | NEES 和 NIS 分箱按聚类自助法规则判定通过（聚类：标定会话 × 布局；均值的 CI 包含 $`m`$，半宽 ≤ $`0.25\,m`$）；χ² 区间仅用于合成数据；NEES 使用 $`\Sigma_i + \Sigma^{\mathrm{gt}}`$ | 已接受 | 同一会话内的样本共享一次标定抽样，因此 χ² 区间会错误地检验真实协方差；GT 误差不应计为估计器误差 | 在真实数据上用 χ² 区间；NEES 只用 $`\Sigma_i`$ |
| ADR-065 | $`p_{\mathrm{wrong}}`$ 校准：$`T_c`$ 和 $`b_0`$ 用部署时的最小边际，在 `synthetic_v1` 加上合并的交叉拟合真实事件上拟合，并按与评估总体相同的方式分层；真实数据以 Brier 技能分数、斜率以及高于 λ 时的错误率作为关口判据；ECE 在合成数据上作为关口判据，真实数据上的斜率界限只在真实错误目标事件 ≥ 100 个时才作为判据 | 已接受 | 在 1-5 % 的基础率下真实错误事件很少，此时仅看 ECE 说明不了什么 | 真实数据上 ECE ≤ 0.05；每个划分 ≥ 100 个错误事件 |
| ADR-066 | 部署的验证规则加入放弃代价 $`C_{\mathrm{abs}}`$ 和实测的观察结果 $`P(p' \mid p)`$；章程规则作为其特例和一项消融保持可见；RC 扫描用 $`s`$ 缩放观察代价，且 $`K_{\mathrm{look}} \in \{0, 1, 2\}`$；P6 工作点是满足 $`\bar T \le \bar T_0 + 1\,\mathrm s`$ 的工作点中验证集 WTR_harm 最低者 | 提议中（需章程确认：章程固定了执行规则） | 章程规则从不权衡观察与放弃，并假定观察总能澄清身份；在验证集上选定工作点使 P6 保持为一项预注册检验 | 仅用章程规则；信息价值规划；在测试集上选择 P6 工作点；覆盖率最大的工作点（它选出的是始终执行） |
| ADR-067 | G0 改进：次要统计量 $`W^{*}_{\mathrm{prop}}`$；平均网格中只用 RGB-D 腕部（45 个单元）；接近角 40-80 deg；IK 可行的预位姿；按回合的延迟偏移加按帧的抖动；`v0_pilot` 的检测由人工点选；按实测 G 深度 σ 判定是否属于 $`\mathcal{R}`$（D = 2.0 m 作为退路）；先根据 $`\sigma_z(D)`$ 膨胀，再根据近距离数据调整机器人误差；零件运输期间准备好代码；按 §5 的 Lite 6 触发条件进入硬件分支 | 已接受（$`W^{*}_{\mathrm{prop}}`$ 封顶是一个待定的章程问题） | 规则和 τ 保持章程原样，同时模拟器与实验台相匹配，避免偏向 GO | RGB-D 与仅 RGB 等权重；0-60 deg；直线 0.50 m 接近；按帧抽取延迟；所有误差共用一个膨胀因子 |
| ADR-068 | GT 目标：通过 V2 运动相关性使 G、W 和 V2 的计时 ≤ 2 ms（95 % CI 半宽），V1 对静态果实和事件时间 ≤ 1 帧；借助 0.6 m 以内的全局快门 V2 和多标签标记板使腕部 GT 位姿 ≤ 0.7 mm 和 0.1 deg，否则测量并扣除 $`\Sigma_{\mathrm{GT}}`$；果实中心使用端到端 $`\Sigma^{\mathrm{gt}}`$ | 已接受 | 0.3 m/s 下 33 ms 的一帧约为 10 mm，大于要测量的误差；GT 必须比 $`X`$ 半宽紧约 3 倍 | 仅用 LED 计时，精度一帧；2 mm 和 0.5 deg 的腕部 GT |
| ADR-069 | 2026-12-14 的同期工作更新（§16）：形成差异。Ren et al. 2026 把单个目标从固定相机绑定到腕部相机，作为已有工作列入现有非主张“通过标定或 FK 在视角之间投影选定目标”（§3）；ConsisX 和 Sight 记为相邻工作（§1、§16）；§3 的主张不变 | 已接受 | Ren et al. 2026 满足 §18 的触发条件，但只针对单个目标；这轮检索没有找到借助运动学先验、在固定相机与移动相机之间关联众多外观相似实例，并包含出生、消亡和经校准的先验证后执行规则的工作 | 调整范围；提前发表研讨会版本 |
| ADR-070 | 在 `prereg/g0` 之前确定的 G0 定义（§9、`sim/g0/SPEC.md`）：B3 在回合中第一个有有效 W 检测的帧上，锁定最接近目标的 G 估计投影的检测（不设门限，不用深度），并用 SORT 式 IoU 跟踪器保持它（IoU ≥ 0.3，外推 ≤ 5 帧，不重捕获）；B5 的各向同性 σ（网格 $`2^{k/2}`$ px，$`k`$ = 2-16）按 $`\sigma^{G}_{z}`$ 水平、速度和腕部传感器各调一次，依据跨 $`\rho`$ 合并的调参计数（在 MR 与最低值相差 1 个百分点以内的取值中，先取 WTR 最低者，再取 MR 最低者，再取最小的 σ），逐单元的选择只作为诊断行（`B5_cell`），从不进入 $`W^{*}`$、决策、稳健标记或改判；B5p 为一阶，静态共享项跨帧传递；零噪声时 B5 和 B5p 的 WTR = 0，B3 在零噪声下只在目标于其锁定帧未被检测到或被部分遮挡时出错；x0.75 和 x1.25 变体只缩放机器人侧误差，Student-t 变体作用于除腕部噪声外的每个误差向量，协方差不变；第 1-4 天地图所用的先验误差模型、场景和接近方式；“稳健”要求每个变体都已计算，缺少任何一个即为不稳健；改判中的“B3/B5 中的最佳者”是真实错认孪生果次数较少者；$`W^{*}`$ 按抽取角度的 10 deg 区间报告；只有附注标签 `prereg/g0` 加上 `--confirm-prereg` 才能解锁 $`\mathcal{R}`$；代码哈希覆盖模拟器的导入闭包和数据文件，不含标定、采集、录制器或 CLI 代码；第 13-14 天的实测误差输入由打标签之前写好的代码读取；B5 不设联合兼容性变体（条目 D1-D12 见 [`docs/prereg/g0_draft.md` §10.1](docs/prereg/g0_draft.md#101-recorded-decisions)） | 提议中（将在创建标签 `prereg/g0` 之前随 G0 预注册草案一并接受） | §9 没有规定这些选择，而每一项都会改变 $`W^{*}`$；部署的 B5 知道自己的 G 距离和速度，却不知道局部的孪生果间距，且 §8 在验证集布局上调参，而不是按测试布局调参；考虑共享误差的匹配由 B5p 和 $`W^{*}_{\mathrm{prop}}`$ 覆盖；模拟器之外的启动调试修正不应改变冻结的哈希 | 逐单元调节 B5（对 $`\rho`$ 而言是神谕，偏向 NO-GO）；B3 在真值交接时刻 $`t_0`$ 锁定（方法无法观测到）；只用文字描述的实测误差规则 |
| ADR-071 | 审查中发现的估计器修正：M5 公共校正的 GLS 更新按每个匹配对独立部分 $`E_k`$ 的逆加权，而不是按 $`S^{\mathrm{ind}}_k`$ 的逆，并从传播得到的先验出发（§6，M5）；迭代的第一阶段在 G0 仍用 $`S^{\mathrm{ind}}`$ 评分，作为已知局限，留一法更新作为 WP5 的一项消融；标定自助法的迹交叉核查只向上缩放，随后施加高斯-牛顿下限和小样本因子，两者都默认开启（§5）；$`\Sigma_{FK}`$ 只减去中心化的 Y 项（§5）（条目 E1-E4 见 [`docs/prereg/g0_draft.md` §10.1](docs/prereg/g0_draft.md#101-recorded-decisions)） | 已接受 | $`S^{\mathrm{ind}}_k`$ 还包含共享误差项，更新会把它计入两次；在 G0-lite 的规模下，仅用自助法的结果过于自信（平均 NEES 最高达 15，而区间为 [4.58, 7.61]，合成数据，估计），迹交叉核查却未能发现；在一次会话内 Y 误差只是一次抽样，因此其恒定部分属于 $`\boldsymbol\varepsilon`$ 的均值 | 此前 README 中的形式（GLS 中的 $`S^{\mathrm{ind}}`$ 权重、可能缩小自助法协方差的迹缩放、未中心化的 Y 项） |

</details>

### 待定问题

<details>
<summary>按截止时间排列的待定问题</summary>

| 必须回答的期限 | 问题 |
|---|---|
| 订购零件之前（第 0 天） | 实际开始日期与实验室准入日期；GPU 型号；7.4 V 还是 12 V 舵机；G 用 D435i 还是 Gemini 336；V1 和 V2 的型号；交货期及 D405 的备选方案；每套果实的 $`d_{\min}`$；G0 使用带独立 USB 3 控制器的笔记本电脑，还是装有 PCIe 扩展卡的台式机；标注是否付费 |
| G0 期间（第 14 天前） | DROID 的逐帧腕部外参（未核实）；装上 D405 后 SO-101 的负载与下垂量；可达到的关节读取频率；D405 和 G 的逐帧元数据与 USB 3 枚举；Ubuntu 24.04 上的 UVC 元数据；D405 的曝光语义与最小距离；实际组装件上的 E 与支架；G 在 1.5 m 处的果实质心深度 σ（D = 2.0 m 作为退路）；平台上 IK 可行的预位姿、可达的视角分布范围，以及 W 视线与 G 光轴的夹角 |
| G1 之前 | V2 腕部位姿精度（对照 0.7 mm 与 0.1 deg）；GT 计时达到 ≤ 2 ms；UV 涂料的可行性；Hub 是否保留无损深度帧；第二名标注者；仿真器噪声与 `lab_v0` 的对比；$`\Sigma_{\mathrm{floor}}`$；$`\Sigma_q`$ 还是 $`\Sigma_{EE}(q)`$；RF-DETR 在约 23 px 时的召回率（1080p G 流）；κ 的稳定性；快门类型；夹爪的“已抓获”信号；收集箱门户设计；SAM 2 流式封装；盆栽植株上的 GT 与全年可得的盆栽草莓；无标定物标定方法的实现；高于 5 Hz 的 G 更新频率（并发 GPU 冒烟测试）；主机算力与机器人时间；Hub 与 Zenodo 的限制（未核实） |
| `prereg/v1-analysis` 或 G2 之前 | 田间孪生果的出现率与有害孪生果的占比；伤害表取值、$`C_{\mathrm{harm}}`$ 与 $`C_{\mathrm{abs}}`$ 的征询（elicitation）；由再看一次片段得到的 $`P(p' \mid p)`$；用于校准的真实错误目标事件数（ADR-065）；$`c_{\mathrm{reopen}}`$；真实窗口上的 LP 整数性；窗口与锁定调参；植株归属；CPU 预算；CP-SAT 还是 HiGHS；最优性间隙较小时基于 FEASIBLE 解执行；条件独立性与有效样本量；针对罕见有害调换的功效；在 $`\mathcal{F}`$ 中达到 ≥ 1,400 个配对评分事件的可行性（最多约 300 个序列）；忠实的 B4 重新实现；$`\mathcal{R}`$ 的速度、角度和可见度假设 |
| 田间采集之前 | 农场许可与栽培方式；附带拍摄的伦理审查；手持方式下的腕部位姿精度 |
| 任何投稿或发布之前（G4） | 与 GraphGit、MaskHarness-WAM、ConsisX、Sight 和 Ren et al. 2026 的重叠；Pauwels et al. 2014 全文；Bise et al. 2011 的假设集；专利（US 12,004,451 及手术物品流转专利族，未核实）；Exo2EgoPolicy 的标题与发表场合；各会议/期刊的截稿日期与匿名规则；AgriSORT、GNN-CCA、SAM 3 输出和 Helios 资产的许可证；对测试集提交进行评分的能力 |
| 章程确认 | G0 如何迁移到插板平台；由 GO-marginal 解锁第二个测试平台；插板是否应成为主平台；中立的田间措辞；非主张列表的扩展；git 历史重写；$`W^{*}_{\mathrm{prop}} < 2.0\,\%`$ 是否把 G0 结论封顶为 GO-marginal；部署的验证规则（ADR-066）还是章程形式；超出 1.8k USD 指导额度的最低配置 |

</details>

## <a name="20-background-research"></a>20. 背景研究

本设计之前进行过一轮 AI 辅助的文献与场景调研（2026 年 12 月）。其工作笔记不属于本设计，也不再维护；与本 README 有出入时，以本 README 为准。本设计所依据的文献见 §16 和参考资料。2026-12-14 的一次后续检查讨论了与腕部相机配对的相机能否从固定相机换成机器人头部相机或人戴的智能眼镜；其结论体现在 TL;DR 的“通俗地说”一条、§16 的更新和 ADR-069 中。

## <a name="references"></a>参考资料

本 README 引用的全部链接，已去重并分组。论文链接到 arXiv、DOI 或出版方；代码链接到对应仓库。收录不代表背书，此处内容也不暗示任何隶属关系。

<details>
<summary>按分组列出的全部链接</summary>

**采摘系统与农业感知：** [PATHoBot](https://arxiv.org/abs/2010.16272) · [Robofruit](https://arxiv.org/abs/2301.03947) · [Detect2Grasp](https://arxiv.org/abs/2501.19395) · [Beldek 2025](https://arxiv.org/abs/2502.12406) · [CLASP](https://arxiv.org/abs/2609.18051) · [Zhu et al. 2026](https://arxiv.org/abs/2606.14089) · [HarvestPoint-ACT](https://arxiv.org/abs/2608.18446) · [Seol 2026](https://arxiv.org/abs/2611.07293) · [Harvey 甜椒采收机器人](https://arxiv.org/abs/1810.11920) · [机器人苹果采收系统](https://arxiv.org/abs/2203.00582) · [HortiBot](https://arxiv.org/abs/2403.15306) · [Velasquez et al. 2026](https://arxiv.org/abs/2612.04687) · [Matos et al. 2026](https://arxiv.org/abs/2602.04722) · [Fusaro et al.](https://arxiv.org/abs/2411.07799) · [MOT-DETR](https://arxiv.org/abs/2311.15674) · [MinkSORT](https://arxiv.org/abs/2307.05219) · [AgriSORT](https://arxiv.org/abs/2309.13393) · [Rapado-Rincon et al. 2022](https://arxiv.org/abs/2211.02760) · [3D 跟踪比较](https://arxiv.org/abs/2404.12963) · [DARP](https://arxiv.org/abs/2608.31002) · [OrchardBench](https://arxiv.org/abs/2607.06337) · [arXiv 2606.28555](https://arxiv.org/abs/2606.28555) · [arXiv 2609.24906](https://arxiv.org/abs/2609.24906)

**跟踪、关联、分割与跨视角身份：** [DIVOTrack](https://arxiv.org/abs/2302.07676) · [Ego-Exo4D](https://arxiv.org/abs/2311.18259) · [O-MaMa](https://arxiv.org/abs/2506.06026) · [VGGT-Segmentor](https://arxiv.org/abs/2604.13596) · [MVTracker](https://arxiv.org/abs/2508.21060) · [SAM 2](https://arxiv.org/abs/2408.00714) · [SAM 3](https://arxiv.org/abs/2511.16719) · [ByteTrack](https://arxiv.org/abs/2110.06864) · [Brasó and Leal-Taixé 2020 (MPN)](https://arxiv.org/abs/1912.07515) · [Luna et al. 2022 (GNN-CCA)](https://arxiv.org/abs/2201.06311) · [SuperGlue](https://arxiv.org/abs/1911.11763) · [Leal-Taixé et al., CVPR 2012](https://is.mpg.de/publications/lealponscvpr2012) · [Altendorfer and Wirkert](https://arxiv.org/abs/1508.04124) · [Murty 1968](https://doi.org/10.1287/opre.16.3.682) · [Kohli and Torr](https://ora.ox.ac.uk/objects/uuid:26452a16-6478-4191-a1db-3aeed392488e) · [Tarlow and Adams, CVPR 2012](https://lips.cs.princeton.edu/bibliography/tarlow2012revisiting/) · [Yin and Collins, CVPR 2008](https://doi.org/10.1109/CVPR.2008.4587542) · [Bise, Yin and Kanade, ISBI 2011](https://doi.org/10.1109/ISBI.2011.5872571) · [Pauwels et al. 2014](https://doi.org/10.1109/IROS.2014.6942936) · [GraphGit](https://arxiv.org/abs/2612.13192) · [MaskHarness-WAM](https://arxiv.org/abs/2609.19974) · [arXiv 2612.08651](https://arxiv.org/abs/2612.08651) · [arXiv 2611.30047](https://arxiv.org/abs/2611.30047) · [Look Closer](https://arxiv.org/abs/2201.07779) · [Hsu et al. 2022](https://arxiv.org/abs/2203.12677) · [Exo2EgoPolicy](https://github.com/hritam-98/exo2egopolicy) · [SplitDiffGrasp](https://github.com/hritam-98/SplitDiffGrasp) · [MessyTable](https://arxiv.org/abs/2007.14878) · [ConsisX](https://arxiv.org/abs/2611.30308) · [Sight](https://arxiv.org/abs/2611.39515) · [MV-RoboBench](https://arxiv.org/abs/2510.19400) · [Ledger](https://arxiv.org/abs/2609.34554)

**机器人学、标定、伺服与标签：** [Flandin et al. 2000](https://ieeexplore.ieee.org/document/846442) · [Lippiello et al. 2007](https://doi.org/10.1109/TRO.2006.886832) · [Cuevas-Velasquez 2018](https://arxiv.org/abs/1803.02285) · [Zarei 2025](https://arxiv.org/abs/2510.05536) · [He et al. 2022](https://arxiv.org/abs/2202.12557) · [Active Observation](https://arxiv.org/abs/2611.30658) · [Know Thyself](https://arxiv.org/abs/2107.09047) · [EasyHeC](https://arxiv.org/abs/2305.01191) · [AnchorHEC](https://arxiv.org/abs/2611.02884) · [SyncHeC](https://arxiv.org/abs/2611.02999) · [MEMS-HEC](https://arxiv.org/abs/2612.06050) · [Solà et al.（机器人学中的李理论）](https://arxiv.org/abs/1812.01537) · [Chaumette and Hutchinson, 2006](https://hal.archives-ouvertes.fr/inria-00350283) · [DROID](https://arxiv.org/abs/2403.12945) · [MCSSL](https://arxiv.org/abs/2102.03442) · [Zeng et al. 2017](https://arxiv.org/abs/1609.09475) · [LUV](https://arxiv.org/abs/2203.04566) · [Ren et al. 2026](https://arxiv.org/abs/2611.00978) · [RayWrist](https://arxiv.org/abs/2612.14342) · [EyeRobot 2.0](https://arxiv.org/abs/2610.03710)

**不确定性、决策与评估方法论：** [Kendall and Gal](https://arxiv.org/abs/1703.04977) · [β-NLL](https://arxiv.org/abs/2203.09168) · [Laves et al.](https://arxiv.org/abs/2104.12376) · [Guo et al. 2017](https://arxiv.org/abs/1706.04599) · [Geifman and El-Yaniv 2017（选择性分类）](https://arxiv.org/abs/1705.08500) · [Geifman et al. 2019（AURC）](https://arxiv.org/abs/1805.08206) · [Datasheets for Datasets](https://arxiv.org/abs/1803.09010) · [Model Cards for Model Reporting](https://arxiv.org/abs/1810.03993) · [无迹变换（Wikipedia）](https://en.wikipedia.org/wiki/Unscented_transform) · [JCBB（Wikipedia）](https://en.wikipedia.org/wiki/Joint_compatibility_branch_and_bound) · [幺模矩阵（Wikipedia）](https://en.wikipedia.org/wiki/Unimodular_matrix) · [三维匹配（Wikipedia）](https://en.wikipedia.org/wiki/3-dimensional_matching)

**人类指认与请求帮助（不在范围内，§16）：** [Shafti et al. 2018](https://arxiv.org/abs/1809.08095) · [HARMONIC](https://arxiv.org/abs/1807.11154) · [Sibirtseva et al. 2018](https://arxiv.org/abs/1801.08760) · [FAM-HRI](https://arxiv.org/abs/2503.16492) · [GAMMA](https://arxiv.org/abs/2601.05336) · [Gaze2Act](https://arxiv.org/abs/2605.30282) · [EDITH](https://arxiv.org/abs/2606.10276) · [HABIT](https://arxiv.org/abs/2606.31682) · [MIGU](https://arxiv.org/abs/2609.24995) · [IAE](https://arxiv.org/abs/2610.12157) · [HEIR](https://arxiv.org/abs/2611.17238) · [GazeWAM](https://arxiv.org/abs/2612.06653) · [KnowNo](https://arxiv.org/abs/2307.01928)

**其他应用场景（§15）：** [arXiv 2509.23815](https://arxiv.org/abs/2509.23815) · [OCWM](https://arxiv.org/abs/2612.10137) · [arXiv 2602.01679](https://arxiv.org/abs/2602.01679) · [arXiv 2609.10169](https://arxiv.org/abs/2609.10169) · [arXiv 2512.14930](https://arxiv.org/abs/2512.14930) · [ARMBench](https://arxiv.org/abs/2303.16382)

**硬件、SDK 与数据集：** [SO-101 D405 腕部支架](https://github.com/TheRobotStudio/SO-ARM100/tree/main/Optional/Wrist_Cam_Mount_RealSense_D405) · [SO-ARM100（SO-101 物料清单与 URDF）](https://github.com/TheRobotStudio/SO-ARM100) · [so101_new_calib.urdf](https://github.com/TheRobotStudio/SO-ARM100/blob/main/Simulation/SO101/so101_new_calib.urdf) · [SO-ARM-102 规格（第三方）](https://github.com/roboninecom/SO-ARM-102/blob/main/docs/specifications.md) · [librealsense d400-device.cpp](https://github.com/realsenseai/librealsense/blob/master/src/ds/d400/d400-device.cpp) · [librealsense rs_frame.h](https://github.com/realsenseai/librealsense/blob/master/include/librealsense2/h/rs_frame.h) · [librealsense](https://github.com/realsenseai/librealsense) · [Orbbec 时间戳指南](https://github.com/orbbec/OrbbecSDK_v2/blob/main/docs/tutorial/timestamp.md) · [RealSense（Wikipedia）](https://en.wikipedia.org/wiki/RealSense) · [GHAI 数据集](https://github.com/AxisAg/GHAIDatasets) · [Laboro Tomato](https://github.com/laboroai/LaboroTomato) · [Helios](https://github.com/PlantSimulationLab/Helios) · [PyHelios](https://github.com/PlantSimulationLab/PyHelios) · [AgML](https://github.com/Project-AgML/AgML)

**软件、工具与基线代码：** [LeRobot 视频编码参数](https://github.com/huggingface/lerobot/blob/main/docs/source/video_encoding_parameters.mdx) · [LeRobot](https://github.com/huggingface/lerobot) · [LeRobot pyproject](https://github.com/huggingface/lerobot/blob/main/pyproject.toml) · [LeRobot RealSense 相机类](https://github.com/huggingface/lerobot/blob/main/src/lerobot/cameras/realsense/camera_realsense.py) · [RF-DETR](https://github.com/roboflow/rf-detr) · [SAM 2 代码](https://github.com/facebookresearch/sam2) · [SAM 3 代码](https://github.com/facebookresearch/sam3) · [Detectron2](https://github.com/facebookresearch/detectron2) · [EdgeTAM](https://github.com/facebookresearch/EdgeTAM) · [DINOv2 代码](https://github.com/facebookresearch/dinov2) · [DINOv3](https://github.com/facebookresearch/dinov3) · [Ultralytics](https://github.com/ultralytics/ultralytics) · [nvdiffrast](https://github.com/NVlabs/nvdiffrast) · [pytorch_kinematics](https://github.com/UM-ARM-Lab/pytorch_kinematics) · [Pinocchio](https://github.com/stack-of-tasks/pinocchio) · [placo](https://github.com/Rhoban/placo) · [ikpy](https://github.com/Phylliade/ikpy) · [HiGHS](https://github.com/ERGO-Code/HiGHS) · [TrackEval](https://github.com/JonathonLuiten/TrackEval) · [MOT-DETR 代码](https://github.com/drapado/mot-detr) · [AgriSORT 代码](https://github.com/Lio320/AgriSORT) · [ByteTrack 代码](https://github.com/ifzhang/ByteTrack) · [O-MaMa 代码](https://github.com/Maria-SanVil/O-MaMa) · [VGGT-Segmentor 代码](https://github.com/buaa-colalab/VGGT-S) · [mot_neural_solver](https://github.com/dvl-tum/mot_neural_solver) · [GNN-CCA 代码](https://github.com/elun15/GNN-Cross-Camera-Association) · [lme4](https://github.com/lme4/lme4) · [uv](https://github.com/astral-sh/uv) · [ruff](https://github.com/astral-sh/ruff) · [pre-commit](https://github.com/pre-commit/pre-commit) · [pyright](https://github.com/microsoft/pyright) · [Hydra](https://github.com/facebookresearch/hydra) · [MLflow](https://github.com/mlflow/mlflow) · [DVC](https://github.com/iterative/dvc)

**流程与许可证：** [OSF](https://osf.io) · [Conventional Commits](https://www.conventionalcommits.org/en/v1.0.0/) · [MADR](https://github.com/adr/madr) · [GitHub 自托管运行器安全](https://github.com/github/docs/blob/main/data/reusables/actions/self-hosted-runner-security.md) · [choosealicense 许可证元数据](https://github.com/github/choosealicense.com/tree/gh-pages/_licenses)

</details>
