# Round 3: scenario tournament. Is there a better scenario than fruit harvesting?
Generated 2026-12-13 from a 12-agent workflow: 4 independent scouts (Yin strengths, real-world need, research frontier, feasibility + local), a curator, 3 adversarial verifiers, 3 blind judges (advisor, reviewer and execution lenses) and a final critic. The baseline was anonymized as P1 for the judges. Precedence: the final decision and verifier verdicts override scout text. Claims marked UNVERIFIED (including patent claim scope, seen only at snippet level) must be checked before use.
## Final decision
- Verdict: **baseline_remains_best** (medium confidence). Winner: P1 (baseline): Fruit-harvesting identity handoff ("Don't Pick the Twin"), strengthened with ideas from P3/P2/P4/P5/P6
- Answer to the user's question: of the five alternatives, none is clearly better than harvesting. Only the surgical needle ledger (P3) comes close on paper. It is better on stakes and venue fit, but it is a weaker bet for a student who wants a multi-camera ROBOTICS project, and it depends on more things nobody has shown yet.
- Aggregate: P1 Borda 14 (ranks 1/2/1). P3 and P6 both score 10 (P3 ranks 2/1/5; P6 ranks 3/3/2). Two of the three judges put P1 first, and no judge named a clear winner other than P1. On every lens P1 is either first or within noise of first; P3's rank swings from 1 to 5.
- Why P1 holds: (1) it is the only candidate with quantitative evidence that a second camera matters: base camera only 0% vs finger camera 87.5% lab / 85% field (Detect2Grasp), fixed+wrist fusion 24.02 -> 4.40 mm (Beldek), and the global camera sees only 40.3% of clusters (CLASP); (2) it is the most robotics-native, and that fills the gap Basak left while Yin's homepage recruits Robotics PhD students; (3) it can start in simulation and run on a year-round mock-up with no IRB and no partner on the critical path; (4) if its core claim fails (geometry is enough), the fallbacks are still multi-camera; (5) it has the lowest scoop risk.
- Caveat on P1's evidence (the reviewer judge's point, which I accept): those numbers show that a close second camera helps REACHING. They do not show that identity handoff is the bottleneck. So P1's real multi-camera-necessity score for the identity contribution is nearer 5-6 than 7. Even after that discount, P1 still leads on feasibility and robotics content.
- Decisive checks I ran on arXiv, with no WebSearch cost: 'fruit eye-in-hand eye-to-hand', 'harvesting robot fixed camera wrist camera', 'cross-view fruit association robot', 'wrist camera identity handoff', 'strawberry harvesting tracking wrist' and 'fruit tracking robot arm camera kinematics'. None found a new fixed-to-wrist multi-instance fruit-identity paper. The only hits were CLASP, Detect2Grasp, a 2026 strawberry spectral-sensing arm (2606.28555) and an orchard pruning servoing paper (2504.07309), none of which is a scoop.
- Decisive checks on P3 (3 WebSearch calls of the 10 allowed). New prior art that the P3 dossier did not have: a Stanford patent family titled 'Method for monitoring object flow within a surgical space during a surgery' (US 11,583,360; US 11,666,409; US 12,605,223; inventors include Amanatullah, Nazerali, Zhao and Haque). Per search snippets it uses cameras to track a needle at the needle driver. If the needle disappears from the driver and is not near the patient or a disposal container, it logs a loss event and can raise an alarm. A later filing adds a probability map of where the lost needle probably is. A related Stanford application (US 2023/0172683) uses fixed optical sensors plus a mobile camera that tracks needle drivers. Separately, a 'Wireless-enabled surgical suture needle' patent (USPTO 12408911) states that existing trackers cannot count or locate suture needles, which supports the need but also weakens the argument that needles cannot be tagged. Claim language is UNVERIFIED (the patent hosts are proxy-blocked) and endoscope coverage is unknown. Even so, this pre-empts P3's room-side ledger, loss alarm and last-seen localization ideas, so its novelty narrows to the endoscope-to-room, cross-trocar in/out-of-body link alone. No deployed or peer-reviewed system that detects needle drops from endoscopic video was found.
- P3's remaining blockers have not changed: no published recall for suture needles seen by room cameras; no SBU surgeon or educator identified; real OR data needs IRB/HIPAA; with one needle at a time the association may reduce to a state machine; the robot only holds the scope. Its upside is real, but three independent prerequisites must all come true before it beats P1.
- P6 (HRC assembly) is the most Yin-native, but its own verifier rates multi-camera necessity about 4/10. Three fixed cameras already beat a single view for improperly fastened screws (2509.23815), OCWM, STORM-PSR, HEIR and MaskHarness crowd the area, and instrumented tools solve powered fasteners. If its multi-camera claim fails, the fallbacks are single-stream.
- P4 (lab custody), P2 (SPD instruments) and P5 (moles) each fail their main multi-camera argument. In P4, tags plus slot bookkeeping already handle identity, and GraphGit already runs fixed + wrist cameras. In P2, the inverted ISMR evidence shows one calibrated top-down camera suffices, and Zhou & Wachs already present instruments to a fixed sensor. In P5, iToBoS plans one close-up per mapped mole, so the link between image and mole is fixed by design, and Canfield sells dermoscopy-to-body-map tagging.
- Recommendation: keep harvesting as the main line, add the strengthening ideas below, and ask Yin at the first meeting whether agriculture is acceptable. If he says no, the pivots in order are: P6 tool-less clip plate on the same rig, or P3, only if he prefers MICCAI and a surgical educator commits and its pilot passes. Scratch files (arXiv parser and raw results only): /tmp/claude-0/s/592002887141/scratchpad/wf3/final-critic/

### Bias checks
- Novelty bias: not observed. The judges did not favour the unfamiliar; if anything the risk ran the other way (status quo / anchoring). P1 was the labelled baseline, coded P1 and listed first, which could give it a position advantage. Check: P1's lead rests on criteria with verified evidence (feasibility 8; quantitative second-camera evidence; robotics content), not on novelty, where P3 scored higher (6.7 vs 5.7). After I discount P1's necessity score for the identity contribution specifically, it still leads.
- Evidence asymmetry: the baseline went through two fact-check rounds, the alternatives through one. Those single rounds mostly corrected alternatives DOWNWARD (S1's evidence turned out inverted; S7 is solved by construction; S6 is crowded; S4 is solved by tags). My own checks today found no new problem for P1 but did find new prior art against P3 (the Stanford object-flow patent family). On balance, the unequal vetting favoured P3 slightly, not P1. P1's two rounds also mean its weaknesses (harmless twin, geometry may saturate, MSU's one-camera argument) are better documented than the alternatives' weaknesses.
- Judge disagreement: P3's ranks are 2/1/5 and P1's are 1/2/1. The disagreement comes from how much weight each lens puts on feasibility and partner dependence, which is legitimate, not noise. Under the reviewer lens P3 leads only 6.3 vs 6.0, and that lens ignores execution risk and the student's robotics goal. P6 is stable at 3/3/2.
- Unverified load-bearing claims: for P1, whether geometry-only FK handoff already saturates (needs the pilot), whether Yin accepts agriculture, and whether indoor plants fruit year-round. For P3, needle detectability from room cameras, a surgeon partner, access to the training da Vinci, and the scope of the Stanford patent claims (snippet-level only). For P6, whether glasses SLAM is available. None of these can be settled by search. The P1 items are cheap to settle (a simulator, and one question to Yin); the P3 items are expensive (partner, IRB, detection pilot).
- Does the winner's edge survive the killer objections? Partly. P1's own objections (a wrong ripe twin is usually harmless; geometry may suffice; MSU says one fixed camera suffices; agriculture is not Yin's venue) cap it at an RA-L/ICRA benchmark-plus-method paper unless the pilot finds regions where geometry fails. However, the alternatives' killer objections hit their central multi-camera or novelty claims directly, while P1's leave the two-camera system and the benchmark standing.
- Advocacy check: the alternatives' dossiers were drafted to argue FOR them, and the verifiers cut them back hard. The baseline's dossier, by contrast, lists its weaknesses openly. That reduces the risk that P1 is being oversold relative to the others.

### Ranking vs baseline

**P1 Fruit-harvesting identity handoff (Don't Pick the Twin)** (is_baseline)

- Why: Only candidate with quantitative evidence that a second camera is needed. Robotics-native, so it fills Yin's robotics gap after Basak left. Cheapest and lowest-risk to execute (simulation-first go/no-go, year-round mock-ups, no IRB). Fallbacks stay multi-camera. Lowest scoop risk: today's arXiv checks found nothing new.
- Main weakness: The evidence shows a second camera helps reaching, not that identity handoff is the bottleneck. Geometry-only FK back-projection may already solve most cases, and picking a wrong ripe twin is usually harmless. Its contribution could therefore shrink to a benchmark plus a failure-region map, in a domain Yin has never published in.
- Evidence: Base-camera-only reaching 0% vs finger-camera servoing 87.5% lab / 85% field <https://arxiv.org/abs/2501.19395>
- Evidence: Fixed + wrist fusion cuts picking-point error 24.02 -> 4.40 mm; success 77.7 -> 88.8% <https://arxiv.org/abs/2502.12406>
- Evidence: Global camera sees only 40.3% of blueberry clusters <https://arxiv.org/abs/2609.18051>
- Evidence: MSU: 80% over 1,738 apple picks with one fixed ToF camera, yet the discussion says an end-effector camera would enable final-approach servoing <https://arxiv.org/abs/2606.14089>
- Evidence: Closest Dec 2026 work is apple-picking learning from demonstration with in-hand camera + ToF, not a cross-view identity scoop <https://arxiv.org/abs/2612.04687>

**P3 Nothing Left Behind: room-camera + robot-held endoscope needle ledger** (worse)

- Why: Narrowly worse as a bet, though comparable on paper. It beats P1 on stakes (a retained needle is a serious reportable event, and the in/out-of-body answer decides whether to X-ray) and on MICCAI fit (Yin is AC 2026; PhysioSplat code reuse). Against it: the robot only holds the scope; the views do not overlap, so FK handoff does not transfer; needle detection from room cameras is unproven; there is no surgeon partner; clinical data needs IRB/HIPAA. New today: a Stanford patent family already claims camera-based needle-flow monitoring with loss-event alarms and lost-needle probability maps, which narrows novelty to the endoscope-to-room link.
- Main weakness: Three independent unproven prerequisites: suture-needle or needle-event detection at room-camera distance (no published recall), an SBU surgeon or educator committing, and the endoscope + manual-count baseline actually failing. On top of that, the robotics content is thin and there is patent prior art on the room-side ledger.
- Evidence: Trocar blind spot: RB1 needle trapped in an AirSeal inflow mechanism, not visible laparoscopically <https://www.ncbi.nlm.nih.gov/pmc/articles/PMC6036700/>
- Evidence: JSLS 2014 survey: ~64% of MIS surgeons have lost a needle; removal through a port is a common loss situation <https://pmc.ncbi.nlm.nih.gov/articles/PMC4254476>
- Evidence: Stanford patent 'Method for monitoring object flow within a surgical space during a surgery': cameras track the needle at the needle driver and log a loss event when it disappears away from the patient or disposal (search snippet; claims UNVERIFIED) <https://patents.google.com/patent/US11666409>
- Evidence: Wireless-enabled suture needle patent: existing trackers cannot count or locate small objects such as suture needles (search snippet) <https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/12408911>
- Evidence: Endoscope-only needle tracking exists (single needle, single endoscope, no count ledger) <https://arxiv.org/abs/2109.12722>

**P6 Which Screw Is Done? Ego + exo + wrist instance-state ledger for HRC assembly** (worse)

- Why: The most Yin-native domain (NRI smart-factory HRC, assembly activity recognition, PoseRAC repetition counting) on the same cheap rig with no seasonality. But its verifier rates multi-camera necessity about 4/10, the field is crowded and moving fast, and if the multi-camera claim fails its fallbacks are single-stream. Best used as a second testbed or HRC pivot, not as the main project.
- Main weakness: 'Just add fixed cameras' and instrumented tools are published or commercial answers, and the stakes rest on trade press only.
- Evidence: Three static cameras already beat a single view at detecting improperly fastened screws <https://arxiv.org/abs/2509.23815>
- Evidence: OCWM: per-component absent / in-progress / in-place state from a single stream <https://arxiv.org/abs/2612.10137>
- Evidence: HEIR already pairs human egocentric video with robot head + wrist cameras <https://arxiv.org/abs/2611.17238>
- Evidence: Yin co-authored PoseRAC repetition counting, robust to viewpoint change <https://arxiv.org/abs/2308.08632>

**P4 LabCustody: fixed + wrist chain-of-custody on lab benches / BNL hutch** (worse)

- Why: Best local funding story (SBU-BNL seed, BNL-led DART, an SBU co-author already on the BNL robot paper) and the ledger code transfers almost 1:1. But labs can tag containers, and the BNL robot already handles identity with ArUco markers, a barcode garage and one wrist camera. GraphGit already runs fixed + wrist cameras with robot-vs-person attribution. There are no failure rates, and venue fit with Yin is weak.
- Main weakness: Tags and slot bookkeeping already solve identity, so the multi-camera need is only a narrow residual problem.
- Evidence: BNL CMS robot: wrist-only Zivid camera, ArUco grid + barcode-defined garage, no failure statistics <https://arxiv.org/abs/2608.19280>
- Evidence: GraphGit: fixed D435i + wrist fisheye, versioned object memory, robot-vs-person attribution <https://arxiv.org/abs/2612.13192>

**P2 Right Tray, No Twins: SPD look-alike surgical instruments** (worse)

- Why: Concrete error-rate data (wrong specification 175 of 398 packaging errors), but the central multi-camera evidence is inverted. One calibrated top-down camera reports high accuracy on look-alikes, a grasp-and-present fixed-sensor station already exists, the robot knows which instrument it grasped, and grasping specular, hinged instruments is an engineering sink.
- Main weakness: A moving wrist camera with FK handoff is not shown to be necessary; a single calibrated camera, a presentation station or DataMatrix codes cover the case.
- Evidence: ISMR 2026: one calibrated top-down camera, high perception accuracy on 31 instruments including 2 vs 3 mm punches <https://arxiv.org/abs/2602.01679>
- Evidence: Zhou & Wachs 2017: grasp and present to a fixed optical sensor, 95.6% recognition <https://engineering.purdue.edu/isat/surgical-instrument-recognition-via-vision-and-manipulation>

**P5 Which Mole Is This? TBP -> robot-held dermoscopy handoff** (worse)

- Why: Two optical roles are physically necessary, but the iToBoS scanner plans each close-up for one mapped mole, so linking images to moles is solved by construction. Canfield already markets dermoscopy-to-body-map tagging. Patient IRB and a robot-safety review are required, and no SBU dermatologist is confirmed.
- Main weakness: Its own NO-GO condition (geometry-only error under 1%) is likely to trigger, and there is no patient access.
- Evidence: iToBoS: four UR10s, per-mole planned close-ups at 30 cm, DHM avatar for correspondence, no association metrics <https://arxiv.org/abs/2609.10169>
- Evidence: Canfield Vectra WB360 links dermoscopy images to unique body-map lesion numbers (vendor claim) <https://canfieldsci.com/imaging-systems/vectra-wb360-imaging-system>

### Plan (baseline strengthened with grafts)

BASELINE WINS. Below is how to make it stronger using the best ideas from the alternatives. Nothing new is claimed as fact; items to measure are labelled as such.

1) Scenario (unchanged core). Tabletop strawberry or cherry-tomato truss mock-up in the lab, year-round. A fixed RGB-D global camera keeps a per-fruit ledger. A wrist camera on an SO-101 receives identity through the FK prior T_g<-w(t) = T_g<-base * FK(q_{t-d}) * X with propagated covariance. A Bise-style sliding-window LP/ILP handles births, deaths, gaps and write-back. Real plants come only in an optional June field capture on Long Island.

2) Raise the stakes, borrowing from P5 and P2/P4. Make the identity error matter by design. The global camera decides to pick from information the wrist close-up cannot recompute: whole-surface ripeness or a defect flag visible only from the global view, a 'do-not-pick' or phenotyping tag, a pick order chosen to avoid knocking neighbours. Plant HARMFUL twins (an unripe or flagged look-alike beside the target) and report WTR split into harmful and harmless swaps. Add the P5 insight in the monitoring variant (report S4): wrist close-ups written into the wrong fruit record corrupt per-fruit histories. The fraction of harmful swaps must be MEASURED, not asserted.

3) A method contribution that survives even if geometry is mostly enough, borrowing from P2/P4. Add a calibrated verify-before-irreversible policy. Before the cut, estimate P(wrong twin) from the LP posterior. Take an extra wrist look or abstain only when P(wrong) x harm exceeds the time cost. Report a risk-coverage curve (harmful-swap rate vs seconds per pick). This answers the reviewer objection that the LP is over-engineering, because the solver's posterior becomes the decision variable.

4) Ledger conservation, borrowing from P3. Use hard count conservation per plant: detected = in ledger + picked + dropped. Treat the gripper and the bin as 'portal' nodes. A fruit that leaves the wrist view must either reach the bin or be flagged as dropped by the global camera. This gives alarm-style metrics without needing a clinical partner.

5) A generality testbed, borrowing from P6. After the go/no-go, run the same rig and ledger code on a 3D-printed plate of identical tool-less clips or push-pins as a non-agricultural second domain. This defuses the objection that agriculture is not Yin's venue and supports a two-domain CVPR-style claim. Its role is generality, not motivation.

Data/hardware/cost: SO-101 leader+follower $229.88 (verified BOM). Wrist D405 or a UVC finger camera, fixed D435i/Orbbec, frame, ChArUco board, magnetic artificial fruit with hidden fiducials for ground truth: about $1.2-1.8k total (estimate; check D405 supply after the Cognex-RealSense deal). Offline data: DROID for real FK/projection residuals, Helios/AgML synthetic paired renders, WUR tomato and AgriSORT for wrist-camera MOT baselines.

Local partners (none contacted yet): the SBU vertical-farm cobot group (Mahalingam et al., ICRA 2024; Chakraborty/Ramakrishnan with CubicAcres); the Cornell Center for Agricultural Robotics and Intelligence (LIHREC is one of its three field sites); Long Island U-pick farms with owner permission (late May to early July). Funding: NSF FRR 27-501 (rolling). Whether NSF-NIFA DCL 24-080 applies to 27-501 is unconfirmed. The FY27 NSF budget is a risk.

First 2 weeks (go/no-go):
- Days 1-4: numpy Monte Carlo failure-region simulator: fruit constellations; depth noise from the literature (3.13 mm at 30 cm vs 24.72 mm at 150 cm, as cited by CLASP); FK, hand-eye and latency noise. Baselines B3 (Robofruit-style back-projection) and B5 (kinematic projection + Hungarian).
- Days 5-8: about 50 DROID projection residuals; build and calibrate the SO-101 and measure its real FK and hand-eye error.
- Days 9-12: 20 real approaches on fiducial-marked artificial twins, including planted harmful twins.
- Days 13-14: failure-region map, a 20 s 'wrong twin' video, 5 slides.
GO for the learned and association parts if the best geometric baseline's WTR is at or above a pre-registered 2-3% in the realistic region (twin spacing within about one fruit diameter, global depth sigma about 25 mm) under the measured SO-101 error. Otherwise NO-GO for the embeddings: pivot to benchmark + failure-region map + LP births/deaths/write-back + calibrated verify-before-pick + W2G ('Two Eyes, One Label'). Scenario-level kill switch: if Yin rejects agriculture as the testbed, move the same rig and ledger to the P6 clip plate. P3 is a fallback only if he prefers MICCAI AND a surgical educator commits AND P3's own pilot passes (port-view event recall of at least 80%; the endoscope + manual-count baseline misclassifying at least 25-30% of planted losses).

Pitch to Yin: a one-page email with three numbers (0% vs 85-87.5%, 40.3%, MSU's own call for end-effector servoing). The framing: 'cell-lineage global data association with a kinematically posed moving microscope', linked to his work with Bise and Kanade, Exo2EgoPolicy (known-but-noisy extrinsics, many look-alike instances) and SplitDiffGrasp's cross-view encoder. Lead with the failure-region map and benchmark, not the solver. State openly that geometry may be enough. Ask four questions, including whether agriculture is acceptable as the main testbed and whether he prefers a benchmark (RA-L/ICRA) or a method (CVPR) first paper.

Risks:
- Geometry saturates: mitigated by points 3-4 and the fallbacks.
- Yin declines agriculture: ask at the first meeting; the pivots are ready.
- Artificial-fruit realism: add potted plants and a June field subset.
- SO-101 backlash: upgrade to a Lite 6 if the measured FK error dominates.
- Scoop: check arXiv monthly; Velasquez 2612.04687 is not a scoop.
- NSF budget: keep costs low and diversify funding.

### Portfolio option

A narrow, sequenced portfolio is better than P1 alone: one method on two testbeds that share a rig. The method is a kinematically-linked ledger with births, deaths and gaps, plus calibrated verify-before-act. Testbed 1 is harvesting, the main and motivating one. Testbed 2 is a P6-style plate of identical tool-less clips, added only after the go/no-go and run on the same SO-101 rig with the same code. Extra cost is small: printed plates and clips (unverified estimate, a few hundred USD at most). It addresses three of P1's weaknesses: seasonality, the objection that agriculture is not Yin's venue, and the risk of being read as an application paper. It also gives a two-domain generality claim that CVPR/ECCV reviewers and Yin's own taste reward. It is NOT better to run P1 and P3 in parallel. P3's views do not overlap, so the FK handoff does not transfer and it becomes a different non-overlapping MTMC problem. It also needs its own surgeon, IRB and detection pilot track, which would split one first-year student across two partner-dependent efforts. Keep P3 as a conditional pivot, not a second testbed. P4 (bench) could also reuse the code, but tags solve its identity problem, so it adds little scientifically. The main risk of any portfolio is dilution. Keep the second testbed to one experiment table until the first paper is submitted.

### Open questions
- Does Prof. Yin accept agriculture as the main testbed, or does he prefer HRC (P6) or surgical/MICCAI work (P3)? This is the single largest unknown, and it is free to answer at the first meeting.
- Does geometry-only FK back-projection already give a wrong-twin rate under 2-3% in realistic conditions on a low-cost arm? This decides whether learned association is a contribution or whether the paper becomes a benchmark plus failure map.
- What fraction of twin swaps are actually harmful (unripe, defective, or flagged fruit) in real tabletop strawberry or truss tomato canopies? This is unmeasured and decides P1's stakes argument.
- Do the Stanford object-flow patents (US 11,583,360 / 11,666,409 / 12,605,223; US 2023/0172683) cover endoscopic or laparoscopic video, or only room cameras? The claims were seen only at snippet level, and this decides P3's remaining novelty.
- Can suture needles, or needle-loaded instruments at the trocar, be detected from room cameras at 0.5-1 m with at least 80% recall? Nothing has been published; this decides whether P3 is viable at all.
- Is an SBU surgeon or surgical educator, with access to the training-only da Vinci, willing to collaborate? Without one, P3 stays phantom-only.
- Do indoor day-neutral strawberries or cherry tomatoes fruit year-round in a lab or the SBU micro-farm? This is unverified and affects P1's off-season realism.
- Warehouse picking of look-alike SKUs was not evaluated in this search, even though it has a natural Amazon link through Yin's Exo2EgoPolicy co-authors and Basak. ARMBench (arXiv 2303.16382, Amazon) already provides pre-pick, transfer and post-placement object-identification data, so the gap would need checking before it is proposed.
- Before applying, confirm the SBU CS Fall 2027 PhD deadline and re-read Yin's homepage recruiting note; both come from snippets only.

## Aggregate of the blind judges (Borda; higher is better)

| code | id | scenario | Borda | mean rank | mean overall |
|---|---|---|---|---|---|
| P1 | BASE | Fruit-harvesting identity handoff | 14 | 1.33 | 6.50 |
| P6 | S6 | Which Screw Is Done? Ego + exo + wrist instance-state ledger for human-robot collaborative assembly | 10 | 2.67 | 5.50 |
| P3 | S2 | Nothing Left Behind: a cross-boundary needle ledger linking room cameras and a robot-held endoscope in laparoscopic / robot-assisted surgery | 10 | 2.67 | 5.43 |
| P4 | S4 | LabCustody: fixed + wrist camera chain-of-custody and verify-before-irreversible for look-alike samples on shared lab benches and in a human-free synchrotron hutch (BNL NSLS-II) | 5 | 4.33 | 4.13 |
| P2 | S1 | Right Tray, No Twins: fixed + wrist camera identity, count ledger and active close-up verification of look-alike surgical instruments in hospital sterile processing (SPD) | 4 | 4.67 | 4.03 |
| P5 | S7 | Which Mole Is This? Global total-body camera to robot-held dermoscopic close-up identity handoff for look-alike nevi | 2 | 5.33 | 3.50 |

## Judge rankings

### Judge: advisor. clear_winner = none

Lens: Prof. Yin as advisor. Under this lens no candidate clearly beats harvesting. P1 ranks first, but the gap to P3 is within noise. P1 wins on filling his robotics/manipulation gap, on direct reuse of his overlapping-view tracking/LP and grasping code, on quantitative multi-camera evidence and on feasibility. P3 wins on home venue (MICCAI, where he is AC 2026), on continuity with his surgical work (PhysioSplat code) and on stakes. Which one leads depends on how much weight one gives 'robotics student' vs 'MICCAI paper'. Hence clear_winner = none, with P1 ranked first. P6 is the most familiar domain for Yin, but it loses on novelty (crowded by OCWM, STORM-PSR, HEIR, MaskHarness) and on multi-camera necessity. P4 has the best local funding, but tags and slot bookkeeping largely solve identity in labs. P2's main multi-camera evidence is inverted. P5 is effectively scooped by iToBoS and Canfield and needs patient access. Checks done in this task (arXiv only; no WebSearch used): (1) Yin's arXiv author listing shows no robotics or 3D preprint since Basak left; Oct-Nov 2026 output is CT deep image prior, any-order generation, SANEval and GLARE. This supports the robotics-gap argument for P1 over P3/P6. (2) arXiv queries ('needle tracking endoscope', 'retained surgical item', 'harvesting eye-in-hand eye-to-hand', 'harvesting robot wrist camera', 'assembly state egocentric robot wrist') found no new scoop for P1, P3 or P6 beyond items already in the dossiers (PinPoint, CLASP, Velasquez 2612.04687, OrchardBench). Not verified here and treated as uncertainty: Yin's personal preference between agriculture and surgical safety, whether an SBU surgeon or educator would partner (decisive for P3), and suture-needle detectability in room cameras (decisive for P3). A practical reading for the student: keep harvesting as the primary testbed. If Yin signals a preference for MICCAI work and a surgical educator commits, P3 is the credible pivot, because it keeps the ledger/LP core and adds his surgical reconstruction code. Its pilot GO conditions (port-view event recall of at least 80%, and the B4 endoscope-plus-manual-count baseline failing the in/out-of-body test) should be met before switching. Scratch files: /tmp/claude-0/s/592002887141/scratchpad/wf3/judge-yin/ (arXiv query parser and raw results only).

- 1. P1 (overall 6.5): Seen from Yin's side as advisor, this is the only candidate where his tracking lineage and his current robotics code are both the core of the project. Bise/Yin/Kanade-style sliding-window LP runs over views that genuinely overlap, joined by an FK prior. The same arm, grasping and cross-view setting carries forward SplitDiffGrasp (K=4 MultiViewEncoder) and Exo2EgoPolicy. It also fills the robotics gap: his arXiv listing, checked in this task, shows no robotics or 3D preprint since Basak left (Oct-Nov 2026 output is CT, any-order generation and listening heads). The multi-camera evidence is the only quantitative evidence among the six: Detect2Grasp base camera 0% vs finger camera 87.5%/85%, Beldek 24.02->4.40 mm, CLASP global camera sees 40.3%. Feasibility is the best: SO-101 rig, year-round mock-ups. Penalties under this lens: (1) he has no agriculture papers, so he would have to accept a new application domain, though the CV problem itself is familiar to him. (2) A benchmark/RA-L/ICRA paper is more likely than a CVPR/ECCV method paper, and his taste runs to method papers. If the go/no-go pilot shows geometry-only FK back-projection is enough, the method contribution shrinks to a benchmark plus a failure-region map. (3) Wrong-but-ripe twins are mostly harmless, so the stakes are modest. (4) Funding (FRR, NIFA DCL) would be new money for his lab, not an extension of an existing grant. My arXiv queries (harvesting eye-in-hand/eye-to-hand, harvesting wrist camera) found no new scoop beyond Velasquez 2612.04687, which the baseline already lists.
- 2. P3 (overall 6): This is the strongest alternative under the Yin lens, and the gap to P1 is within noise. For it: MICCAI is his home venue (AC 2026), and he holds a BMI appointment. PhysioSplat's rigid-tool/deformable-tissue split (verified in its repo) can be reused for last-seen localization in a tissue frame. Bise-style LP with births, deaths and gaps becomes the core ledger solver. CCDNet (small targets among distractors) and his HRC activity-recognition work map onto tiny specular needles and portal-event detection. Stakes are real: a retained needle is a serious reportable event, near-miss count events mostly involve needles (76% at Mayo), and discrepancies have a PPV of about 1.6%. Against it as a PhD project with him: (1) the robot only holds and steers the scope, so it barely fills the robotics/manipulation gap he is recruiting for. (2) The views do not overlap, so the FK handoff primitive does not transfer. The problem becomes non-overlapping MTMC, and in one-needle-at-a-time workflows it may reduce to a timestamped state machine. (3) The decisive technical risk is unproven: no published recall exists for suture needles seen by room cameras. (4) There is no surgeon partner, and clinical data needs 6-12 months or more of IRB/HIPAA work. A phantom-only benchmark is a weaker MICCAI main-track submission. (5) Funding is weak in 2026 (AHRQ cuts; FRR fit marginal; NIH calls unverified). Room-side camera sharps tracking is already patented. My arXiv checks (needle tracking endoscope; retained surgical item) found no academic room-plus-endoscope ledger, so the novelty claim holds for now. It would overtake P1 only if a surgical educator commits early and the pilot passes both GO conditions: port-view event recall of at least 80%, and B4 (endoscope-only tracking plus manual count) failing the in/out-of-body test.
- 3. P6 (overall 5.5): This is the most Yin-native domain. Supporting record: NSF NRI smart-factory HRC (investigator, project ended); fine-grained assembly activity recognition; PoseRAC repetition counting (2308.08632, which my arXiv listing check confirms as a Yin co-authored paper); the action-anticipation work of current student Moniruzzaman; Bise LP for event-to-slot assignment. He would not need to learn a new domain, and CVPR/ICRA/RO-MAN fit. Under the advisor lens it still loses to P1/P3 because a new PhD needs a defensible first paper, and this space is crowded and moving fast. OCWM (Dec 2026) already does per-component absent/in-progress/in-place state. STORM-PSR handles occlusion from a single egocentric stream. HEIR already pairs human ego video with robot head and wrist cameras. MaskHarness grounds identical instances with head plus wrist views. A three-camera static QC system (EUSIPCO 2025) beats single view for improperly fastened screws. The verifier's own necessity estimate is about 4/10. Instrumented tools and tool tracking solve powered fasteners, and the stakes rest on trade press. It also returns Yin to a line that ended with the Leu NRI grant, rather than continuing his 2025-2026 3D/grasping/surgical work. The Exo2EgoPolicy hook is weaker than first pitched: it is not a head-camera registration method. Feasibility is high: tabletop, cheap, minimal-risk IRB.
- 4. P4 (overall 4): This has the best local funding story for his lab. SBU-BNL seed grants are overhead-free, he has a prior SBU-BNL seed (medium confidence), BNL leads DART, and an SBU Mechanical Engineering co-author is already on the BNL robot paper. The bench version reuses the ledger code almost 1:1. As a main PhD project under his supervision, however: (1) identity is mostly solved by tags and slot bookkeeping. The BNL robot runs a single wrist camera with an ArUco grid and a barcode garage, and labs can tag containers where fruit cannot be tagged. (2) GraphGit (Dec 2026) already runs fixed plus wrist cameras with robot-vs-person attribution, and OCC4M, Ledger, LabRobFail and multimodal behavior trees crowd the rest. (3) No wrong-sample or fault rates exist for robot labs. (4) Venues (CASE, Digital Discovery) are off his home list. (5) The hutch variant depends on DOE O 142.3C access, which could block a student from a Country of Risk; the student's nationality is unknown. Best used as a funded side testbed for the ledger code, not as the thesis.
- 5. P2 (overall 3.5): The recognition side fits his few-shot and label-efficiency students (DOTGraph, AMiF hard negatives, annotation-efficient counting), and the BMI appointment helps. His tracking core, though, becomes near-trivial bookkeeping, because the robot knows which instrument it grasped. Decisive against: the central multi-camera evidence is inverted. ISMR 2026's 'struggle' sentence describes a pilot ResNet-18; the final single calibrated top-down camera reports high accuracy on the same look-alike pairs. Overview plus close-up recognition in clutter exists (Zhou & Wachs 2017, a fixed presentation sensor, 95.6%), and heap singulation dates to GE's ICRA 2014 system. DataMatrix/RFID marking can turn identity into code reading. Grasping flat, specular, hinged instruments with an SO-101 is an engineering sink that produces no CV paper. There is no hospital partner, and the venues are ICRA/ISMR rather than CVPR/MICCAI main track. The harm per error is mostly OR delay.
- 6. P5 (overall 3): It is MICCAI-adjacent and cell-like (births are new nevi, deaths are excisions), and two optical roles are physically necessary (TBP vs dermoscopic resolution). From the advisor's side, though, it is the weakest bet. The iToBoS group already has the multi-robot scanner, real patients, per-mole planned close-ups and a DHM avatar for correspondence, so image-to-lesion linking is solved by construction. Canfield markets dermoscopy-to-map tagging. A fixed-to-moving handoff for a supine patient with planned views may already be under 1% error, so the project's own NO-GO could trigger. Meaningful results need patients, IRB approval for sensitive skin photos and a robot-near-patient safety review. No SBU dermatology partner is confirmed, so a new student would be limited to phantoms, which is a weak basis for MICCAI. Yin has no dermatology record, the funding routes are unverified, and the stakes rhetoric was partly overstated (20/664 dermatologic wrong-site reports).

### Judge: reviewer. clear_winner = none

Verdict as a top-venue reviewer: no candidate clearly beats harvesting. Only P3 (the surgical needle ledger) is competitive. It scores higher on significance (a retained needle is a never-event, and the in/out-of-body question drives X-ray decisions) and on novelty. It scores lower on quantitative evidence for multi-camera necessity, on detection feasibility, on clinical realism and on robotics content. The gap is within noise (6.3 vs 6.0), so clear_winner is none. P3 should be called better than harvesting only if its two-week pilot passes: needle or needle-event recall of at least 80% in the port view, and endoscope + manual-count baseline B4 misclassifying at least 25-30% of planted losses. If needles cannot be detected at room distances, or B4 already resolves nearly every planted loss, harvesting stays the main scenario. A practical framing for the student: harvesting remains the default robotics-native main line, and P3 is the strongest MICCAI-side alternative or second application; it is the only one worth an early pilot. P6 is the HRC fallback if Yin prefers it. P5, P4 and P2 do not beat harvesting.

Checks I ran in this task (scratch: /tmp/claude-0/s/592002887141/scratchpad/wf3/judge-reviewer/):
- About 14 arXiv keyword queries (needle tracking, lost needle, retained foreign object, trocar camera, needle detection laparoscopic, harvesting wrist camera, fruit eye-in-hand, cross-view fruit). They found no academic room-plus-endoscope needle ledger and no new harvesting identity-handoff scoop. The only new needle-tracker hit, 2612.12248, is about ultrasound and irrelevant.
- One WebSearch (of 3 allowed). No deployed AI product for retained needles and no live-OR validation were found. It surfaced the MICCAI 2021 SimSurgSkill/EndoVis challenge (arXiv 2212.04448), where an entry reportedly detected needle drops from the endoscope view alone by needle-clevis relations. I confirmed the challenge exists via its abstract; the drop-detection detail is snippet-level and UNVERIFIED. This strengthens the endoscope-only baseline P3 must beat and should be cited. It does not scoop the cross-boundary ledger.
- Patent coverage for endoscope + room-camera linking remains unsearched. A Google Patents search is required before any P3 novelty claim.

Common weakness across all six: the global LP/ILP association that ties each scenario to Yin's roots may turn out unnecessary (geometry saturates in P1, one needle at a time in P3, the robot knows its own grasp in P2, tags in P4). Every pitch should lead with the benchmark and the failure-region measurement, not with the solver.

- 1. P3 (overall 6.3): Ranked first, but only narrowly: it is the one candidate with both a real academic gap and high significance. The multi-camera need is built into the setting. The body wall splits the inside view from the outside view, and the trocar is a documented blind spot (AirSeal needle-entrapment case reports in 2018, 2021 and 2024). Removing a needle through a port is named as a common way needles get lost (JSLS 2014). Only an outside camera can answer the in-body vs out-of-body question, and that answer decides whether an X-ray is needed; count discrepancies have a PPV of only about 1.6%. My own arXiv queries ('suture needle tracking', 'retained foreign object', 'trocar camera', 'needle detection laparoscopic') found only single-endoscope needle trackers (Chiu 2109.12722, PinPoint 2603.23365, STITCH 2.0) and after-the-fact X-ray RFO work (2507.06937, 2605.24787). None of them builds a room-plus-endoscope ledger. One WebSearch found no deployed AI product for retained needles. It did find that endoscope-only needle-drop detection exists in the VR SimSurgSkill/EndoVis 2021 challenge (2212.04448; the drop-detection detail comes from a search snippet). That supports the single-camera baseline B2/B4 rather than scooping this project. How a reviewer would attack it: (1) the cameras do not overlap, so the method is classic non-overlapping MTMC network flow with portal nodes; (2) with needles passed one at a time, the ILP may be no better than a timestamped state machine; (3) nobody has shown that a 17-30 mm specular needle can be detected from a room camera, and if it cannot, the in/out claim collapses into 'instrument near trocar' event detection; (4) evaluation would be phantom-only with staged events and no clinical data. MICCAI, IPCAI or IJCARS is the realistic venue, not CVPR. The patents (US 9,168,104 / 10,765,563) already cover room-side sharps tracking. There is no quantitative evidence comparable to Detect2Grasp's 0% vs 85%. The robot's role is thin for a robotics PhD. On significance and novelty it beats harvesting; on evidence and robotics content it loses. Whether it actually comes out ahead depends on its own go/no-go pilot (needle-event recall in the port view, and B4 failing on at least 25-30% of planted losses).
- 2. P1 (overall 6): Of all six candidates, this one has the strongest quantitative evidence that two cameras are needed: base camera alone 0% vs finger camera 85-87.5% (Detect2Grasp); fixed+wrist fusion 24.02 to 4.40 mm (Beldek); the global camera sees only 40.3% of clusters (CLASP). It is also the most feasible to run year-round (SO-101 plus lab mock-ups) and produces a clean, controllable benchmark (HS@k, re-acquisition latency, wrong-twin rate, failure-region map). A top-venue reviewer would still raise three objections. First, the evidence shows that a second camera helps reaching precision, not that identity handoff is the bottleneck; MSU reaches 80% over 1,738 picks with one fixed camera. Second, Robofruit-style back-projection plus Hungarian matching may already saturate, which would make the LP and embeddings look like over-engineering. Third, picking a ripe twin is mostly harmless, so significance is modest and the work risks being read as an application paper; RA-L/ICRA is likely, CVPR is not. The novelty is a real but narrow extension of multi-object tracking with known camera motion (HortiBot, MOT-DETR, Robofruit). My arXiv check ('harvesting wrist camera', 'fruit harvesting eye-in-hand') found no new scoop beyond the known Velasquez 2612.04687. On my scores it is within noise of P3: lower stakes and novelty, but more solid evidence and feasibility, and the robotics content is native.
- 3. P6 (overall 4.8): Best Yin fit of the six: the NRI smart-factory HRC project, assembly activity recognition, and his own PoseRAC repetition counting (2308.08632). But from a reviewer's view the space is crowded and the multi-camera need is contestable. OCWM (2612.10137) already models per-component absent/in-progress/in-place state. STORM-PSR handles occlusion from a single egocentric stream. HEIR (2611.17238) already records the ego + robot-head + wrist camera triad. MaskHarness-WAM covers instance identity of look-alikes across head and wrist views. Most damaging, a three-fixed-camera system (2509.23815, EUSIPCO 2025) already beats a single view at detecting improperly fastened screws, which is exactly the 'just add fixed cameras' rebuttal. For powered fasteners, instrumented tools and tool tracking already solve the problem. The proposed pivot to tool-less clips helps but rests on a toy plate. Stakes are supported only by trade press. A strong backup if Yin prefers HRC, but not better than harvesting under this lens.
- 4. P5 (overall 4.5): The need for two optical roles is physical and strong: TBP cannot resolve dermoscopic detail (iToBoS resolves 22.1 um vs 8.8 um for contact dermoscopy), and attaching an image to the wrong lesion corrupts its history. But the specific contribution, a fixed-to-moving identity handoff, is close to solved by construction in the leading system. iToBoS (2609.10169) mounts wide-angle, ToF and dermoscopic cameras on each end-effector and plans each close-up for one mapped mole on a supine patient. Canfield WB360 already tags dermoscopy images to a body map and projects them forward (vendor claim). Longitudinal matching is published (Skin3D; Huang et al., 98.2% for subjects with more than 200 lesions). A reviewer would ask whether geometry-only error is already below 1%, and the dossier's own NO-GO allows that. Without a dermatology partner the work stays on mannequin phantoms, which MICCAI reviewers would judge unrealistic. The iToBoS group could add association metrics at any time.
- 5. P4 (overall 3.9): Best local funding story (SBU-BNL seed grants, DOE DART at BNL, and an SBU co-author already on the BNL robot paper 2608.19280), and the bench version is very feasible. But labs can tag containers and fruit cannot: the BNL robot already handles identity with an ArUco grid, a barcode garage and a single wrist Zivid. GraphGit (2612.13192) already runs a fixed D435i plus a wrist camera with versioned object memory and robot-vs-person change attribution. Multimodal behavior trees (ICRA 2025) already verify capping and insertion. No wrong-sample or fault rates exist for robot labs, so significance cannot be shown. The genuine multi-camera residual (hutch detector/motor clearance) is a fixed-camera safety problem, not identity tracking, and on-site work may face DOE O 142.3C access limits. Reviewers at CASE/ICRA would see an incremental systems paper. Best kept as a side collaboration.
- 6. P2 (overall 3.6): The stakes data are concrete: wrong specification is 175 of 398 packaging errors (Zhu 2019), defects affect 5% of cases (Alfred 2021), and Nichol 2024 reports about 10.16 min of delay per affected case. But the multi-camera case fails the reviewer test. The ISMR 2026 system (2602.01679) reports high accuracy on singulated look-alikes, including 2 vs 3 mm punches, with ONE calibrated top-down camera, and the 'struggle' quote refers to a pilot ResNet-18. Overview-plus-close-up recognition in clutter already exists (Zhou & Wachs RAS 2017, grasp and present to a fixed sensor, 95.6%), and heap singulation dates back to GE ICRA 2014. In a static tray scene the robot knows which instance it grasped, so cross-view handoff reduces to bookkeeping, and Yin's tracking lineage adds little. DataMatrix/UDI marking can make identity trivial. Grasping flat, specular, hinged instruments with an SO-101 is mostly engineering. Weakest scenario under this lens.

### Judge: execution. clear_winner = P1

Verdict under the student-execution-risk lens: none of the five alternatives beats harvesting. P1 leads P6 by a narrow but real margin.

Decisive reasons:
1. P1's go/no-go can start in simulation before buying hardware.
2. If P1's core claim fails (geometry is enough), the two-camera system still matters (Detect2Grasp: 0% vs 85-87.5%), and the planned fallbacks (benchmark plus failure-region map; 'Two Eyes, One Label') stay multi-camera. If P6's core claim fails, its fallbacks are single-stream.
3. Scoop risk is lowest for P1. My arXiv curl checks today found no new fixed-to-wrist fruit-identity paper. P6's area moved fast in Sep-Dec 2026 (OCWM, HEIR, MaskHarness).

P6 is the best hedge: same rig, no season, most advisor-native, public datasets for an offline paper. It needs an IRB determination for head-camera recordings.

P3 has the highest upside but the most external dependencies: a surgeon commitment, unproven needle detection, and IRB/HIPAA for real data. Pursue it only if Yin clearly prefers a MICCAI/surgical direction and an SBU surgical educator commits early.

P2 and P4 are cheap and regulation-light on the bench, but their pilots are likely to trigger their own NO-GO. For P2, ISMR's single top-down camera and Zhou & Wachs's presentation station already cover the case. For P4, tags plus slots already solve identity, and GraphGit is a near-scoop. P4's hutch variant may also be blocked by DOE O 142.3C for some nationals; the student's nationality is unknown and not assumed. P5 is last: iToBoS and Canfield already occupy the space, it needs patient IRB/HIPAA plus a robot-safety review, and its likely NO-GO is geometry-only handoff under 1% error.

Practical recommendation: keep P1. At the first meeting, ask Yin whether agriculture is acceptable as the testbed. That one question is P1's largest execution risk, and answering it costs nothing. If he says no, switch to P6 (HRC) or P3 (surgery, with conditions). The same rig and ledger/LP code transfers to both.

Budget: no WebSearch calls were used. UNVERIFIED items I did not check: year-round fruiting of indoor day-neutral strawberries, access to glasses with SLAM (e.g., Project Aria) for P6, and SO-101 payload for P2 instruments. Scratch files: /tmp/claude-0/s/592002887141/scratchpad/wf3/judge-exec-risk/

- 1. P1 (overall 7): Lowest-risk path to a first paper in 12-18 months.
- Cost and access: about $1.2-1.8k (SO-101 BOM $229.88 verified). Lab mock-ups run year-round. No IRB, HIPAA, biosafety or partner on the critical path.
- Pilot: the go/no-go can start as a numpy Monte Carlo failure-region simulator (fruit constellations plus measured or literature depth/FK/hand-eye noise) before any hardware exists, then 20 real SO-101 approaches.
- If the main idea fails (geometry-only FK back-projection already gives a low wrong-twin rate), fallbacks are already planned: benchmark plus failure-region map plus LP births/deaths/write-back (RA-L/workshop), and the offline label-efficiency paper 'Two Eyes, One Label'. The multi-camera system itself survives that failure, because Detect2Grasp shows base-camera-only reaching at 0% vs 85-87.5% with a finger camera. Only the learned-association contribution shrinks.
- Scoop risk is the lowest of the six. My arXiv checks today found no new fixed-to-wrist multi-instance fruit-identity paper (2612.04687 is apple-picking LfD, not a scoop).
- Real execution risks:
  - Yin has no agriculture papers. Whether he accepts agriculture as the testbed must be settled at the first meeting.
  - Wrong-twin harm is modest, which hurts the CVPR pitch.
  - The real-plant field window is only late May to early July. That is off the critical path but lands late if the student starts Fall 2027.
  - Expect reviewer criticism of artificial-fruit realism.
  - Year-round indoor fruiting plants were not checked (UNVERIFIED).
- 2. P6 (overall 6.2): Closest competitor and the best hedge.
Where it matches or beats P1:
- Same cheap tabletop rig and no partner needed.
- No seasonality.
- Strongest advisor-native support: NRI smart-factory HRC (ended; Yin was an investigator), assembly-activity papers, PoseRAC repetition counting, and a current student on action anticipation and localization.
- Public datasets (Assembly101, IndustReal, IndEgo, HA-ViD) allow an offline paper even if hardware stalls.
Why it ranks below P1 on execution risk:
- Head-camera recordings of participants need an IRB determination (likely minimal risk, but it adds delay) and extra consent and logistics.
- The pilot is likely to trigger its own NO-GO. Necessity is about 4/10: three fixed cameras already beat a single view for improperly fastened screws (2509.23815, EUSIPCO 2025), STORM-PSR handles occlusion from a single ego stream, and instrumented tools solve powered fasteners.
- The area moved fast in Sep-Dec 2026 (OCWM 2612.10137; HEIR 2611.17238 already records the ego plus robot-head plus wrist camera triad; MaskHarness 2609.19974), so scoop and 'incremental' risk is high.
- Decisive point: if the multi-camera claim fails here, the fallback papers are single-stream, so the student loses the multi-camera project. In P1 the cameras stay essential.
- Ego pose from glasses SLAM may dominate the error budget (UNVERIFIED availability).
- 3. P2 (overall 5): Bench version is safe on regulation: real (new, training-grade) instruments, no patients, PHI or IRB, year-round. But two execution sinks.
1. Engineering: grasping flat, specular, hinged and interlocking instruments from heaps with an SO-101 (electromagnetic adapter cost and payload UNVERIFIED) must work before any vision result exists.
2. The pilot is likely to fire its own NO-GO:
   - ISMR 2026 (2602.01679) gets high accuracy from ONE calibrated top-down camera on singulated look-alikes, including 2 vs 3 mm punches.
   - Zhou & Wachs 2017 already grasp-and-present to a fixed sensor (95.6% recognition).
   - DataMatrix/RFID marking can make identity trivial where adopted.
Fallback is 'overview + inspection station' or few-shot fine-grained recognition (TrayBench): workshop/ICRA-level, with no wrist/FK multi-camera claim. Stakes are real but mostly delay (Zhu 2019: 175 of 398 packing errors were wrong specification; Nichol 2024: 10.16 min per affected case). There is no SPD partner and the instrument cost is unverified.
- 4. P4 (overall 4.5): For:
- The bench variant has the cheapest, simplest manipulation of all six (tubes, water, dye).
- It has the best local funding story: SBU-BNL seed (~$70k, overhead-free), BNL-led DART, and an SBU Mechanical Engineering co-author on the BNL robot paper. That funding needs a BNL partner, and the 2026 seed deadline has passed.
Against:
- The main idea is the one most likely to fail its pilot. The BNL robot already solves identity with an ArUco grid, a barcode-defined garage and one wrist Zivid, and 'codes + slot bookkeeping ~0% errors' is the stated NO-GO.
- GraphGit (2612.13192, Dec 2026) already runs fixed D435i plus wrist fisheye with robot-vs-person attribution on a real arm, so scoop risk is high in a crowded, fast-moving area.
- There are no peer-reviewed wrong-sample or fault rates to motivate the work.
- The hutch variant depends on beam-off time, busy staff and DOE O 142.3C foreign-national review. That could block on-site work for a student from a Country of Risk (nationality unknown).
- Fallbacks (transparent fill level, verification policy) are narrow, and Yin and venue fit are weak.
- 5. P3 (overall 4): Highest upside of the alternatives: a retained needle is a serious reportable event, inside and outside the body are disjoint views with a documented trocar blind spot (AirSeal case reports), and the fit with Yin's MICCAI/BMI work is good. But it has the most independent failure points for a new student:
1. Its own GO condition requires an SBU surgeon or surgical educator to commit within month 1. None is identified, and access to the training da Vinci is UNVERIFIED.
2. Detecting suture needles (10-30 mm, thin, specular) in room views at 0.5-1 m has no published recall.
3. In one-needle-at-a-time workflows the association may collapse to a timestamped state machine, which removes the LP contribution.
4. Real OR video needs IRB, HIPAA and consent (6-12+ months). True loss events are rare, so phantom-only results risk being called unrealistic.
5. The robot's role is thin for a Robotics PhD, and AHRQ funding was cut back in 2026 (grants halted, an AI-safety R18 ended early).
Fallbacks are occupied: endoscope-only needle tracking (Chiu, PinPoint), and room-side counting is patented. A phantom benchmark paper (MICCAI workshop or IJCARS) is still plausible, so it is not hopeless.
- 6. P5 (overall 3): Worst execution profile.
- Competitor and data access: the iToBoS group (2609.10169) already has four UR10 scanners, real patients, per-mole planned close-ups and a DHM avatar for cross-scan correspondence. Canfield Vectra WB360 markets dermoscopy-to-body-map tagging and forward projection (vendor claim).
- Pilot: with a supine patient and close-ups planned from a 3D map, geometry-only handoff will likely stay under 1% error, which triggers the dossier's own NO-GO.
- Regulation and partners: any real data needs IRB/HIPAA approval (sensitive, sometimes intimate skin photos) plus a robot-near-patient safety review. No SBU dermatologist is confirmed. Mannequin phantoms face a realism critique (texture, hair, freckles).
- Fallback: longitudinal lesion matching is already occupied (Skin3D; Huang et al., 98.2% for subjects with more than 200 lesions).
- Stakes are real but partly overstated, and the frequency of handoff errors is unknown.

## Shortlist and verifier verdicts

### S1: Right Tray, No Twins: fixed + wrist camera identity, count ledger and active close-up verification of look-alike surgical instruments in hospital sterile processing (SPD)

Merged from: yin-strengths:Right Forceps, Right Tray; need-pull:TrayLedger; frontier:Count, Check, Pack

**Survives: True**. Revised scores: {'yin_fit': 6, 'multi_camera_necessity': 4, 'novelty_gap': 5, 'stakes_impact': 6, 'feasibility': 7, 'publishability': 5, 'fundability_local': 5}

**Single-camera alternative:** Strongest case: (1) Singulate, then look with ONE camera. The robot (or a vibration/spreading step) drops each instrument onto a calibrated, high-contrast stage under a single high-resolution overhead camera. The ISMR 2026 system did this (with a technician singulating) and reports high accuracy on 31 instruments, including 2 vs 3 mm punches and straight vs curved mosquitoes; calibrated aspect ratio made explicit size features unnecessary. (2) For close-up inspection, Zhou & Wachs 2017 grasp the instrument and present it to a fixed optical sensor in a set pose (95.6% recognition): that is a fixed second camera, not a wrist camera, and needs no FK handoff. (3) Non-vision: DataMatrix/RFID tags (the GE/VA 2013 plan; some hospitals mark every instrument). Does it hold? For identity of singulated instruments, largely yes on current evidence. For heaps without singulation, unknown (untested). For millimetre-scale inspection, a close-up view is needed, but a fixed presentation-station camera likely suffices. So '>=2 cameras' survives only weakly for inspection, and 'moving wrist + FK handoff' is not shown to be necessary.

**Killer objections:**
- The dossier's central multi-camera evidence is misread. ISMR's 'continued to struggle' refers to a pilot ResNet-18; the final system, with one calibrated top-down camera, reports high perception accuracy on the same look-alike pairs.
- Overview + close-up recognition in clutter already exists (Zhou & Wachs RAS 2017: grasp, present to an optical sensor, 95.6%), and heap singulation dates to GE's ICRA 2014 system. The novelty must shrink to the fixed + wrist FK ledger and certified release.
- In a static tray scene the robot knows which instance it grasped, so the baseline's handoff/association core becomes near-trivial bookkeeping. Yin's tracking lineage contributes little; the problem is fine-grained recognition and inspection.
- Code marking (GS1 DataMatrix, RFID) turns identity into a code-reading task wherever adopted; prevalence is unverified, and the objection cannot be dismissed without SPD data.
- Zachem's 60-80% is a small-data result (1,660 images, U-Net); its authors ask for more data, not more views.
- Harm per error is mostly OR delay, there is no hospital partner, and grasping flat, specular, hinged instruments with an SO-101 is a large engineering sink.

**Prior art found:**
- Zhou & Wachs, 'Needle in a haystack: Interactive surgical instrument recognition through perception and manipulation', Robotics and Autonomous Systems 97:182-192 (2017) <https://engineering.purdue.edu/isat/surgical-instrument-recognition-via-vision-and-manipulation>: High. Segments instruments in clutter, grasps one, presents it to an optical sensor in a set pose and recognizes it (95.6% per abstract summary). This is an existing overview + close-up recognition pipeline and the strongest alternative to a wrist camera. Kills the claim that no overview + close-up instrument-identity system exists.
- Xu et al. (GE Global Research), 'A vision-guided robot manipulator for surgical instrument singulation in a cluttered environment', ICRA 2014 (seen in the reference list of arXiv 2602.01679) <https://arxiv.org/abs/2602.01679>: High. Robotic singulation of instruments from heaps dates to 2014. Refutes 'the only SPD robot singulates via technician' and the novelty of heap handling.
- GE Global Research / GE Healthcare / VA robotic sterilization project (2013, $2.5M, 2 years): robotics + RFID + computer vision, unique IDs on tools <https://www.ge.com/news/press-releases/ge-develop-robotic-enabled-intelligent-system-which-could-save-patients-lives-and>: Medium. Shows the 'just tag it' route was the industry plan a decade ago. Outcome unknown.
- Wu et al., dual-arm robot for surgical instrument sorting (RAS 2019); Li et al., stereo-vision sorting (ICIA 2017); Lavado 2018 thesis on cluttered-tray occlusion reasoning; Ng et al., ROBIO 2024 multimodal instrument transfer and sorting platform (all seen in the reference list of 2602.01679) <https://arxiv.org/abs/2602.01679>: Medium. A sizable robotic instrument-sorting literature exists, so novelty must be narrowed to the fixed + wrist FK ledger, selective verification and certified release.
- ISMR 2026 full text: with the full 6,975-image set, yolo12n matched ResNet-based classifiers; size meta-features did not significantly help because the calibrated crop encodes aspect ratio <https://arxiv.org/abs/2602.01679>: High. Undercuts the dossier's main multi-camera argument: one calibrated top-down camera handled singulated look-alikes, including 2 vs 3 mm punches.
- GS1 DataMatrix direct marking at Tokyo Medical and Dental University Hospital (all 40,000 instruments; GS1 reference book 2023-2024) <https://www.gs1.org/system/files/reference_book_2023-2024_jpn_final_.pdf>: Medium. Shows instrument-level code marking can make identity a code-reading problem where adopted; the prevalence of marking in US SPDs remains UNVERIFIED.

**Claim checks:**
- [confirmed] arXiv 2602.01679 uses a single calibrated top-down camera and a technician places instruments (singulated): A camera views the stage where the technician places each instrument after inspection; hand-eye calibrated (<0.3 px). Staubli TX2-60L with a dual electromagnetic gripper.
- [refuted] ISMR system 'continued to struggle with fine-grained distinctions': The sentence refers to a plain ResNet-18 on a 10-instrument pilot set (about 100 instances per class). On the full dataset, yolo12n matched the ResNet-based models, and the abstract reports 'high perception accuracy'. It is misused as evidence that the final single-camera system struggles.
- [confirmed] ISMR names straight vs curved forceps, mosquito vs crile, and 2 vs 3 mm punch as hard look-alikes: Straight/curved and mosquito/crile appear in related work as a general challenge for recognition systems with small data. 2 vs 3 mm punch and straight vs curved mosquito were deliberately included in the dataset.
- [confirmed] ISMR: 31 instruments, 6,975 images, electromagnetic gripper, non-magnetic instruments as future work: 225 images per class after cleaning. Future work: handle non-magnetic instruments (titanium, plastics) and open/close instruments.
- [refuted] ISMR is the only existing SPD robot and the first beyond technician singulation: GE Xu et al. ICRA 2014 (heap singulation), Zhou & Wachs RAS 2017, Wu RAS 2019, Li ICIA 2017 and Ng ROBIO 2024 exist.
- [confirmed] Zachem 2023: 80-100% on 25 classes but 60-80% for Adson/Gerald/DeBakey; 25 classes vs 27 instruments/1,660 images; OSF open data: Both are true: 1,660 images of 27 instruments, evaluated as 25 classes (19/25 above 90%). Data on OSF. The authors attribute the shortfall to training data, not viewpoint.
- [confirmed] BMC Surgery 2024: 236 errors / 147 cases, 10.16 min delay, $6.75-9.42M lost charges, 88.6% visual inspection/identification failures: Nichol et al., BMC Surg 24:110. 88.6% is 'failed visualization (inspection, identification, function)'. Setting: 7 pediatric ORs at one children's hospital (summer 2021).
- [unverified] BMC Surgery 2024: 160 missing, 44 broken; two-hospital campus: Not in the snippets seen. The methods snippet says 7 pediatric ORs; 'two-hospital campus' conflicts and is unchecked.
- [confirmed] BMJ Qual Saf 30(4):271 and PMC7979531 are the same paper; 3,900 defects, 5% of 41,799 cases, missing 17.6%, ~1 in 10 trays: Alfred et al., 'Work systems analysis of sterile processing: assembly'. Both URLs returned for the same study. Missing instruments 17.6% (n=700). The '1 in 10 trays' figure is cited in its introduction (secondary).
- [confirmed] PubMed 30890128: wrong specification is the largest packaging-error category (175 of 398), ahead of missing (77): Zhu et al., BMC HSR 2019: 33,839 packages, 398 errors (1.18%). Wrong spec 175; missing 77; incomplete 70; malfunction 27; wrong tag 8.
- [refuted] No published fixed + wrist / overhead + close-up multi-camera system for look-alike instrument identity: Narrowly true for fixed + WRIST with FK handoff (none found in about 10 arXiv searches). False for 'overview + close-up': Zhou & Wachs 2017 grasp-and-present to an optical sensor.
- [confirmed] PInVerify: active NBV gave no reliable gains for instance verification: 'we do not observe reliable gains from active viewpoint selection within the tested NBV strategies'. Offline MLLM benchmark with natural-language attributes; CVPR 2026 workshop.
- [unverified] Prevalence of laser-etched/UDI codes, and whether instrument tracking makes identity trivial: No adoption rate found. FDA did not intend to enforce Class I direct marking before 24 Sep 2022, so legacy instruments may be unmarked. Some hospitals mark everything (Tokyo Medical and Dental: 40,000). The Zhu 2019 hospital had a tracking system yet logged 175 wrong-spec errors.
- [confirmed] SurgeCount: two SO-101 arms with wrist cameras + fixed scene camera; 47/60 and 12/20 vs 27/60 and 3/20: Three RGB cameras (two wrist, one fixed overhead), 30 fps, 640x480. ML4H 2026 Findings.
- [confirmed] Chain-of-Look: WACV 2026, SurgCount-HD 1,464 images, authors incl. Junsong Yuan and Steven Schwaitzberg, affiliation: SUNY Buffalo affiliation confirmed in the arXiv HTML (buffalo.edu emails).
- [unverified] SPD guidance recommends lighted magnification of at least 5x: AAMI ST79 Annex D mentions lighted magnifying glasses (secondary quotes). The '5-10x' figure was seen only in an HSPA study guide.

**Corrected dossier:**

TITLE: Right Tray, No Twins (CORRECTED). Overview + close-up camera identity, count ledger and selective close-up verification of look-alike surgical instruments in hospital sterile processing (SPD).

SETTING: The assembly and inspection table of a hospital Sterile Processing Department (SPD), after washing and before packaging and sterilization. It runs year-round. Users are SPD technicians and perioperative quality teams; OR staff are downstream. A robot cell takes 20-60 instruments per tray from a washer basket or an unsorted, overlapping heap and must tell look-alikes apart: Adson vs Gerald vs DeBakey forceps, straight vs curved mosquito, mosquito vs crile vs kelly, 2 mm vs 3 mm bone punch, and the same scissors in two sizes. Optionally it screens jaw teeth, box locks and tips for visible cracks, rust or residue. It packs the tray against the procedure count sheet, then either issues a 'tray complete' certificate with a calibrated false-complete probability or routes the tray to a human.

CORRECTION: this is NOT the first robot to work from heaps, and the ISMR 2026 system is not the only SPD robot. Earlier work (most cited in the reference list of arXiv 2602.01679):
- GE Global Research, Xu et al., ICRA 2014: a vision-guided manipulator for singulating surgical instruments in clutter. It was part of a 2013 GE/VA project ($2.5M over 2 years) that combined robotics, RFID and computer vision and planned unique IDs on every tool.
- Zhou & Wachs, RAS 2017, 'Needle in a haystack': segment an instrument in clutter, grasp it, present it to an optical sensor in a set pose, and recognize it (92% picking, 95.6% recognition, per abstract summaries).
- Wu et al., RAS 2019: a dual-arm sorting system.
- Li et al., ICIA 2017: stereo-vision sorting.
- Lavado 2018 (thesis): occlusion reasoning on cluttered trays.
- Ng et al., ROBIO 2024: an instrument transfer and sorting platform.
The ISMR 2026 robot is the latest SPD tray-assembly system.

CAMERAS:
(1) A fixed, metrically calibrated, high-resolution overhead RGB(-D) camera (4K/12 MP webcam or D435-class) over the basket or heap and the open tray. It does instance segmentation, holds a coarse type posterior, measures metric length, keeps the count/completeness ledger, and logs arm/human occlusion and technician interventions.
(2) A close-up camera. Either a wrist D405-class or UVC macro camera with ring light, posed by FK(q)·X, or (strong alternative, see below) a fixed macro camera at a presentation pose. It sees jaw teeth, serrations, box locks, ratchets and tip curvature, gets metric size from depth, and reads laser-etched DataMatrix/UDI codes.
(3) Optional: an oblique or under-plate camera for undersides and heap occlusion.
Roles: the overview camera owns count, completeness and instance IDs; the close-up camera owns fine-grained type and inspection evidence.

CORE PROBLEM: Only partly a transfer of the baseline.
- Transfers: FK-projected handoff of the selected overhead instance into the wrist view, and episode-level association across pick, flip and place.
- Caveat: the scene is static except for the robot and technician. The robot knows which instance it grasped because it chose the grasp in the overhead view, so cross-view identity handoff is close to trivial bookkeeping. Births (instruments exposed under the heap) and deaths (packed or missing) are simple compared with harvesting.
- The real difficulty: (a) fine-grained category recognition under a 5-10x scale change; (b) choosing which instruments, parts, viewpoints or flips get a close-up under a time budget; (c) a calibrated, risk-controlled tray-level release decision, where the costly error is a false 'complete'.
Yin's tracking/global-association core is therefore secondary here.

METHOD:
- M1 overhead ledger: SAM 2/3 masks, few-shot DINOv2 prototype embeddings plus metric length, and assignment to the count sheet with missing/extra slots.
- M2 kinematic projection T_g<-w = T_g<-base·FK(q)·X with propagated covariance, Hungarian matching with empty slots.
- M3 selective close-up: a learned confusion graph of look-alike classes; for each ambiguous instance, choose the viewpoint, part, flip or regrasp with the largest expected risk reduction per second. Wrist-depth size is fused only when appearance is ambiguous (CALIPER-style margin-gated fusion).
- M4 episode-level LP association over heap re-ordering.
- M5 close-up anomaly screening for visible residue, cracks and rust, with abstain.
- M6 conformal or risk-controlled release.
- M7 close-ups auto-label overhead crops.
- Gripper: electromagnetic (as in ISMR) or soft; non-magnetic instruments are out of scope at first.
BASELINES (must include):
- overhead-only;
- ISMR-style singulate-onto-a-calibrated-stage with one high-resolution camera;
- Zhou & Wachs-style grasp-and-present to a FIXED macro camera;
- close-up of every item (raster);
- Harvey-style single wrist camera that rescans;
- a DataMatrix-reading-only baseline on code-marked instruments.
DELIVERABLE: TrayBench, with synchronized overhead + close-up + joint states, per-instance IDs and defect labels.
METRICS: false-complete / tray-escape rate (primary), false-hold rate, missing-instrument recall, look-alike confusion rate, code read rate, seconds per tray, inspection coverage, labels needed.

WHY MULTI-CAMERA (CORRECTED; weaker than first stated):
- ISMR 2026 (arXiv 2602.01679): the sentence 'the model continued to struggle with fine-grained distinctions between closely related instruments' describes a plain ResNet-18 trained on a 10-instrument PILOT set, not the final system. With the full 6,975-image set, yolo12n alone matched the ResNet-based models, and the abstract reports 'high perception accuracy'. Explicit size meta-features did not significantly help, because the calibrated top-down crop already carries aspect ratio. So one calibrated top-down camera apparently handled the paper's look-alike set (straight vs curved mosquito, 2 vs 3 mm punch) for SINGULATED instruments. Per-class accuracies are only in a figure and were not checked.
- Zachem 2023's 60-80% on Adson/Gerald/DeBakey comes from a U-Net trained on 1,660 images of 27 instruments (25 classes); the authors call for more training data, not more views.
- Where close range is genuinely needed:
  - Inspection of serrations, box locks and residue. AAMI ST79 Annex D mentions lighted magnification; the '5-10x' figure was seen only in a secondary study guide, so treat it as UNVERIFIED.
  - Reading small direct-part-mark codes.
- A fixed macro camera at a presentation pose (Zhou & Wachs) provides close-ups without a wrist camera.
Net: an overview camera plus a close-up camera is plausible for inspection, but a MOVING wrist camera with FK handoff is not shown to be necessary. No direct single-camera-fails result exists. Necessity must be shown in the pilot, specifically for heaps (untested by ISMR) and millimetre-scale defects.

ERROR CONSEQUENCE (CORRECTED):
- Nichol et al., BMC Surgery 2024;24:110 (PMC11017563). Direct observation in 7 pediatric ORs at one children's hospital (summer 2021, 24 trained student observers):
  - 236 instrument errors affecting 147 cases;
  - 88.6% of errors came from failed visualization (inspection, identification and function);
  - mean delay 10.16 min per affected case;
  - modeled annual lost charges $6,751,058-$9,421,590, at $107.71-177.00/min.
  - The 160-missing / 44-broken split was not seen (UNVERIFIED). 'Two-hospital campus' conflicts with the methods snippet (UNVERIFIED).
- Alfred et al., BMJ Qual Saf 2021;30(4):271-282 (PMC7979531 appears to be the same paper):
  - 3,900 assembly-phase tray defects affected 5% of 41,799 cases;
  - missing instruments were the most common assembly defect (17.6%, n=700);
  - the introduction cites about 1 in 10 trays reaching the OR with missing instruments.
- Zhu et al., BMC Health Serv Res 2019 (PubMed 30890128; Soochow University hospital whose tracking system logs packing errors):
  - 398 errors in 33,839 packages (1.18%);
  - wrong specification 175 ('same category instruments set with the wrong specification, or assembled incorrectly'), missing 77, incomplete package 70, malfunction 27, wrong tag 8.
- PMC6252925 (86 errors / 17,348 trays) was not checked (UNVERIFIED).
A wrong-spec look-alike is always an error, but the harm per error is mostly delay, extra trays opened, and occasionally a broken instrument.

EVIDENCE (checked):
(1) Nichol 2024, as above: https://link.springer.com/article/10.1186/s12893-024-02407-1
(2) Alfred 2021: https://qualitysafety.bmj.com/content/30/4/271.full
(3) Zhu 2019: https://pubmed.ncbi.nlm.nih.gov/30890128/
(4) Zachem 2023: 1,660 images, 27 instruments, 25 classes, 19/25 above 90%, Adson/Gerald/DeBakey 60-80%, data open on OSF: https://arxiv.org/abs/2312.03001
(5) ISMR 2026 (Sankaranarayanan et al., Louisville + Saint Vincent's SPD): Staubli TX2-60L, dual electromagnetic gripper, one hand-eye-calibrated top-down camera over a stage where the technician places each inspected instrument; YOLO12 + part-aware cascaded ResNet; 31 instruments; 6,975 images; non-magnetic (titanium, plastic) instruments are future work: https://arxiv.org/abs/2602.01679
(6) Chain-of-Look (WACV 2026, SUNY Buffalo; authors incl. Schwaitzberg and Junsong Yuan): SurgCount-HD, 1,464 images: https://arxiv.org/abs/2602.11024
(7) SurgeCount (ML4H 2026 Findings): two SO-101 arms, two wrist cameras + fixed overhead camera; 47/60 slots and 12/20 procedures vs 27/60 and 3/20: https://arxiv.org/abs/2611.31037
(8) CALIPER: metric fusion gives up to +37.4 pp on unseen classes: https://arxiv.org/abs/2609.17820
(9) PInVerify (CVPR 2026 FMEA workshop): no reliable gain from NBV within the tested strategies (MLLM agents, natural-language attributes, offline): https://arxiv.org/abs/2605.30639
(10) Zhou & Wachs 2017: https://engineering.purdue.edu/isat/surgical-instrument-recognition-via-vision-and-manipulation
(11) GE/VA 2013 project: https://www.ge.com/news/press-releases/ge-develop-robotic-enabled-intelligent-system-which-could-save-patients-lives-and
(12) FDA UDI direct marking (21 CFR 801.45) applies to devices that must bear a UDI and are reprocessed. FDA did not intend to enforce Class I direct-mark requirements before 24 Sep 2022, and legacy inventory predates this. The fleet-wide share of marked instruments is UNVERIFIED. Single hospitals mark everything; Tokyo Medical and Dental University Hospital marks all 40,000 instruments with GS1 DataMatrix (GS1 reference book).

YIN FIT:
- SplitDiffGrasp / 'Fixed Reality, Diffused Possibility' (ECCV 2026): cluttered grasping with a K=4 cross-view contrastive MultiViewEncoder.
- AMiF (CVPR 2025): hard-negative mining plus OT alignment.
- DOTGraph (WACV 2026) and the Biswas & Yin ECCV 2026 pose-scale few-shot paper (cite by title only): few-shot enrollment and the scale gap.
- Annotation-Efficient Cell Counting (MICCAI 2021).
- CCDNet.
- Bise, Yin & Kanade (ISBI 2011): ledger bookkeeping.
- Ruwen Qin inspection/defect parsing (arXiv 2307.07643).
- Biomedical Informatics appointment and MICCAI 2026 AC.
HONEST LIMITS: no SPD or hospital-operations papers; the tracking/LP lineage is secondary because recognition, inspection and active viewing dominate. Fit is moderate; it suits his current few-shot and label-efficiency students more than his tracking roots.

CLOSEST PRIOR WORK:
(a) ISMR 2026 tray assembly: one calibrated top-down camera, singulated by a technician, high reported accuracy.
(b) Zhou & Wachs 2017: clutter, grasp, present to an optical sensor; the closest 'overview + close-up' precedent. Its exact camera configuration is UNVERIFIED (full text not read).
(c) GE Xu et al. ICRA 2014: singulation in clutter. GE/VA 2013: RFID + vision + robotics.
(d) Wu 2019; Li 2017; Lavado 2018; Ng ROBIO 2024.
(e) Zachem 2023: single-image classification.
(f) Chain-of-Look; Deol et al. 2024 (Mayo) counting.
(g) SurgeCount: same hardware class, sponges.
(h) CALIPER: single-view metric-fusion component.
(i) PInVerify: offline AIV.
(j) Unsupervised instrument defect detection, arXiv 2509.21561.
(k) RoboNurse-VLA and 'Give me scissors': handover.
Novelty status: no fixed + WRIST FK-handoff instrument-identity system and no certified tray-release work were found in about 10 arXiv searches. But 'overview + close-up recognition in clutter' and 'heap singulation' are NOT new.

DATA / HARDWARE / COST:
- SO-101 leader+follower (official BOM $229.88, VERIFIED), D405 wrist or fixed macro camera, overhead 4K/12 MP camera or D435: about $1.2-1.8k (estimate).
- Electromagnetic gripper adapter (~$50-150, UNVERIFIED); SO-101 payload for heavy instruments UNVERIFIED.
- 30-60 new training-grade instruments in 4-8 look-alike groups (~$300-1,000, UNVERIFIED); printed micro DataMatrix tags as UDI stand-ins.
- Public data: Zachem OSF (1,660 images / 27 instruments / 25 classes), HOSPI-Tools (Rodrigues et al. 2022; used by PWISeg arXiv 2311.09819), SurgCount-HD. Release of the ISMR dataset is UNVERIFIED.
- No synchronized overview + close-up instrument-ID dataset was found.

LOCAL RESOURCES:
- SBU Hospital SPD/ORs and Northwell SPDs (both UNVERIFIED, not contacted).
- Yin's BMI appointment (VERIFIED).
- SBU ME cobot researchers (UNVERIFIED as partners).
- SUNY Buffalo Chain-of-Look group (affiliation VERIFIED on arXiv; willingness UNVERIFIED).

FUNDING:
- NSF FRR 27-501 (rolling; VERIFIED in earlier notes).
- NSF/NIH Smart Health (status unclear).
- AHRQ, SPD/instrument-tracking industry, hospital QI budgets (all UNVERIFIED).
- SUNY AI Platform / SBU AI3 small grants.

FEASIBILITY / REGULATION: High for the bench version: no patients, no PHI, no IRB, year-round, cheap. Never bring used or contaminated instruments into a CS lab. Observing a real SPD needs hospital permission, and filming staff may need a QI/IRB determination. Hard parts: grasping flat, specular, hinged and interlocking instruments; glare; and the low-cost arm.

FIRST TWO WEEKS: As originally planned (20-50 instruments in 4-5 look-alike groups; about 600 overhead images of heaps and touching layouts; about 600 close-ups; DINOv2 prototypes at equal labeling budget; 30 scripted heap-to-tray episodes). ADD two baselines:
(d) grasp-and-present to a FIXED macro camera;
(e) singulate onto a calibrated stage under one 12 MP camera.
GO only if overhead-only look-alike accuracy in heaps is below about 90-95% or its false-complete rate is above 2%, AND wrist-camera selective verification beats (d) and (e) on time per tray at equal accuracy.
NO-GO, or reframe as 'overview + inspection station' with no wrist claim, if (d) or (e) matches it.
In parallel, ask the SBU SPD whether instruments are DataMatrix-marked and scanned individually.

RISKS:
(1) The ISMR result already suggests one calibrated top-down camera suffices for singulated look-alikes.
(2) A Zhou & Wachs-style presentation station makes the wrist camera decorative.
(3) DataMatrix/RFID marking (GE/VA plan; Tokyo Medical and Dental's 40,000 marked instruments) can make identity trivial where adopted; the share of unmarked legacy instruments is UNVERIFIED.
(4) PInVerify found no NBV gain.
(5) Grasping is engineering-heavy.
(6) No hospital partner.
(7) Venue: ICRA/IROS/RA-L/ISMR/IPCAI more than CVPR/MICCAI main track.
(8) Harm per error is mostly delay.
(9) Claim visible-residue screening only.

HONEST COMPARISON TO BASELINE:
- Better: a wrong look-alike is always an error; concrete frequency and delay data (wrong-spec 175/398 packaging errors; 5% of cases affected; 10.16 min per affected case); year-round; cheap; reuses the rig.
- Worse than first claimed:
  - The main multi-camera evidence is inverted on inspection: the ISMR 'struggle' was a pilot baseline, and the final single-camera system reports high accuracy.
  - Overview + close-up instrument recognition in clutter has existed since 2017.
  - The baseline's FK-handoff/association core becomes near-trivial in a static scene.
  - There is no partner, and venue fit is lower.
VERIFIER VERDICT: survives only as a conditional fallback or second application. On present evidence it does NOT beat harvesting on multi-camera necessity, and it beats it on stakes only by a modest margin (delays, not injuries).

### S2: Nothing Left Behind: a cross-boundary needle ledger linking room cameras and a robot-held endoscope in laparoscopic / robot-assisted surgery

Merged from: yin-strengths:Count Every Needle; feasibility-local:Nothing Left Behind

**Survives: True**. Revised scores: {'yin_fit': 7, 'multi_camera_necessity': 7, 'novelty_gap': 6, 'stakes_impact': 7, 'feasibility': 6, 'publishability': 6, 'fundability_local': 4}

**Single-camera alternative:** Strongest case: endoscope-only needle tracking (Chiu/PinPoint-style) plus the mandatory manual count or a needle counter, with a magnetic retriever or X-ray for search.
- The manual count already detects discrepancies, so a room camera adds little to detection.
- Most in-body losses happen during suturing inside the endoscope's view, so endoscope-video replay or automatic tracking gives the 'last seen' point for those.
- The magnetic retriever finds needles faster than visual search (2.9 vs 8.0 min, porcine).
- The room-side counting part is already patented and commercially pursued.
Does it hold? Partially. It covers in-view losses and detection-by-count. It fails on the cases the literature flags as common or dangerous: needles lost during removal through a port, needles trapped in trocar mechanisms (not visible laparoscopically), and needles dropped outside the body. In those cases the endoscope's 'left toward the port' observation cannot tell exit from drop. Resolving in-body versus out-of-body is what decides X-ray and re-exploration, and count discrepancies have a PPV of only ~1.6% for true retention. So the second (room) camera adds real, specific value, but its size is unquantified and must be measured by baseline B4 in the pilot.

**Killer objections:**
- No quantitative evidence that cross-camera vision is the bottleneck. Endoscope-only tracking plus manual count (and a magnetic retriever or X-ray) may resolve most real events, and the pilot's B4 baseline could show the room camera adds little.
- Suture needles (~10-30 mm, thin, specular) may be undetectable from room cameras at 0.5-1 m; no published recall exists. Without needle or needle-event detection at the port, the cross-boundary ledger collapses.
- In typical one-needle-at-a-time workflows the association reduces to a timestamped state machine. The Yin-style global LP/ILP contribution may look like overkill unless multi-needle cases (double-armed sutures, parked needles) are common in the target procedures.
- The room-side camera tracking of sharps on the sterile field is already patented (US 9,168,104 / 10,765,563 and others); a patent with endoscope integration may exist but was not searched exhaustively.
- Clinical validation needs an OR partner, IRB/HIPAA and rare real events; no SBU surgeon has been identified, and phantom-only results may be judged unrealistic.
- The robot only holds and steers the scope, so it is thin as a 'robotics' PhD project; funding routes are weak in 2026 (AHRQ freeze, FRR fit marginal).

**Prior art found:**
- US 9,168,104 / US 10,765,563 'Intra-operative system for identifying and tracking surgical sharp objects, instruments, and sponges' (ceiling-arm/stand cameras, continuous video of the sterile field, time-stamped sharps identified by barcode or needle shape) <https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/9168104>: Pre-empts the room-side camera sharps tracking part. Novelty must rest on the room-endoscope cross-boundary ledger, in/out-of-body resolution, localization and the benchmark. Endoscope integration in this family was not checked.
- US 9,320,516 family 'Systems and methods for increased operating room efficiency' (needle trap with sensor; processor reads images of trap and suture pack) and related US 10,987,100 / 9,433,408 / 9,451,949 / 10,603,033 <https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/9320516>: Camera and sensor needle counting outside the body is patented, so do not claim 'camera-based needle counting'.
- US 12,011,320 'Systems and methods for surgical field item detection' (Magvation); US 12,053,310 'Machine vision needle counting imaging tray'; US 12,573,188 'Object counting system using CNN for medical procedures' <https://patents.google.com/patent/US12011320>: More recent patent activity in surgical-field item detection. Claims were not read; a full patent search is required before any novelty claim.
- Magnetic laparoscopic needle retriever (porcine trial: 2.9 vs 8.0 min to recover a needle) and magnetometer surgical device patents <https://ip.mountsinai.org/blog/magnetic-needle-retriever/>: Non-vision competitor for the search/localization step. It does not answer the in/out-of-body question or provide a ledger, so it is a baseline rather than a scoop.
- Smart Operation Theatre: AI-based surgical gauze counting (SGH), arXiv 2603.20752 <https://arxiv.org/abs/2603.20752>: Room-only In/Out tray counting; confirms the room-side baseline B1 and that no in-body view is used.
- SurgeCount (ML4H 2026), arXiv 2611.31037 <https://arxiv.org/abs/2611.31037>: SO-101 wrist cameras plus overhead camera for tabletop sponge counting only. Shows that low-cost SO-101 surgical-safety work is publishable at workshop level; not a scoop.
- Mayo instrument detection and counting proof of concept (YOLOv9, 13,213 instances) <https://www.ncbi.nlm.nih.gov/pmc/articles/PMC11265075/>: Static table counting of larger instruments. No evidence on suture-needle detection at room distances.
- Computer Vision for Identification of Instruments in the Neurosurgical OR, arXiv 2312.03001 <https://arxiv.org/abs/2312.03001>: Adjacent OR instrument identification; no ledger and no endoscope.
- Multi-Camera AR Guidance System for Surgical Instrument Handling and Assembly, arXiv 2606.04992 <https://arxiv.org/abs/2606.04992>: Multi-camera 6D instrument pose for scrub nurses outside the body; adjacent, not a scoop.
- SurgRFO: synthesis of critical retained foreign objects in intraoperative chest X-rays, arXiv 2605.24787 <https://arxiv.org/abs/2605.24787>: Shows post-hoc X-ray RFO detection is an active area; complementary rather than competing.
- Case reports of needles entrapped in AirSeal trocars (2018, 2024) and lost needle in RARP (review) <https://www.ncbi.nlm.nih.gov/pmc/articles/PMC11375274/>: Strengthens the 'trocar blind spot' necessity argument.

**Claim checks:**
- [confirmed] JSLS 2014 survey (PMC4254476): needle removal through a port and laparoscopic suturing are the two most common needle-loss situations: Jayadevan et al. JSLS 2014; 305 respondents of 2,027 surveyed (~15% response). Confirmed via search-result text of the PMC page; full text not read (host blocked).
- [unverified] 63.8% of MIS surgeons had a lost-needle event within 12 months: The JSLS paper reports ~64% of participants ever experienced a lost needle and at least 112 needles lost in the past year. The exact '63.8% within the last 12 months' wording appears only in a patent document citing a survey. Use '~64% reported a lost needle'.
- [unverified] >13% of lost-needle events took >30 min to resolve: Not found in any result. A separate systematic review of retained sharps reports 21-30 min spent managing each near-miss sharps event. Drop the >13% figure.
- [confirmed] PMC4098594: cost per incident $37,041-$2,350,000, ~$95k average: A search snippet of PMC4098594 states $37,041 to $2.35M per incident with an average of about $95,000. Full text not read.
- [confirmed] RSIs up to 1 in 5,500 operations; needles 9% of retained items: Primary source is the Mayo review (Cima et al. 2008, PubMed 18589366): ~1 in 5,500; needles 3/34 (9%). Needles were also the miscounted item in 76% of near-misses. Cite 18589366 rather than PMC4098594 for these numbers.
- [confirmed] $932 extra OR cost per count discrepancy in CABG: CABG study (academic center, 2000-2004) via an NLM digital-repository PDF; ~$24M national estimate. A related 153,263-case CABG analysis found count-discrepancy PPV for a retained item of only 1.6%.
- [confirmed] Retained-needle incidence 0.06-0.11% (PubMed 29556867 / Medina et al. J Robotic Surg 2018): Medina et al., J Robot Surg 2018;12:391-395. The abstract gives ~0.06-0.11% for intraoperatively retained instruments including needles (not robot-specific). PubMed 29556867 co-occurs in results and is very likely the same paper (not directly confirmed).
- [confirmed] arXiv 2603.20752 (SGH gauze counting): a single surveillance view of In/Out trays, no in-body view; YOLOv5, 11,000 images, 15 FPS: Abstract: real-time video surveillance of 'In' and 'Out' trays, YOLOv5, 11,000 training images, 8 to 15 FPS, SGH partnership, manual count adjustment. The camera count is not stated in the abstract; there is no in-body view.
- [confirmed] Novelty: no published system links room/back-table cameras with an endoscope into a cross-boundary ledger of needles or small items: Holds for academic literature: about 25 arXiv queries and 6 web searches found none. Patents US 9,168,104/10,765,563 already cover ceiling-camera sharps tracking on the sterile field; endoscope linkage in patents was not exhaustively checked.
- [confirmed] arXiv 2611.31037 (SurgeCount): two SO-101 arms with wrist cameras + fixed overhead camera, tabletop sponge counting only (47/60, 12/20): Full-text HTML: 'three RGB cameras (right-wrist, left-wrist, and a fixed overhead scene camera)'; 47/60 slots, 12/20 procedures; ML4H 2026 workshop.
- [confirmed] PMC6036700: needle retained in an AirSeal trocar during robot-assisted prostatectomy (trocar as blind spot): Moynihan & Moinzadeh 2018: RB1 needle trapped in the AirSeal inflow mechanism, not visible on laparoscopic inspection; the second such event in one year. Further case reports in 2021 and 2024 (PMC11375274).
- [confirmed] USPTO 9320516: cameras watching a needle pack/trap: Title 'Systems and methods for increased operating room efficiency'. The snippet describes a needle trap with sensor/transmitter and a processor reading images of the trap and suture pack.
- [unverified] USPTO 9320516 estimates suture-needle miscounts in ~4% of operations: Not seen in any result.
- [unverified] Published evidence on detecting suture needles in room/overhead OR cameras at 0.5-1 m: None found. The Mayo work counts larger instruments on tables (precision 98.5%, recall 99.9% on staged photos); in-endoscope needle detectors exist. Room-distance needle detection is an open risk.
- [confirmed] PubMed 25081938: RF technology reduced retained sponges by 93%: Williams et al., J Am Coll Surg 2014: 93% reduction in reported retained sponges at 5 RF-adopting organizations vs 77% at 5 non-adopters. Observational and supported by the RF vendor.
- [unverified] Suture needles cannot carry RF tags: No source found either way. Related patents use RFID on needle-counting devices, not on needles.
- [unverified] SBU Surgical Skills Center (FLS, SimNow, FES) and SBM da Vinci program pages are current: Partly confirmed by snippets: SimNow plus a dedicated training-only da Vinci robot and console (24/7 for residents); Skills Center opened 2011 (1,800 sq ft). FLS/FES status was NOT confirmed for SBU. Currency of pages not verified.
- [unverified] A dVRK exists at SBU: A search found no SBU dVRK. Treat as absent until shown otherwise.
- [unverified] Retained surgical items are an NQF 'never event': Standard knowledge (NQF serious reportable event: unintended retention of a foreign object), not re-checked in this task.
- [confirmed] Yin-fit components: ISBI 2011 global association, CVPR 2008 re-detection, D4Recon, PhysioSplat rigid/deformable split, CCDNet, MICCAI 2026 AC, BMI appointment: Consistent with the verified Yin summary and round1_yin VERIFICATION (PhysioSplat code split confirmed; D4Recon confirmed; CCDNet confirmed). The ISBI 2011 PDF content itself was not re-read.
- [refuted] AHRQ patient-safety mechanisms are a funding route: As a reliable 2026 route: AHRQ halted at least 104 grants in July 2026, ended the AI and healthcare safety R18 (PA-24-261) early in March 2026, and had issued few new grants (AJMC, July 2026). Only the R03 small-grant NOFO was still listed.

**Corrected dossier:**

S2 - Nothing Left Behind: a cross-boundary needle ledger linking room cameras and a robot-held endoscope in laparoscopic / robot-assisted surgery (verifier-corrected)

SETTING: Laparoscopic and robot-assisted (da Vinci-type) surgery. Users are the scrub nurse, circulating nurse, bedside assistant and surgeon. Needles are opened at the back table / Mayo stand and passed through the assistant port (trocar) into the body. They are used for suturing, sometimes 'parked' in tissue or the abdominal wall, and removed through a port into the sharps box or needle counter. Double-armed sutures (e.g., a running anastomosis) put two identical needles in the body at once; this is the main case where per-needle identity matters.

The system keeps a live per-needle ledger (opened, on table, in hand, portal-in, in body, parked, portal-out, counted/discarded). It raises an alarm on a discrepancy. Above all it answers the question a count mismatch raises: is the missing needle IN the patient or OUTSIDE (drapes, floor, trocar)? It also gives the last-seen 3D location in a robot- or tissue-referenced frame, and a robot-held scope can then actively search that location. Clips and small sponges are possible extensions; sponges are secondary because RF-tagged sponge systems exist. Development path: a box-trainer phantom (lab bench), then dry-lab robotic suturing (possibly on SBU's training-only da Vinci, access UNVERIFIED), then OR video only after IRB approval.

CAMERAS: (1) A fixed overhead camera on the back table, Mayo stand, needle counter and sharps box. It records births (packs opened) and deaths (counted or discarded). (2) A fixed ceiling or boom RGB(-D) camera about 0.5-1 m above the port/trocar sites and the assistant's hands. Its main job is to detect portal EVENTS (an instrument loaded with a needle approaching or leaving a trocar; hand-instrument-object interaction). Resolving the needle pixel-perfectly at 1 m is not required, but it helps if feasible. (3) A moving, robot-held (stereo) endoscope inside the cavity. On research platforms its pose comes from robot kinematics; clinical da Vinci kinematics access is UNVERIFIED, so vision-based scope odometry is assumed clinically. In the phantom it is a USB borescope held by an SO-101, posed by FK + hand-eye. (4) Optional: assistant egocentric glasses (EgoExOR-style).

CORE PROBLEM: NOT a direct transfer of the baseline. The body wall splits the outside domain from the inside, and the trocar and instrument jaws form an unobservable gap, so the cameras mostly do not overlap. The baseline's FK-projection primitive (project a ledger entry into a second camera that sees the same object at the same time) applies only inside the endoscope: ego-motion removal, and re-acquiring needles after instrument or tissue occlusion. The Bise-style LP/ILP global association with births, deaths and gaps carries over and becomes the core. It is recast as non-overlapping cross-camera tracking of identical items with trocar 'portal' transition nodes, learned dwell-time distributions and hard flow/count conservation (opened = in hand + in body + discarded).

CAVEAT: needles are usually passed one at a time, so in many cases the association is close to a timestamped state machine. The global solver must be shown to beat a simple event-counter baseline, and that win will come from multi-needle cases (double-armed sutures, parked needles, simultaneous passes) and from missed or false detections. Identity matters because the ledger must say WHICH needle is unaccounted for and where it was last seen.

METHOD: (a) Per-view detection. In the room/table views: small-object detection of thin, specular needles with distractor-aware hard negatives (instrument glints, clips), plus action/interaction recognition for portal events. In the endoscope: needle arc/keypoint tracking in the style of Chiu et al. (arXiv 2109.12722), with PinPoint (arXiv 2603.23365) as a possible component. Training is label-efficient: SAM2 pseudo-labels plus a few manual labels. (b) Per-camera tracklets. In the endoscope, ego-motion is removed using kinematics and stereo gives 3D. (c) Portal events: crossings at each trocar are detected in the room view and matched within time windows to in-body appearances and disappearances near the port. The trocar is treated as a known 3D portal that can also hold a needle; trocar entrapment is a documented failure. (d) Global ledger: a sliding-window min-cost-flow/ILP. Nodes: birth at pack opening, table-to-assistant handoff, portal-in, in-body tracklet, in-body gap, parked, portal-out, in-trocar, and death at the sharps box/needle counter. Constraints: flow conservation and mutual exclusion. Each needle gets a confidence, and unmatched flow mass above a threshold raises an alarm. (e) In/out-of-body posterior and last-seen localization in a tissue-attached frame, using D4Recon/PhysioSplat-style dynamic Gaussian splatting with a rigid-tool / deformable-tissue split. (f) The alarm policy is calibrated to trade missed discrepancies against false alarms; note that manual count discrepancies already have a very low positive predictive value (see below). (g) Active search: on an alarm, the robot-held endoscope plans views over the posterior location (last-seen point plus a gravity/drift prior). This should be compared with a magnetic retriever as a non-vision baseline where possible.

Deliverable: a phantom benchmark with scripted drops, needles stuck in the port sleeve, needles carried out in jaws under hand occlusion, double-armed sutures, parked needles, swaps and simultaneous passes. Metrics: discrepancy-detection recall at a fixed false-alarm rate, in/out-of-body classification accuracy for missing needles, time to alarm, last-seen localization error, search time, cross-boundary identity F1, final count accuracy, and false alarms per hour.

WHY MULTI-CAMERA: The necessity is structural. No single camera sees a needle's whole life cycle, and losses happen at the boundaries. The JSLS 2014 survey names removing a needle through a port, and laparoscopic suturing, as the two most common loss situations. The trocar is a blind spot: Moynihan & Moinzadeh 2018 found an RB1 needle trapped in the AirSeal inflow mechanism that was not visible on laparoscopic inspection (their second such event in one year), and later case reports (2021, 2024) repeat this.

Room-only counting (SGH-style In/Out trays, or the patented ceiling-camera sharps tracking) can flag a mismatch but cannot say whether or where a needle is in the body. The endoscope alone cannot count and loses needles that leave its small field of view. Its 'needle left toward the port' observation cannot tell exit from drop; the room camera resolves the in-versus-out question, which is what decides whether an X-ray is needed. Robot kinematics tie the endoscope frame to the room frame.

CAVEATS: there is no quantitative multi-camera evidence comparable to Detect2Grasp's 0% vs 85%. The strongest single-camera competitor is endoscope-only tracking plus the mandatory manual count (see below), and it covers a large share of in-view losses. Detecting tiny specular needles in room views is unproven.

ERROR CONSEQUENCE: A missed discrepancy can leave a needle in the patient. Retention of a foreign object is on the NQF serious-reportable-event list (standard knowledge; not re-checked in this task).
- Medina et al., J Robotic Surgery 2018 (12:391-395) report an incidence of about 0.06-0.11% for intraoperatively retained instruments including needles.
- Mayo Clinic review (Cima et al. 2008, PubMed 18589366; 191,168 operations): retained items in about 1 in 5,500 operations. Needles were 3 of 34 true retained items (9%), and the miscounted item in 76% of near-miss count events.
- Cost per retained-item incident: $37,041 to $2.35M, average about $95k, per the PMC4098594 review (confirmed via search snippet only).
- False alarms are costly too. A CABG study put the incremental OR cost of a count discrepancy at $932. A 153,263-case CABG analysis found a final count discrepancy raised the odds of a retained item about 113-fold, but its positive predictive value was only 1.6%: most discrepancies are false alarms that trigger searches and X-rays, and some small needles are not visible on X-ray.
- A systematic review of retained sharps reports about 21-30 min spent managing each near-miss sharps event.
- JSLS 2014 (Jayadevan et al.; 305 respondents, about 15% response rate): about 64% of MIS surgeons had lost a needle, at least 112 needles in the past year. The '63.8% within 12 months' wording appears only in a secondary (patent) citation. The '>13% took >30 min' figure was NOT found and is removed.

Both kinds of error are costly, unlike picking a harmless ripe twin. But truly retained needles are rare, and the commonest cost is OR time and X-rays from discrepancies.

EVIDENCE:
(1) Retained instruments/needles ~0.06-0.11% (Medina 2018): https://dx.doi.org/10.1007/s11701-018-0802-9 ; https://www.pubmed.gov/29556867/
(2) JSLS 2014 survey (port removal and laparoscopic suturing are the most common loss situations; ~64% of surgeons lost a needle): https://pmc.ncbi.nlm.nih.gov/articles/PMC4254476
(3) 1 in 5,500 operations; needles 9% of retained items; needles in 76% of near-misses: https://pubmed.ncbi.nlm.nih.gov/18589366
(4) Cost $37,041-$2.35M per incident, ~$95k average: https://pmc.ncbi.nlm.nih.gov/articles/PMC4098594
(5) $932 per CABG count discrepancy: https://digirepo.nlm.nih.gov/pdfdownload/nlm:nlmuid-101563469-pdf
(6) RF technology: 93% reduction in reported retained sponges at 5 adopting organizations vs 77% at 5 non-adopters (observational, manufacturer-supported); nothing found on RF-tagged suture needles: https://pubmed.ncbi.nlm.nih.gov/25081938/
(7) Patent family 'Systems and methods for increased operating room efficiency' (US 9,320,516 and relatives): a needle trap with a sensor, and a processor reading images of the trap and suture pack. The '~4% miscount' figure was NOT verified: https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/9320516
(8) Patents US 9,168,104 / US 10,765,563 'Intra-operative system for identifying and tracking surgical sharp objects, instruments, and sponges': ceiling-arm/stand cameras continuously video-monitor the sterile field and time-stamp sharps identified by barcode or needle shape. This is closer prior art for the room-side part: https://image-ppubs.uspto.gov/dirsearch-public/print/downloadPdf/9168104
(9) Mayo proof of concept: YOLOv9 instrument counting on staged table photos (13,213 instances; scalpels, needle drivers, not suture needles); clinical validation still needed: https://www.ncbi.nlm.nih.gov/pmc/articles/PMC11265075/
(10) SGH gauze counting: video surveillance of 'In' and 'Out' trays, YOLOv5, 11,000 training images, 8 to 15 FPS, manual adjustment; no in-body view: https://arxiv.org/abs/2603.20752
(11) SurgeCount (ML4H 2026 workshop): two SO-101 arms with wrist cameras + a fixed overhead camera; tabletop sponge counting only (47/60 slots, 12/20 procedures): https://arxiv.org/abs/2611.31037
(12) Hopkins RFOs Bench: 144 critical-RFO chest X-rays over 18 years; detection is after the fact: https://arxiv.org/abs/2507.06937
(13) AirSeal trocar needle entrapment case reports: https://www.ncbi.nlm.nih.gov/pmc/articles/PMC6036700/ ; https://www.ncbi.nlm.nih.gov/pmc/articles/PMC11375274/ ; https://www.ncbi.nlm.nih.gov/pmc/articles/PMC10436752/
(14) Magnetic needle retriever, porcine: 2.9 vs 8.0 min to recover a needle (developer group); a non-vision competitor for the search step: https://ip.mountsinai.org/blog/magnetic-needle-retriever/
(15) Hand-held instrument motion is lost once inside: https://arxiv.org/abs/2609.25577
(16) Multi-view OR datasets have no needle ledger: EgoExOR https://arxiv.org/abs/2505.24287 , MM-OR https://arxiv.org/abs/2503.02579 . Synchronized multi-endoscope data: iMED https://arxiv.org/abs/2611.04755
(17) SBU simulation: SimNow and a dedicated training-only da Vinci robot and console available to residents 24/7; Surgical Skills Center opened 2011 (1,800 sq ft). Search snippets: https://www.stonybrookmedicine.edu/node/1053

YIN FIT:
- Bise, Yin & Kanade, ISBI 2011: MAP/LP tracklet linking with enter/leave/birth/death, which becomes the ledger solver once count conservation is added: https://www.ri.cmu.edu/pub_files/2011/0/ISBI2011_BISE_Final.pdf
- Yin & Collins, CVPR 2008: tracking and re-detection after occlusion with a moving camera: https://mlanthology.org/cvpr/2008/yin2008cvpr-object
- Annotation-efficient cell counting (MICCAI 2021): counting with few labels.
- His smart-factory worker-activity recognition (EAAI 2020, arXiv 1908.07519): this matches the room-side portal-event detection (hand-instrument-object interactions).
- D4Recon (MICCAI 2025): https://papers.miccai.org/miccai-2025/0210-Paper1587.html
- PhysioSplat (MICCAI 2026), whose code splits a rigid tool field from a deformable tissue field: https://github.com/hritam-98/physiosplat
- CCDNet, small targets among distractors: https://arxiv.org/abs/2603.29228
- MICCAI is his home venue (AC MICCAI 2026), and he holds a Biomedical Informatics appointment: https://www3.cs.stonybrook.edu/~zyin/
HONEST LIMITS: Yin has no clinical-safety papers and may prefer reconstruction-centered surgical work. The robot's role (scope holder, active search) is thin for a 'Robotics' student.

CLOSEST PRIOR WORK:
(a) Camera-based sharps/needle counting patents. US 9,168,104 / 10,765,563: continuous ceiling-camera tracking of sharps on the sterile field. US 9,320,516 family: needle pack/trap cameras. Also US 12,011,320 (Magvation, 'surgical field item detection'; scope not verified), US 12,053,310 ('machine vision needle counting imaging tray') and US 12,573,188 ('object counting system using CNN for medical procedures'). We must cite these and must not claim 'camera-based needle counting' or 'room-camera sharps tracking'. Whether any patent links room cameras with endoscope video was NOT checked exhaustively; do a Google Patents search before claiming novelty.
(b) SGH gauze counting (arXiv 2603.20752): one room view; no endoscope, needles or localization.
(c) SurgeCount (arXiv 2611.31037): tabletop robotic sponge manipulation.
(d) Mayo instrument counting (PMC11265075) and neurosurgical OR instrument identification (arXiv 2312.03001): static table images.
(e) Hopkins RFOs Bench (arXiv 2507.06937) and SurgRFO (arXiv 2605.24787): after-the-fact X-ray detection.
(f) Chiu et al. (arXiv 2109.12722) and PinPoint (arXiv 2603.23365): one needle inside one endoscope, no count ledger.
(g) EasyVis2 (arXiv 2412.16742): a micro-camera array in a trocar, used for tool pose.
(h) EgoExOR / MM-OR: scene graphs, no item ledger.
(i) Scrub-nurse robotics and OR instrument AR: RoboNurse-VLA (arXiv 2409.19590), 'Give me scissors' (arXiv 2603.02553), multi-camera AR instrument handling (arXiv 2606.04992). None tracks items across the body boundary.
Novelty status: about 25 arXiv queries (needle/sponge/instrument counting, retained items, lost needle, trocar camera, OR object tracking, scrub nurse, OR plus endoscope fusion) and 6 web searches found NO academic work linking room/back-table cameras with endoscope video into a cross-boundary item ledger. This is not exhaustive. The Navab group's OR perception (MM-OR, EgoExOR) is the strongest adjacent competitor, and the SUNY Buffalo group behind Chain-of-Look (Yuan, Schwaitzberg, Kim; arXiv 2602.11024) is a possible competitor or collaborator.

DATA / HARDWARE / COST: Phantom rig, under about $1.2-2k: an FLS-style box trainer with port holes ($100-500, UNVERIFIED), a USB borescope or low-cost stereo endoscope ($20-300, UNVERIFIED), an SO-101 as scope holder ($229.88 BOM, VERIFIED), 2-3 webcams or one D435i ($50-400, UNVERIFIED), suture needles including double-armed sutures, clips, gauze, a trocar sleeve, a ChArUco board, and a GPU.
Public data for pipeline parts: JIGSAWS (dry-lab da Vinci suturing and needle passing with kinematics, used in arXiv 2106.11962); EgoExOR and MM-OR (room side); iMED (multi-endoscope); SurgCount-HD (1,464 dense instrument images, arXiv 2602.11024). No public synchronized room + endoscope needle-ID dataset was found, so building one is a contribution. A dVRK is not needed at first.

LOCAL RESOURCES:
- VERIFIED via search snippets: the SBU surgical simulation program uses Intuitive SimNow and has a dedicated training-only da Vinci robot and console (24/7 resident access). The Surgical Skills Center opened in 2011 (1,800 sq ft). There is a Clinical Simulation Center page.
- NOT confirmed: FLS/FES testing-site status at SBU.
- VERIFIED: the Stony Brook Medicine clinical da Vinci program (search snippets, pages may be dated) and Yin's Biomedical Informatics appointment.
- UNVERIFIED: any named SBU surgeon, OR nurse or surgical educator willing to collaborate; whether researchers may mount cameras on, or record, the training da Vinci; any SBU dVRK (none found); a Northwell/Feinstein surgical CV program (none found).

FUNDING:
- NSF FRR 27-501 (VERIFIED, rolling): the fit is weak unless the active-search robotics component is substantial.
- NIH NIBIB R21/R01: current calls UNVERIFIED.
- AHRQ: WEAK in 2026. AHRQ halted at least 104 grants in July 2026, many on patient safety; its 'AI and healthcare safety' R18 (PA-24-261) was ended early in March 2026; the R03 small-grant NOFO was still listed in May 2026.
- SBU AI3 small grants (up to $60k; program verified).
- Industry (Intuitive; sponge-counting/RFID vendors such as Stryker): UNVERIFIED.
- The FY2027 NSF cut has been proposed, not enacted.

FEASIBILITY / REGULATION: Phantom work needs no IRB or IACUC if no people are recorded; it runs year-round and is cheap. Recording residents or surgeons in the skills center likely needs an IRB determination (probably exempt; UNVERIFIED). Real OR video needs IRB approval, HIPAA handling, consent and hospital IT, realistically 6-12 months or more, so keep it off the critical path. Access to da Vinci kinematics on clinical (or training) systems is UNVERIFIED; assume vision-only scope pose clinically. Phantom benchmark plus method in 12-18 months; a clinical pilot in year 2 or later.
The hardest technical risk is detecting tiny specular needles in room views. No published recall figure for suture needles in room/overhead cameras was found; the Mayo work covers larger instruments on a table. Mitigate by putting cameras close to the ports and the Mayo stand, and by recasting the room camera's job as event detection.

FIRST TWO WEEKS:
- Days 1-3: build a box trainer with 1-2 ports (one with a real trocar sleeve), 2 fixed webcams (back table, ports) and a USB borescope on an SO-101 or tripod; calibrate.
- Days 4-8: record about 30 scripted 'suturing case' sequences with 3-10 identical needles each (including double-armed sutures and parked needles), planting at least 10 discrepancy events: a drop behind a phantom organ or outside the scope view, a needle stuck in a port sleeve, a needle carried out in jaws under hand occlusion, a needle dropped on the drape outside the body, swaps, simultaneous passes. Hand-label ground truth.
- Days 9-12: run baselines. B1: room-only / back-table In/Out tally (SGH-style). B2: endoscope-only detection and count. B3: per-camera tallies summed (naive conservation). B4: endoscope-only tracking + a 'manual count' oracle (the strongest single-camera competitor). B5: a timestamped event state machine without global optimization. Measure discrepancy recall, in/out-of-body accuracy for missing needles, false alarms, last-seen localization error, and per-view needle detection recall with 200 or fewer labels.
- GO if B4/B5 misclassify in/out-of-body for at least 25-30% of planted losses or give no usable last-seen location for more than 50% of drops, AND needle (or needle-loaded-instrument) event detection recall reaches at least 80% in the port view after about a day of labels, AND one SBU surgeon or surgical educator agrees to a 30-min feedback session within the first month.
- NO-GO if needle events cannot be detected at feasible port-camera placements (then reframe to endoscope + back table only), if B4 already resolves nearly every planted loss, or if clinicians say in/out resolution adds little beyond X-ray plus a magnetic retriever.

RISKS:
(1) Tiny, thin, specular needles may be undetectable at OR-camera distances; detection and event recognition, not association, may be the bottleneck.
(2) The association problem may be nearly trivial in typical one-needle-at-a-time workflows, which weakens the Yin-style global-association contribution.
(3) Clinical access (IRB, HIPAA, hospital partner) may take a year, and phantom-only results may be judged unrealistic.
(4) Real lost-needle events are rare, so evaluation relies on staged events and real event rates are hard to validate.
(5) Patents cover camera counting and room-camera sharps tracking, so novelty must rest on the cross-boundary, in-body ledger, in/out resolution and the benchmark. Patents linking the endoscope have not been searched exhaustively.
(6) Alarm fatigue: manual-count discrepancies already have about 1.6% PPV, and the system must not add false alarms.
(7) Workflows vary between hospitals.
(8) Robotics content may look thin.
(9) Strong OR-perception groups and RFID/needle-counter vendors may preempt parts of the space.
(10) Clinical da Vinci kinematics may be unavailable.
(11) Yin may prefer reconstruction-centered surgical work.
(12) AHRQ funding is unreliable in 2026.

HONEST COMPARISON TO BASELINE:
Better:
- The error consequence: a retained needle is a serious reportable event, needle-driven count discrepancies cost OR time and X-rays, and the in/out question is real. Compare a mostly harmless ripe twin.
- The multi-camera necessity is structural: disjoint inside and outside domains, with a documented trocar blind spot.
- It fits Yin's MICCAI/surgical line, his counting/association roots and his HRC activity-recognition line.
- It runs year-round on a cheap phantom, and SBU has a training-only da Vinci and a skills center.
Worse:
- There is no quantitative evidence that cross-camera vision is the bottleneck (no equivalent of Detect2Grasp's 0% vs 85%).
- A strong single-camera-plus-process alternative exists: endoscope tracking plus the mandatory manual count, plus a magnetic retriever or X-ray.
- Clinical validation is far harder than a strawberry field, and no surgical partner has been identified.
- The baseline's FK projection does not transfer, because the views do not overlap; the problem looks more like non-overlapping multi-target multi-camera tracking (MTMC) than kinematic handoff.
- Manipulation content is thin, detecting tiny needles may dominate, the association may be simple in typical cases, and patents cover the room side.
VERIFIER VERDICT: survives. No fatal flaw, no academic scoop found, core facts mostly confirmed after corrections. Roughly comparable to harvesting overall; better on stakes and venue fit, worse on feasibility, partner access and robotics content. It becomes 'better than harvesting' only if the two-week pilot passes its GO conditions and a surgical educator commits early.

### S3: Context and Fovea: overview-to-high-magnification cell/colony identity handoff for an autonomous (optionally picking) microscope

Merged from: feasibility-local:Context and Fovea; frontier:Zoom Without Losing Them; yin-strengths:Lineage-to-Pick

**Survives: False**. Revised scores: {'yin_fit': 9, 'multi_camera_necessity': 2, 'novelty_gap': 4, 'stakes_impact': 4, 'feasibility': 6, 'publishability': 6, 'fundability_local': 6}

**Single-camera alternative:** The strongest case: one camera on a motorized microscope runs a ZEISS-Guided-Acquisition-style loop. It takes periodic low-magnification overview frames (objective switch or a large-FOV sensor), detects and tracks cells with a lineage tracker, and dispatches high-magnification visits chosen by an RMPMAB-style scheduler. Identity across the gap comes from the most recent overview frame plus stage coordinates, which commercial stages repeat well (not checked this round). The fovea image itself can re-identify cells by registering it to a downsampled overview. Colony picking is already done commercially by scan-then-pick coordinate mapping. This holds for most cases: short fovea dwells, static colonies, and moderate cell motility. It weakens only when (a) the fovea must dwell for tens of minutes at high NA with an immersion objective, so returning to a dry low-magnification objective is slow and disruptive and the rest of the dish goes unobserved; or (b) a pick tool occludes the field during picking. Neither condition has been quantified. On current evidence the single-camera case largely holds, which is why the multi-camera framing is judged non-essential.

**Killer objections:**
- The only quantitative pro-multi-view number (ICSI 60.5 to 48.0 s, 2608.10401) compares automatic vs manual FOV selection on one single-objective microscope; it says nothing about a second camera.
- Context+fovea systems that track already exist (WormPicker with picking, MoTraScope with an XY-stage fovea, the Oxford self-driving dual-resolution light-sheet), and ZEISS Guided Acquisition does overview-detect-detail commercially with one camera. Only the multi-cell lineage identity piece is left.
- RMPMAB (2512.14930) already solves budgeted 'when and where to image' for live cells (+93% events), removing the active-scheduler contribution.
- Once a continuous context stream exists, the hard problem is sparse-revisit lineage tracking, a single-camera cell-tracking problem (cf. CellSplat4D), not a multi-camera robotics problem.
- The robotics content is stage motion only; it does not deliver what the student asked for (a multi-camera robotics project) and is weaker than harvesting on that axis.
- Practical optics: a top-down context camera conflicts with the condenser and incubator on an inverted live-cell microscope; OpenFlexure's 12 x 12 mm travel and lack of incubation limit the low-cost route.
- Wet-lab host not contacted and Yin's co-PI role unconfirmed; the clonality-picking motivation may be shrinking (unverified).

**Prior art found:**
- RMPMAB: Restless Multi-Process Multi-Armed Bandits with Applications to Self-Driving Microscopies (Peris et al., Dec 2025) <https://arxiv.org/abs/2512.14930>: Pre-empts the budgeted active scheduler (module 4): decides when/where to image thousands of live-cell ROIs under time and photobleaching budgets with Whittle-index policies. Reports >37% lower regret in simulation and 93% more biologically relevant events in live imaging. Any S3 scheduler must beat it.
- WormPicker: A robotic system for automated genetic manipulation and analysis of C. elegans (PNAS Nexus 2023) <https://www.ncbi.nlm.nih.gov/pmc/articles/PMC10321491/>: Already builds the context + fovea + pick architecture. One objective, beamsplitter into low-mag (6 cm field) and high-mag (1.88 x 1.57 mm) streams; low-mag frames track worms and the pick in real time. The handoff is a fixed optical mapping, which undercuts novelty of the two-camera architecture (worms, not dividing cells).
- MoTraScope: A Dual View motion tracking Microscope (UCD poster, mmc-series) <https://www.mmc-series.org.uk/abstract/3050-the-motrascope-a-dual-view-motion-tracking-microscope.html>: A low-magnification camera tracks a target with OpenCV while a high-magnification microscope on a motorized XY stage follows it. This is the exact fixed-context + moving-fovea stage design, for single small marine invertebrates rather than many dividing cells.
- Self-driving dual-resolution light-sheet microscope (Oxford ORA manuscript) <https://ora.ox.ac.uk/objects/uuid:5d662ab0-9437-4ba9-b900-b0729956d592/files/rnz8062238>: A low-res light-sheet path (~11.1x) plus a high-res path (~55.56x) with a separate tube lens/camera; it adjusts the high-res region on the fly as the specimen develops (multi-scale tracking of immune-cancer interactions). Close architectural precedent; details seen only via search snippet.
- ZEISS ZEN Guided Acquisition (knowledge base + mitotic-progression app note) <https://knowledge.zeiss.com/rms/en/zen/toolkits-modules/acquisition-toolkits/guided-acquisition>: Commercial single-camera overview scan, then detection, then high-magnification detailed acquisition (mitosis example with LLC-PK1 cells), repeatable over time. The strongest single-camera alternative.
- Automatic FOV Adjustment for a View-Expansive Microscope (Yokoe, Hara, Aoyama; IEEE Access 2025, arXiv 2608.10401) <https://arxiv.org/abs/2608.10401>: Re-read: a SINGLE objective with galvanometer multiview. The 60.5 to 48.0 s gain is automatic vs manual FOV adjustment on the same microscope, so it does not support two cameras and removes the dossier's only quantitative pro-multi-view number.
- ZEISS Celldiscoverer 7 core-facility documentation (pre-scan unit / carrier overview for navigation) <https://www.gu.se/index%2ephp/en/core-facilities/cd7-general-system-properties>: Commercial live-cell systems already acquire a carrier overview for navigation alongside objective imaging (navigation only, no cell identity), showing the overview + detail pairing is standard.
- Reconceptualizing Smart Microscopy (Kesavan & Nordenfelt 2025) <https://arxiv.org/abs/2505.20466>: A framework paper calling for 'hierarchical context integration' in smart microscopy; conceptual overlap with the context-ledger idea, no implementation.
- Dual-mode multichannel imaging system for high-throughput live-cell monitoring across large fields of view (J. Biomed. Opt., Dec 2025) <https://www.ncbi.nlm.nih.gov/pmc/articles/PMC12698289/>: Addresses the magnification vs FOV trade-off for live cells in organ-on-chip with a dual-mode design; more evidence that the optics side is being addressed (seen only via search snippet).

**Claim checks:**
- [confirmed] SBU AI3 small grant 'A Curiosity-Driven Autonomous Microscope' exists and is led by Lina Carlini (Biochemistry and Cell Biology): A search snippet of ai.stonybrook.edu/node/328780 lists it as project 1, PI Lina Carlini, Assistant Professor in Biochemistry and Cell Biology. It is one of 10 projects from 63 applications, with $450K in total, and is described as pursuing 'a planned line of enquiry while reasoning about what it observes'.
- [unverified] Yin is co-PI on the AI3 autonomous-microscope grant: Only in the round-1 dossier (Research Connect snippet, medium confidence). Three searches this round found no confirmation.
- [unverified] AI3 grant is up to $60k and starts about June 2026: June 2026 start confirmed ('anticipated to commence at the start of June 2026'). The $450K total across 10 awards implies about $45K average; the $60K per-award cap was not seen this round. The page date (Aug 10, 2025) conflicts with a Feb 2026 launch.
- [unverified] The AI3 project is live-cell biology rather than materials microscopy: The lead PI is in Biochemistry and Cell Biology, which argues against the 'probably materials' speculation, but the project text seen does not mention live cells.
- [refuted] arXiv 2608.10401: a view-expansive microscope with simultaneous large-FOV and high-resolution views cut ICSI task time from 60.5 to 48.0 s: The numbers are correct but the attribution is wrong. The paper (IEEE Access 2025) uses one objective lens with galvanometer multiview. The 60.5 to 48.0 s compares LSTM automatic vs manual FOV adjustment on the SAME view-expansive microscope; no conventional or single-view comparison was run. It cannot be cited as evidence that simultaneous or multiple cameras help.
- [confirmed] arXiv 2610.04199 CellSplat4D: robotic microscope 'cannot afford to look as often'; needs 'which cell is which'; evaluated on CTC; single imaging stream: Abstract quotes confirmed. Evaluated on CTC C. elegans embryo and CHO sequences; fills temporal gaps of one stream with 4D Gaussian reconstruction.
- [confirmed] ZEISS Guided Acquisition app note: commercial single-camera overview -> detection -> high-magnification workflow exists: Via search snippets of the app note and ZEISS knowledge base: overview scan at low magnification, image-analysis detection, detailed high-magnification acquisition at each object, repeatable over time. Mitosis example: LLC-PK1 cells with H2B-mCherry/tubulin-mEmerald. The PDF host is blocked, so this was not read directly.
- [confirmed] WormPicker: low- and high-magnification streams split by a beamsplitter from one objective: Search snippets of the PMC/bioRxiv versions: one objective plus beamsplitter; 0.035X and 10X paths; 6 cm circular field vs 1.88 x 1.57 mm. Low-mag frames track worms and the pick in real time; about 3 animals/min sorting. This is also a two-stream context+fovea+pick precedent.
- [unverified] Novelty: no published system does overview-camera -> high-magnification identity handoff of motile, dividing cells with lineage under stage error: No exact match was found on arXiv (more than 10 queries) or in one web search. But the architecture is not novel (WormPicker, MoTraScope, Oxford dual-resolution light-sheet, ZEISS GA), and the scheduler is pre-empted by RMPMAB. Only the multi-instance lineage-aware identity piece remains open; bio venues not fully searched.
- [confirmed] arXiv 2109.06842: OpenFlexure autofocus explicitly handles backlash and drift: The abstract says 'procedures for reliably acquiring a stack of focused images on a system affected by backlash and drift'.
- [confirmed] FDA slides: limited info on a ClonePix-generated MCB was not sufficient for clonality assurance; imaging is supplementary evidence: Search snippets of the Rawat (FDA/OPQ) slides: information on MCB generation via a single ClonePix round was 'very limited and was not sufficient to provide assurance of clonality'. Welch 2017: imaging can supplement, providing supporting evidence rather than proof. Hosts blocked; snippets only.
- [unverified] Regulated clonality workflows have largely moved to single-cell-per-well dispensing, reducing colony-picking relevance: Vendor material shows emphasis on day-0 single-cell imaging and sorter/dispenser deposition plus imaging. No independent survey was found, so 'largely' is not supported; ClonePix is still marketed for screening and day-0 checks.
- [confirmed] SBU-BNL Seed Grants: ~$70k average, no overhead, ~6-7/yr; next deadline: Snippets: average award $70,000, roughly 6-7 awards per cycle; 2026 deadline June 4, 2026 (passed). The 2025 call said funds are free from all overhead and no grad tuition is charged; the 2026 overhead terms and next deadline are UNVERIFIED. 2024 funded 6 of 18 proposals.
- [confirmed] arXiv 2603.20465: low-cost 5-DOF arm colony picking <1 mm error, colony IoU 0.537: Abstract: mean positional error below 1 mm, joint-angle error below 4 degrees, IoU 0.537, Dice 0.596.
- [confirmed] OpenFlexure lowest-cost variant costs a few tens of dollars excluding the printer: Wikipedia, citing Collins 2020: no-motor webcam variant about $5 PLA + $5 webcam + $5-26 hardware. Stage travel is only 12 x 12 x 4 mm, too small for a whole 35 mm dish. Motorized cost not checked.

**Corrected dossier:**

S3 (VERIFIER-CORRECTED): Context and Fovea: overview-to-high-magnification cell/colony identity handoff for an autonomous (optionally picking) microscope. Merged from feasibility-local 'Context and Fovea', frontier 'Zoom Without Losing Them' and yin-strengths 'Lineage-to-Pick'.

VERIFIER BOTTOM LINE: Not a better MULTI-CAMERA ROBOTICS scenario than harvesting. Three findings drive this. (1) The only quantitative evidence offered for a second simultaneous view, the ICSI 60.5 to 48.0 s result, was misread. It compares automatic vs manual field-of-view selection on the same single-objective microscope, not two views vs one. (2) Systems combining a context view with a high-magnification view, all of which do some tracking, already exist: WormPicker (two streams from one objective, plus picking), MoTraScope (a low-mag camera tracks; a high-mag XY stage follows), an Oxford self-driving dual-resolution light-sheet, and ZEISS Guided Acquisition (single camera). The budgeted 'which region to image next' scheduler is also published (RMPMAB, +93% events). (3) The robotics content is a stage. It survives only as a Yin-native single-camera smart-microscopy / sparse-revisit lineage-tracking CV side project, gated by a pilot. A single camera that interleaves overview frames is the default design; the multi-camera framing would need the pilot to show it loses events, e.g. during long immersion-objective dwells.

SETTING: Cell-biology labs and imaging cores running live-cell experiments of hours to days. Candidate on-campus host: the SBU AI3 small grant 'A Curiosity-Driven Autonomous Microscope'. Its lead PI is Lina Carlini (Assistant Professor, Biochemistry and Cell Biology), confirmed by an AI3 announcement snippet. That announcement describes a microscope that 'pursues a planned line of enquiry while reasoning about what it observes'. Whether it targets live cells, fixed cells or other samples is UNVERIFIED, though Carlini's department suggests biology rather than materials. Yin's co-PI role is UNVERIFIED: it appears only in the round-1 dossier, and three searches this round could not confirm it. Tier 1 task: decide which cell to inspect next (rare events such as mitosis, death or infection) under a light-dose budget, re-acquire that cell at high magnification despite cell motion, division and stage error, and write the high-magnification measurements back into the lineage tree. Tier 2 task: pick or perturb specific cells or colonies, e.g. iPSC/cell-line-development clones (CellCelector/ClonePix-type) or BSL-1 microbial colonies, with an auditable identity chain from day-0 image to aspiration.

CAMERAS: (1) A fixed low-magnification 'context' camera: a top-down USB microscope or telecentric lens, or a second optical path. Feasibility caveat: on an inverted live-cell microscope the transmitted-light condenser and stage-top incubator sit above the dish, so a top-down context camera conflicts with illumination and incubation. A beamsplitter second path (WormPicker-style) is more realistic, but it makes the context-to-fovea mapping a fixed optical transform. (2) A high-magnification 'fovea' camera through the objective (10-40x) that moves with the motorized stage. Its pose comes from stage encoders plus a backlash/drift model. (3) Tier 2: a side or pick-head camera for tip localization. Low-cost version: OpenFlexure. Its stage travel is only 12 x 12 x 4 mm (Wikipedia, citing Collins et al. 2020), which is smaller than a 35 mm dish, and it has no incubation.

CORE PROBLEM: Cells move and divide between a context observation and the next fovea visit, so the handoff is cross-camera plus cross-time association: cell tracking with lineage under sparse revisits. Verifier note: once a continuous context stream exists, the identity problem is the sparse-temporal-sampling lineage problem, and that does not inherently require two cameras. A single camera that interleaves low-magnification frames, or a single large-FOV sensor, creates the same problem. For static colonies, stage repeatability plus fiducials likely solves the handoff geometrically (to be measured; stage repeatability figures were not checked this round). The genuinely multi-camera piece is narrow: keeping the whole-dish ledger alive while the fovea dwells for a long time at high NA (e.g. a 30-60 min high-resolution mitosis series with an immersion objective), when switching back to a dry low-magnification objective is slow or disruptive. Whether this loses enough events to matter is unmeasured.

METHOD (unchanged in substance, with prior art flagged): (1) Context: lineage-aware tracking (Bise-style LP over tracklets; CTC metrics). Mitosis-aware multi-hypothesis tracking is already an active area (Kaiser et al. 2403.15011). (2) Fovea handoff: fiducial-slide calibration of stage backlash and drift (OpenFlexure autofocus already handles backlash and drift, 2109.06842), covariance propagation, Hungarian matching with empty slots plus a sliding-window LP that allows motion and division in the gap, and abstention. (3) A cross-scale identity embedding learned self-supervised from co-observations. (4) Active scheduling under dose/time budgets. PRIOR ART: RMPMAB (2512.14930) already formulates 'when and where to image' over thousands of ROIs under photobleaching and time budgets as a restless multi-process bandit with Whittle-index policies; it reports >37% lower regret in simulation and 93% more biologically relevant events in live imaging. Any scheduler must beat it, not raster scanning. (5) Fovea-to-context pseudo-labels. (6) Tier 2 dish re-registration, tip localization and pick verification. Simulation from CTC sequences and Yin's Sci Data 2018 set. Metrics: handoff success, wrong-cell rate vs revisit gap/density/stage error, mother/daughter confusions, TRA/AOGM, events per dose (vs RMPMAB and ZEISS-GA-style overview-detect-detail), abstention.

WHY MULTI-CAMERA (weak; corrected): A high-magnification field sees a tiny fraction of the dish, and objective switching costs time and context. CORRECTION: the view-expansive microscope (2608.10401, IEEE Access 2025) uses ONE objective lens with galvanometer-mirror multiview and high-speed vision. Its 60.5 to 48.0 s ICSI reduction compares LSTM automatic FOV adjustment vs manual mouse-wheel FOV adjustment on that same microscope. The paper says the advantage over conventional microscopes was shown in an earlier paper, and novices with the system were statistically equivalent to an expert on a conventional microscope (median 51.5 s vs 45 s). It is therefore not evidence for a second simultaneous camera. Single-path counter-evidence: ZEISS Guided Acquisition (single camera, overview scan, detection, detailed high-magnification acquisition, repeatable over time; mitosis app note with LLC-PK1 cells); ESEM dual magnification by frame alternation (2508.06523); Celldiscoverer 7 uses a carrier overview/pre-scan for navigation. Two-path precedents exist but make the handoff a fixed or tracked mapping of few targets: WormPicker (one objective, beamsplitter, 6 cm low-mag field vs 1.88 x 1.57 mm high-mag field; low-mag frames track worms and the pick); MoTraScope (a low-mag camera tracks one animal; a high-mag microscope on an XY stage follows); the Oxford self-driving dual-resolution light-sheet (separate tube lens/camera pair; the high-res region is adjusted on the fly). No quantified evidence was found that a second simultaneous camera is needed for multi-cell lineage work. Scout necessity self-scores: 6/3/4; verifier: 2.

ERROR CONSEQUENCE: Tier 1: data silently attributed to the wrong lineage, missed rare events, wasted multi-day runs, phototoxicity. Tier 2: a non-clonal pick wastes weeks. FDA (Rawat, OPQ slides, via search snippet): a sponsor's single-round ClonePix master-cell-bank information was 'very limited' and 'not sufficient to provide assurance of clonality'. The FDA recommends two ClonePix rounds or ClonePix plus limiting dilution. Welch (FDA 2017): imaging supplements limiting dilution/FACS/ClonePix data as supporting evidence, not proof. Whether regulated workflows have 'largely' moved to single-cell dispensing is UNVERIFIED. Vendor material shows a trend to single-cell deposition plus day-0 imaging, with colony picking used for screening, but no survey was found. Stakes are scientific and economic, not patient safety.

EVIDENCE (re-checked): CellSplat4D (2610.04199) quotes confirmed: a robotic microscope 'cannot afford to look as often as it would like'; the record of 'which cell is which' and 'which cell divided into which two' breaks under sparse sampling. Single imaging stream; evaluated on the CTC C. elegans embryo and CHO sequences. OpenFlexure backlash/drift (2109.06842) confirmed. OpenFlexure's lowest-cost variant (no motors) was about $15-36 excluding the printer; the motorized cost was not checked. Low-cost 5-DOF colony picking (2603.20465): mean positional error <1 mm, colony IoU 0.537, Dice 0.596 (confirmed). Mitosis-aware MHT about 6x on biologically inspired metrics (2403.15011, confirmed). EAP4EMSIG (2504.00047): autofocus MAE 0.105 um, Cellpose PQ 93.36% (confirmed). ORNL curiosity-driven AFM (2504.20011): static materials samples (confirmed). Robot-held microscopic camera FOV control (2309.10287, ICRA 2024): 94.1% vs 54.4% time in FOV (confirmed). Not re-checked this round: Mahecic 2022, PMC6715441 (iPSC expert observation), the Sartorius page, and patent 11465140.

YIN FIT: The strongest of all candidates on record. Bise, Yin & Kanade ISBI 2011 global data association; the Sci Data 2018 phase-contrast tracking dataset; MedIA 2012 phase-contrast optics; NSF CAREER IIS-1351049 (2014, ended); MICCAI 2016 mitosis detection; MICCAI 2021 annotation-efficient counting; MICCAI 2026 AC. Possible AI3 co-PI role (UNVERIFIED). SBU-BNL seed with Xianghui Xiao on annotation-efficient biological discovery (dossier, medium confidence). But it does not continue his current robotics line (SplitDiffGrasp/Exo2EgoPolicy).

CLOSEST PRIOR WORK: CellSplat4D 2610.04199 (temporal gap filling, single stream); RMPMAB 2512.14930 (budgeted when/where scheduling, +93% events); ZEISS Guided Acquisition (single-camera overview-detect-detail, repeatable); WormPicker PNAS Nexus 2023 (two streams, one objective, tracking + picking of worms); MoTraScope (UCD; low-mag tracking camera + high-mag XY-stage microscope, single target); Oxford self-driving dual-resolution light-sheet (details unverified; ORA record); 2608.10401 (single-objective galvo multiview; auto FOV); 2508.06523 (ESEM frame alternation); 2603.20465 (low-cost colony picking); 2309.10287 (robot-held microscope FOV); 2504.00047 (EAP4EMSIG); 2505.20466 (smart-microscopy framework incl. 'hierarchical context integration'); Kaiser 2403.15011. Remaining gap (arXiv plus one web search): multi-instance, lineage-aware identity handoff of motile, dividing cells across revisit gaps with calibrated uncertainty and abstention. This is a narrow cell-tracking gap, not a camera-architecture gap. Bio-venue novelty is still UNVERIFIED.

DATA / HARDWARE / COST: Offline from day 1 on CTC sequences and Yin's Sci Data 2018 set (simulated context = 4-10x downsample; fovea = full-resolution crop at a noisy stage pose after a gap). Hardware: the partner's inverted microscope (preferred, because of incubation) with a beamsplitter or second-port camera, or OpenFlexure (12 x 12 mm travel; no incubation; suits fixed samples or microbial plates under a gantry). Roughly $1-3k excluding lab space (UNVERIFIED). Cells: partner lines (BSL-2) or yeast/E. coli (BSL-1).

LOCAL RESOURCES: VERIFIED (snippet): the Carlini-led AI3 project, one of 10 awards from 63 applications; $450K total across the 10; projects anticipated to start June 2026; the announcement page date is inconsistent (Aug 2025 vs a Feb 2026 launch). UNVERIFIED: the $60K per-award cap, Yin's co-PI role, the live-cell vs other focus, the host microscope, and willingness to add a camera. SBU-BNL seed with Xiao: dossier only.

FUNDING: AI3 small grant (host-side, ~$45K average). SBU-BNL Seed Grants (snippet): average ~$70K, ~6-7 awards per cycle, 2026 deadline June 4, 2026 (passed); the 2025 call said overhead-free with no grad tuition charged; 2024 funded 6 of 18. Next cycle UNVERIFIED. NIH/NSF DBI/CZI/biopharma: UNVERIFIED.

FEASIBILITY / REGULATION: Year-round; offline start immediate. Biosafety registration and BSL-1/2 training; human-derived lines may need IBC review (UNVERIFIED). Main dependency: the Carlini lab hosting a prototype, with Yin's role unconfirmed. Live-cell runs take days. Robotics content thin; the picking tier likely slips past 18 months.

FIRST TWO WEEKS (revised): Week 1, offline: simulate context/fovea on 3-4 CTC/Sci Data sequences with stage error 5-50 um and revisit gaps 10-120 min. Compare four designs: (a) geometry-only handoff; (b) a SINGLE-CAMERA interleaving baseline (periodic overview frames between fovea dwells, with realistic objective-switch and refocus overheads as parameters); (c) the dual-camera continuous ledger; (d) RMPMAB-style scheduling vs raster. GO for a multi-camera framing only if (c) beats (b) by a clinically or scientifically meaningful margin (e.g. at least 2x fewer wrong-cell handoffs or lost mitoses at realistic dwell times) AND geometry-only wrong-cell rate is at least 5%. Otherwise pursue it, if at all, as a single-camera lineage/smart-microscopy CV paper. Week 2: meet the Carlini lab through Yin and confirm his role, the microscope model, a free camera port, and the target 'exceptions'.

RISKS: (1) Multi-camera not essential: single-camera overview-detail is commercial, and two-path systems exist for worms, marine animals and light-sheet. (2) Judged as lab automation/microscopy rather than robotics. (3) Wet-lab partner and Yin's role unconfirmed. (4) Commercial pickers already map scan-to-pick coordinates. (5) The clonality picking use case may be shrinking (unverified). (6) Bio-venue novelty unchecked. (7) Picking hardware slips. (8) It likely ends as a cell-tracking paper.

HONEST COMPARISON TO BASELINE: Better than harvesting on Yin fit, year-round data and public lineage ground truth. Worse on multi-camera necessity (the lowest of any candidate checked), robotics content, and what the student asked for. Its main quantitative pro-multi-view evidence was misread. Verdict: NOT better than harvesting as the multi-camera robotics thesis. A reasonable optional side collaboration or fallback CV paper if Yin prefers biomedical work.

### S4: LabCustody: fixed + wrist camera chain-of-custody and verify-before-irreversible for look-alike samples on shared lab benches and in a human-free synchrotron hutch (BNL NSLS-II)

Merged from: need-pull:LabCustody; frontier:Which Tube Was It?; feasibility-local:Eyes in the Hutch

**Survives: True**. Revised scores: {'yin_fit': 5, 'multi_camera_necessity': 4, 'novelty_gap': 4, 'stakes_impact': 5, 'feasibility': 7, 'publishability': 5, 'fundability_local': 7}

**Single-camera alternative:** Strongest case: tag everything and let one wrist camera read tags on demand, as the BNL robot already does with an ArUco grid, a barcode-defined garage and a single wrist Zivid. The robot knows where it placed each object from its own kinematics and schedule. Cap and seating checks use vacuum (Robotiq ePick) or force feedback, plus a single camera at a fixed check station (multimodal behavior trees, PREVENT). Human interference is handled by policy or LiDAR zones (current MRCs). This holds for identity in structured SDLs and in the hutch. It does not fully hold for: (i) unannounced human swaps of untagged or handwritten-labeled containers on shared benches; (ii) side-view fill-level checks; (iii) hutch clearance with moving detectors, which needs fixed outside-in cameras (a safety/monitoring problem, not identity). Multi-camera is therefore essential only for a narrow residual problem.

**Killer objections:**
- Labs can tag containers and fruit cannot. The BNL robot already resolves identity with ArUco plus a barcode garage and a single wrist camera, so the identity core may be a solved engineering problem.
- GraphGit (Dec 2026) already runs fixed + wrist cameras with versioned object memory and robot-vs-person attribution on a real arm; with OCC4M, Ledger, LabRobFail and multimodal behavior trees, the area is crowded.
- There is no evidence that wrong-sample or fault events are frequent in robot labs or beamlines; the BNL paper reports none, so the stakes cannot be quantified.
- The hutch variant's real vision need (detector/motor clearance) is a fixed-camera safety problem where identity is peripheral; deployment depends on beam time, staff and DOE O 142.3C access, which may block a student from a Country of Risk.
- Weak Yin fit and venue fit (CASE/Digital Discovery/ICRA rather than CVPR/MICCAI).

**Prior art found:**
- GraphGit: scene-graph memory with typed commits attributing changes to robot vs person; real Piper X arm with a fixed calibrated D435i scene camera (4.3 mm RMS) plus a wrist fisheye camera (Dec 2026) <https://arxiv.org/abs/2612.13192>: High for novelty. The same fixed + wrist hardware with explicit change-history and robot/person attribution already exists. LabCustody must differentiate on label anchors, physical state, FK handoff and a verification-cost policy.
- Fakhruldeen et al., 'Multimodal Behaviour Trees for Robotic Laboratory Task Automation' (ICRA 2025): verification of vial capping (88%) and rack insertion (92%) with error detection <https://arxiv.org/abs/2506.20399>: Medium. Execution and state verification for lab tasks with multimodal perception is published (Cooper group); it overlaps the cap/seating-check piece.
- DenseSSD: machine vision for vial positioning detection toward safe automation of material synthesis (2022) <https://arxiv.org/abs/2206.07272>: Low-medium. Prior vision-for-safety in robotic chemistry labs.
- From Transparent Labware Segmentation to Collision Avoidance (LabGlass-IS, multi-view triangulation, 93.3% collision avoidance), Aug 2026 <https://arxiv.org/abs/2608.04769>: Low-medium. Covers the transparent-glassware perception component, and a baseline for M1.
- DOE DART (BNL-led, PI Shinjae Yoo), one of four DOE robotics/autonomy testbed selections, 8 Oct 2026 <https://www.energy.gov/science/articles/doe-announces-four-national-laboratory-led-selections-advance-robotics-and>: Positive for funding and partnership: it focuses on whether robot outcomes are scientifically valid, which fits verification. Dollar figures are unverified.
- Bondada et al. 2026 co-author list includes Eric Yuan Xiao, Stony Brook Mechanical Engineering <https://arxiv.org/abs/2608.19280>: Positive local link: an SBU person is already on the BNL robot paper.

**Claim checks:**
- [confirmed] arXiv 2608.19280: UR5e + wrist Zivid 2+ only (no fixed cameras); ArUco grid + barcode-defined garage; ~1 mm placement; radiation-safety quote; future-work quote on AI machine vision with moving motors and detectors: All confirmed in the full text; no fixed cameras are described. Also: 'beamline geometry is sufficiently static' for collision primitives, and no failure statistics are reported. Authors include CFN/BNL, Princeton and SBU ME (Eric Yuan Xiao).
- [confirmed] LabRobFail: 'irreversible and safety-critical' wording; target-object substitution (wrong reagent) as a failure type: Both verbatim. Simulation-based (LabRobFail-Sim), under review.
- [confirmed] PREVENT: Dexterous Vision + Navigational Vision cameras; improperly capped vial exposing researchers; multimodal beats single-modality: Multimodal accuracies 'higher than the average of the corresponding uni-modal skills'. Submitted to RAS.
- [confirmed] Novelty: no lab-robot paper does fixed + wrist kinematic identity handoff with label anchors and physical-state tracking (vs Ledger, OCC4M, GraphGit): Narrowly confirmed: no such combination found in about 10 arXiv searches. But GraphGit already uses a fixed D435i + wrist fisheye with robot/person attribution, and Ledger is simulation-only, so the 'fixed or single camera' description of priors is partly wrong.
- [unverified] Any peer-reviewed rate for wrong-sample / mislabel / barcode no-read events in research labs or SDLs: None found. Clinical-lab rates exist (CAP Q-Probes 55 per million; 1.12% blood-bank mislabeling), plus a vendor blog's 1.5% biospecimen identity error. These are mostly human labeling errors, not robot-handling errors.
- [confirmed] DOE DART: BNL leads one of four national-lab robotics/autonomy selections ($30M total) announced Oct 2026: Four selections and BNL-led DART (PI Shinjae Yoo, 8 Oct 2026) are confirmed. The $30M total (about $2M FY26 + outyears) comes only from a third-party blog and remains unverified; the selection is not a funding commitment.
- [confirmed] DOE O 142.3C foreign-national access rules applied to BNL access for students from countries of risk: Approved 31 Mar 2026, risk-based review. Countries of Risk per summaries: China, Russia, Iran, North Korea, Belarus; DOE approval is needed before access. Student-specific BNL procedures remain unverified.
- [unverified] SBU-BNL Seed Grant terms (~$70k, no overhead, BNL co-PI) and next deadline; Yin's existing SBU-BNL seed with Xianghui Xiao: Terms confirmed: $70k average, 6-7 awards, overhead-free (2025 call), BNL PI budget separate; 2026 deadline 4 June 2026 has passed. Next deadline unknown. Yin-Xiao seed: medium confidence from round-1 notes, not re-checked.
- [confirmed] arXiv 2606.12936 (Pipette): top/main/wrist cameras; ACT 60.3% with 30 demos per task: Observation o_t = {I_top, I_main, I_wrist, s_t}; Franka default.

**Corrected dossier:**

TITLE: LabCustody (CORRECTED). Fixed + wrist camera chain-of-custody and verify-before-irreversible checks for look-alike samples on shared lab benches, with a secondary variant in a human-free synchrotron hutch (BNL NSLS-II 11-BM CMS).

SETTING: Two variants of one problem.
(a) BENCH: chemistry and biology self-driving labs (SDLs) and 'brownfield' shared benches. A scripted or learned (ACT/VLA) arm handles look-alike tubes, vials and plates (aliquoting, capping, re-racking, plate moves) while people share the bench.
(b) HUTCH: the NSLS-II 11-BM Complex Materials Scattering beamline. A UR5e with a Wingman tool changer, a Robotiq ePick vacuum gripper and a custom pipettor picks thin-film samples from a barcode-defined garage, dispenses, spin-coats, anneals, mounts them on the measurement stage and returns them. Radiation-safety rules exclude humans during X-ray exposure.
TASK: keep each container's or sample's identity and state (capped/open, fill level, process history) correct through robot moves, human moves, arm occlusion, intermittent label reads and deliberate appearance change. Before each irreversible step, estimate P(wrong sample) and decide whether a close-up re-check is worth its time. In the hutch, verify pick/place/seating and check detector/motor clearance.

CAMERAS:
(1) 1-2 fixed overview RGB(-D) cameras for the global ledger (racks, slots, state, robot vs person moves), workspace monitoring and outside-in verification when the gripper blocks the wrist camera.
(2) Bench: a fixed side camera for liquid levels and menisci in transparent tubes.
(3) A wrist RGB-D camera (D405-class in the SBU mock-up). It reads 1D/2D codes and printed or handwritten labels at close range, checks caps and fill, and verifies pick/place.
CORRECTION/CONTEXT:
- The BNL robot today uses ONLY a wrist-mounted Zivid 2+ structured-light camera. It also uses Zivid point clouds to fit static collision primitives, and the paper states the 'beamline geometry is sufficiently static'.
- Lab-robot platforms already use top/main/wrist RGB trios (Pipette).
- PREVENT uses Dexterous Vision + Navigational Vision cameras plus a gas sensor.
- GraphGit's real robot already pairs a fixed calibrated D435i scene camera (4.3 mm RMS) with a wrist fisheye camera.

CORE PROBLEM: The baseline method transfers almost as-is: FK-prior projection, Hungarian fusion with empty slots, and a sliding-window LP with births (a person adds a tube), deaths (consumed or discarded), gaps (arm occlusion), and 'unobserved human move/swap' hypotheses.
New pieces:
(a) fusing sparse, sometimes unreadable identity anchors (codes, OCR) with geometry, appearance and protocol expectations;
(b) physical-state tracking (fill level with refraction-aware geometry, cap state);
(c) identity through deliberate appearance change (coupons after spin-coating or annealing), via a custody prior;
(d) a risk-aware verify-before-irreversible policy;
(e) hutch: execution verification and swept-volume clearance checks.
Honest note: in structured SDLs and in the hutch, identity is mostly solved by markers, barcodes and slot bookkeeping (BNL: an ArUco grid plus a barcode-defined garage). The defensible residual problems are (i) unannounced human interventions with untagged or handwritten-labeled containers, (ii) physical-state checks tags cannot provide, and (iii) hutch clearance monitoring. The last is a fixed-camera safety problem, not an identity problem.

METHOD:
- M1 fixed cameras: transparent-aware instance segmentation and depth (TransBiolab pretraining; compare LabGlass-IS edge-aware segmentation); hand-object interaction marks touched containers 'identity uncertain'; robot-vs-person attribution with URDF-rendered arm masks (GraphGit already attributes robot vs person changes).
- M2 FK-projected association of ledger entries to wrist close-ups, then code/OCR reading and cap/fill estimation.
- M3 Bise-style LP over a sliding window with robot moves, human moves, swaps, births and deaths, plus protocol priors.
- M4 verify-before-irreversible: re-read when P(wrong) x cost exceeds the time cost.
- M5 hutch: a digital twin (URDF plus detector/motor states from Bluesky/ROS 2); seated/in-gripper classifiers fused with vacuum (ePick) and gripper signals; fixed-camera free-space checks against predicted swept volumes.
- M6 LabCustody benchmark with scripted human interventions and injected faults.
BASELINES (add): GraphGit-style fixed+wrist scene-graph memory; OCC4M; Fakhruldeen et al. multimodal behavior trees (ICRA 2025) for capping and rack-insertion verification; BNL-style wrist-only ArUco/slot ledger; a re-read-everything policy.
METRICS: undetected substitution rate before irreversible steps (primary), custody error rate, volume MAE, cap accuracy, detection latency for human changes, seconds of verification per operation, hutch fault-detection recall, false stops per hour.

WHY MULTI-CAMERA:
- From the overview camera, look-alike tubes often differ only by label or cap. Labels and codes sit on curved or frosted sides and need a close, oriented view; fill level needs a side view.
- The wrist camera cannot watch the rest of the bench or the people while it works, and the arm and hands block the top camera during handling.
- In the hutch nobody may enter during X-ray (abstract of 2608.19280, verbatim). The wrist camera cannot watch the moving detector or motors, and the BNL authors list 'AI-driven machine vision to maintain safety operation with moving motors and detectors' as future work (verbatim).
- PREVENT reports that multimodal skills beat the average of the corresponding unimodal skills.
STRONGEST OBJECTION, now reinforced: identity in SDLs and in the BNL hutch is already handled by tags and slots (ArUco grid, barcode garage), and the robot knows where it put each object. GraphGit (Dec 2026) already runs fixed + wrist cameras with robot-vs-person change attribution. Multi-camera necessity therefore rests on human interventions with untagged containers and on state checks, which the pilot must show.

ERROR CONSEQUENCE:
- LabRobFail (simulation; under review) describes SDL reliability as 'constrained by the irreversible and safety-critical nature of chemical experiments'. Its failure model includes target-object substitution (e.g., selecting the wrong reagent) leading to safety-constraint violations.
- PREVENT and Fakhruldeen 2025: improper capping can expose researchers to toxic chemicals.
- Beamline: a wrong or mis-seated sample wastes beam time; the NSLS-II scoring threshold (4.0) was not checked (UNVERIFIED). Detector collision cost is UNVERIFIED.
- No peer-reviewed wrong-sample rate for research labs, SDLs or beamline robots was found. The BNL paper reports no failure statistics.
- Clinical-lab analogues (search summaries only): CAP Q-Probes 55 patient-ID errors per 1,000,000 billable tests; 1.12% blood-bank tube mislabeling (2009); a vendor blog cites a 1.5% biospecimen identity error rate. Most of these are human labeling errors at collection, which robot cameras would not fix.
Overall stakes: moderate, usually not life-threatening, and unquantified for robot labs.

EVIDENCE (checked):
(1) LabRobFail: 20,000+ simulated trajectories, 11 failure types; VLM supervisor +4-16 points: https://arxiv.org/abs/2607.23704
(2) PREVENT: https://arxiv.org/abs/2510.21438
(3) BNL NSLS-II CMS robot (Bondada [CFN/BNL], Wall, Burlingame, Loo [Princeton], Eric Yuan Xiao [Stony Brook Mechanical Engineering], Tsai [CFN/BNL], Li): UR5e; wrist Zivid 2+; ArUco grid + barcode-defined garage; about 1 mm placement accuracy; MoveIt 2 + ROS 2: https://arxiv.org/abs/2608.19280
(4) TransBiolab (ACM MM 2026): 161,315 frames, 98 scenes, 1.03M instances, calibrated multi-view: https://arxiv.org/abs/2607.21071
(5) Human-aware robot behaviour in SDLs: LiDAR obstruction detection makes robots wait passively: https://arxiv.org/abs/2603.08420
(6) Pipette: top/main/wrist cameras; ACT 60.3% with 30 demos per task: https://arxiv.org/abs/2606.12936 . SAGE-LabBench: best long-horizon average 56.3% (vs 88.3% on basic tasks): https://arxiv.org/abs/2612.01851 . BioProVLA-Agent: transparent/reflective labware is a key challenge: https://arxiv.org/abs/2605.07306
(7) Object memory:
  - OCC4M 96.6% vs 54.6% memory success in simulation, plus 20 fixed-camera Franka episodes: https://arxiv.org/abs/2609.28798
  - Ledger: object permanence 86.7% vs 56.2% on RoboMME, simulation: https://arxiv.org/abs/2609.34554
  - GraphGit: fixed D435i + wrist fisheye on a real Piper X arm, robot-vs-person attribution: https://arxiv.org/abs/2612.13192
(8) Multimodal behavior trees for lab tasks (ICRA 2025): capping 88%, rack insertion 92%, with error detection: https://arxiv.org/abs/2506.20399
(9) Vial-position detection for safe automation (DenseSSD, mAP above 95%): https://arxiv.org/abs/2206.07272
(10) Transparent labware segmentation plus multi-view triangulation for collision avoidance (93.3%): https://arxiv.org/abs/2608.04769
(11) NanoTerasu unstaffed soft X-ray end-station with two robots: https://arxiv.org/abs/2610.22384
(12) BNL is operated by Brookhaven Science Associates, an equal partnership of Stony Brook University and Battelle (Wikipedia, checked).
(13) DOE DART: BNL-led (PI Shinjae Yoo), one of four lab-led robotics/autonomy selections announced 8 Oct 2026 (with ORNL TRACE, ANL MAESTRO, SLAC SPIRE). It aims to judge whether robot outcomes meet experimental requirements. The '$30M total' figure comes only from a third-party blog (about $2M FY26 + $28M outyears; UNVERIFIED): https://www.energy.gov/science/articles/doe-announces-four-national-laboratory-led-selections-advance-robotics-and
(14) SBU-BNL Seed Grants: average about $70k, 6-7 awards per cycle; funds free of overhead (2025 call); a BNL PI submits a separate BNL budget; the 2026 deadline (4 June 2026) has passed: https://www.stonybrook.edu/bnl/seed-grants.html
(15) DOE O 142.3C, approved 31 Mar 2026: risk-based foreign-national access. Countries of Risk per CASRAI/LBL summaries: China, Russia, Iran, North Korea, Belarus: https://www.energy.gov/media/359610

YIN FIT:
- Bise, Yin & Kanade (ISBI 2011): ledger with births, deaths and gaps.
- SplitDiffGrasp (ECCV 2026): K=4 cross-view encoder.
- SemiDAViL (CVPR 2025): label-efficient segmentation.
- Phase-contrast optics modeling (MedIA 2012) is a better physics-prior hook for refraction-aware fill level than PhysioSplat (surgical tissue).
- Microscopy and biology-lab orientation (CAREER; Sci Data 2018).
- Research Connect lists an SBU-BNL seed with Xianghui Xiao and a DOE crystallography-compression project (medium confidence; not re-checked here).
- AI3 'Curiosity-Driven Autonomous Microscope' co-PI (medium).
HONEST LIMITS: no lab-automation papers; hutch venues (ICRA/CASE/Digital Discovery) fit his taste less well.

CLOSEST PRIOR WORK:
(a) Bondada et al. 2026, BNL CMS robot: wrist-only camera, markers and slots, no failure statistics; vision for moving motors/detectors is future work.
(b) GraphGit (Dec 2026): fixed + wrist cameras, versioned scene graph, robot-vs-person attribution. The closest to custody; no label anchors, physical state, FK handoff or verification cost.
(c) Fakhruldeen et al. ICRA 2025 and PREVENT: multimodal verification of capping and insertion.
(d) OCC4M, Ledger: object memory.
(e) LabRobFail: simulated failure diagnosis.
(f) TransBiolab, LabGlass-IS: transparent perception.
(g) Pipette, SAGE-LabBench, BioProVLA: wet-lab VLA benchmarks without custody metrics.
(h) In-rack test-tube pose estimation (arXiv 2308.10411) and test-tube rearrangement planning (arXiv 2401.09772).
(i) NanoTerasu end-station; Argonne beamline agents (arXiv 2509.00098, not re-checked).
Novelty status: no paper found with FK handoff + label anchors + physical state + verification policy, but each piece exists, and the area moved fast in Sep-Dec 2026.

DATA / HARDWARE / COST:
- Baseline rig: SO-101 ($229.88 BOM, VERIFIED), wrist D405, overhead D435/Orbbec, side webcam, about $1.2-1.8k (estimate).
- Racks, tubes, vials, plates, dye, labels: about $100-200 (UNVERIFIED). No hazardous chemicals.
- Mock hutch under about $1k (estimate): printed garage, look-alike coupons with hidden ground-truth marks, a mock vacuum stage, and a second SO-101 or linear rail as a moving 'detector'.
- Public sim/data: TransBiolab, Pipette sim, SAGE-LabBench demos, RoboMME (licences UNVERIFIED).
- Real BNL logs only via collaboration (UNVERIFIED).

LOCAL RESOURCES:
- The BNL CMS robot authors (E. Tsai and A. Bondada at CFN/BNL; R. Li; not contacted).
- NEW: an SBU Mechanical Engineering co-author (Eric Yuan Xiao) is on the BNL robot paper, a direct campus link.
- BNL's DART testbed (PI Shinjae Yoo).
- SBU co-manages BNL through BSA.
- Yin's prior SBU-BNL seed collaborator (medium).
- CSHL and SBU core labs (UNVERIFIED).

FUNDING:
- SBU-BNL Seed Grant: about $70k average, overhead-free, needs a BNL partner; next deadline UNVERIFIED, likely mid-2027.
- DART and DOE Genesis-Mission autonomous-lab funds are lab-led; university access is via a BNL partner (UNVERIFIED).
- NSF FRR 27-501 (rolling).
- NSF PCL Test Bed 25-541 (existing facilities only; UNVERIFIED).
- BNL LDRD needs a BNL PI (UNVERIFIED).
The best local funding story of the three candidates.

FEASIBILITY / REGULATION:
- The bench version is the most feasible: tabletop, year-round, water and dye, same rig.
- Filming lab-mates as 'swappers' should be cleared with the IRB (likely minimal risk). Avoid BSL work.
- Real hutch work needs a BNL partner, beam-off time, radiation-safety training, a user proposal, and DOE foreign-national approval under DOE O 142.3C. For nationals of Countries of Risk (including China) this means supplemental review and possible delays. The student's nationality is unknown, so this could be blocking for on-site work.

FIRST TWO WEEKS: As originally planned (shell-game bench with 24 look-alike tubes, half coded and half handwritten; about 40 scripted episodes with human swaps; mock hutch with 50 cycles and injected faults). ADD GraphGit-style and multimodal-behavior-tree baselines, and log how often a code read alone resolves identity.
GO only if fixed-only or tag-only custody shows at least 5-10% wrong-identity events after realistic human interventions, AND re-reading everything costs at least 2x cycle time; or, in the hutch, the wrist-only/slot baseline misses at least 20% of injected faults that fixed cameras catch and BNL confirms such faults occur.
NO-GO if codes plus slot bookkeeping give about 0% errors, if BNL reports faults are rare or already caught by vacuum/force feedback, or if site access is blocked.

RISKS:
(1) 'Just tag it' (ArUco, barcodes, RFID) likely solves identity in structured labs.
(2) A crowded, fast-moving area (GraphGit, OCC4M, Ledger, LabRobFail, multimodal behavior trees).
(3) No peer-reviewed wrong-sample or fault rates.
(4) Transparent-liquid fill estimation may become its own project.
(5) Hutch: identity is not central, there are few deployments, it depends on busy staff, and DOE O 142.3C access.
(6) Partners may want throughput rather than research prototypes.

HONEST COMPARISON TO BASELINE:
- Better: feasibility (bench) and local funding (SBU-BNL seed, DART, an SBU co-author already on the BNL paper); the baseline code transfers almost 1:1; irreversible-step stakes.
- Worse: the weakest essential-vision argument, since labs can tag containers and fruit cannot; novelty is crowded (GraphGit already has fixed + wrist with robot/person attribution); stakes have no rates; Yin's fit is weaker.
VERIFIER VERDICT: survives as a second testbed or a funded side collaboration that reuses the ledger and verification code; NOT better than harvesting as the main PhD scenario.

### S5: LevelLock: vertebral-level identity between an OR camera and a robot-mounted close-up camera to prevent wrong-level spine surgery

Merged from: need-pull:LevelLock

**Survives: False**. Revised scores: {'yin_fit': 5, 'multi_camera_necessity': 3, 'novelty_gap': 3, 'stakes_impact': 7, 'feasibility': 4, 'publishability': 4, 'fundability_local': 3}

**Single-camera alternative:** Strongest case: one overhead stereo/structured-light camera head (as in 7D Surgical) sees several exposed levels, registers them as a chain to CT, and, with robot kinematics or a tracked reference, tells which level the tool is over. No robot-mounted close-up camera is needed for IDENTITY: the close-up only improves local accuracy. Even without cameras, a navigated robot registered to intraoperative CT through a bone-anchored reference frame knows its level geometrically; its known failure is accuracy loss of a few mm at distant levels, not a level swap. Separately, LevelCheck automates the fluoroscopic anchor, where most wrong-level errors originate. Does it hold? Yes, largely. Mm-level registration and FK errors are about an order of magnitude smaller than inter-level spacing, so cross-camera identity handoff is nearly trivial whenever the anchor is right, and when the anchor is wrong neither one nor two cameras fix it. A second camera helps with occlusion of the wide view, but that is a robustness and accuracy argument (Hein et al.), not an identity one. This is a fatal flaw for the 'multi-camera identity' framing.

**Killer objections:**
- Identity is anchored by the same fluoroscopic level check where most wrong-level errors originate (miscounting, misread images, anatomic variants in ~10% of people, displaced markers). The camera system propagates an anchor error rather than catching it.
- Geometric handoff is nearly trivial: registration and FK errors (~2-3 mm) are roughly 10x smaller than inter-level spacing, so the 'look-alike twins' association problem that motivates the baseline barely exists here. Multi-camera is not needed for identity.
- Machine-vision wrong-level detection already exists: the commercial 7D Surgical structured-light navigation, the CNS 2018 NEVER Wrong abstract (4 vision detection methods with 'strong ability' to identify the correct level), and LevelCheck on radiographs. The core idea is not new.
- The fraction of wrong-level events that occur after a correct anchor (the only failure mode this system addresses) is unquantified, so the clinical value of the safety net is speculative.
- There is no spine surgeon partner or SBU robotic spine program found, incumbents own the clinical data, phantom realism is poor, and the robot is only a camera carrier; feasibility for a new student in 12-18 months is low.

**Prior art found:**
- 7D Surgical machine-vision image-guided surgery (structured light + stereo cameras register exposed spine surface to CT; multiple levels per registration) <https://pmc.ncbi.nlm.nih.gov/articles/PMC7960759>: A commercial single-camera-head system already does vision-based multi-level spine registration. It removes the need for a second camera for chain identity and pre-empts 'camera-based level verification'.
- NEVER Wrong: Novel Extended Vertebral Registration for Wrong Level Spinal Surgery - virtual trial with patient-specific anatomy and machine vision image guidance (Zagzoog, Guha, Merali, Gupta, Leung, Yang; CNS 2018 late-breaking abstract) <https://www.cns.org/meetings/archived-abstracts-detail/congress-of-neurological-surgeons-2018-annual-meeting---late-breaking-science-25956>: Direct prior art on machine-vision wrong-level detection: four methods showed 'strong ability' to predict whether a level was correct. It suggests shape/registration alone can discriminate levels, which undercuts the necessity premise. Only the abstract was seen.
- LevelCheck (JHU I-STAR, Siewerdsen group): 3D-2D registration labels vertebral levels on intraoperative radiographs; MR-LevelCheck extension <https://pmc.ncbi.nlm.nih.gov/articles/PMC5045321>: Automates the anchor step (fluoroscopic level labeling), the step where most wrong-level errors originate; a stronger intervention point than post-anchor camera tracking.
- Navigation error vs distance from dynamic reference frame (Global Spine J 2018 cadaveric/clinical study) <https://pmc.ncbi.nlm.nih.gov/articles/PMC6686387>: Inter-level error grows by about 2 mm or more at 2 or more levels from the reference frame: an accuracy issue far below inter-level spacing, so level identity does not drift geometrically.
- SurgPointTransformer: vertebrae shape completion with RGB-D data, arXiv 2410.01443 <https://arxiv.org/abs/2410.01443>: Adjacent single-camera RGB-D spine work with vertebra-wise segmentation; no identity over time.
- Acquiring submillimeter-accurate multi-task vision datasets for computer-assisted orthopedic surgery, arXiv 2501.15371 <https://arxiv.org/abs/2501.15371>: Shows the incumbents are building high-accuracy spine vision datasets; competition for data and benchmarks.
- VERIDAH: enumeration-anomaly-aware vertebra labeling, arXiv 2601.14066 <https://arxiv.org/abs/2601.14066>: Addresses numbering anomalies (a root cause of wrong-level surgery) in preoperative imaging, again upstream of the proposed camera handoff.

**Claim checks:**
- [confirmed] PMC8790839 (UK survey of 105 spine surgeons): 47.5% (29/61) involved in wrong-level surgery; only 38% re-check the level before instrumentation: Naqvi, Magill, Anjarwalla, Patient Saf Surg 2022 (BASS members). 38% = 40/105. 47.5% is of the 61 who answered that question; the denominators differ.
- [confirmed] US surveys: ~50% performed wrong-level lumbar surgery at least once; ~20% malpractice (source mapping): Both figures come from Groff et al. 2013 (AANS/CNS Spine Section, PubMed 24012429; 569/1,045 responded). Mody et al. 2008 separately reported ~50% of more than 400 surgeons.
- [confirmed] NASS survey: 68% admitted wrong-level localization with a 7.4% response rate: Spine J 2014: 2,338 surveyed, 173 completed (7.4%); 68% admitted wrong-level exposure or surgery in their careers (the figure covers exposures too).
- [confirmed] arXiv 2305.03535 (Hein et al.): single-view pose insufficient; best method uses five cameras (1.01 mm / 0.89 deg); dataset public: Abstract confirms all of these; it concerns instrument pose (drill 1.01 mm / 0.89 deg; screwdriver 2.79 mm / 3.33 deg), not anatomy identity.
- [confirmed] arXiv 2610.21696 (Daly et al.): ground truth from fluoroscopy 'already acquired during routine level checks'; 2.06 mm / 3.35 deg: Exact phrase in the abstract; 2.06 ± 0.29 mm, 3.35 ± 0.93 deg on optically tracked ovine vertebrae ex vivo; 11 vertebrae, 1,500 clinical frames, 3 sequences.
- [refuted] Novelty: no markerless spine registration/navigation paper models vertebral-level identity over time or raises wrong-level alarms: True for End2Reg, Liebmann and SpineAlign abstracts and about 20 arXiv queries. But machine-vision wrong-level detection exists: the CNS 2018 NEVER Wrong abstract (4 detection methods, machine vision, patient-specific anatomy), 7D Surgical's machine-vision navigation (claimed to help reduce wrong-level surgery) and LevelCheck on radiographs. Only the narrow two-camera handoff formulation is unpublished.
- [unverified] Commercial navigated/robotic spine systems with bone-anchored reference frames already prevent level drift after initial registration: Evidence found concerns accuracy degrading with distance from the reference frame (about 2 mm or more at 2 or more levels), not identity errors. No evidence that post-registration level-identity errors occur in navigated cases, so the camera safety net's added value is unquantified.
- [unverified] Adjacent lumbar vertebrae are not distinguishable by close-up surface shape alone: No direct published result found. The NEVER Wrong abstract reports that machine vision with patient-specific anatomy strongly predicts correct level, which suggests shape-plus-CT matching can discriminate (full data not seen).
- [confirmed] Review figure: wrong-level exposure in 0.32-15% of cases: A search snippet attributes 'wrong-level exposure is reported in roughly 0.32% to 15% of cases' to the 2013 multi-institution localization study (PubMed 24012429 context). Full text not read. Other incidence figures: ~1/3,110 surgeries; 1/2,222-1/3,010; 0.09-4.5 per 10,000.
- [confirmed] arXiv 2505.10251 (SRT-H): dVRK endoscope + two wrist cameras; 100% on 8 unseen ex vivo gallbladders: Full text: dVRK Si; stereo endoscope as global view; wrist cameras near the instrument tips for close-up; 100% on eight unseen ex vivo gallbladders. The authors note the wrist cameras would not fit through laparoscopic ports.
- [confirmed] arXiv 2611.15135 (ARTS) about $137,000 open three-arm platform: Abstract: built from purchasable parts for about USD 137,000; submitted to ISMR 2027.
- [unverified] Stony Brook Medicine has a robotic spine program / spine surgeon partner: A search returned no SBU robotic spine page (Mazor/ExcelsiusGPS results were from other hospitals).

**Corrected dossier:**

S5 - LevelLock: vertebral-level identity between an OR camera and a robot-mounted close-up camera to prevent wrong-level spine surgery (verifier-corrected; verdict: does not survive as a main project)

SETTING: Robot-assisted or navigated posterior lumbar spine surgery (pedicle screws, decompression) and emerging radiation-free markerless RGB-D navigation. Users are spine surgeons and the robot/navigation system. The intended task is to keep 'which level am I on' correct between the intraoperative fluoroscopic level check and each screw or decompression, through surgeon occlusion, retractor moves, bleeding and robot repositioning, and to raise a 'level drift' alarm before drilling. Secondary testbed, only with a dVRK-class partner: autonomous cholecystectomy, keeping cystic duct vs cystic artery identity between the endoscope (global) and instrument wrist cameras, the SRT-H configuration.

CAMERAS: (1) A fixed overhead/OR RGB-D camera, or a surgeon head-mounted camera as in the Hein et al. data. It sees the exposure, the anatomical context and the robot, and keeps the ordered chain of exposed vertebrae registered to preoperative CT. (2) A robot-mounted RGB-D camera near the end effector, posed by FK·X. It sees one level at close range. Identity anchor: the routine fluoroscopic level check, used once; it is not a camera.

CORE PROBLEM (as proposed): Persistent identity of repetitive, ordered anatomical instances (look-alike vertebrae) across a global camera and a kinematically posed close-up camera, with occlusion gaps, soft-tissue deformation and a single external anchor. The output would be a per-level posterior and an alarm before irreversible actions.

VERIFIER CORRECTION: once the chain is registered (TRE about 2-3 mm in the markerless literature), FK handoff of a close-up camera to the right vertebra needs an error of roughly half an inter-level spacing (on the order of 15-20 mm in the lumbar spine; anatomical approximation, UNVERIFIED here) before identity flips. Registration error that grows with distance from the reference frame is reported at about 2 mm or more at 2 or more levels from the dynamic reference frame (Global Spine J 2018, via search snippet). That is an accuracy problem, not an identity problem. The identity association over about 5 ordered instances is therefore close to trivial geometrically, unlike look-alike fruit, which can sit within one fruit diameter. The failure modes that actually produce wrong-level surgery are mostly upstream of this handoff: miscounting, misreading the localization image, anatomic variants (about 10% of people have numbering variants; lumbosacral transitional vertebrae in 4-36%), poor visualization, displaced skin markers, and failure to relocalize after exposure. The proposed system inherits the fluoroscopic anchor and cannot correct an anchor error.

METHOD (as proposed; kept for reference): M1, a fixed-camera per-vertebra segmentation and chain-constrained registration to CT (End2Reg/Liebmann-style components). M2, close-up multi-hypothesis registration against {L_k-1, L_k, L_k+1}. M3, an FK·X projection prior. M4, an HMM/LP over time with an order constraint and an alarm before drilling. M5, a PhysioSplat-style rigid/deformable split. Metrics: per-action level-ID accuracy, alarm recall at a fixed false-alarm rate, recovery time after occlusion, TRE.

WHY MULTI-CAMERA (as claimed) and VERIFIER ASSESSMENT: The claim is that the close-up camera cannot tell L4 from L5 by shape, while the wide view sees the chain but is occluded and less accurate. Hein et al. show single-view INSTRUMENT pose is not accurate enough for navigation and that a 5-camera fusion is best (1.01 mm / 0.89 deg for a drill). That is an accuracy argument for instrument tracking, not evidence that level IDENTITY needs two cameras.

A single wide stereo/structured-light camera head already sees several levels. The commercial 7D Surgical machine-vision navigation system does exactly this: structured light plus a stereo camera register exposed bone to CT, often with several levels per registration. Robot kinematics plus that registration localize the tool's level without a second camera.

Prior art on vision-based level verification: the CNS 2018 'NEVER Wrong' abstract (Zagzoog, Guha, ..., Yang) tested four machine-vision detection methods using patient-specific anatomy and reported 'strong ability to correctly predict whether a spine level was the correct level'. Full data were not seen, and no journal version was found. LevelCheck (JHU, Siewerdsen group) automates level labeling on intraoperative radiographs via 3D-2D registration (100% geometric accuracy retrospectively; improved surgeon confidence in 373/410 cases per a JHU release).

The 38% UK re-check statistic and Groff 2013's 'failure to relocalize after exposure' do show a workflow gap between localization and instrumentation. But the share of wrong-level events that occur AFTER a correct anchor is unquantified. Revised necessity: low.

ERROR CONSEQUENCE: Wrong-level surgery is serious and often irreversible: unnecessary fusion or decompression, a second operation, neurologic risk, litigation.
- UK survey (Naqvi, Magill, Anjarwalla, Patient Saf Surg 2022; 105 BASS surgeons): 47.5% (29/61 answering) had been involved in wrong-level surgery; only 38% (40/105) re-checked the level intraoperatively before instrumentation.
- US: Groff et al. 2013 (AANS/CNS Spine Section; 569/1,045 responded, 54%): almost 50% had performed wrong-level lumbar surgery at least once, and nearly 20% had faced at least one related malpractice case. The same 10-institution localization study reports wrong-level exposure in about 0.32-15% of cases and names poor communication, failure to relocalize after exposure and poor counting as common intraoperative error sources.
- NASS survey (Spine J 2014; 173/2,338 completed, 7.4% response rate): 68% admitted wrong-level localization (exposure or surgery) during their careers.
- Mody et al. 2008: about 50% of more than 400 surveyed surgeons.
- Incidence estimates: about 1 in 3,110 spine surgeries (up to 1 in 700 for lumbar discectomy), 1 in 2,222-3,010 (NEVER Wrong abstract), 0.09-4.5 per 10,000.
Stakes are high, but the addressable fraction (post-anchor drift) is unknown.

EVIDENCE:
(1) UK survey: https://www.ncbi.nlm.nih.gov/pmc/articles/PMC8790839/
(2) Groff 2013 (~50% lumbar, ~20% malpractice, 0.32-15% wrong-level exposure, error sources): https://www.pubmed.gov/24012429/ ; AHRQ PSNet entry on Mody 2008: https://psnet.ahrq.gov/issue/prevalence-wrong-level-surgery-among-spine-surgeons
(3) Hein et al. (MedIA): single-view instrument pose insufficient; 5-camera fusion best; public multi-view ex vivo spine RGB-D dataset with static + head-mounted cameras: https://arxiv.org/abs/2305.03535
(4) Daly et al. 2026: per-vertebra ground truth from fluoroscopy 'already acquired during routine level checks'; 2.06 ± 0.29 mm / 3.35 ± 0.93 deg ex vivo on optically tracked ovine vertebrae; clinical data of 11 vertebrae, 1,500 frames, 3 sequences: https://arxiv.org/abs/2610.21696
(5) End2Reg (MICCAI 2026 early accept): -32% median TRE, -61% mean RMSE: https://arxiv.org/abs/2512.13402
(6) Liebmann et al. 2023: 96% successful registrations, TRE 2.73 mm, per-vertebra refinement, surgeon occlusion handling: https://arxiv.org/abs/2308.02917
(7) SpineAlign / clinical RGB-D spine dataset: https://arxiv.org/abs/2506.23657
(8) SRT-H: dVRK Si endoscope as the global view + two wrist cameras near the instrument tips; 100% on 8 unseen ex vivo gallbladders; the authors note the wrist cameras would not fit current ports: https://arxiv.org/abs/2505.10251
(9) ARTS open three-arm platform, about $137,000: https://arxiv.org/abs/2611.15135
(10) 7D Surgical machine-vision navigation (review): https://pmc.ncbi.nlm.nih.gov/articles/PMC7960759
(11) NEVER Wrong CNS 2018 abstract: https://www.cns.org/meetings/archived-abstracts-detail/congress-of-neurological-surgeons-2018-annual-meeting---late-breaking-science-25956
(12) LevelCheck: https://pmc.ncbi.nlm.nih.gov/articles/PMC5045321
(13) Navigation error vs distance from the reference frame: https://pmc.ncbi.nlm.nih.gov/articles/PMC6686387
(14) SurgPointTransformer, RGB-D vertebra shape completion: https://arxiv.org/abs/2410.01443

YIN FIT:
- PhysioSplat (MICCAI 2026) rigid-tool / deformable-tissue split: https://github.com/hritam-98/physiosplat
- D4Recon (MICCAI 2025): https://papers.miccai.org/miccai-2025/0210-Paper1587.html
- MICCAI is his home venue (AC 2026), and the joint BMI appointment fits clinical imaging.
- His global data association (ISBI 2011) is poorly matched here: about 5 ordered instances with an order constraint is a tiny HMM, not a cell-tracking-scale association problem.
- The student would mainly do medical registration, which is not Yin's core.
- The Exo2EgoPolicy link holds only if the moving camera is head-mounted.
Revised Yin fit: moderate.

CLOSEST PRIOR WORK:
(a) 7D Surgical machine-vision (structured light + stereo) navigation: commercial, camera-based, multi-level registration to CT; reviews say machine vision 'may help reduce' wrong-level surgery.
(b) NEVER Wrong (CNS 2018 abstract): machine-vision level verification with patient-specific anatomy.
(c) LevelCheck (JHU): automatic level labeling on intraoperative radiographs; this addresses the anchor step itself.
(d) End2Reg, Liebmann 2023, SpineAlign, SurgPointTransformer: single-camera markerless registration and shape completion; no explicit level-identity posterior over time.
(e) Hein et al.: multi-view instrument pose; the main public data source.
(f) Daly et al. 2026: an X-ray ground-truth pipeline.
(g) SRT-H: endoscope + wrist cameras fused implicitly in a policy.
(h) EgoExOR: ego + exo views with emulated spine procedures.
Incumbent groups (Balgrist/ETH, Imperial, JHU I-STAR, the Toronto/7D group) own clinical data and products.
Novelty: the exact 'fixed + robot close-up camera level-identity posterior' formulation was not found on arXiv (about 20 queries), but vision-based wrong-level detection itself is NOT new.

DATA / HARDWARE / COST: Offline: Hein et al. public multi-view ex vivo spine RGB-D data; VerSe CT (374 scans, 355 patients, 4,505 labeled vertebrae; https://arxiv.org/abs/2001.09193) for 3D-printing labeled lumbar phantoms; EgoExOR; SpineAlign (availability UNVERIFIED). Bench: the baseline rig (SO-101 as a posed camera carrier only, D405, overhead D435; about $1.2-1.8k estimated) plus 3D-printed L1-S1 phantoms in silicone (~$100-300, UNVERIFIED). Ex vivo animal-tissue rules UNVERIFIED. The secondary testbed needs a dVRK or an ARTS-class platform (~$137k), so a partner is required.

LOCAL RESOURCES: Yin's BMI appointment (VERIFIED). A search for Stony Brook Medicine robotic spine programs (Mazor, ExcelsiusGPS) returned nothing; any SBU spine surgeon champion, Northwell spine services or a local dVRK is UNVERIFIED.

FUNDING: NIH NIBIB image-guided-intervention mechanisms (UNVERIFIED). NSF/NIH SCH (between cycles). NSF FRR 27-501 (poor fit: the robot is only a camera carrier). Spine-robot/navigation industry (UNVERIFIED). SBU AI3 seed grants. AHRQ is unreliable in 2026 (grant halts).

FEASIBILITY / REGULATION: Medium-low. Phantom and public-data work needs no IRB and runs year-round, but realistic tissue, blood and drapes are hard to emulate. Clinical data needs IRB/HIPAA and a surgeon champion (none found), so clinical validation likely slips beyond 18 months.

FIRST TWO WEEKS (if pursued at all, as a falsification test): 3D-print L2-S1 from 2-3 VerSe CTs. Capture overhead D435 views and D405 close-ups from 20-40 logged poses per level. Measure: (i) close-up-only level ID by registration against all 5 CT models; (ii) single overhead-camera chain registration + FK handoff (no close-up); (iii) the FK + registration error budget relative to inter-level spacing. Expected outcome per this verification: (ii) alone gives near-100% level identity whenever the anchor is right, so the two-camera identity story collapses into ordinary registration. NO-GO is the likely result.

RISKS: (1) Identity depends on the fluoroscopic anchor, where most real errors occur. (2) Geometric handoff is nearly trivial at mm-level errors versus cm-level inter-level spacing. (3) Commercial machine-vision navigation (7D) and LevelCheck already target wrong-level prevention. (4) No clinical partner; IRB/HIPAA delays. (5) Incumbents own data. (6) Phantom realism. (7) The robot is only a camera carrier.

HONEST COMPARISON TO BASELINE: Stakes are higher than harvesting and the venue (MICCAI/IPCAI) is Yin's home ground. But multi-camera necessity is weaker than harvesting: in harvesting, look-alike twins can sit within one fruit diameter, while here instances are spaced roughly 10x the registration error. Feasibility and partner access are far worse, and the core idea (machine-vision level verification) has commercial and academic precedent.
VERIFIER VERDICT: does not survive as a replacement for harvesting, and is weak even as a surgical-transfer chapter. Use S2 or the S7 surgical transfer (endoscope + room camera) for a surgical chapter instead. A reframing that might survive, such as detecting reference-frame displacement or post-registration drift in markerless navigation, is a different problem squarely in the incumbents' territory.

### S6: Which Screw Is Done? Ego + exo + wrist instance-state ledger for human-robot collaborative assembly

Merged from: yin-strengths:Which Screw Is Done?

**Survives: True**. Revised scores: {'yin_fit': 8, 'multi_camera_necessity': 4, 'novelty_gap': 4, 'stakes_impact': 4, 'feasibility': 7, 'publishability': 6, 'fundability_local': 4}

**Single-camera alternative:** For powered fasteners the single-sensor case largely holds. An instrumented nutrunner already logs every rundown with torque-angle pass/fail, and tool-position tracking (Radix-style codes, or a single tool-mounted or overhead camera mapping the tool tip to a bolt map; Purdue and UT theses, >85% detection) assigns each rundown to a slot. Skips and doubles are flagged without any camera on the worker. The robot can check a slot with its own wrist camera immediately before acting (verify-before-act), and a fixed multi-camera post-hoc QC pass (2509.23815) catches improperly fastened screws. Vision cannot see torque anyway, so cameras add little for 'fastened vs merely inserted'. The case is weaker for tool-less repeated parts (snap clips, connectors, cable ties, push-pins). There, no tool logs the event, the hand covers the part at the moment of install, seating differences are subtle, and connector-confirmation work reports that vision/AR/circuit methods have limited ability. A single fixed camera can still check post hoc, but only after the hand leaves, and the robot may need the state earlier. So the single-camera / instrumented-tool alternative holds for screws and only partly holds for tool-less parts. That is why the scenario should pivot to tool-less parts.

**Killer objections:**
- For powered fasteners, instrumented tools plus camera tool-tracking against bolt maps already solve 'which screw is done' (GM, Radix, Purdue/UT theses, vendor products), and vision cannot verify torque.
- 'Add more fixed cameras' is already published: three-view fusion detects improperly fastened screws better than single view (2509.23815, EUSIPCO 2025).
- Per-component assembly state tracking is crowded and moving fast (OCWM Dec 2026, STORM-PSR, IndustReal PSR, VLM installed/uninstalled tracking, progress-aware HRC, STEP), and HEIR already records the ego + robot-head + wrist camera triad.
- The Exo2EgoPolicy 'registration' hook is overstated; head-camera pose would come from glasses SLAM, so the Yin-specific technical advantage is mostly in activity recognition and association, not ego registration.
- Stakes rest on trade press only; no peer-reviewed escape rates or cost per escape; toy plates and no local manufacturing partner.
- Ego-camera pose error under fast head motion may dominate the error budget, and wearables add IRB/consent burden.

**Prior art found:**
- A Multi-Camera Vision-Based Approach for Fine-Grained Assembly Quality Control (Nazeri et al., EUSIPCO 2025) <https://arxiv.org/abs/2509.23815>: Three static camera views with fusion detect improperly fastened small parts such as screws and significantly outperform single view; public dataset. Directly implements the 'just add fixed cameras' rebuttal for post-hoc fastener QC.
- The Object Is the State: A Configuration World Model for Procedural Video Understanding (OCWM, Dec 2026) <https://arxiv.org/abs/2612.10137>: Per-component state (absent / in progress / in place) world model with exact inference for completed steps; transition-F1 13 to 29 on IndustReal. Pre-empts much of the 'instance state ledger' idea for a single stream; must be a baseline.
- STORM-PSR: Learning to Recognize Correctly Completed Procedure Steps in Egocentric Assembly Videos (CVIU) <https://arxiv.org/abs/2510.12385>: Occlusion-resilient step-completion recognition from a single egocentric stream; reduces completion-detection delay 26.1% on IndustReal. Weakens the claim that hand occlusion requires multiple cameras.
- Robustifying Long-term HRC through an Intent- and Progress-Aware Framework (Yu et al.) <https://arxiv.org/abs/2411.15711>: A robot estimates human-led assembly progress from RGB-D and predicts the next step (Kinova, toy car, 91.8% success). Existing HRC progress tracking, though not per-identical-instance.
- From Perception to Symbolic Task Planning: VLM-guided HRC structured assembly (Chen & Deng 2026) <https://arxiv.org/abs/2601.00978>: VLM agents output installed/uninstalled component sets for online state tracking (97% state accuracy, 27-component timber frame). Overlaps with the ledger concept.
- STEP: State-Aware Task Estimation and Planning with MM-LLMs for HRC (RO-MAN 2026) <https://arxiv.org/abs/2608.27225>: Explicit state estimation and transition prediction for robot assembly planning (simulation); adds to crowding.
- HEIR: Harness Egocentric Intent for Human-Robot Interactions (Nov 2026) <https://arxiv.org/abs/2611.17238>: Pairs human egocentric video + gaze with robot 2 head cameras + 2 wrist cameras. The same ego + robot-global + wrist camera triad already exists as a dataset, though for household intent grounding rather than identical-part state.
- MaskHarness-WAM: Instance-Grounded Harnessing for Long-Horizon Robot Manipulation (Sep 2026) <https://arxiv.org/abs/2609.19974>: A head view grounds the identity of identical-looking instances, two wrist views give local geometry, and per-subtask completion status is verified before switching target instance. The robot-only half of S6's identity problem is addressed.
- Development and Evaluation of a Digital System for Assembly Bolt Pattern Traceability and Poka-Yoke (Purdue thesis) <https://docs.lib.purdue.edu/dissertations/AAI30504427>: A single-camera vision system tracks tool location relative to each fastener, records torque order and blocks progression on error. A working single-view solution for powered fasteners.
- 3-D tracking ensures engine integrity (Vision Systems Design; Radix Tool Tracker) <https://www.vision-systems.com/factory/consumer-packaged-goods/article/16736645/3d-tracking-ensures-engine-integrity>: Industrial tool tracking codes + PLC + machine vision verify bolt sequence, position and torque. Shows the powered-fastener need has been served commercially for years.
- Bolt-sequence error detection with a tool-mounted camera (UT Austin thesis) <https://repositories.lib.utexas.edu/handle/2152/86986>: A tool-mounted camera plus ML warns when the tool moves to the wrong bolt position (>85% detection across lighting, per snippet). A strong single-camera alternative.
- Localized Acoustic-Event Measurement Probe: Connector Confirmation Utilizing Acoustic Signatures (2025) <https://arxiv.org/abs/2510.24017>: States that vision/AR/circuit-based connector-mating verification has had limited ability, and proposes acoustic sensing. A non-vision alternative for connectors, but it also supports the pivot to tool-less parts, where vision is not yet sufficient.
- Advancements in Repetitive Action Counting: Joint-Based PoseRAC (Chen, Leu, Moniruzzaman, Yin, Hajmohammadi) <https://arxiv.org/abs/2308.08632>: Yin's own repetition-counting work, robust to viewpoint change. Strengthens Yin fit for repeated identical actions; also shows counting-based single-view baselines exist.

**Claim checks:**
- [confirmed] arXiv 2606.20150 (RO-MAN 2026): best state-tracking method differs by task; repeated identical actions need duration modelling without additional sensing: The abstract says 'optimal approaches are not uniform across different tasks' and 'methods which model expected action duration are also important for tasks with repeated actions where no additional sensing is provided'. Accepted to RO-MAN 2026.
- [confirmed] Novelty: no prior work combines worker ego camera + fixed cameras + robot wrist camera to track per-instance state of identical parts (vs FAM-HRI, HEIR, GazeWAM, MaskHarness-WAM): No exact match on arXiv or in one web search. Caveats: HEIR already pairs human ego video with robot 2 head + 2 wrist cameras (household intent, no part-state ledger); MaskHarness-WAM uses head + 2 wrist views for identical instances with verified completion (robot-only); FAM-HRI is Aria gaze+speech commanding; GazeWAM is ego intent forecasting. Per-component state tracking itself is crowded (OCWM, STORM-PSR, 2601.00978, 2411.15711).
- [unverified] Industrial error-proofing (tool positioning, torque-angle monitoring) already prevents skipped fasteners in practice; peer-reviewed escape/miss rates: Partly supported: the GM trade-press article says restricting tool footprints 'greatly reduced missed fasteners'; camera/tool tracking against bolt maps with skip flags is established (Radix Tool Tracker, Purdue and UT theses, vendor products). No peer-reviewed escape or miss rates were found, so effectiveness in practice is not quantified.
- [confirmed] arXiv 2511.19684 (IndEgo): NeurIPS 2025 D&B; ego + exo industrial recordings with mistake annotations; no robot/wrist camera: Accepted to NeurIPS 2025 D&B; 3,460 egocentric (~197 h) and 1,092 exocentric (~97 h) recordings; mistake annotations and mistake-detection benchmark. Collaborative work is between two workers; no robot or wrist camera mentioned.
- [confirmed] arXiv 1908.07519 acknowledges NRI-1830479: Acknowledgment: 'supported by the National Science Foundation grants CMMI-1646162 and NRI-1830479'.
- [refuted] Exo2EgoPolicy handles exo-to-ego SE(3) alignment under unknown camera extrinsics, which is exactly the head-camera registration step: First half confirmed: the project page says it 'disentangles pose from camera transformation and captures the ambiguity induced by unknown camera extrinsics', with poses identifiable up to a global rigid transform. The 'exactly the head-camera registration step' part is overstated: it translates uncalibrated exocentric human video into egocentric hand-object pose for policy co-training and does not localize a live head-mounted camera in a workcell frame.
- [confirmed] Assembly101 (2203.14712) uses 8 static + 4 egocentric views: Abstract: 'simultaneous static (8) and egocentric (4) recordings'; 4,321 videos; includes a mistake-detection task.
- [confirmed] PoseRAC (Chen, Leu, Moniruzzaman, Yin, Hajmohammadi) and JMSE 2022 gesture+speech HRC were found via the reference list of 2308.08632: Correction: 2308.08632 IS the Yin co-authored joint-based PoseRAC repetition-counting paper (RepCount MAE 0.211, OBO 0.599; targets viewpoint-change robustness). The JMSE 2022 gestures-and-speech HRC paper (Chen, Leu, Yin) appears in its reference list.
- [confirmed] GM nutrunner error-proofing let fasteners be missed (trade press): Assembly Magazine (Brad Lewis): the system often did not stop the line when fasteners were missed, or failed to record misses, due to tool travel outside station footprints. The fix (restricting tools) became mandatory in GM North American plants and greatly reduced misses. Trade press, not peer-reviewed.
- [confirmed] Purdue dissertation on bolt-pattern traceability (single viewpoint, human only): The work exists: it tracks tool location relative to each fastener, records torque order and blocks progression on error. Snippets call it a thesis (likely master's), so 'dissertation' is a minor mislabel.

**Corrected dossier:**

S6 (VERIFIER-CORRECTED): Which Screw Is Done? Ego + exo + wrist instance-state ledger for human-robot collaborative assembly. From yin-strengths.

VERIFIER BOTTOM LINE: Survives as a candidate, but weakened. No published system was found that combines a worker egocentric camera, fixed cell cameras and a robot wrist camera to track per-instance state of identical parts. However: (a) for POWERED fasteners the industrial need is largely met by instrumented tools and camera tool-tracking against bolt maps, and vision cannot see torque; (b) a three-camera static system already detects improperly fastened screws better than a single view (EUSIPCO 2025), which is exactly the 'add more fixed cameras' rebuttal; (c) per-component state tracking from video is an active area (OCWM Dec 2026, STORM-PSR, IndustReal PSR, VLM installed/uninstalled tracking, progress-aware HRC); (d) the Exo2EgoPolicy hook is weaker than claimed: it is not a head-camera registration method. Recommended pivot: TOOL-LESS repeated parts (snap clips, connectors, cable ties, push-pins), where no instrumented tool logs the event, hands occlude fixed cameras, and even acoustic/vision connector verification is described as limited. Overall: about equal to harvesting or slightly below. Better on Yin fit and feasibility; worse on novelty, necessity and verified stakes.

SETTING: Human-robot collaborative assembly of panels or enclosures with many identical repeated parts (clips, connectors, cable ties, push-pins; screws only as a secondary case). Users: line workers and cobot/quality engineers. The robot must know which instances the human has completed before acting, and the cell must flag skipped or duplicated instances before the part moves on.

CAMERAS: (1) The worker's egocentric head camera: moving, and it sees hand-part contact. Its pose should come from the glasses' own SLAM/VIO plus a panel fiducial; that this is available on commercial research glasses was not checked this round. Exo2Ego-style alignment is not the registration tool. (2) 1-2 fixed overhead/side cell cameras: panel layout, worker and robot positions. (3) The cobot wrist camera: known kinematics; close-up seating verification and the robot's own targeting.

CORE PROBLEM: Assign repeated identical 'install' events to the right slot under heavy hand occlusion, fusing a moving ego view (pose from SLAM, noisy), fixed views and a kinematically known wrist view, and maintain a per-slot state ledger (empty / in progress / installed / verified / skipped) that the robot reads before acting. RO-MAN 2026 (2606.20150) confirms that state tracking from action recognition alone is non-trivial: no method wins across tasks, and repeated actions need duration modelling when no additional sensing is available. Per-slot visual evidence is the proposed additional sensing.

METHOD: (a) A slot map from CAD or the first frame. (b) Per-view evidence: exo occupancy where visible; ego hand-part contact events registered via glasses SLAM plus a fiducial; wrist close-up seating checks projected through FK. (c) Event-to-slot association: a sliding-window ILP with one-transition-per-slot constraints and gap hypotheses (Bise-style). (d) A ledger-conditioned robot policy, with wrist verification only on uncertain slots. (e) Cross-view label efficiency: wrist close-ups auto-label exo and ego views. Must compare against OCWM-style single-stream component-state world models and STORM-PSR, not only naive fusion. Metrics: per-slot state accuracy, skip/duplicate detection recall, detection latency, robot redundant-action rate, transition-F1.

WHY MULTI-CAMERA (moderate, contested): Hands and tools hide the active slot from fixed cameras; the ego camera sees contact but needs the global layout to disambiguate identical neighbours; the wrist camera sees only near the robot. Assembly101 used 8 static + 4 egocentric views (confirmed). Hsu et al. (ICLR 2022): the hand-centric view helps only when its observability suffices; otherwise a third-person view is necessary (confirmed). COUNTER-EVIDENCE: a three-camera static QC system (2509.23815, EUSIPCO 2025) already outperforms single-view detection of improperly fastened screws, so more fixed cameras is a published answer. A tool-mounted camera warning on wrong bolt positions reports >85% detection (UT thesis, snippet). STORM-PSR infers step completion under partial occlusion from a single egocentric stream. Ego-exo correspondence numbers (~50-68% IoU) are not task-level failure evidence. Necessity: about 4/10.

ERROR CONSEQUENCE: A skipped part is a latent escape (rework, field failure); a duplicate wastes cycle time; a robot acting on a completed slot risks collision or over-insertion. Trade press (Assembly Magazine, 2010, by a former GM fastening consultant): DC-nutrunner error-proofing at GM still let fasteners be missed, failing to stop the line or to record misses, because tools travelled outside their station. Restricting tool footprints 'greatly reduced' misses. This shows the problem was mitigated by tool positioning, not multi-camera vision. Connector mis-mating and missed connections are a documented manual-assembly defect source (2510.24017). No peer-reviewed escape rates or cost-per-escape were found; stakes are UNVERIFIED-moderate.

EVIDENCE (re-checked): 2606.20150 (RO-MAN 2026; Fant-Male & Pieters; 5 state trackers, 2 datasets; 'optimal approaches are not uniform across different tasks'; duration modelling for repeated actions) confirmed. IndEgo 2511.19684 (NeurIPS 2025 D&B; 3,460 ego recordings ~197 h, 1,092 exo ~97 h; mistake annotations; collaborative work is two humans; no robot) confirmed. IndustReal 2310.17323 (WACV 2024; egocentric PSR with omissions and execution errors; assembly state detection) confirmed. Assembly101 2203.14712 (8 static + 4 egocentric) confirmed. Hsu 2203.12677 confirmed. HA-ViD 2307.05721 (3,222 multi-view videos, human-robot shared annotations) confirmed. The Purdue bolt-pattern traceability work (tracks tool location relative to each fastener, records torque order, blocks progression on error) exists; snippets describe it as a thesis (likely master's), not a dissertation.

YIN FIT: Strongest 'unfair advantage' among the arm scenarios. NSF NRI smart-factory HRC (Yin one of the investigators; ended; NRI-1830479 acknowledged in 1908.07519, confirmed). Worker activity from IMU + camera (EAAI 2020). Fine-grained assembly activity from RGB + hand skeleton (J. Intell. Manuf. 2024). Real-time gesture+speech HRC (JMSE 2022, confirmed via the reference list of 2308.08632). CORRECTION: arXiv 2308.08632 is itself a Yin co-authored paper (Chen, Leu, Moniruzzaman, Yin, Hajmohammadi), 'Advancements in Repetitive Action Counting: Joint-Based PoseRAC'. It improves repetition counting robustness to viewpoint changes (RepCount MAE 0.211, OBO 0.599), which is directly relevant to counting repeated identical fastening actions. Exo2EgoPolicy (ECCV 2026; project page: 'disentangles pose from camera transformation and captures the ambiguity induced by unknown camera extrinsics', poses identifiable up to a global rigid transform; confirmed). But it translates exocentric human video into egocentric hand-object pose for policy learning; it is NOT 'exactly the head-camera registration step'. It is relevant mainly as a source of ego-frame hand-object pose priors. Bise/Yin/Kanade ISBI 2011 for event-to-slot assignment. Do NOT call Yin PI of the NRI project or describe it as current funding; the two-C920 rig was capture only.

CLOSEST PRIOR WORK: (a) RO-MAN 2026 2606.20150 (state from action labels). (b) OCWM 'The Object Is the State' 2612.10137 (Dec 2026): component states absent / in progress / in place with exact inference; transition-F1 50 to 58 on IMPACT, 13 to 29 on IndustReal; single stream, no robot. (c) STORM-PSR 2510.12385 (CVIU): occlusion-resilient egocentric step-completion recognition. (d) IndustReal 2310.17323; IndEgo 2511.19684. (e) Multi-camera fine-grained assembly QC 2509.23815: three static views detect improperly fastened screws, beating single view. (f) Intent- and progress-aware HRC 2411.15711: RGB-D assembly progress estimation on a Kinova; 91.8% success. (g) VLM perception-to-symbolic state 2601.00978: installed/uninstalled component sets, 97% state accuracy, timber frame. (h) STEP 2608.27225 (RO-MAN 2026): MM-LLM state-aware HRC planning. (i) HEIR 2611.17238: human egocentric video + gaze paired with robot 2 head + 2 wrist cameras (household intent grounding, not part-state ledgers); the same camera triad exists. (j) MaskHarness-WAM 2609.19974: head view grounds identity of identical-looking instances, two wrist views for local geometry, verified per-subtask completion (robot-only). (k) FAM-HRI 2503.16492 (Aria glasses gaze + speech commanding a robot), GazeWAM 2612.06653 (egocentric intent, no robot state ledger). (l) Industrial/vendor: Radix Tool Tracker (2006; tool tracking codes + PLC + vision verify bolt sequence, position and torque), camera-based screwdriving error-proofing that flags skipped and double-driven screws (Roboflow, vendor claim), a UT thesis on bolt-sequence errors with a tool-mounted camera. (m) Look Closer 2201.07779 (RA-L 2022; static + wrist cross-view attention, uncalibrated). Remaining gap: the instance-level ego/exo/wrist ledger that a robot reads before acting on identical tool-less parts.

DATA / HARDWARE / COST: Public: Assembly101, IndustReal, IndEgo, HA-ViD, IMPACT (via OCWM) for pretraining and single-stream baselines. New: a small synchronized ego + exo + wrist dataset on a clip/connector plate (plus a screw plate as a secondary condition). Hardware (UNVERIFIED except SO-101 $229.88): SO-101 or a lab cobot, a head camera or research glasses with SLAM, 2 webcams, a wrist camera, 3D-printed plates with identical snap clips/push-pins and M3/M4 screws, an electric screwdriver. About $1-2k. An SO-101 cannot do real torque fastening; the robot does insertion/verification and the human fastens.

LOCAL RESOURCES: Ming Leu (past NRI collaborator, project ended); Ruwen Qin (SBU Civil Engineering, worker-safety vision); SBU AI3 membership. No Long Island manufacturing partner found (UNVERIFIED).

FUNDING: NSF FRR 27-501 (verified; NRI topics moved to FRR via NSF 22-081). ARM Institute / DoD ManTech / tool vendors UNVERIFIED. Yin's ended NRI record helps credibility. National budget risk for NSF FY2027 noted elsewhere.

FEASIBILITY / REGULATION: Tabletop, cheap, year-round. Video of human participants needs IRB (likely minimal risk; exact category UNVERIFIED); head-mounted recording adds consent and privacy handling. No biosafety or animal issues. Deliverable in 12-18 months.

FIRST TWO WEEKS (revised): Print two plates: 12 identical snap clips or push-pins (primary) and 12 M3 screws (secondary). Record 20 sequences per plate with 1-2 deliberate skips or partial seatings, using a head camera, 2 fixed cameras and a wrist verification sweep. Baselines must include: (i) one well-placed high-resolution fixed camera with a post-hoc inspection pass; (ii) three fixed cameras (2509.23815-style); (iii) ego-only STORM-PSR/OCWM-style state tracking; (iv) a simulated instrumented-tool log for the screw plate. GO if, on the clip plate, the best fixed-camera-only and ego-only baselines stay below ~85% skip recall or ~95% per-slot accuracy at the moment the robot must act (before post-hoc inspection), and the fused oracle clearly exceeds them. NO-GO if fixed cameras with a post-hoc pass reach ~99%, or if the instrumented-tool log solves the screw case, unless the robot-acts-before-inspection timing argument holds.

RISKS: (1) Crowded: PSR/state world models, HRC progress estimation, LLM planners, ego-glasses + robot datasets (HEIR has the same camera triad). (2) Poka-yoke and instrumented tools already solve powered fastening; vision cannot verify torque. (3) A published multi-fixed-camera QC answer exists. (4) Stakes not quantified in peer-reviewed sources. (5) Toy plates; no LI manufacturing partner. (6) Ego pose error may dominate. (7) The baseline report already listed factory HRC as transfer scenario S6; three of four scouts rejected HRC variants.

HONEST COMPARISON TO BASELINE: Better on Yin fit (NRI HRC, assembly activity, repetition counting, Exo2Ego/ego-exo interest), feasibility (no season, no agronomy partner) and venue fit (CVPR/ICRA/RO-MAN). Error harm (robot acting on a done slot) is more concrete than picking a ripe twin. Worse on novelty (more crowded than harvesting handoff), multi-camera necessity (fixed multi-camera and instrumented-tool alternatives are published or commercial), and verified stakes (trade press only). Verdict: about equal to harvesting, slightly below on the student's multi-camera criterion; viable mainly as the Yin-native comparison point or if Yin prefers HRC over agriculture.

### S7: Which Mole Is This? Global total-body camera to robot-held dermoscopic close-up identity handoff for look-alike nevi

Merged from: yin-strengths:Which Mole Is This?

**Survives: True**. Revised scores: {'yin_fit': 6, 'multi_camera_necessity': 7, 'novelty_gap': 4, 'stakes_impact': 7, 'feasibility': 3, 'publishability': 6, 'fundability_local': 3}

**Single-camera alternative:** Strongest case: one camera cannot do both jobs. TBP cameras do not reach dermatoscopic detail (iToBoS 22.1 um and handheld 8.8 um vs TBP), and a dermoscope alone lacks body context. So a single camera fails on physics. But a single robot-mounted RIG with co-mounted wide-angle, ToF and dermoscopic optics (iToBoS), or a handheld dermoscope with clinician tagging on a TBP map (Canfield), removes the need for a fixed-to-moving handoff. Planning each close-up for a specific mapped lesion makes association largely by construction for a supine patient. So multi-camera (multi-optic) is necessary; the specific fixed + moving identity-handoff problem may be easy and is unproven.

**Killer objections:**
- The iToBoS group already has the multi-robot hardware, real patients, per-mole planned close-ups and a DHM avatar for cross-scan correspondence; adding association metrics is a small step for them.
- Commercial TBP (Canfield Vectra WB360) already links dermoscopy images to unique body-map lesion numbers and projects tagged lesions forward across visits (vendor claims).
- With a supine patient and close-ups planned from a 3D map, geometry-only handoff may already be under 1% error; the dossier's own NO-GO may trigger.
- A clinical study needs IRB/HIPAA approval for sensitive skin photos plus a robot-near-patient safety review; no SBU dermatology partner is confirmed, so a new student would be limited to phantoms.
- The stakes rhetoric is partly overstated: 'leading cause of medical errors' is unconfirmed, wrong-site dermatologic surgery is mainly a biopsy-site identification problem, and dermatology is about 3% (20/664) of PA wrong-site reports.

**Prior art found:**
- iToBoS multi-robot scanner full text: all cameras (wide-angle 2D, ToF, dermoscopic) on each robot end-effector; global exploration then per-mole planned close-ups at 30 cm; supine patient; DHM avatar transfers locations between explorations; no association metric or motion handling reported <https://arxiv.org/abs/2609.10169>: High. Corrects the dossier (there is no fixed global camera, and the dermoscopic camera is non-contact at 30 cm). Shows image-to-lesion linking is solved by construction in the leading system, which narrows the gap to association under motion and abstention.
- Canfield VECTRA WB360: dermoscopy images linked to a unique lesion number and tagged to the 3D body map; tagged lesions automatically projected forward with markerless tracking (vendor claims) <https://canfieldsci.com/imaging-systems/vectra-wb360-imaging-system>: Medium-high. Commercial dermoscopy-to-map linking and longitudinal forward projection exist; the degree of automation is unverified.
- 3DSkin-mapper: cylindrical multi-camera whole-body rig with lesion detection, mapping and longitudinal tracking (CMPB 2023) <https://arxiv.org/abs/2205.07085>: Low-medium. Another multi-camera global-scale lesion tracking system (no close-up handoff).
- iToBoS dataset: 16,954 TBP skin-region tiles from 100 participants with lesion boxes <https://arxiv.org/abs/2501.18270>: Useful public data for the global-view detector; no close-up pairing.
- DermDepth: monocular metric-scale 3D for dermoscopic and macroscopic images (MICCAI 2026) <https://arxiv.org/abs/2607.13010>: Component for close-up depth; shows MICCAI interest in dermatology 3D.
- Pennsylvania PA-PSRS wrong-site surgery study (664 events, 237 facilities, 2015-2024) and April 2026 dermatology feature <https://patientsafety.pa.gov/newsletter/Pages/newsletter-april-2026.aspx>: Confirms 20/664 dermatologic and Mohs 8/20; corrects 'mostly Mohs'.

**Claim checks:**
- [confirmed] arXiv 2609.10169: four UR10s; wide-angle 2D + ToF + dermoscopic cameras per end-effector; global low-res 3D first then close-up planning; 22.1 um vs 8.8 um; outperforms Vectra on most features: All confirmed. Correction: no fixed camera; the global scan uses the robot-mounted cameras at predefined poses; dermoscopic capture is non-contact at 30 cm; mole detection only for lesions larger than 3 mm; 156 lesions; most 2.2-3.7 mm, mean 3.2 mm.
- [unverified] iToBoS already associates each dermoscopic image to a body-map lesion ID automatically, and handles patient motion (novelty-critical): Each close-up is planned for one detected mole, so linking is by construction. No association accuracy, abstention or patient-motion handling is reported in the text (keyword search). The patient lies supine and is turned once; a DHM avatar transfers locations across explorations. So it is not scooped on an uncertainty-aware handoff, but the need is unproven.
- [confirmed] arXiv 2412.07132: 25K lesion pairs, 198 subjects; 89.9% at 10 mm; 98.2% for >200 lesions; dataset availability: Numbers confirmed in the abstract ('first large-scale dataset'); public availability not checked.
- [confirmed] arXiv 2105.00374 (Skin3D): 88% matching on prominent lesions; 71% longitudinal accuracy with detection errors: MedIA 2021; 25,000+ public 3DBodyTex annotations.
- [unverified] PubMed 26990257: site identification described as a leading cause of medical errors in dermatology: Abstract summary: dermatologic surgery is a major area where errors occur; wrong-site surgery results from failure to identify the site. The 'leading cause' wording was not found. The topic is biopsy-site identification, which differs from dermoscopy association.
- [confirmed] patientsafety.pa.gov April 2026: 20 of 664 wrong-site reports over 10 years were dermatologic (mostly Mohs): 20/664 confirmed (2015-2024). Correction: Mohs 8 of 20 (largest category, not most); excision 5, biopsy 4, curettage 2, laser 1.
- [unverified] FotoFinder / Canfield Vectra already automatically link dermoscopic images to body-map lesions: Canfield: dermoscopy images linked to a unique lesion number and tagged to the 3D map, with automatic forward projection across visits (vendor). Whether tagging is automatic or clinician-initiated is unclear. FotoFinder auto-linking not confirmed.
- [unverified] Stony Brook Medicine has a dermatology TBP/mole-mapping service or potential dermatologist partner: SBU Medicine has a Pigmented Lesion Center (director named in a search snippet), a plausible contact. No evidence of TBP or mole mapping; not contacted.

**Corrected dossier:**

TITLE: Which Mole Is This? (CORRECTED). Global body map to robot-held dermoscopic close-up identity handoff for look-alike nevi.

SETTING: Skin-cancer surveillance for high-risk patients with many nevi (atypical mole syndrome). Today the workflow is total-body photography (TBP) plus a separate manual handheld dermoscopy pass. A 2026 research scanner (iToBoS: University of Girona and Hospital Clinic Barcelona, among others) automates the dermoscopy pass with four UR10 arms around a medical bed on which the patient lies supine; the patient is turned once.
TASK: attach every dermoscopic image to the correct body-map lesion, link it to that lesion's history, and flag new lesions (births) and changes. Users are dermatologists and clinic staff.

CAMERAS (CORRECTED):
- In iToBoS there is NO fixed global camera. Each UR10 end-effector carries a wide-angle 2D camera (Lucid Triton, 24 MP lens), a ToF 3D camera (Lucid Helios2+) and a non-contact dermoscopic camera (Oryx with a liquid lens and cross-polarized ring light). The global map is built by the SAME robot-mounted cameras at predefined exploration poses. A closer exploration at 40 cm then feeds mole detection (YOLOv8; lesions larger than 3 mm), and a per-mole dermoscopic pose is planned at 30 cm. The dossier's '1-2 cm field of view' is UNVERIFIED.
- A lab version for this project: 2-4 fixed RGB/RGB-D cameras around a mannequin build the lesion ledger, and an SO-101 holds a USB macro or dermatoscope camera posed by FK, optionally with a co-mounted wide-angle context camera.

CORE PROBLEM: The baseline method transfers nearly as-is: kinematic projection with propagated covariance, global association with births and deaths, and write-back. Differences: a NON-RIGID, breathing, posture-shifting body; a larger scale gap; and a longitudinal re-identification layer across visits. Nevi resemble cells (many small look-alike instances, births, excisions, evolution).
CAVEAT:
- In iToBoS each close-up is planned for one detected mole from the 3D map, so image-to-lesion linking is by construction. The paper reports no association accuracy, abstention or patient-motion handling (full text searched).
- With a supine patient and planned 30 cm views, geometry-only handoff may already be adequate.
- Longitudinal matching between visits is an established topic:
  - Skin3D;
  - Huang et al. MICCAI 2023 and 2024 (98.2% matching for subjects with more than 200 lesions);
  - the iToBoS deformable-human-model avatar transfers locations between explorations;
  - Canfield markets markerless forward projection of tagged lesions.

METHOD:
(a) A global lesion ledger on a fitted body mesh (SMPL/DHM), with each lesion's position, size, colour and neighbour 'constellation'.
(b) Kinematic projection with covariance from calibration, mesh fit and a learned non-rigid motion model.
(c) Cross-scale matching using context and constellation rather than lesion appearance.
(d) Sliding-window association with birth hypotheses, 'not found' handling and abstention.
(e) A longitudinal layer reusing TBP lesion-tracking methods.
(f) Label efficiency: close-ups supervise the global detector on small or faint lesions; DermDepth (MICCAI 2026) can provide metric depth from dermoscopic images as a component.
METRICS: wrong-lesion attachment rate, abstention rate, missed-birth rate, time per patient.

WHY MULTI-CAMERA: Resolution and context come from different optics.
- TBP systems (Vectra, DermoScan, ATBM) do not reach dermatoscopic detail, so lesions still need separate handheld dermoscopy (iToBoS introduction).
- iToBoS resolves 22.1 um features vs 8.8 um for contact dermoscopy; its images beat Vectra on most clinically relevant features (dots, globules, pigment network, streaks, vascular structures), while Vectra is better only for light-brown pigmentation.
- In the iToBoS dataset of 156 lesions, sizes range from 0.7 to 16 mm, mean 3.2 (SD 1.9) mm, and most are 2.2-3.7 mm.
Necessity of >=2 optical roles is physical and strong. CORRECTION: the need for a FIXED-to-MOVING handoff is not established. iToBoS co-mounts wide-angle, ToF and dermoscopic cameras on the same end-effector and plans each close-up from the map, and commercial systems link handheld dermoscopy images to the body map.

ERROR CONSEQUENCE (CORRECTED):
- Attaching a dermoscopic image or follow-up to the wrong nevus corrupts the change history, so a melanoma's evolution can be missed or the wrong lesion excised.
- The 2016 review (Dermatol Surg 42(4):477-84, PubMed 26990257) says dermatologic surgery is a major area where medical errors occur and attributes wrong-site surgery to failure to identify the surgical site (e.g., well-healed biopsy sites). The phrase 'leading cause of medical errors in dermatology' was NOT confirmed. That failure mode is biopsy-site identification, a related but different problem from nevus-dermoscopy association.
- Pennsylvania PA-PSRS (2015-2024; April 2026 newsletter): 20 of 664 wrong-site surgery reports were dermatologic (about 3%): Mohs 8, excision 5, biopsy 4, curettage 2, laser 1. 'Mostly Mohs' is overstated; Mohs is the largest single category.
Stakes per error are high, but the frequency of robot-handoff errors is unknown.

EVIDENCE (checked):
(1) iToBoS multi-robot scanner (under review at RAS): https://arxiv.org/abs/2609.10169
(2) Huang et al. 2024: 25K lesion pairs, 198 subjects; 89.9% at the 10 mm criterion; 98.2% for subjects with more than 200 lesions. Public availability of the dataset is UNVERIFIED: https://arxiv.org/abs/2412.07132
(3) Skin3D (MedIA 2021): 88% matching on prominent lesions across poses; 71% longitudinal accuracy including detection errors; 25k public annotations on 3DBodyTex: https://arxiv.org/abs/2105.00374
(4) Huang et al. MICCAI 2023, lesion correspondence in TBP: https://arxiv.org/abs/2307.09642
(5) Shape-aware TBP system (JBHI): https://arxiv.org/abs/2505.16228
(6) 3DSkin-mapper (CMPB 2023), a cylindrical multi-camera rig: https://arxiv.org/abs/2205.07085
(7) iToBoS TBP dataset: 16,954 tiles, 100 participants: https://arxiv.org/abs/2501.18270
(8) DermDepth (MICCAI 2026): https://arxiv.org/abs/2607.13010
(9) PubMed 26990257 and the PA newsletter, as above.
(10) Canfield Vectra WB360: dermoscopy images are linked to an automatically generated unique lesion number and tagged to the 3D body map ('selectable tagging routines'); previously tagged lesions are automatically projected forward via markerless tracking (vendor claims; how automatic the tagging step is remains UNVERIFIED). Whether FotoFinder auto-links is unconfirmed: https://canfieldsci.com/imaging-systems/vectra-wb360-imaging-system

YIN FIT:
- Bise, Yin & Kanade (ISBI 2011): births and deaths map to new and excised nevi.
- Sci Data 2018 cell-tracking dataset: a precedent for a handoff benchmark.
- AMiF (CVPR 2025): hard negatives and OT for look-alike neighbours.
- SemiDAViL (CVPR 2025): bridging the TBP vs dermoscopy gap.
- BMI appointment and MICCAI 2026 AC.
LIMIT: no dermatology papers; the topic is MICCAI-adjacent. Fit is moderate.

CLOSEST PRIOR WORK:
(a) iToBoS scanner: already the full hardware (global first, then planned robot-mounted close-ups) on real patients, plus a DHM avatar for cross-exploration correspondence. It reports image quality, not association metrics. The largest scoop risk.
(b) Huang et al. 2024 / MICCAI 2023: visit-to-visit matching between global scans.
(c) Skin3D.
(d) Shape-aware TBP; 3DSkin-mapper.
(e) Canfield Vectra WB360: commercial dermoscopy-to-body-map tagging and forward projection.
Novelty status: no published uncertainty-aware fixed-to-moving dermoscopic handoff with abstention under patient motion was found (6 arXiv searches), but the incremental gap over iToBoS's by-construction linking may be small.

DATA / HARDWARE / COST:
- Public: 3DBodyTex + Skin3D annotations; the iToBoS TBP dataset; the Huang lesion-pair dataset (availability UNVERIFIED). No public data pairs dermoscopic close-ups with body-map IDs and robot poses.
- Lab: a mannequin or silicone skin with printed look-alike nevi and hidden fiducials; an SO-101 with a USB macro or dermatoscope camera; 2-4 fixed cameras; an inflatable bladder for 'breathing'. About $1.5-2.5k (UNVERIFIED except the SO-101 at $229.88).

LOCAL RESOURCES:
- Yin's BMI appointment (VERIFIED).
- Stony Brook Medicine has a Pigmented Lesion Center within dermatology (a director is named in search snippets); whether it runs TBP or mole mapping is UNVERIFIED; no contact made.
- SBU ME robotics for patient-side safety (UNVERIFIED as a partner).

FUNDING:
- NIH NCI/NIBIB (current calls UNVERIFIED).
- NSF Smart Health (status unclear).
- NSF FRR 27-501 (rolling).
- Melanoma foundations and vendors (UNVERIFIED).

FEASIBILITY / REGULATION:
- Phantom work is easy and year-round.
- Any patient imaging needs IRB/HIPAA (skin photos, sometimes intimate areas), and a robot near patients needs a safety review. A clinical study within 12-18 months is unrealistic without a committed dermatologist.
- A handheld, tracked dermoscope under IRB is a lower-risk step but not a robot system.
- Phantoms may be judged unrealistic (texture, hair, freckles, tattoos).

FIRST TWO WEEKS: As originally planned (about 200 printed nevi of 2-5 mm on a mannequin; 2 fixed cameras; SO-101 with macro camera; controlled shifts of 0/5/10/20 mm and inflation). ADD an iToBoS-style baseline: plan the close-up at the projected lesion and take the detection nearest the image centre.
GO if wrong attachment exceeds about 3% at realistic deformations (5-10 mm; supine breathing amplitude UNVERIFIED) and constellation/context halves it.
NO-GO if geometry-only stays under 1% up to 20 mm.
In parallel, email the SBU Pigmented Lesion Center.

RISKS:
(1) The iToBoS group has the robot, patients and an avatar-based correspondence layer and could add association metrics at any time.
(2) IRB and robot-safety burden; without a dermatology partner the work stays on phantoms.
(3) Canfield already markets dermoscopy-to-map tagging and lesion forward projection.
(4) No dermatology record for Yin.
(5) Phantom realism.
(6) In clinical practice the close-up device is handheld, so the robot framing depends on research scanners the student cannot access.

HONEST COMPARISON TO BASELINE:
- Better: a wrong-lesion record is genuinely harmful; a MICCAI-native problem; a physical resolution gap makes >=2 optical roles necessary.
- Worse: much harder data access (patients, IRB, robot safety); a well-funded EU group already owns the hardware and patients; commercial tagging exists; the fixed-to-moving handoff may be easy for a supine patient with planned views; no verified SBU partner.
VERIFIER VERDICT: not better than harvesting for this student unless an SBU dermatologist commits early AND the phantom pilot shows geometry-only handoff fails at realistic motion.

## Dropped by the curator
- **frontier:Is It the One I Picked? (warehouse multi-view pick identity and multi-pick verification)**: The proposing scout concluded it is 'not better than harvesting overall'. All three other scouts independently rejected warehouse picking, for these reasons: data and deployment are internal to Amazon, whose teams are direct competitors; picking another unit of the same SKU is harmless, the same weakness as the baseline; ARMBench (https://arxiv.org/abs/2303.16382) and a centroid-triplet-loss identification line (https://arxiv.org/abs/2404.06277) already exist; production workcells already use multi-camera tunnels and barcode scanners; there is no Long Island advantage; and Yin has no warehouse papers, so the link is only through Amazon co-authors and Basak. Its one real asset, dataset-level multi-camera necessity for multi-pick detection (single-view multi-pick recall 0.34 at 5% FPR in ARMBench), is not enough to compete with the shortlist. It is better kept as a possible Amazon internship angle.
- **need-pull:EggLedger (oocyte/embryo identity between dish overview camera and moving microscope)**: Its own scout called it 'clearly worse than harvesting as a main project'. Feasibility self-score 3: human gametes need clinical partners and IRB, mouse oocytes need IACUC, and micromanipulation rigs are expensive. Multi-camera necessity self-score 4: stage coordinates plus one-cell-per-droplet protocols may already guarantee identity, and the documented mix-ups appear to come from human labeling and storage steps, not in-microscope confusion. A closed, fully automated industrial system (Conceivable AURA) is already deployed, and the IEEE robotic-ICSI literature was not checked. The yin-strengths and frontier scouts also rejected IVF/ICSI for the same access reasons. Its useful idea, cross-magnification identity of look-alike cells under a stage-kinematic prior, is covered by S3.
- **frontier:Two Shins and a Head (multi-camera foothold anticipation for prostheses/exoskeletons)**: Its own scout concluded 'not better overall'. Multi-camera necessity is unproven (self-score 4): single cameras already do well, e.g. Tread's chest camera reaches 96.3% terrain classification with 1.46 s anticipation (https://arxiv.org/abs/2610.19067). There is no identity-handoff problem, so the baseline method does not transfer, and there is no arm manipulation. It needs IRB and amputee/clinical partners, and the public Yin-group dataset releases only HOF features, not raw video. The yin-strengths and feasibility-local scouts rejected the prosthetic-camera line for the same reasons. It is worth raising with Yin only if he prioritizes his prosthetic-care grant; the link of CMMI-2246673 to that project is UNVERIFIED.
- **feasibility-local:Which Well? (ego + fixed + wrist invisible-state ledger for a shared wet-lab bench)**: Its own scout concluded 'not better than harvesting; useful only as a quick first paper or a fallback'. The core problem differs from the baseline: container identity is fixed by rack geometry, and the task is attributing invisible dispense events to wells. Stakes are weakly evidenced (no wrong-well error-rate study found; the self-score of 4 is the lowest). The area is crowded (lab VLAs, procedural mistake detection, LabWorld-style reconstruction). A single overhead camera or a commercial LED plate guide may make multiple cameras unnecessary, and the local advantage is weak. Its only distinctive asset, using a human egocentric camera with the public FineBio data (5 fixed + 1 head-mounted, https://arxiv.org/abs/2402.00293) to attribute human-made state changes, could be an optional extension of S4 (LabCustody); it is not a standalone scenario.

## Scouts: all candidates and rejected ideas

### Scout: yin-strengths

Candidates:
- Count Every Needle: a cross-camera foreign-object ledger for robot-assisted surgery: Keep an auditable, identity-level ledger of every suture needle (later clips and small items) as it moves between the back table, the assistant port and the inside of the abdomen. Three cameras are needed because each one sees only one leg of the needle's journey: a back-table camera, a camera on the port and assistant, and the robot-held endoscope.
- Which Screw Is Done? Ego-exo-wrist instance-state ledger for human-robot collaborative assembly: In a shared assembly cell, track the completion state (inserted, fastened, skipped) of each of many identical fasteners or connectors, using the worker's head camera, fixed cell cameras and the cobot's wrist camera, so that neither the human nor the robot skips or repeats one.
- Which Mole Is This? Global-to-dermoscopic lesion identity handoff with a robot-held close-up camera: Hand off the identity of look-alike nevi (often hundreds per patient) from a total-body global camera ledger to a robot-held dermoscopic close-up camera that sees only about 1-2 cm with no context, despite patient motion, and write dermoscopic findings back to the right lesion.
- Right Forceps, Right Tray: global + wrist cameras for look-alike surgical-instrument sorting and tray verification: A cobot in the sterile processing department picks instruments from a cluttered table, uses an overhead camera for layout and identity hypotheses and a wrist camera for close-up disambiguation of look-alike instruments (e.g., Adson vs DeBakey vs Gerald forceps), and keeps a count ledger of tray contents against the count sheet.
- Lineage-to-Pick: colony identity from day-0 imaging to the robotic pick, using an overview camera and a pick-head microscope camera: Keep an auditable identity chain for each clonal colony from the day-0 single-cell image, through days of growth, to the moment a robotic pick head aspirates it. The selected colony is handed off from a low-magnification overview camera to a moving high-magnification pick-head camera, and the pick is verified afterwards.

Considered and rejected:
- Robotic C. elegans / small-organism picking with low- and high-magnification cameras (WormPicker-style): WormPicker splits low- and high-magnification streams from ONE objective with a beamsplitter (PNAS Nexus 2023, https://www.ncbi.nlm.nih.gov/pmc/articles/PMC10321491/), so the cross-camera handoff is a fixed mapping solved by optics. The stakes are research-only, and Yin has no organism-handling work.
- Robotic IVF / ICSI embryo and oocyte handling (identity of look-alike oocytes across dish overview and microscope): Stakes are the highest of all (embryo mix-ups), but human-embryo research rules, clinical access and IACUC for animal proxies make it infeasible for a new student in 12-18 months. Lab tests use pseudo-oocytes (e.g., https://arxiv.org/abs/2506.18212). Commercial witnessing systems may already handle identity (UNVERIFIED).
- Zebrafish / Drosophila embryo microinjection with top and side cameras: Multiple cameras are used for needle depth, not identity; embryo identity comes from array position. Yin has no record here, and animal-protocol overhead applies (UNVERIFIED details).
- Vision-guided powered prosthesis / exoskeleton with shank-mounted or egocentric cameras (Yin's own prosthetic-care-robot grant line): Best funding and dataset fit for Yin (bilateral shank-camera + IMU dataset, https://github.com/Md-Sanzid-Bin-Hossain/Multi-modal-IMU-and-Wearable-Camera-Dataset; UCF project page https://www.ucf.edu/research/research-project/collaborative-research-an-integrated-proactive-and-ubiquitous-prosthetic-care-robot-for-people-with-lower-limb-amputation-sensing-device-designing-and-control/). However, prior art works with ONE chest or knee camera (Tread https://arxiv.org/abs/2610.19067, visual-inertial prosthesis https://arxiv.org/abs/2404.18612, StairNet https://arxiv.org/abs/2310.20666). There is no multi-instance identity problem, so multi-camera necessity is weak, and amputee-subject studies need partners and IRB approval.
- Multi-endoscope dynamic surgical reconstruction (PhysioSplat extended to 2 moving endoscopes; iMED dataset): Excellent MICCAI and Yin fit, and a synchronized multi-endoscope dataset now exists (iMED, ECCV 2026, https://arxiv.org/abs/2611.04755). But a second endoscope is not standard clinical practice, so the extra camera mainly serves benchmarking rather than being clinically essential, and the work is reconstruction rather than robot perception and action. Worth a side paper, not the multi-camera robotics thesis.
- Robotic sponge counting alone: Already done with nearly identical low-cost hardware (SurgeCount: two SO-101 arms with wrist cameras plus an overhead camera, https://arxiv.org/abs/2611.31037). RF-tagged sponge systems reduced retained sponges by 93% (https://pubmed.ncbi.nlm.nih.gov/25081938/), so vision adds little for sponges. Folded into the needle-ledger candidate, since needles cannot be RF-tagged.
- Robotic scrub nurse / instrument handover to the surgeon: Active prior art (RoboNurse-VLA https://arxiv.org/abs/2409.19590; ICRA 2026 dual-arm delivery https://arxiv.org/abs/2603.02553). One camera suffices for handover, and the look-alike identity issue is covered better by the SPD tray candidate.
- Total-body / mole-mapping without a robot (handheld dermoscope linked to TBP): A valid CV problem, but it is not a robot system. It is kept inside the robot-held dermoscopy candidate as a lower-risk clinical step.
- Robotic pollination with microscopic verification in indoor farms (flower ledger + microscope): A real global-to-close-up ledger problem (https://arxiv.org/abs/2409.12311: endoscope camera + 2-DOF microscope on the end-effector), but it is agricultural, with stakes similar to harvesting (a missed flower means lost fruit) and the same Yin-fit and venue weakness. It would not beat the baseline.
- Warehouse / e-commerce mis-pick of look-alike SKUs (overhead + gripper cameras): Costly at scale, and Yin has Amazon co-authors. But realistic data and systems are internal to large companies, a student cannot get comparable data, and Amazon's own teams are direct competitors. Public-benchmark claims (e.g., ARMBench) were not verified in this run.
- Bridge / infrastructure inspection drones (with Ruwen Qin): Defect identity is a cross-time re-identification problem from one drone camera; a second camera is not essential and there is no manipulation. Yin already covers it as offline video analysis.
- Lab automation of tubes and plates (identity of identical tubes between deck camera and gripper camera): Barcodes and deck positions already solve identity, so multi-camera vision would be decorative.
- Robotic venipuncture (NIR stereo + ultrasound): The second sensor is ultrasound, not a camera, and the area is dominated by established device groups (UNVERIFIED). Yin has no fit, and patient-contact risk is high.
- Robotic ultrasound with an external RGB-D camera: The moving 'camera' is an ultrasound probe; this is crowded MICCAI territory with heavy clinical access needs and no look-alike multi-instance identity problem.
- Ophthalmic or micro-surgery with microscope + iOCT: These are multi-modal rather than multi-camera, need ex-vivo or animal eyes (e.g., https://arxiv.org/abs/2306.10127 line), and Yin has no record here.
- Mouse craniotomy or other animal micro-surgery robots with stereo microscopes: One stereo microscope suffices (https://arxiv.org/abs/2410.18630), there is no identity handoff, and IACUC applies.
- Robotic hair transplant (follicle harvesting ledger): There is a look-alike instance ledger, but it is a closed commercial domain with cosmetic stakes, no public data, and no Yin fit.
- Dairy milking robots / livestock: Agricultural, needs IACUC, mature commercial systems, and no verified Long Island dairy base; it does not beat harvesting.
- Aquaculture fish re-ID with underwater cameras: No robot manipulation; costly underwater hardware; identity tracking would be single-platform. Long Island's aquaculture share is noted in the earlier scenario scan but does not justify it.
- Assistive feeding robots (wrist camera + face camera): Crowded, with no Yin record. The face camera is needed for mouth pose, not for an identity-handoff problem.
- Curiosity-driven autonomous microscope as a multi-camera robot: The seed grant listed in the dossier could not be confirmed in this run, and if it exists it is probably materials microscopy. Stage-registered single-microscope acquisition does not need a second camera.

### Scout: need-pull

Candidates:
- TrayLedger: a fixed + wrist camera instance ledger for assembling and counting surgical-instrument trays: A fixed overhead camera keeps a count ledger of every instrument in the washer basket and the tray against the count sheet. The arm's wrist camera takes close-up looks to tell look-alike instruments apart (straight vs curved mosquito, mosquito vs crile, Adson vs DeBakey, 2 mm vs 3 mm punch) and to read the small etched UDI codes, so the tray is not certified complete while it holds the wrong twin or is missing one.
- LevelLock: keeping vertebral-level identity between an OR camera and a robot-mounted close-up camera (wrong-level prevention): The routine fluoroscopic level check anchors the vertebra labels once. After that, a fixed OR camera tracks the exposed spine as an ordered chain of look-alike vertebrae, and a robot-mounted close-up camera registers the vertebra it is working on. Kinematically linked association keeps the level identity across occlusions and moves, and raises a wrong-level alarm before drilling.
- LabCustody: multi-camera chain of custody for look-alike samples in autonomous labs and beamline hutches: A fixed bench or hutch camera keeps a custody ledger of every look-alike tube, vial or sample holder, including moves made by people. The arm's wrist camera reads labels and checks caps and fill level at pick and place. Before every irreversible step (dispense, mix, anneal, X-ray), the system estimates P(wrong sample) and decides whether a close-up re-check is worth the time.
- EggLedger: identity handoff of look-alike oocytes and embryos between a dish overview camera and a moving microscope: In automated IVF or cell micromanipulation, a fixed overview camera tracks dishes, droplets and the pipette tip, while a motorized-stage microscope (stage encoders as the kinematic prior) sees individual oocytes or embryos. Cell-tracking-style global association keeps each egg's patient/droplet identity through aspiration, transfer, injection and division.

Considered and rejected:
- Warehouse picking of identical or look-alike SKUs and multi-pick detection (Amazon Robotics link via Basak and Yin's Amazon co-authors): Picking another unit of the same SKU is harmless (the same weakness as the baseline). Sibling-SKU identification and multi-pick/defect detection are already benchmarked by Amazon's ARMBench (235K+ picks, images before the pick, during transfer and after placement; https://arxiv.org/abs/2303.16382), with follow-ups on object identification (https://arxiv.org/abs/2404.06277). The data and deployment belong to industry, and the cost per error is modest. Kept only as a possible internship angle.
- Hospital clinical-lab specimen tubes and pathology blocks/slides: Identity is dominated by barcodes and the LIS. A search summary reports barcoding cuts collection errors from about 12.1 to 0.4 per 10,000 (source mapping UNVERIFIED), and most mislabeling happens at bedside collection, not during robotic handling. Commercial track systems are closed, so camera-based identity handoff adds little.
- Pharmacy and IV-compounding robots (look-alike/sound-alike vials): High stakes, but these are closed commercial systems that already use barcodes and gravimetric checks. Drug handling is regulated, and an arXiv search ('IV compounding robot', 'pharmacy robot vision') found no academic community to publish into. Low feasibility for a student.
- Robot-assisted feeding / home assistive robots: The harm is physical (bite transfer, face contact), not identity among look-alike instances. The field is well developed by specific groups (FLAIR, https://arxiv.org/abs/2407.07561; Feel the Bite, https://arxiv.org/abs/2403.04067). It needs IRB with vulnerable users, and multi-camera identity is not the bottleneck.
- Bridge and infrastructure inspection with Ruwen Qin (wide/zoom drone cameras, crack identity across visits): This is the only verified local co-investigator (Qin, SBU Civil Engineering), and Yin has bridge-parsing papers (https://arxiv.org/abs/2209.02141). But the closest work already formulates cross-view and cross-time crack-instance tracking (https://arxiv.org/abs/2610.33550, Dec 2026). A single camera revisiting over time largely suffices, harm is indirect (a reporting error, not a robot action), and drone rules add friction. Multi-camera necessity is weak. Better as a side collaboration.
- Factory human-robot collaboration kitting with look-alike fasteners or parts (Yin's NRI line): Already the baseline's transfer scenario S6. Industry solves identity with segregated bins, pick-to-light and other poka-yoke. Mistake detection on multi-view assembly video is crowded (Assembly101, https://arxiv.org/abs/2203.14712; HA-ViD), and generic identical-object manipulation memory is crowded in 2026 (MaskHarness-WAM, https://arxiv.org/abs/2609.19974).
- Autonomous cholecystectomy: cystic duct vs artery identity between the endoscope and instrument wrist cameras (the SRT-H configuration): Exact global + wrist configuration and extreme stakes (https://arxiv.org/abs/2505.10251), but it needs a dVRK or an ARTS-class platform (about $137k, https://arxiv.org/abs/2611.15135) plus tissue work, and no local dVRK was identified. Folded into LevelLock as a secondary testbed, only if a partner exists.
- Dental robots and wrong-tooth procedures (adjacent look-alike teeth): A plausible analogue of wrong-level surgery, but I gathered no evidence on incidence or robot camera configurations during this task (UNVERIFIED) and it is niche. Noted as a possible variant of LevelLock.
- Surgical sponge counting: Already demonstrated on SO-101 with wrist + fixed cameras (SurgeCount, https://arxiv.org/abs/2611.31037). Sponges are not fine-grained look-alikes, and tagged-sponge systems exist commercially (UNVERIFIED). Absorbed into TrayLedger's OR count-reconciliation extension.
- Recycling and waste-sorting conveyors (upstream sensor to downstream robot identity handoff): The handoff problem is real, but a mis-pick only lowers bale purity slightly: low stakes per error. Mostly fixed cameras with known conveyor motion, so little need for a moving camera.
- Food and meat processing lines: Perception relies on X-ray or hyperspectral sensing for bones and contamination, and instance identity is irrelevant. Hygiene and plant access are hard.
- Electronics PCB assembly and rework: Component identity is guaranteed by reel and feeder barcode verification, and AOI is mature and commercial. A camera identity handoff adds little.
- Laundry folding and home tidying: Picking the wrong look-alike instance is harmless.
- BNL isotope or radiopharmacy hot cells (telemanipulators with fixed + gripper cameras): High stakes and local, but access, radiation safety and security make it infeasible for a new student (UNVERIFIED details). The beamline-hutch version is kept inside LabCustody.
- Macromolecular crystal harvesting and mounting at NSLS-II: Pucks and pins are bookkept by position and code (UNVERIFIED), and crystal centering is resolved by diffraction raster scans, so a vision identity handoff adds little. Niche; folded into LabCustody's BNL anchor.
- Colony, organoid and single-cell picking: The plate is static, and stage-coordinate bookkeeping from the scan image already gives identity, so a second camera would be decorative. arXiv searches found little activity.
- Dairy milking robots (teat identity): Arm-mounted ToF cameras are already standard commercially. IACUC and farm access are required, and Long Island has no dairy base.
- Robotic pollination and the controlled-cross ledger in breeding: Agricultural. Stakes are high only in controlled breeding crosses; microscope-camera verification of pollination already exists (https://arxiv.org/abs/2409.12311). It does not clearly beat harvesting and shares its seasonality.
- Generic 'object ledger / object permanence' for VLA manipulation, without a domain: Crowded in late 2026 (Ledger https://arxiv.org/abs/2609.34554; OCC4M https://arxiv.org/abs/2609.28798; GraphGit https://arxiv.org/abs/2612.13192; MaskHarness-WAM). A domain where look-alike errors are costly and a fixed + moving camera pair is truly needed is required to stand out. This also weakens the baseline's own 'ledger' novelty claim.

### Scout: frontier

Candidates:
- Count, Check, Pack: fixed + wrist camera verification of look-alike surgical instruments in sterile processing (SPD): A robot cell in a hospital sterile-processing department builds each surgical tray. A calibrated overhead camera keeps a per-instrument ledger (count, layout, metric size) against the procedure count sheet. The wrist camera is spent only where the ledger is ambiguous or where inspection is required (teeth, box locks, tips, tiny etched IDs). The tray is released only when the estimated risk of a missing, wrong or damaged instrument is below a set threshold.
- Which Tube Was It? Chain-of-custody perception for a bench or biosafety-cabinet lab robot with fixed + wrist cameras: A general-purpose lab robot keeps an auditable ledger of identity and state (fill level, cap, contents history) for look-alike tubes, vials and plates. A fixed top camera and a side camera track the bench; the wrist camera verifies close-up states and small codes. Kinematics links the views, so the ledger survives arm occlusion, re-racking and human interventions.
- Zoom Without Losing Them: cross-scale cell identity handoff for an autonomous live-cell microscope with an overview camera and a high-magnification camera: A low-magnification overview camera keeps a lineage ledger of every cell in the dish. A motorized stage sends the high-magnification camera to the cells most likely to show a rare event (mitosis, death, infection) under a light-dose budget. The method hands identities across a 10-20x scale gap despite cell motion and stage backlash, and writes high-magnification measurements back into the lineage tree.
- Is It the One I Picked? Multi-view identity and multi-pick verification for warehouse robotic picking: A warehouse picking cell follows the picked item's identity from the pre-pick tote image through the grasp into several fixed transfer cameras, with the gripper pose known from FK. It fuses views with calibrated confidence to confirm the item and detect multi-picks. When unsure, it actively rotates the item in front of the cameras rather than reaching high precision by luck.
- Two Shins and a Head: multi-camera foothold anticipation for powered prostheses and exoskeletons from body-mounted moving cameras: Bilateral shank-mounted cameras plus a head or chest camera, posed by body-worn IMUs (a human kinematic chain acting as noisy FK), are fused into a short-horizon local 3D terrain and foothold map. The map anticipates stair, curb and obstacle transitions early and reliably enough to switch a prosthesis or exoskeleton controller safely.

Considered and rejected:
- Making multi-view VLA policies robust when a camera moves, is bumped or goes dark (wrist + third-person policies): Very crowded in 2026: CoRe-VLA 2609.37150, WARP-VLA 2610.11508, view collapse 2609.33707, VersaCamVLA, RayWrist 2612.14342, FoveaVLA, blackout/freeze 2609.39145 (all in round1_robotview). It also fits Yin poorly (he is not a policy-learning group), and a new student would compete with large labs.
- Generic object permanence and instance memory for tabletop VLAs ('which cup was it?'): Crowded in Sep-Dec 2026: Ledger 2609.34554, OCC4M 2609.28798, GraphGit 2612.13192, LATCH-VLA 2612.01416, ESM-VLA 2612.08651, RMR-VLA 2611.30145, TRACE 2606.14551, with the RoboMME benchmark. The 'object ledger' idea itself is published. The surviving multi-camera, high-stakes version was folded into the 'Which Tube Was It?' candidate.
- Egocentric human demonstration to robot wrist-camera policy transfer (extending Exo2EgoPolicy): Crowded: EgoZero 2505.20290, EgoMimic 2410.24221, Smart Lenses 2511.16661, EgoMirror 2611.35934, EMBODY 2612.10702, Act-Sense-Act 2602.04600. Yin's own Amazon team holds this line with far more data and compute. Multiple cameras matter only at training time, so 'multi-camera robotics' would be weak.
- Live human-robot collaboration with the worker's smart glasses (ego) + robot wrist + fixed workcell camera (Yin's NRI/HRC line): Good Yin fit, but the area is filling up: FAM-HRI 2503.16492 (Aria glasses + robot), HEIR 2611.17238 (ego gaze/video paired with robot observations), GazeWAM 2612.06653. Stakes are moderate (assembly mistakes). It needs IRB, and the multi-camera evidence is ego-exo correspondence at about 50-68% IoU (round1_robotview), not task-level failure. Kept only as an extension.
- 4D reconstruction of deformable objects or surgical phantoms from a static camera plus a moving wrist/tool camera (PhysioSplat/D4Recon line): The physics-twin and dynamic-GS field is crowded (PhysTwin 2503.17973, MorphTwin 2611.25963, BendTwin 2608.06164, AIM 2610.07116, PhySPRING 2605.07687; many endoscopic GS papers). In real laparoscopy only one endoscope exists, so the clinical need for multiple cameras is weak. dVRK access at SBU is unverified.
- Live-OR robotic scrub nurse with ceiling, wrist and staff head-mounted cameras (instrument handover and counting): Same instrument-identity stakes as the SPD candidate, but it needs live-surgery access, IRB and hospital approval, and robotic scrub nurses already exist (RoboNurse-VLA 2409.19590; Give me scissors, ICRA 2026, 2603.02553). SPD captures the stakes without patients. Multi-view OR datasets (EgoExOR 2505.24287, MVOR) could later support an extension.
- Robotic micromanipulation under multi-view microscopes (ICSI, embryo injection, mouse craniotomy): Very high stakes and a cell-level Yin fit, but it needs clinical (human embryo) or IACUC approval and specialised micromanipulators. A few systems already use stereo or multi-view microscopes (2410.18630 microscopic stereo for mouse skull; 2608.10401 view-expansive microscope for ICSI). A new student cannot reach a go/no-go in 2 weeks.
- Learned camera placement for multi-camera robot cells: Already shown that the best exterior camera pose depends on the policy checkpoint and task (2612.08282, round1_robotview). Low stakes and a weak Yin fit; better as a section than a thesis.
- Multi-robot shared perception (two arms whose wrist cameras share identities, no fixed camera): DARP (2608.31002) already provides a two-eye-in-hand dataset. No high-stakes scenario was found where two moving cameras beat fixed + moving. Weak Yin fit.
- Active next-best-view learned from human egocentric data for manipulation: Crowded: Act-Sense-Act 2602.04600, ActiveAlign 2610.36859, HALOMI 2606.18772, HoMMI 2603.03243, EgoReveal (round1_scenarios), plus AV-ALOHA and Observer-Actor. Global-camera-guided wrist NBV survives only inside the candidates above (SPD active verification).
- Other agricultural tasks: greenhouse tomato de-leafing or sucker pruning ('don't cut the leader'), blossom thinning or pollination: De-leafing raises the stakes over harvesting (a wrong cut is irreversible) and runs year-round in greenhouses, but it keeps every other ag weakness: Yin has no ag papers, ag venues, and plant-node NBV already exists (2311.16759, 2306.09801). It is a stakes upgrade inside the baseline, not a better scenario class, and could be offered to Yin as a variant of the baseline. Pollination and thinning have bloom windows shorter than strawberry season (UNVERIFIED length), which makes seasonality worse.
- Automated colony picking and cell-culture plate handling: Plates sit in fixed, registered positions, so commercial pickers solve identity by calibration. Multiple cameras would be decorative.
- Recycling or conveyor picking with an upstream imaging camera and a downstream robot camera: Handoff across cameras is solved by conveyor encoder tracking. Low novelty and moderate stakes. Not checked further.
- Bridge and infrastructure inspection with Ruwen Qin (drone or crawler close-up + global camera): High stakes and a real Yin collaborator, but field access and drone rules make it impractical for a student. The core problem is multi-temporal defect change detection rather than multi-camera robotics. Not checked on arXiv in depth.
- Robot-assisted feeding or dressing with a wrist camera + fixed face camera: IRB-heavy with vulnerable users and established competing labs. Not checked on arXiv in this task, so this is a judgement, not evidence.
- Nuclear glovebox handling at a national lab (material accountancy): Extreme stakes, but student access is restricted. Folded into the lab-custody candidate as a possible BNL extension (BNL DART verified only through a search summary).
- Synchrotron crystallography sample mounting and loop centering (NSLS-II, BNL): Local and linked to Yin's DOE crystallography work, but a niche venue, restricted access, and centering mainly uses goniometer rotation of one camera. Not checked on arXiv.
- Underwater or aquaculture manipulation (Long Island oysters or kelp): Long Island aquaculture is real (about 28% of LI farms per round1_scenarios), but stakes per error are low, tank or field logistics are hard, and the fit with Yin is weak. Not checked on arXiv.
- Multi-camera autonomous driving or traffic perception (Yin's driving-video work with Qin): Not manipulation robotics, extremely crowded, and no lab-scale testbed advantage.

### Scout: feasibility-local

Candidates:
- Nothing Left Behind: a cross-boundary ledger for surgical needles and sponges (room cameras + robot-held endoscope): Keep a per-item ledger of identical suture needles and small sponges as they move from the back table, through a trocar, inside the body and back out. Fixed room cameras see the outside, a kinematically posed endoscope sees the inside, and a global association layer raises an alarm with a last-seen location when an item is unaccounted for.
- Context and Fovea: two-camera cell-identity handoff for an autonomous (and optionally picking) microscope: A fixed low-magnification 'context' camera keeps a lineage-aware ledger of every cell in a well. A high-magnification 'fovea' camera on a motorized stage (stage encoders act as FK, with backlash and drift) is sent to inspect, perturb or pick specific cells. The task is to hand off cell identity correctly even though cells move and divide between looks.
- Eyes in the Hutch: multi-camera sample ledger and execution verification for a human-free synchrotron beamline robot (BNL NSLS-II): BNL's in-hutch beamline robot currently sees only through one wrist camera and ArUco markers, and humans cannot enter during X-ray exposure. Add fixed hutch cameras, then use the FK-linked ledger to keep marker-free identities of look-alike samples through processing and to verify every pick, placement and detector motion before the beam fires.
- Which Well? An invisible-state ledger for a shared human-robot wet-lab bench (ego + fixed + wrist cameras): When a scientist and a low-cost robot share a pipetting protocol, adding clear liquid to a well leaves no visible change. Fuse the human's head camera, fixed bench cameras and the robot's wrist camera to attribute every dispense event to the right container, keep a per-well state ledger, and hand that state from the human to the robot.

Considered and rejected:
- Warehouse pick verification with multi-camera transfer stations (Amazon ARMBench): Public data exists (ARMBench, ICRA 2023, https://arxiv.org/abs/2303.16382: pre-pick, transfer and post-placement images; 235K+ picks), and Yin has Amazon co-authors. But object identification on ARMBench already has a state-of-the-art line (https://arxiv.org/abs/2404.06277), Amazon owns the problem and data, there is no Long Island advantage, and multi-camera necessity is moderate.
- 2D-material flake ledger at BNL CFN QPress (cataloger microscope to stacker microscope): QPress is a unique, verified local facility (exfoliator, cataloger, stacker; a stack can take over a month, per BNL news snippets), and a wrong flake is a costly, late-discovered error. But the 'multi-camera' part is cross-instrument microscopes rather than a robot with fixed+moving cameras. Flake detection and indexing is crowded (MaskTerial https://arxiv.org/abs/2412.09333, TACoS https://arxiv.org/abs/2607.07169, Columbia indexing pipeline https://arxiv.org/abs/2509.01826, Qumus https://arxiv.org/abs/2605.18407, AI-driven robotic hetero-assembly https://arxiv.org/abs/2605.20420). It also needs CFN user access, materials skills and DOE foreign-national approval. Better kept as a second testbed of the BNL candidate.
- Robotic pollination or plant-breeding crosses with a flower ledger (the 'already pollinated' state is invisible): Identity stakes are stronger than in harvesting, but it is still agriculture and offers no local edge beyond the SBU vertical-farm team. Temporal flower-cluster matching with stationary RGB-D already exists (WVU, https://arxiv.org/abs/2503.20631), as do a multi-arm pollinator (Stickbug, https://arxiv.org/abs/2404.03489) and an end-effector with endoscope plus microscope (https://arxiv.org/abs/2409.12311). Not clearly better than the baseline.
- Greenhouse/vertical-farm long-term monitoring with fixed + arm cameras (baseline S4): An agricultural extension of the baseline with lower stakes; it does not beat harvesting and is already covered as a baseline transfer scenario.
- Smart-factory HRC with look-alike parts (Yin's NRI line, baseline S6): No Long Island manufacturing partner was identified (not checked beyond the dossier). Yin's NRI project has ended. Stakes for interchangeable parts are modest. Multi-view assembly data and egocentric industrial benchmarks are crowded (Assembly101, HA-ViD, IndEgo https://arxiv.org/abs/2511.19684).
- Macromolecular crystallography at NSLS-II AMX (robotic sample changers, loop/crystal centering): AMX's robotic sample changers are real (Lazo 2021; Schneider 2022, seen in the reference list of https://arxiv.org/abs/2608.19280). But centering is typically done with an on-axis camera plus rotation, and identity is carried by pucks and barcodes (both UNVERIFIED), so a second camera is not clearly essential. The same DOE site-access risk applies.
- C. elegans / zebrafish / embryo micromanipulation (worm picking, ICSI): These have motile look-alike targets and real stakes, and a multi-scale view-expansive ICSI microscope exists (https://arxiv.org/abs/2608.10401). But no local partner was verified (a CSHL automation search found nothing). IVF/ICSI is heavily regulated. WormPicker-style prior art could not be verified in this task. Its best parts are absorbed into the 'Context and Fovea' candidate.
- Surgical room camera + endoscope for instrument pose or OR scene graphs (baseline S7 as-is): Crowded (Navab group: MM-OR https://arxiv.org/abs/2503.02579, EgoExOR https://arxiv.org/abs/2505.24287; SurgRIPE) and with weaker stakes than the item-ledger variant, which is proposed instead as 'Nothing Left Behind'.
- Robotic ultrasound / ultrasound-guided needle insertion with external cameras: Crowded (EgoExOR already includes ultrasound-guided needle insertion with ego+exo+ultrasound). Probe hardware costs more than the budget allows (UNVERIFIED), and patient studies need IRB approval.
- Hospital pharmacy / IV compounding with look-alike vials: Barcodes and gravimetric checks dominate, regulation is heavy, no local partner was verified, and the vision contribution would be marginal.
- Yin's wearable shank-camera / IMU prosthetic-care line as a robot multi-camera project: It is Yin's funded line (dataset with shank-mounted egocentric cameras, per the dossier), but the robot's role could not be verified (no arXiv hits). It needs IRB approval with amputee patients and is not a manipulation multi-camera identity problem as far as verified.
- Bridge-inspection drones with Ruwen Qin (SBU Civil Engineering): Local and a Yin collaborator, but there is no manipulation; the problem is re-identification of defects across flights rather than a fixed+moving camera robot. Airspace rules add friction.
- Conveyor waste/recycling sorting: Conveyor-encoder tracking already solves identity handoff, the industry is crowded, and no local partner exists.
- Multi-view VLA camera-robustness: Very crowded in 2026 (CoRe-VLA, WARP-VLA, VersaCamVLA, RayWrist; see round1_robotview.md); the baseline report already advises against competing there.
- Several arms sharing one fixed camera (baseline S5): Weak evidence of need (MSU's arms barely overlap); speculative.
