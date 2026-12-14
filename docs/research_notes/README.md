# Research notes

Raw outputs of the three research rounds behind `../research_report_zh.md` (rounds 1-3), plus a later evaluation (round 5). Round 4 wrote the project README (`../../README.md`) and has no separate notes here.

| File | What it is |
|---|---|
| `round1_yin.md` | Prof. Zhaozheng Yin profile (career, threads, grants, students, taste) |
| `round1_agri.md` | Camera configurations and perception in harvesting robots, focused on multi-camera setups |
| `round1_robotview.md` | Wrist + static cameras in general robotics/CV: robot learning, cross-view association, hand-eye calibration, active vision, 3D foundation models |
| `round1_scenarios.md` | Use scenarios, Long Island/NY context, funding programs |
| `round1_resources.md` | Datasets, simulators, hardware, metrics |
| `round2_fact_checks.md` | Targeted verification of the professor-facing claims |
| `round2_candidate_ideas.md` | 6 candidate ideas from 3 independent lenses (method-first, system-first, feasibility-first) |
| `round2_novelty_judgment.md` | Adversarial novelty check against arXiv, with scores and ranking |
| `round2_synthesis.md` | Synthesized design: the winner plus grafted elements |
| `round2_critique.md` | Critic review of the synthesis |
| `round3_scenario_tournament.md` | Round 3 (2026-12-13): search for scenarios better than fruit harvesting. 4 scouts proposed 18 candidates; 7 were shortlisted and adversarially verified (2 killed); 3 blind judges ranked the survivors against the anonymized harvesting baseline; a final critic checked for bias. Verdict: harvesting remains best (medium confidence) |
| `round5_cross_view_identity_zh.md` | Round 5 (2026-12-14), in Chinese: can the wrist camera and a first- or third-person camera (the fixed camera, a robot head camera, a person's glasses or phone, other robots or days, any two uncalibrated views) agree on which fruit is which? Relation to DPT, feasibility of each case, the recommended "view-link ladder", a two-week pilot, and the corrections from two skeptics and a fact-check. Verdict: the fixed-camera case is DPT itself; a robot head camera is a small extension; human-worn and calibration-free cases are a different, harder problem |

**Precedence when files disagree:**
1. `research_report_zh.md`, which applies all corrections.
2. `round2_critique.md`, `round2_fact_checks.md`, and in `round3_scenario_tournament.md` the final decision and the verifier verdicts (which override scout text).
3. The `VERIFICATION` section at the end of each round-1 file.
4. The researcher text.

In particular, `round2_synthesis.md` still contains a few errors that the critique fixes: MSU's "~1 s" is already reclaimed; VMC's first author is He et al.; the min-cost-flow formulation was replaced by fuse-then-link LP/ILP.

Round 5 is separate: `round5_cross_view_identity_zh.md` is already the corrected synthesis (its §4.4 lists the corrections). Where any note differs from `../../README.md`, the README is authoritative.

Network note: many publisher, university and agency sites were blocked by the research environment's proxy. Claims about those pages rest on search-engine snippets and should be re-checked on the original page before external use.
