# Deviations from pre-registration

Every departure from a pre-registration tag is logged here: dated, with a reason, and written
before any analysis that uses it (README §8 and §18). Where a deviation changes a reported number,
both results are reported (README §8). The tags are `prereg/g0` (day 0 of G0), later
`prereg/v1-design` (G1) and `prereg/v1-analysis` (before any `lab_v1` test scoring); they are never
moved (README §12). Gate memos link here, and each G4 gate checks that this file is complete
(README §10).

**Status on 2026-12-15: no deviations recorded.** No pre-registration tag exists yet; the G0 draft
is [docs/prereg/g0_draft.md](docs/prereg/g0_draft.md). Entries start once `prereg/g0` is created.

## What goes here

- After `prereg/g0` (g0_draft §13): any change to a frozen item, to `sim/g0/SPEC.md`, to the
  simulator configuration (it changes `SimConfig.generation_hash()`) or to the hashed code (it
  changes `python -m sim.g0.run --code-hash`). That hash covers the simulator's import closure
  in the repository and the data files it reads (ADR-070 D11; `CODE_GLOBS` in
  `sim/g0/run.py`), so a fix inside that closure counts, while bring-up fixes in calibration,
  capture, recorder or CLI code do not.
- A measured-error file (`measured_errors.json`, ADR-070 D12) built by a procedure other than
  the pre-registered one (g0_draft §6.2 and the real-data defaults of §10.2 item 3 as accepted).
- Real-data choices that differ from the pre-registered ones: replay or NIS settings, an exclusion
  for a reason that was not pre-registered, a tail model other than Student-t with 4 degrees of
  freedom, an inflation that departs from the rule (runbook:
  [docs/gates/G0_runbook.md](docs/gates/G0_runbook.md#deviations)).
- Later: any cut in double labelling (README §14, risk R14).
- Not here: applying a pre-registered conditional as written; safety events (`docs/safety/`); plan
  changes (issues and ADRs).

## How to add an entry

Append one row per deviation; never edit a row after an analysis has used it (a correction is a
new row that points to the old one). *Rule* names the tag and the item departed from. *Impact*
states the effect on the reported results; for G0, on W*, W*_prop and the outcome. Write roles,
never names: the repository is public until its owner makes it private.

| # | Date | Rule (tag and item) | Change | Reason | Impact | Link |
|---|---|---|---|---|---|---|

No entries.
