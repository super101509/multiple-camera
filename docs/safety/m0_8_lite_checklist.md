# M0.8 lite: checklist before the first powered motion (G0)

> **Status on 2026-12-15: template, not used yet.** No robot has been built or powered. Several
> controls below do not exist yet and are marked **planned**. Local lab rules and required training
> take precedence over this checklist (README §17). The full safety checklist and review follow in
> WP1.8 (README §5 "Full", §11). Chinese translation:
> [m0_8_lite_checklist_zh.md](m0_8_lite_checklist_zh.md); where the two differ, this English
> version wins.

**Scope.** G0 (WP0.4): the SO-101 follower with the D405 wrist payload, the leader arm for
teleoperation, static cameras G and V1, approach-only motions (no grasp, no pull, no blades).
Sources: README §5 (payload; G0-lite item "E-stop, limits and a checklist before first motion"),
§11 (WP0.4), §14 (risk R18), §17 (robot and lab safety; workspace limits, stop responses, pinch
points and optical safety). Runbook: [docs/gates/G0_runbook.md](../gates/G0_runbook.md) (Chinese:
[G0_runbook_zh.md](../gates/G0_runbook_zh.md)); parts:
[hardware/bom_g0.csv](../../hardware/bom_g0.csv).

**How to use.** Fill in one copy per sign-off. Tick every item, or mark it n/a with a reason. Any
unticked item blocks powered motion unless the owner records a written decision in the sign-off
(section L). No such decision replaces the two G0 rules of README §17 (sections G and H): new
motions are dry-run kinematically on the pinned URDF, and scripted motion waits for the heartbeat
watchdog; until it exists the arm moves only by teleoperation with the leader arm, with the e-stop
manned. Keep filled copies and the safety log in `docs/safety/` with dated file names. The
repository is public until its owner makes it private: write roles or pseudonymous IDs, never names.

## Status of the README §17 controls at G0

| Control (README §17) | Status at G0 |
|---|---|
| Latching e-stop that opens a contactor on the servo supply | to build (BOM) |
| Speed ≤ 0.3 m/s; ≤ 0.1 m/s within 0.1 m of the plant; ≤ 0.05 m/s for the first runs of any new trajectory family | planned in the arm controller; during teleoperation the operator keeps them |
| Joint limits: URDF limits minus 5 deg; `wrist_roll` limited by the cable routing | limits and the margin check exist in `dpt.platform.so101` (`within_limits(q, margin)`, `clip`); enforcement on the arm planned |
| Joint steps of about 2 deg per tick; end-effector steps ≤ 6 mm per 20 ms tick; keep-out boxes | planned (LeRobot's follower default applies no clip; its default end-effector step is 0.05 m) |
| Stop on a missed `core` or `controller` heartbeat > 200 ms; no goals after a servo-bus timeout > 100 ms | planned; scripted motion waits for it (section H) |
| MuJoCo dry run of every new motion with the official SO-101 model | planned (WP1.10); at G0 the dry run is kinematic (next row) |
| G0 (M0.8 lite): kinematic dry run of the planned joint trajectory on the pinned URDF against the joint limits, keep-out boxes and minimum height | FK and the limit check exist (`dpt.platform.so101`); `dpt.platform.reach.plan_approach` checks joint limits and a 0.02 m height floor (est.) along approach paths; the keep-out-box check and a minimum-height check over whole trajectories are planned (section G; new module `dpt.platform.safety`, outside the simulator code hash) |
| G0 (M0.8 lite): until the watchdog exists, motion only by teleoperation with the leader arm, with the e-stop manned | procedure (section H) |
| Plant removed and two people present, one at the e-stop, for the first hardware runs | procedure |
| Taped robot zone of about 1 m radius, nobody inside during autonomous runs | procedure |
| Soft, clear drop zone | procedure |
| On an overload or protection flag: stop, move slowly to the rest pose, torque off; repeated bound clipping aborts the episode | planned in the controller; by hand until then |
| Normal shutdown moves to the rest pose first | procedure |
| Safety glasses for load tests and first runs | procedure |
| IR projectors switched off when not needed; LED box ≤ 2 Hz in a shielded box | procedure; the LED box is not used at G0 (WP1) |
| Magnets away from implanted medical devices, counted in and out | n/a unless magnet fruit are used |
| Every stop, near miss or damage logged in `docs/safety/` and reviewed at the next weekly meeting | procedure |
| No irreversible action unless the latest association solve is OPTIMAL and no alarm is active | n/a at G0 (approach-only) |

## A. People and roles

- [ ] Operator and second person entered in the sign-off by role or pseudonymous ID only.
- [ ] The second person is present for the first powered motion, the load check and the first runs
      of every new trajectory family, standing at the e-stop with a free hand (README §17).
- [ ] Both have read this checklist, including the fault responses (section J), and agreed on a
      spoken stop word (runbook proposal).
- [ ] Local lab rules and required training checked for the place where G0 runs (README §17).
- [ ] Nobody inside the taped robot zone during scripted runs; hands out of the workspace during any
      motion; during teleoperation the operator's hands stay on the leader arm.
- [ ] Safety glasses on for the load check and first runs.
- [ ] No people in any camera view (README §17, privacy).

## B. E-stop and power

- [ ] The latching e-stop opens a contactor or relay on the follower's servo supply (README §17);
      the contactor is rated for DC at the supply voltage and current.
- [ ] The supply voltage matches the servos (7.4 V or 12 V set): read both labels before connecting.
- [ ] E-stop test with the arm in a low pose above the padding: pressing it cuts servo power and the
      arm goes limp; power returns only after a deliberate reset.
- [ ] The second person reaches the e-stop without leaning into the robot zone.
- [ ] The drop zone under the arm's reach is clear and padded.
- [ ] Power and USB cables are off walkways and away from liquids (runbook proposal).

## C. Mechanics and payload (README §5)

- [ ] Robot base clamped to the table; the table does not move.
- [ ] Servo horns and screws tight; the D405 holder screws (2 x M3) are short enough not to bottom
      out in the camera (est. M3 x 8; thread depth UNVERIFIED).
- [ ] Wrist payload weighed: D405, holder and cable drag (README: about 75-90 g, est.) and, for
      calibration poses, the flag board with its adapter; compared with the 150 g payload reported
      by a third party (UNVERIFIED).
- [ ] 10-min load check planned: 10 poses including full extension, full payload, two people, safety
      glasses; stop on any overload, voltage or temperature protection event.
- [ ] Witness marks on the mount screws and cable clips.

## D. Cables

- [ ] Wrist USB-C 3.x cable ≤ 2 m (or an active cable) with service loops at each joint, strain
      relief and clips (README §13).
- [ ] With torque off, every joint moved by hand through its range: no snag, pull or pinch; the
      `wrist_roll` range that the cable allows is recorded.
- [ ] Servo-bus and power cables cannot catch on the arm, the table edge, the G tripod or V1.
- [ ] No USB hub between the depth cameras and the host (README §5).

## E. Joint limits (README §17)

- [ ] Software joint limits are the URDF limits minus 5 deg (pinned
      [so101_new_calib.urdf](../../hardware/so101/so101_new_calib.urdf)), loaded and checked:

  | Joint | URDF limits (deg) | Limits minus 5 deg (deg) |
  |---|---|---|
  | `shoulder_pan` | -110.00 to 110.00 | -105.00 to 105.00 |
  | `shoulder_lift` | -100.00 to 100.00 | -95.00 to 95.00 |
  | `elbow_flex` | -96.83 to 96.83 | -91.83 to 91.83 |
  | `wrist_flex` | -95.00 to 95.00 | -90.00 to 90.00 |
  | `wrist_roll` | -157.21 to 162.79 | -152.21 to 157.79, further limited by the cable (record) |

  `dpt.platform.so101.SO101.within_limits(q, margin=np.deg2rad(5))` checks a joint trajectory
  against the right-hand column.
- [ ] The mapping from LeRobot's joint readings to URDF q (sign and zero offset) is checked at low
      speed at a few poses before any IK output is sent to the arm (UNVERIFIED until then).
- [ ] Joint steps of about 2 deg per tick: set the per-step clip of the pinned LeRobot version
      (option name UNVERIFIED; the follower default applies no clip) or enforce it in our controller
      (planned).
- [ ] End-effector steps ≤ 6 mm per 20 ms tick, enforced by our keep-out boxes and controller
      (planned).
- [ ] Repeated bound clipping aborts the episode (planned in the controller).

## F. Speed limits (README §17)

- [ ] ≤ 0.3 m/s everywhere; ≤ 0.1 m/s within 0.1 m of the plant (layout); ≤ 0.05 m/s for the first
      runs of every new trajectory family (calibration poses, latency excitation, envelope runs,
      approaches).
- [ ] Scripted motion (only once section H is ticked): the controller enforces the limits (planned),
      and the planned trajectory is checked before execution (`ApproachPlan.peak_qdot`; end-effector
      speed from FK).
- [ ] Teleoperation: the operator moves the leader slowly; the second person watches the speed.

## G. Workspace and keep-out (README §17)

- [ ] Taped robot zone of about 1 m radius around the base.
- [ ] End-effector bounds: a box around the plant region below the G line of sight; keep-out boxes
      around G, V1 and the laptop; a minimum height above the table (the reach code uses 0.02 m,
      est.).
- [ ] New motions are dry-run first. README §17: at G0 (M0.8 lite), before the MuJoCo harness
      exists (WP1.10), the dry run is kinematic: the planned joint trajectory is checked on the
      pinned URDF against the same joint limits (minus 5 deg), keep-out boxes and minimum height.
      Exists: FK and the limit check (`dpt.platform.so101`: `fk`, `within_limits`);
      `dpt.platform.reach.plan_approach` checks joint limits and a 0.02 m height floor (est.) along
      approach paths. Planned, needed before the first scripted motion: the keep-out-box check and
      a minimum-height check over the whole trajectory. Then a hardware run with the layout
      removed, two people present and ≤ 0.05 m/s.
- [ ] Workspace clear of loose objects and tools.

## H. Watchdog and software stops (README §17)

- [ ] The controller stops on a missed `core` or `controller` heartbeat > 200 ms and sends no goals
      after a servo-bus timeout > 100 ms. Status: planned. Scripted motion does not start before
      this item is ticked (README §17); no owner decision replaces it.
- [ ] Until then the arm moves only by teleoperation with the leader arm, with the e-stop manned
      (README §17). Teleoperation does not pass through our controller; its only stop is the
      e-stop.

## I. Optical and other hazards (README §17)

- [ ] D435i or Gemini 336 IR projector: follow the vendor laser-safety notice (classification to be
      read from the datasheet, UNVERIFIED); switch the projector off when it is not needed.
- [ ] LED box (M0.4-d) not used at G0 (WP1). When used: ≤ 2 Hz in a shielded box, and people nearby
      are told before tests.
- [ ] Magnets, if magnet fruit are used: away from implanted medical devices; counted in and out.
- [ ] No blades. Approach-only: the gripper stays open and never closes on a fruit.

## J. Fault responses

| Event | Response |
|---|---|
| Unexpected motion, anyone feels unsafe, or a person enters the robot zone | press the e-stop; the arm goes limp onto the padding; do not try to catch it |
| Overload, voltage or temperature protection flag | stop; move slowly to the rest pose; torque off (README §17); let the servos cool; log it |
| Repeated bound clipping | abort the episode (README §17); check the plan, the limits and the joint mapping |
| Servo-bus timeout or USB disconnect of the arm | no new goals (planned: after 100 ms); if the arm still moves, press the e-stop; reconnect and restart from the rest pose |
| Camera disconnect or a failed integrity check | stop the recording; check cables and the USB topology; record again |
| Mount or cable moved (witness marks) | stop; fix it; repeat the per-session calibration checks (README §5) and recalibrate X if needed |
| Smoke, smell or a hot supply | press the e-stop; unplug the supply; do not resume before an inspection |
| Injury | first aid and local rules; end the session |
| Normal shutdown | move to the rest pose first, then torque off (LeRobot disables torque on disconnect by default) |

After any stop, near miss or damage: log it in `docs/safety/` (date, what happened, cause, action,
follow-up; roles only) and review it at the next weekly meeting (README §17).

## K. Pre-session checklist (every session, README §17)

- [ ] E-stop test.
- [ ] Cable and mount witness marks intact.
- [ ] Workspace clear; nobody in the robot zone; padding in place.
- [ ] Limits loaded: joint limits minus 5 deg, the `wrist_roll` cable range, keep-out boxes, speed
      limits.
- [ ] Watchdog alive (once it exists; before that, teleoperation only).

## L. Sign-off

| Field | Entry |
|---|---|
| Date | |
| Checklist version (git commit) | |
| Operator (role or pseudonymous ID) | |
| Second person (role or pseudonymous ID) | |
| Items marked n/a, with reasons | |
| Owner decisions on other unticked items (not sections G and H) | |
| Motion allowed: teleoperation only, or also scripted (section H ticked) | |
| Powered motion allowed (yes or no) | |
