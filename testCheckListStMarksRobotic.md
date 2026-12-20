# Test-Day Checklist: St. Mark's Robotics (FRC Team 3566)

Robot validation of the PerformanceFix changes made on 2026-12-19/20. Print this, take it to the
robot, and tick each box. Details and rationale: `PerformanceFix.md`, especially the
"Bug-fix status log" and the "TODO list" at the end.

Tester: ______________________  Date: ____________  Robot / battery: ____________

---

## 1. Where this code lives

| | Repository | Branch | Commit |
|---|---|---|---|
| **Team repo (upstream)** | [`frc3566/2026-Test-Kraken`](https://github.com/frc3566/2026-Test-Kraken) | `dcmp-beta` | `84b56a0` "fix: auto path" (the base of this work) |
| **Fork** (forked from the team repo) | [`qmandev/2026-Test-Krake`](https://github.com/qmandev/2026-Test-Krake) | `dcmp-beta-ma` | branched from `dcmp-beta` @ `84b56a0` |

The team repo's `master` (and the fork's `master`, `2510bfe`) is a stale skeleton. **Do not
deploy `master`.** The season code is on `dcmp-beta`, and this work is on `dcmp-beta-ma`.

Commits on `dcmp-beta-ma` on top of the team's `dcmp-beta`:

| Commit | What | Pushed to the fork? |
|---|---|---|
| `406f2b9` | Design doc, PerformanceFix plan, CLAUDE.md | yes |
| `bb2cb80` | Clean up unused files | yes |
| `f617070` | Add back design/performance docs | yes |
| `f2f55c3` | **Fixes 11–14:** stale vision poses, red-alliance HeadToAngle, DriveToPoseNew requirements, PathPlanner feedforwards, 4 `.path` files (Rotation2d error) | yes (2026-12-20) |
| `8ab921b` | Opt-in sim regression test for Fixes 11–13 | yes (2026-12-20) |
| `40f69ed` | **Fix 15:** HeadToAngle stalls short of target | yes (2026-12-20) |
| `544f811` | **Fixes 3, 4, 8:** AutoPrime spins flywheel, Intake → IntakeArm/IntakeRoller, tunable shot speeds | yes (2026-12-20) |
| `72e2ea0` | Docs: Neutral-auto cancellation, decision deferred | yes (2026-12-20) |
| `190bf9a` | **Fixes 10, 2, 1, 5, 6:** hub-active tracker + rumble, at-speed feed gate, motor configs (gated OFF), vision in auto, AimAndShoot | yes (2026-12-20) |
| `8403ede` | Test-day checklist (this file) | yes (2026-12-20) |

> **Status (2026-12-20):** every commit above has been pushed to the **fork's** `dcmp-beta-ma`,
> so the robot laptop can get it with
> `git fetch https://github.com/qmandev/2026-Test-Krake.git dcmp-beta-ma`, or by cloning the
> fork and checking out `dcmp-beta-ma`. **Nothing has been pushed or merged to the team repo**
> `frc3566/2026-Test-Kraken`. Open a pull request from `qmandev:dcmp-beta-ma` into
> `frc3566:dcmp-beta` only after this checklist passes and the team agrees.

---

## 2. Before enabling

- [ ] Check out `dcmp-beta-ma` at commit `________` (fill in `git log --oneline -1`).
- [ ] `src/main/java/frc/robot/Constants.java`: confirm
      `Motors.ApplyCodeConfigs = false`. **Leave it false all day** unless you finish §5.
- [ ] `./gradlew build` passes. Then `./gradlew deploy`.
- [ ] Robot code boots with no red errors in the DS console. In particular, no
      "x and y components of Rotation2d are zero".
- [ ] The dashboard shows the new keys: `Shooter/At Speed`, `Shooter/Setpoint (rps)`,
      `Shooter/Measured Velocity (rps)`, `Teleop/Our Hub Active`, `Vision/MultiTagOnly`,
      `ShotLog/Entries`, `Preferences/Shots/*`, `Preferences/Vision/*`.
- [ ] **Preferences are stored on the roboRIO and survive reboots.** Before testing, confirm
      they are at their defaults (or write down what they are):

      | Preference | Default | On robot |
      |---|---|---|
      | `Shots/AtSpeedTolFloorRPS` | 2.0 | |
      | `Shots/AtSpeedTolFraction` | 0.05 | |
      | `Shots/AimStartTolDeg` / `AimHoldTolDeg` | 2.0 / 3.0 | |
      | `Vision/TranslationStdDevScale` | 1.0 | |
      | `Vision/MaxSpeedForUpdateMps` | 0.0 (off) | |
      | `Shots/FeederRPS` / `FixedFeederRPS` | 80 / 90 | |

- [ ] `Shooter/Has Ball Sensor` = **false**. The beam break isn't installed yet (Fix 7, port −1),
      so shoot commands keep their fixed durations.
- [ ] Safe area. The shooter points somewhere safe. **Driver-1 A now feeds balls automatically.**

---

## 3. MUST: before the robot plays a match (do in order)

### 3.1 Flywheel "at speed" (Fix 2). Highest risk: if this fails, teleop can't shoot
- [ ] Driver 2 presses **X** (50 RPS). `Shooter/Measured Velocity (rps)` climbs to about
      **+50**. It must not read negative or in different units.
- [ ] `Shooter/At Speed` turns **true** within about 1–2 s. Time: ______ s
- [ ] Hold driver 1's **LT**: the feeder runs only while `At Speed` is true. A ball shoots.
- [ ] 3+ ball volley: the feeder pauses briefly between balls, with **no rapid on/off chatter**.
- [ ] Driver 2 presses **A**: the flywheel and feeder stop.
- If `At Speed` never turns true or the feeder chatters:
  - raise `Preferences/Shots/AtSpeedTolFloorRPS` from 2.0 to 3.0. It takes effect
    immediately, with no redeploy. Final value: ______;
  - if the velocity sign or units look wrong, record the values: ______________________
- Notes: ____________________________________________________________

### 3.2 Driver-1 A = AimAndShoot (Fix 6). It feeds automatically
- [ ] **DS alliance = Blue:** hold A about 3 m from the hub, facing away.
  - [ ] The robot turns to the hub.
  - [ ] `AimAndShoot/Heading Error (deg)` is < 2. Reading: ______
  - [ ] It spins up, `AimAndShoot/Ready` turns true, and it feeds.
- [ ] **DS alliance = Red:** same test. The heading error must read < 2, **not about 180**.
      Reading: ______
- [ ] Releasing A stops the flywheel, feeder and roller.
- [ ] While holding A, driver 2 presses **A**: AimAndShoot is cancelled.
- [ ] Driving the left stick while holding A still translates the robot.
- If it never feeds although it looks aimed: raise `Preferences/Shots/AimStartTolDeg` (2.0) /
  `AimHoldTolDeg` (3.0). These apply immediately. Final values: ______ / ______
- If it fails outright: in `RobotContainer.java`, swap in the commented-out `TurnToHub`
  binding right under the driver-1 A binding, then redeploy.

### 3.3 Heading buttons, both alliances (Fixes 12 and 15)
For each alliance, hold the button and push the left stick **forward**:

| Button (driver 1) | Target | Blue: drives correct way / reaches heading / stops turning | Red: same |
|---|---|---|---|
| RT | 90° | [ ] / [ ] / [ ] | [ ] / [ ] / [ ] |
| Y | −90° | [ ] / [ ] / [ ] | [ ] / [ ] / [ ] |
| X | 180° | [ ] / [ ] / [ ] | [ ] / [ ] / [ ] |

"Correct way" means the same direction as normal driving without the button. Before Fix 12,
red was reversed.

### 3.4 Drive-to-pose buttons (Fix 13)
- [ ] Driver 1 **LB** / **RB**: the robot drives to the left/right trench pose.
- [ ] Driver 1 **POV left/right**: the robot drives to the trench-neutral poses.
- [ ] While one is running, pressing driver 1 **A** takes over the drivetrain (AimAndShoot runs).

### 3.5 Every auto you will use at competition (Fixes 3, 5, 14, and Fix 2 timing)
**Do NOT select `LeftNeutral` or `RightNeutral`.** They are cancelled at the start
(known issue, decision pending).

| Auto | Ends at correct spot | No mid-path jumps | Flywheel already spinning at shot spot | Shots score | `AutoPower/Distance to Target` vs tape (m) |
|---|---|---|---|---|---|
| CenterShoot | [ ] | [ ] | [ ] | __/__ | ____ / ____ |
| LeftShoot | [ ] | [ ] | [ ] | __/__ | ____ / ____ |
| RightShoot | [ ] | [ ] | [ ] | __/__ | ____ / ____ |
| LeftShootDepot ¹ | [ ] | [ ] | [ ] | __/__ | ____ / ____ |
| RightShootHuman ¹ | [ ] | [ ] | [ ] | __/__ | ____ / ____ |
| LeftSingleSwipe | [ ] | [ ] | [ ] | __/__ | ____ / ____ |
| RightSingleSwipe | [ ] | [ ] | [ ] | __/__ | ____ / ____ |
| LeftDoubleSwipe ¹ | [ ] | [ ] | [ ] | __/__ | ____ / ____ |
| RightDoubleSwipe ¹ | [ ] | [ ] | [ ] | __/__ | ____ / ____ |

¹ Runs past 15 s in sim. In a real match the robot is disabled at 15 s, so note what gets cut
off.

- [ ] During auto, `Vision/MultiTagOnly` = true. After auto, in teleop, it is false.
- **Distance column:** after each auto, read `ShotLog/Entries`. There is one line per shot
  start, with the robot's pose and its distance to the hub front-center tag. Tape-measure the
  same distance at each shot stop. The log is cleared at the start of every auto.
- If paths jump when vision corrects, use the dashboard (no redeploy):
  - raise `Preferences/Vision/TranslationStdDevScale` (1.0 → 2–4) for gentler corrections, and/or
  - set `Preferences/Vision/MaxSpeedForUpdateMps` (0 = off → e.g. 1.0) to accept vision only
    while moving slowly.
  - Final values: ______ / ______
- If tracking is worse than before (Fix 14: closed-loop drive + PathPlanner feedforwards):
  note which auto and where.

### 3.6 Arm and roller controls (Fix 4: Intake split into IntakeArm/IntakeRoller)
Everything must behave **exactly as before**.
- [ ] Driver 2 **POV up / down**: the arm goes to the up/down setpoints.
- [ ] Driver 2 **LB** (hold): the arm moves up and down repeatedly. POV up/down interrupts it.
- [ ] Driver 2 **LT / RT**: roller in / out. Release: it stops.
- [ ] Driver 2 **POV left / right**: manual arm. Release: it stops.
- [ ] Driver 2 **RB** with the arm up: the encoder resets to the up setpoint.

---

## 4. SHOULD: if time allows

- [ ] **Fix 8, shot speeds:** `Preferences/Shots/*` are visible.
  - [ ] Change `Shots/TeleopScoreRPS` to 48, press driver-2 X, and confirm
        `Shooter/Setpoint (rps)` = 48.
  - [ ] Power-cycle the robot: the value is kept. Set it back to 50.
- [ ] **Fix 5, heading:** without running auto, run `seedFieldCentric` facing downfield.
      Vision is accepted (`Vision/<cam>/Filter Reject Reason` = "Passed" for some frames).
      If the heading is more than 35° wrong, all vision is rejected.
- [ ] **Fix 11, stale vision:** cover all cameras while driving. The pose must not snap back
      to an old vision pose.
- [ ] **Fix 10, hub tracker:** with FMS or the DS practice-mode timer, driver 1 feels a short
      rumble at each shift change where our hub switches between active and inactive.
      `Teleop/Our Hub Active` matches the HUB lights.
- [ ] **Fix 14, decide:** if time allows, A/B the same auto with and without the path
      feedforwards. Keep: [ ] yes [ ] no

---

## 5. MUST: before ever setting `ApplyCodeConfigs = true` (not needed to compete)

Reading the settings changes nothing on the robot. Takes about 20 minutes. Doing this at the
first session also protects you if a motor gets swapped at an event.

- [ ] Phoenix Tuner X: record **every** config of TalonFX **50, 51, 52, 53** (shooter/indexer),
      **40** (roller), **42** (arm) and CANcoder **41**: gains for every slot, current limits,
      **inversion**, neutral mode, feedback/sensor settings, Motion Magic, soft limits, ramps.
- [ ] Copy `docs/motor-flash-snapshot-TEMPLATE.md` to `docs/motor-flash-snapshot-<date>.md`
      and fill it in. It lists every setting to record and the current code value for each.
- [ ] Record the arm's real travel (fully up / fully down positions) on the template. The soft
      limits [−0.05, 0.45] depend on it.
- [ ] Later, off the robot:
  - [ ] Copy each motor's **Inverted** value into `Constants.Motors.*Inverted`. Until then they
        are placeholders.
  - [ ] Reconcile the other config values with the snapshot.
  - [ ] Set `Constants.Motors.InversionFromSnapshot = true`. This is a safety lock: while it is
        false, configs are never applied, even with `ApplyCodeConfigs = true`, and the DS shows
        an error instead.
  - [ ] Set `ApplyCodeConfigs = true`, deploy, and confirm:
  - [ ] there are no "Config apply FAILED" messages;
  - [ ] the flywheel coasts down when stopped;
  - [ ] the arm stays inside its soft limits [−0.05, 0.45].

---

## 6. Results summary

| Section | Pass | Fail | Notes |
|---|---|---|---|
| 3.1 At-speed / LT feed | [ ] | [ ] | |
| 3.2 AimAndShoot | [ ] | [ ] | |
| 3.3 Heading buttons | [ ] | [ ] | |
| 3.4 Drive-to-pose | [ ] | [ ] | |
| 3.5 Autos | [ ] | [ ] | |
| 3.6 Arm / roller | [ ] | [ ] | |
| 4 Should-do items | [ ] | [ ] | |
| 5 Flash snapshot | [ ] | [ ] | |

Tuned values to copy back into the code defaults (`TunableShots.DEFAULT_*`, `Vision`), so a
new roboRIO gets them:

| Preference | Final value |
|---|---|
| `Shots/AtSpeedTolFloorRPS` | |
| `Shots/AimStartTolDeg` / `AimHoldTolDeg` | |
| `Vision/TranslationStdDevScale` | |
| `Vision/MaxSpeedForUpdateMps` | |

Bring this sheet back so the results can go into the `PerformanceFix.md` status log. A fix
moves from ◐ to ☑ only after its section passes here.
