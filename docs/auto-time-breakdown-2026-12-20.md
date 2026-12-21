# Autonomous time breakdown: the four autos that run past 15 s

For the team/mentor discussion (PerformanceFix TODO: "Four autos run past 15 s in sim").
St. Mark's Robotics, FRC 3566. Prepared 2026-12-20 from the robot simulation of branch
`dcmp-beta-ma` @ `4f458d9` (fork `qmandev/2026-Test-Krake`).

**The rule that matters:** the robot is disabled at **15.0 s**. Anything scheduled after that
never happens in a match, and anything in progress is cut off.

## Summary

| Auto | Sim length | Over by | What a real match loses at 15 s | Severity |
|---|---|---|---|---|
| **RightShootHuman** | 21.3 s | 6.3 s | Almost the whole **second volley**: it starts feeding at 14.2 s, so it gets ≈ 0.8 s of feeding instead of 7 s | **High** |
| **LeftDoubleSwipe** | 18.8 s | 3.8 s | The **entire second shot** (its marker fires at ≈ 17.9 s), and the last ≈ 3.8 s of the second path | **High** |
| **RightDoubleSwipe** | 18.6 s | 3.6 s | Same as LeftDoubleSwipe (second shot at ≈ 17.8 s) | **High** |
| **LeftShootDepot** | 15.4 s | 0.4 s | The last 0.4 s of a 10.5 s feeding window, probably already empty | Low |

The two DoubleSwipe autos and RightShootHuman each lose a full scoring action. LeftShootDepot is
essentially fine.

## How the numbers were measured

- The real robot code ran in simulation. Each auto was started on its own (blue alliance), and
  the start and end of every path, wait and named command were recorded.
- PathPlanner's own planned (ideal) drive time is listed for each path. The sim matched it within
  0.02 s, so path times are reliable.
- The shooter in the sim is a stand-in model (spin-up time constant 0.3 s), so the feeding start
  times are approximate.
- **Not in the sim, and must be measured on the robot:** how long `ArmDown` takes, and any
  difference in real path tracking. See "Robot-only risk" below.

---

## 1. RightShootHuman: 21.3 s (over by 6.3 s)

| # | Step (in order) | Start | End | Length | Notes |
|---|---|---|---|---|---|
| 1 | `ArmDown` ∥ (path **RightBack** + `AutoPrime`) | 0.0 | 1.9 | 1.9 s | Path ideal 1.91 s. Flywheel spun up while driving (Fix 3). |
| 2 | `RightPrimeAndShoot` (prime 1 + shoot 4) ∥ wait 1.5 → `ArmUpAndDown` | 1.9 | 7.0 | **5.0 s** | Feeding from 2.5 s (wheel already spinning). |
| 3 | path **RightShootToHuman** | 7.0 | 8.7 | 1.7 s | Last 25 % of the path is capped at **0.5 m/s**. |
| 4 | wait **3.0 s** (human player) | 8.7 | 11.7 | **3.0 s** | |
| 5 | path **RightHumanToShoot** | 11.7 | 13.3 | 1.6 s | **No `AutoPrime`** on this path, so the flywheel is cold on arrival. |
| 6 | `RightPrimeAndShootLong` (prime 1 + shoot **7**) ∥ wait 3 → `ArmUpAndDown` | 13.3 | 21.3 | **8.0 s** | Feeding from 14.2 s; **disabled at 15.0 s**. |

**Lost at 15 s:** the second volley feeds for only ≈ 0.8 s.

**Ways to recover time (estimates, for discussion):**

| Option | Saves | Trade-off / question |
|---|---|---|
| a. First volley shoot time 4 → 2.5 s | ≈ 1.5 s | How long does the hopper really take to empty? (The Fix 7 beam break would end it automatically.) |
| b. Human-player wait 3.0 → 1.5–2.0 s | 1.0–1.5 s | How fast can our human player load? |
| c. Race **RightHumanToShoot** with `AutoPrime` (like step 1) | ≈ 0.4 s to first ball | None. Arrive with the wheel spinning. |
| d. Raise the 0.5 m/s cap at the end of RightShootToHuman | ≈ 0.3–0.5 s | Is the slow approach needed to line up with the station? |
| e. Second volley shoot time 7 → ≤ 4 s | 0 inside 15 s | Only tidies the timeline. Anything after 15 s is cut anyway. |

With **a + b + c**, the second volley would start ≈ 10.3 s and feed from ≈ 10.8 s, giving
**≈ 4 s of feeding before 15 s** instead of 0.8 s.

---

## 2. LeftDoubleSwipe: 18.8 s, and RightDoubleSwipe: 18.6 s (over by ≈ 3.7 s)

Both mirror each other; Left is shown. These autos contain only paths and a wait. All
arm-down, intake and shooting comes from **event markers** inside the paths (the markers shared
with the Neutral autos; see the Neutral-auto decision entry in `PerformanceFix.md`).

| # | Step | Start | End | Length | Notes |
|---|---|---|---|---|---|
| 1 | path **LeftNeutralFirst** | 0.0 | 6.9 | **6.8 s** | Ideal 6.82 s. Markers: `TrigArmDown` 0.0 s, `TrigRollerIn` 1.2 s, **`TrigPrimeAndShoot` 5.9 s**. |
| — | *trigger shot* (`PrimeAndShoot` prime 1 + shoot 3, runs on its own) | 5.9 | ≈ 9.9 | 4.0 s | Feeding from 6.8 s. |
| 2 | wait **3.0 s** | 6.9 | 9.9 | **3.0 s** | Lets the trigger shot finish while stopped. |
| 3 | path **LeftNeutralSecondShoot** | 9.9 | 18.8 | **8.9 s** | Ideal 8.91 s (Right: 8.78 s). Markers: `TrigRollerIn` at 13.2 s, **`TrigPrimeAndShoot` at ≈ 17.9 s**. |

**Lost at 15 s:** the robot is ≈ 5.1 s into the 8.9 s second path when it is disabled. The
second shot (≈ 17.9 s) **never happens**. Only the collecting part of the second leg runs.

**Ways to recover time (estimates, for discussion):**

| Option | Saves | Trade-off / question |
|---|---|---|
| a. Wait 3.0 → 0.5–1.0 s | 2.0–2.5 s | The trigger shot keeps running on its own, so the robot would start driving while still shooting. Is shooting while moving acceptable here? |
| b. Raise the 1.7 m/s cap in the second path's collection zone | ≈ 0.5–1.0 s | Collection reliability at higher speed. |
| c. **Redesign the second leg shorter** | needs ≈ 6 s total | For a second shot with 1 s prime + ≈ 2 s feeding before 15 s, its marker must fire by ≈ 12 s instead of 17.9 s. **a + b alone don't get there.** |
| d. Accept the second leg as "collect only" | — | Then DoubleSwipe = SingleSwipe (≈ 6.9 s, one shot) plus pre-loading fuel for teleop. Is ending in the neutral zone with a loaded hopper worth it? |

**Bottom line:** as drawn, the DoubleSwipe autos score the same as SingleSwipe in a match. Either
the second leg gets about 6 s shorter (a path redesign), or the team treats it as collection only.

---

## 3. LeftShootDepot: 15.4 s (over by 0.4 s)

| # | Step | Start | End | Length | Notes |
|---|---|---|---|---|---|
| 1 | `ArmDown` ∥ (path **LeftDepotToShoot** + `AutoPrime`) | 0.0 | 4.4 | 4.4 s | Ideal 4.34 s. A 0.4 m/s cap over the depot pickup section. |
| 2 | `LeftPrimeAndShoot` (prime 1 + shoot **10**) | 4.4 | 15.4 | **11.0 s** | Feeding from 4.9 s. |

**Lost at 15 s:** the last 0.4 s of a 10.5 s feeding window, very likely after the hopper is
already empty.

**Options:** shoot time 10 → 9.5 s, or shorter if the hopper empties sooner. Or leave it as is:
being cut off at 15 s costs nothing here. With the Fix 7 beam break installed, the command ends
by itself when the hopper is empty.

---

## Robot-only risk: `ArmDown` can make step 1 longer on the real robot

In **RightShootHuman** and **LeftShootDepot**, step 1 runs `ArmDown` **in parallel** with the
first path. A parallel group waits for **both** to finish.

- In the sim, `ArmDown` ends at once, because the sim arm already reads "down".
- On the robot, the arm starts **up** (0.377 rot) and must travel down. `ArmToSetpoint` finishes
  only when the arm is within **0.02 rot** of the target, or after a **5 s timeout**.
- **RightShootHuman** (path 1.9 s): if the arm takes longer than 1.9 s, every later step shifts.
  If it rests just outside 0.02 rot (e.g. on a hard stop), the group waits the full 5 s:
  **+3.1 s**.
- LeftShootDepot (path 4.4 s) is only affected if the arm takes longer than 4.4 s.
- **Measure on the robot:** how long `ArmDown` takes from the starting position (log it, or
  time the first step).
- **If it's a problem:** change step 1 from a *parallel* group to a *deadline* group with the
  path as the deadline, so the arm keeps moving but never delays the auto. That is a `.auto`
  edit in PathPlanner.

---

## Questions for the team and mentor

1. **RightShootHuman:** how long does the first volley really take to empty, and how fast can
   the human player load? Those two numbers decide options a and b.
2. **DoubleSwipe:** redesign the second leg about 6 s shorter, or accept it as collect-only?
   (This is linked to the Neutral-auto marker decision, since they share paths.)
3. Is shooting while moving OK after the first swipe (DoubleSwipe option a)?
4. **LeftShootDepot:** leave it as is, or trim the shoot time to 9.5 s?
5. On the robot: time `ArmDown` at the start of RightShootHuman, and consider switching step 1 to
   a deadline group.

*The timings in this document come from simulation. Re-measure on the robot with
`testCheckListStMarksRobotic.md` §3.5. In the sim, the feeder flag turned on roughly every
0.8 s while shooting; that is the sim's fake per-ball speed dip, not real behavior.*
