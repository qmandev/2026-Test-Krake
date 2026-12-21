# PerformanceFix.md — Execution Plan for Competitive Improvements

**Target branch:** `dcmp-beta` (create a working branch off it, e.g. `perf-fixes`)
**Context docs:** `CLAUDE.md` (build commands, conventions), `FRC3566Design.md` §7 (the analysis Fixes 1–9 come from) and §11 (2026 rules deep-dive behind Fix 10)
**Plan written:** 2026-07-07 against commit `84b56a0`. Line numbers below are approximate —
**always locate code by searching for the quoted snippet, never by line number alone.**

## How to use this file

- Work **one fix at a time, in order** (later fixes depend on earlier ones; dependencies are called out).
- After every fix: run `./gradlew build` — it must compile with zero errors before moving on.
- Fixes marked **[HW-TEST]** change robot behavior and must be validated on the real robot
  before competition. Fixes marked **[SIM-OK]** can be validated with `./gradlew simulateJava`.
- **Do not** delete commented-out code unless a step says to — the team uses it as reference.
- Checkboxes track progress. Update them as you complete steps.

## Global safety rules (read before touching anything)

1. **Units convention in this codebase**: shooter/feeder "power" methods take **rotations per
   second (RPS)** for closed-loop velocity; intake roller methods named "rps" actually set
   **duty cycle** (`rps/100`). Do not "fix" call-site values when changing method internals —
   keep commanded behavior identical unless a step says otherwise.
2. **Phoenix 6 config trap**: `motor.getConfigurator().apply(fullTalonFXConfiguration)`
   overwrites **every** config group on the device — any field you didn't set in code resets
   to factory default, wiping Tuner-X-flashed tuning (inversion, limits, gains). Never apply
   a full `TalonFXConfiguration` unless the code object is a *complete* description of the
   intended device state. Applying a single group object (e.g. `Slot0Configs`) only
   overwrites that group.
3. **WPILib composition trap**: two commands inside the same `ParallelCommandGroup` /
   `Commands.race(...)` / `ParallelDeadlineGroup` **may not require the same subsystem** —
   it throws `IllegalArgumentException` at construction (robot code crashes on boot).
   This is why Fix 4 requires the subsystem split before adding `addRequirements`.
4. WPILib commands can only be **composed or scheduled once**. Never reuse a `Command`
   instance in two compositions. When in doubt, wrap in a factory/`ProxyCommand` (see
   `RobotContainer.getAutonomousCommand()` for the existing pattern and its comment).

---

## Fix 1 — Apply motor configs in code [HW-TEST]

**Problem:** `Shooter.java` and `Intake.java` build `TalonFXConfiguration` objects but every
`apply(...)` call is commented out. All real config (PID, current limits, neutral mode,
CANcoder fusing, soft limits) lives only in motor-controller flash. A motor swap or factory
reset at an event yields an unconfigured motor.

**Files:** `src/main/java/frc/robot/subsystems/Shooter.java`,
`src/main/java/frc/robot/subsystems/Intake.java`

### Step 1.1 — Snapshot the flash configs (BLOCKING; requires robot access)

- [ ] Connect to the robot with **Phoenix Tuner X**. For each device — TalonFX 50, 51, 52,
      53 (shooter/indexer), 40 (roller), 42 (arm), CANcoder 41 — open the config page and
      export/record **all** config values (gains for every slot, current limits, inversion,
      neutral mode, feedback settings, Motion Magic, soft limits, ramps).
- [ ] Save the snapshot into a new file `docs/motor-flash-snapshot-<date>.md` in this repo
      (create the `docs/` directory). This is the ground truth for Step 1.2.

> ⚠️ If you cannot access the robot, **stop Fix 1 after writing the code but leave the
> `apply()` calls behind a disabled flag** (see Step 1.4) and flag this in your report.
> Do not enable code-side config with unverified values.

### Step 1.2 — Reconcile code constants with flash

- [ ] For every field where flash differs from the values currently written in
      `Shooter.java` / `Intake.java` (e.g. `kP = 0.55`, `kV = 0.12`, stator 160 A /
      supply 80 A), **update the code to match flash** — flash is the competition-tuned
      truth. Record each difference in the snapshot doc.
- [ ] Fields present in flash but absent from the code config objects (e.g. motor
      **inversion** on shooter/indexer/roller, any ramps) must be **added** to the code
      config objects. The code object must become a complete device description
      (see Global rule 2).
- [x] Two deliberate deviations from flash (make these, and only these, on purpose):
      - Flywheel + indexer `MotorOutput.NeutralMode` = **`NeutralModeValue.Coast`**
        (currently `Brake` in the dead code — braking a flywheel dumps energy and stresses
        the belt). Keep the **arm** in `Brake`.
      - Arm soft limits **enabled**: in `Intake.java`, change
        `armConfig.SoftwareLimitSwitch.ForwardSoftLimitEnable = false;` → `true;` and
        `ReverseSoftLimitEnable = false;` → `true;` (thresholds already come from
        `Constants.Arm`). Verify on-robot that the arm's full legal travel stays inside
        [−0.05, 0.45] rotations before trusting this in a match.

### Step 1.3 — Write the apply helper

Add a small retry helper (Phoenix config calls can fail transiently on a busy CAN bus).
Put it in a new file `src/main/java/frc/robot/util/PhoenixUtil.java`:

```java
package frc.robot.util;

import com.ctre.phoenix6.StatusCode;
import java.util.function.Supplier;
import edu.wpi.first.wpilibj.DriverStation;

public final class PhoenixUtil {
    private PhoenixUtil() {}

    /** Runs a Phoenix config call up to 5 times until it returns OK. Reports failure to DS. */
    public static void tryUntilOk(Supplier<StatusCode> configCall, String deviceName) {
        for (int i = 0; i < 5; i++) {
            if (configCall.get().isOK()) return;
        }
        DriverStation.reportError("Config apply FAILED for " + deviceName, false);
    }
}
```

### Step 1.4 — Enable the applies

- [x] In `Shooter.java`, replace the commented block

  ```java
  // ShooterLeft.getConfigurator().apply(upperMotorConfig, 0.05);
  // ShooterRight.getConfigurator().apply(upperMotorConfig, 0.05);
  // IndexerLeft.getConfigurator().apply(lowerMotorConfig, 0.05);
  // IndexerRight.getConfigurator().apply(lowerMotorConfig, 0.05);
  ```

  with

  ```java
  PhoenixUtil.tryUntilOk(() -> ShooterLeft.getConfigurator().apply(upperMotorConfig), "ShooterLeft");
  PhoenixUtil.tryUntilOk(() -> ShooterRight.getConfigurator().apply(upperMotorConfig), "ShooterRight");
  PhoenixUtil.tryUntilOk(() -> IndexerLeft.getConfigurator().apply(lowerMotorConfig), "IndexerLeft");
  PhoenixUtil.tryUntilOk(() -> IndexerRight.getConfigurator().apply(lowerMotorConfig), "IndexerRight");
  ```

  Note: if left and right motors have **different inversion** in flash, you need per-motor
  config objects (clone the config, set `MotorOutput.Inverted` per side). Check the
  snapshot. The `StrictFollower` calls that follow must stay **after** the config applies.
- [x] In `Intake.java`: enable `armLeaderMotor.getConfigurator().apply(armConfig)` (wrapped
      in `tryUntilOk`). For the roller, the existing `rollerConfig` is only a `Slot0Configs`;
      build a full `TalonFXConfiguration` for the roller from the snapshot (inversion,
      current limits, neutral mode, Slot0) and apply that instead.
- [x] Add a supply-current limit to the **roller** and **arm** configs if flash doesn't have
      one (suggested: 40 A supply, matching the brownout mitigation intent of commit
      `cc85063`). Record what you chose.
- [x] Resolve the stale comment `//TODO: DO NOT USE VALUES, USE FILE CONFIG INSTEAD` —
      delete it and replace with a comment pointing to the snapshot doc.

### Step 1.5 — Verify

- [x] `./gradlew build` passes.
- [ ] **[HW-TEST]** Deploy. Confirm in Tuner X that device configs now match the snapshot
      (plus the two deliberate deviations). Drive, intake, and shoot; behavior must be
      unchanged except the flywheel now coasts down slowly when stopped.
- [ ] Check the Driver Station log for any "Config apply FAILED" messages — there must be none.

---

## Fix 2 — Real flywheel velocity + at-speed feed gating [HW-TEST]

**Problem:** `Shooter.getUpperVelocity()` returns `ShooterLeft.get() * 100` — duty cycle,
not velocity. The teleop feed interlock (`RobotContainer`, first driver's left trigger) and
therefore shot quality depend on it. Separately, `PrimeAndShoot`/`PrimeAndShootFixed` feed
on a timer, not on the flywheel actually being at speed.

**Files:** `Shooter.java`, `RobotContainer.java`,
`commands/shooter/PrimeAndShoot.java`, `commands/shooter/PrimeAndShootFixed.java`

### Step 2.1 — Track the commanded setpoint in `Shooter`

- [x] Add a field: `private double upperSetpointRps = 0;`
- [x] In `setUpperPower(double rps)`: add `upperSetpointRps = rps;` before the `setControl`.
- [x] In `stopUpper()`: add `upperSetpointRps = 0;`.

### Step 2.2 — Fix the velocity getter and add the gate

- [x] Replace the body of `getUpperVelocity()`:

  ```java
  /** Measured flywheel velocity in rotations per second (leader motor). */
  public double getUpperVelocity(){
      return ShooterRight.getVelocity().getValueAsDouble();
  }

  /** Last commanded flywheel setpoint in RPS (0 when stopped). */
  public double getUpperSetpoint() {
      return upperSetpointRps;
  }

  /**
   * True when a nonzero setpoint is commanded and measured velocity is within
   * tolerance of it. Tolerance: 5% of setpoint, floor of 2 RPS.
   */
  public boolean isUpperAtSpeed() {
      if (upperSetpointRps <= 0) return false;
      double tol = Math.max(2.0, 0.05 * upperSetpointRps);
      return Math.abs(getUpperVelocity() - upperSetpointRps) <= tol;
  }
  ```

  ⚠️ Search the codebase for other callers of `getUpperVelocity()` (`grep -rn
  getUpperVelocity src/`) — as of `84b56a0` the only caller is the LT binding in
  `RobotContainer`; if more appeared since, re-check each one's threshold semantics.
- [x] Add to `periodic()`:
      `SmartDashboard.putBoolean("Shooter/At Speed", isUpperAtSpeed());`
      `SmartDashboard.putNumber("Shooter/Setpoint (rps)", upperSetpointRps);`

### Step 2.3 — Update the teleop feed interlock

In `RobotContainer.configureBindings()`, find the `firstDriver.leftTrigger().whileTrue(` block
containing `shooter.getUpperVelocity() > 10` and replace the condition with
`shooter.isUpperAtSpeed()`. Keep the runEnd structure and `stopLower()` calls as-is.

### Step 2.4 — Gate feeding in PrimeAndShoot / PrimeAndShootFixed

In **both** commands, replace the `execute()` feed logic. Current form:

```java
if (timer.get() > primeTime) {
    shooter.setLowerPower(80);   // 90 in PrimeAndShootFixed
}
```

New form (identical in both, keep each file's RPS number):

```java
// Feed when the flywheel is truly at speed. Fallback: if the at-speed check
// never passes (e.g. bad tolerance), start feeding anyway after 2x primeTime
// so autos can't dead-stall.
boolean atSpeed = shooter.isUpperAtSpeed();
boolean fallback = timer.get() > (2.0 * primeTime);
if ((atSpeed || fallback) && timer.get() > primeTime * 0.5) {
    shooter.setLowerPower(80);
} else {
    shooter.stopLower();   // pause feeding while flywheel recovers between balls
}
```

Note this also *pauses* the feeder during between-ball velocity dips — that is intentional
and is the main accuracy win.

### Step 2.5 — Verify

- [x] `./gradlew build` passes.
- [ ] **[HW-TEST]** On robot: command X (50 RPS) on driver 2, watch `Shooter/At Speed` go
      true only after spin-up; hold LT — feeder must not start until at-speed. Shoot a
      3+ ball volley and confirm the feeder visibly pauses between balls and grouping
      tightens. If the feeder chatters (rapid start/stop), widen the tolerance floor from
      2.0 → 3.0 RPS or add a small debounce.

---

## Fix 3 — Make `AutoPrime` actually prime [SIM-OK to compile; HW-TEST for timing]

**Problem:** `commands/shooter/AutoPrime.java` is registered as the "prime while driving"
NamedCommand but only runs the intake roller; the flywheel spin-up is commented out. Autos
pay full spin-up at every shooting stop.

**Files:** `AutoPrime.java`, `RobotContainer.java`

### Steps

- [x] Add a speed field and constructor to `AutoPrime`:

  ```java
  private final double speedRps;

  public AutoPrime(Shooter shooter, Intake intake, double speedRps) {
      this.shooter = shooter;
      this.intake = intake;
      this.speedRps = speedRps;
  }
  ```

  Keep the existing 2-arg constructor delegating with `speedRps = 0`
  (`this(shooter, intake, 0);`). ⚠️ **Constructor-overload hazard:** there is an existing
  `AutoPrime(Shooter, Intake, int timeOut)` constructor. An `int` literal third argument
  will bind to it, a `double` will bind to the new one. The `timeOut` field is never used —
  **delete the `int timeOut` constructor and the `timeOut` field** to remove the ambiguity
  (verify no callers first: `grep -rn "new AutoPrime" src/`).
- [x] In `initialize()`, under `intake.rollerIn(70);`, add:

  ```java
  if (speedRps > 0) {
      shooter.setUpperPower(speedRps);
  }
  ```

- [x] Deliberately do **not** stop the flywheel in `end()` — AutoPrime is raced against a
      path; when the following `PrimeAndShoot*` starts it takes over an already-spinning
      wheel. Add a comment saying exactly that.
- [x] In `RobotContainer.configureAutoCommand()`, change the registration:

  ```java
  NamedCommands.registerCommand(
      "AutoPrime",
      new AutoPrime(shooter, intake, autonomousPower)
  );
  ```

  (`autonomousPower` is a `double` field = 55, so it binds to the new constructor.)
- [x] While in that method: **delete the duplicate second registration of
      `"SwipePrimeAndShoot"`** (the identical block registered twice back-to-back).
- [ ] Verify: `./gradlew build`; **[HW-TEST]** run one shooting auto and confirm the wheel
      is already spinning on arrival and total time-to-first-shot drops.

---

## Fix 4 — Subsystem split (Arm/Roller) + correct `addRequirements` [SIM-OK + HW sanity]

**Problem:** `PrimeAndShoot` and `ArmUpAndDown` declare no requirements, so the scheduler
cannot arbitrate (the universal cancel can't interrupt `PrimeAndShoot`; concurrent commands
can fight over motors). Requirements can't simply be added because
`TrigPrimeAndShoot` runs `Commands.race(PrimeAndShoot(...uses roller...),
...ArmUpAndDown(...uses arm...))` — with a shared `Intake` requirement that composition
**throws at construction** (Global rule 3). The arm and roller are physically independent,
so split the subsystem.

**Files:** `Intake.java` (split), `RobotContainer.java`, `Robot.java`, and every command
under `commands/intake/` and `commands/shooter/`.

### Step 4.1 — Split `Intake` into `IntakeArm` and `IntakeRoller`

- [x] Create `src/main/java/frc/robot/subsystems/IntakeArm.java`: move from `Intake.java`
      everything arm-related — `armLeaderMotor`, `ArmCanCoder`, `motionMagicRequest`,
      `mmUp`/`mmDown` + MM constants, `ARM_GEAR_RATIO`, the arm config block from the
      constructor (including the Fix-1 apply), and methods `setArmPosition`,
      `getArmPosition`, `armAtSetpoint`, `stopArm`, `armUp`, `armDown`, `setArmPower`,
      `setArmEncoderPosition`, plus the arm-related `periodic()` dashboard lines.
- [x] Create `src/main/java/frc/robot/subsystems/IntakeRoller.java`: move `rollerMotor`,
      the roller config block (with Fix-1 apply), `rollerIn`, `rollerOut`, `stopRoller`,
      and the roller `periodic()` dashboard lines.
- [x] Delete `Intake.java` once nothing references it.
- [x] Keep all method names, dashboard keys, CAN IDs, and behavior **identical** — this is
      a mechanical move, not a redesign.

### Step 4.2 — Update every reference

Run `grep -rn "Intake" src/main/java --include=*.java -l` and fix each file:

- [x] `RobotContainer.java`: replace `public final Intake intake = new Intake();` with
      `public final IntakeArm intakeArm = new IntakeArm();` and
      `public final IntakeRoller intakeRoller = new IntakeRoller();`. Update every binding:
      roller calls (`rollerIn/rollerOut/stopRoller`, `TrigRollerIn`) → `intakeRoller`;
      arm calls (`ArmToSetpoint`, `ArmUpAndDown`, `setArmEncoderPosition`, `setArmPower`,
      `stopArm`) → `intakeArm`; `PrimeAndShoot*`/`AutoPrime` constructor args per Step 4.3.
- [x] `Robot.java`: `disabledInit` → `m_robotContainer.intakeArm.stopArm();`
      `autonomousExit` → `m_robotContainer.intakeArm.setArmPosition(...)`.
- [x] `commands/intake/ArmToSetpoint.java`, `ArmUpAndDown.java`, `ArmSwitch.java`,
      `GetIntakeData.java`: change `Intake` → `IntakeArm` (`GetIntakeData` may touch both —
      read it and route each call to the right class).
- [x] `commands/shooter/PrimeAndShoot.java`, `PrimeAndShootFixed.java`, `AutoPrime.java`:
      change the `Intake` field/parameter to `IntakeRoller` (these commands only use
      `rollerIn`/`stopRoller`).
- [x] `commands/TestCommands.java`: update whatever it references.

### Step 4.3 — Add the requirements

- [x] `PrimeAndShoot`: in the main constructor add `addRequirements(shooter, roller);`
- [x] `PrimeAndShootFixed`: change existing `addRequirements(shooter, intake)` to
      `addRequirements(shooter, roller);`
- [x] `AutoPrime`: add `addRequirements(roller);` — **not** `shooter`. Reason: `AutoPrime`
      runs in parallel/race with paths while a subsequent shoot command may overlap during
      transitions; it sets the flywheel once in `initialize()` and never needs exclusive
      ownership. (If post-change testing shows flywheel command fights, revisit.)
- [x] `ArmUpAndDown`: add `addRequirements(intake);` (the `IntakeArm` parameter).
- [x] `ArmToSetpoint`: already has `addRequirements(intake)` — keep (now `IntakeArm`).

### Step 4.4 — Verify the compositions still construct

- [x] `./gradlew build`.
- [x] `./gradlew simulateJava`: robot code must boot with **no
      `IllegalArgumentException: ...cannot require the same subsystems`** in the console.
      Specifically exercise: select each auto in the chooser and enable autonomous in the
      sim GUI — every `Commands.race(...)` in `configureAutoCommand` constructs at bind
      time, but scheduling flushes out runtime conflicts.
- [x] Confirm the second-driver **A** (universal cancel, requires `shooter`) now interrupts
      a running `PrimeAndShoot` in sim (schedule via auto, press A → command's
      `end(interrupted=true)` print appears).

---

## Fix 5 — Vision in autonomous + real filtering [HW-TEST]

**Problem:** (a) vision pose updates are disabled during auto (pure odometry → left/right
shot-power asymmetry); (b) the ambiguity filter rebuilds the target list but keeps the pose
computed from all targets; (c) the rotation gate at 180° never rejects; (d) one "lost robot"
counter is shared by all three cameras.

**Files:** `Vision.java`, `Robot.java`

### Step 5.1 — Per-camera lost counter

- [x] In the `Cameras` enum, add a field `public double longDistancePoseCount = 0;`
- [x] In `filterPose(...)`, the counter logic currently uses the subsystem-level
      `longDistangePoseEstimationCount`. `filterPose` receives only the camera *name* —
      change its signature to take the `Cameras camera` enum instead of `String cameraName`
      (derive `cameraName = camera.name()` inside; update the single call site in
      `updatePoseEstimation`). Then replace every use of the shared counter with
      `camera.longDistancePoseCount`. Delete the now-unused subsystem field.

### Step 5.2 — Make the ambiguity filter reject contaminated frames

- [x] In `filterPose`, find the block that builds `goodTargets` and then constructs
      `var filtered = new EstimatedRobotPose(pose.get().estimatedPose, ...)`.
      Change the policy from "rebuild with good targets" to "reject the frame if any used
      target is bad":

  ```java
  boolean anyBadTarget = pose.get().targetsUsed.stream()
      .anyMatch(t -> t.getPoseAmbiguity() >= 0 && t.getPoseAmbiguity() >= activeThreshold);
  if (anyBadTarget) {
      SmartDashboard.putString(cameraKey + "/Filter Reject Reason",
          "Contains target above ambiguity threshold (" + activeThreshold + ")");
      return Optional.empty();
  }
  var filtered = pose.get();  // frame is clean; use as-is
  ```

  Keep the existing dashboard logging of good/total counts above it. Delete the
  now-dead `goodTargets.isEmpty()` branch and the `new EstimatedRobotPose(...)` rebuild.
- [x] Change `private final double maximumRotationDifferenceDeg = 180;` → `= 35;`.
      (The rotation-vs-odometry gate directly below the ambiguity code now actually works.)

### Step 5.3 — Multi-tag-only mode for autonomous

- [x] Add to `Vision`:

  ```java
  /** When true, only multi-tag pose estimates are accepted (used during auto). */
  private boolean multiTagOnly = false;
  public void setMultiTagOnly(boolean enabled) {
      multiTagOnly = enabled;
      SmartDashboard.putBoolean("Vision/MultiTagOnly", enabled);
  }
  ```

- [x] At the top of `filterPose`, after the empty-check, add:

  ```java
  if (multiTagOnly && pose.get().targetsUsed.size() < 2) {
      SmartDashboard.putString(cameraKey + "/Filter Reject Reason", "MultiTagOnly: single tag");
      return Optional.empty();
  }
  ```

- [x] In `Robot.java`:
      - `autonomousInit()`: add `m_robotContainer.vision.setMultiTagOnly(true);`
      - `autonomousPeriodic()`: replace the commented-out line with a live call:
        `m_robotContainer.vision.updatePoseEstimation(m_robotContainer.drivetrain);`
      - `teleopInit()`: add `m_robotContainer.vision.setMultiTagOnly(false);`
      - `autonomousExit()`: the existing one-shot `updatePoseEstimation` call can stay.

### Step 5.4 — Verify

- [x] `./gradlew build`; `./gradlew simulateJava` — in the sim GUI, run an auto and watch
      `Vision/<cam>/Filtered Pose Available`: single-tag frames must be rejected during
      auto (`Filter Reject Reason` = "MultiTagOnly: single tag") and accepted again in teleop.
- [ ] **[HW-TEST]** On the practice field: run Left and Right shooting autos and compare
      `AutoPower/Distance to Target (m)` at each stop against tape-measure truth. If pose
      is now accurate on both sides, switch the Right-side autos from `PrimeAndShootFixed`
      back to pose-based `PrimeAndShoot` (edit the NamedCommand registrations, one at a
      time, retesting each) — that is the payoff of this fix.
- [ ] If auto paths visibly "jump" when vision corrects mid-path, raise the translation
      stddevs (first elements of the `VecBuilder.fill` per camera) until corrections are
      gentle, or gate updates to when the robot is slow
      (`Math.hypot(speeds.vx, speeds.vy) < 1.0`).

---

## Fix 6 — One-button Aim-and-Shoot supercommand [HW-TEST]

**Problem:** a scored shot needs three inputs across two drivers (driver 1 A = aim,
driver 2 X/B/Y = power, driver 1 LT = feed). Combine into one command with interlocks.
**Depends on:** Fix 2 (`isUpperAtSpeed`), Fix 4 (`IntakeRoller` + requirements discipline).

**Files:** new `src/main/java/frc/robot/commands/shooter/AimAndShoot.java`, `RobotContainer.java`

### Step 6.1 — Create the command

One class, owning drivetrain + shooter + roller, mirroring `TurnToHub`'s heading logic and
`AutoPower`'s power logic (open both files and copy the referenced pieces exactly):

```java
package frc.robot.commands.shooter;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.commands.vision.TagUtil;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.IntakeRoller;
import frc.robot.subsystems.Shooter;

/**
 * Hold-to-score: aims at the hub (driver keeps translation), spins the flywheel from
 * pose distance, and feeds automatically once heading AND flywheel are within tolerance.
 */
public class AimAndShoot extends Command {
    private static final double HEADING_TOL_DEG = 2.0;

    private final CommandSwerveDrivetrain drivetrain;
    private final Shooter shooter;
    private final IntakeRoller roller;
    private final DoubleSupplier velocityX, velocityY;
    private final Supplier<Translation2d> targetSupplier;
    private boolean isBlueAlliance;
    private Translation2d target;

    private final SwerveRequest.FieldCentricFacingAngle drive;

    public AimAndShoot(CommandSwerveDrivetrain drivetrain, Shooter shooter, IntakeRoller roller,
                       DoubleSupplier velocityX, DoubleSupplier velocityY,
                       double maxSpeed) {
        this.drivetrain = drivetrain;
        this.shooter = shooter;
        this.roller = roller;
        this.velocityX = velocityX;
        this.velocityY = velocityY;
        this.targetSupplier = TagUtil::getHubCenterTranslation;

        drive = new SwerveRequest.FieldCentricFacingAngle()
            .withDeadband(maxSpeed * 0.1)
            .withRotationalDeadband(0)
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage)
            .withForwardPerspective(SwerveRequest.ForwardPerspectiveValue.OperatorPerspective);
        drive.HeadingController.setPID(4.0, 0.0, 0.1);   // same as TurnToHub
        drive.HeadingController.enableContinuousInput(-Math.PI, Math.PI);

        addRequirements(drivetrain, shooter, roller);
    }

    @Override
    public void initialize() {
        isBlueAlliance = DriverStation.getAlliance()
            .orElse(DriverStation.Alliance.Blue) == DriverStation.Alliance.Blue;
        target = targetSupplier.get();
        SmartDashboard.putBoolean("AimAndShoot/Enabled", true);
    }

    @Override
    public void execute() {
        Pose2d pose = drivetrain.getPose();

        // --- aim (same math + red-alliance offset as TurnToHub) ---
        double dx = target.getX() - pose.getX();
        double dy = target.getY() - pose.getY();
        Rotation2d targetHeading = new Rotation2d(Math.atan2(dy, dx));
        if (!isBlueAlliance) targetHeading = targetHeading.plus(Rotation2d.kPi);
        drivetrain.setControl(
            drive.withVelocityX(velocityX.getAsDouble())
                 .withVelocityY(velocityY.getAsDouble())
                 .withTargetDirection(targetHeading));

        // --- power ---
        double distance = pose.getTranslation().getDistance(target);
        shooter.autoPower(distance);

        // --- feed gate ---
        double headingErrDeg = Math.abs(
            targetHeading.minus(pose.getRotation()).getDegrees());
        boolean aimed = headingErrDeg < HEADING_TOL_DEG;
        boolean ready = aimed && shooter.isUpperAtSpeed();
        SmartDashboard.putNumber("AimAndShoot/Heading Error (deg)", headingErrDeg);
        SmartDashboard.putBoolean("AimAndShoot/Ready", ready);
        if (ready) {
            shooter.setLowerPower(80);
            roller.rollerIn(70);
        } else {
            shooter.stopLower();
            roller.stopRoller();
        }
    }

    @Override
    public void end(boolean interrupted) {
        shooter.stopUpper();
        shooter.stopLower();
        roller.stopRoller();
        SmartDashboard.putBoolean("AimAndShoot/Enabled", false);
        SmartDashboard.putBoolean("AimAndShoot/Ready", false);
    }

    @Override
    public boolean isFinished() { return false; }   // hold-to-run
}
```

⚠️ Heading-error caveat: on red alliance, `targetHeading` has the +180° operator-perspective
offset while `pose.getRotation()` is field-frame — verify on-robot which frame
`getState().Pose` heading is in for red before trusting `headingErrDeg`; if the error reads
~180° when visually aimed, compute the error against the un-offset field heading instead
(keep a second local `fieldHeading` without the `plus(kPi)` for the error calculation only).
`TurnToHub` publishes the same style of error today (`TurnToHub/Heading Error (deg)`) —
compare against it on red.

### Step 6.2 — Bind it

- [x] In `RobotContainer.configureBindings()`, replace the `firstDriver.a().whileTrue(new
      TurnToHub(...))` binding with:

  ```java
  firstDriver.a().whileTrue(new AimAndShoot(drivetrain, shooter, intakeRoller,
      () -> -firstDriver.getLeftY() * MaxSpeed,
      () -> -firstDriver.getLeftX() * MaxSpeed,
      MaxSpeed));
  ```

  Keep `TurnToHub` and the LT feed binding intact as the fallback path — do not delete them.
- [x] Note in the commit message that driver 2's X/B fixed-power modes remain untouched as
      the manual fallback.

### Step 6.3 — Verify

- [x] `./gradlew build`; sim boot clean (requirement conflicts would throw here — `AimAndShoot`
      requires `shooter`, and driver 2's Y (`AutoPower`) also requires `shooter`; that is
      *fine* because they are separate bindings, not one composition — last-scheduled wins).
- [ ] **[HW-TEST]**: from three field positions, hold A with balls loaded — robot must snap
      heading, spin up, and volley without any second-driver input. Confirm A on driver 2
      still cancels everything (it requires `shooter`, so it interrupts `AimAndShoot`; the
      command's `end()` then stops the drivetrain requests naturally on unbind).

---

## Fix 7 — Beam-break sensing + shoot-until-empty [BLOCKED ON HARDWARE]

**Precondition:** electrical must mount a beam-break sensor in the feeder path and give you
its DIO port number. **Until then, implement behind a feature flag** so the code merges
safely and activates by flipping one constant.

**Files:** `Constants.java`, `Shooter.java` (or the feeder-owning subsystem),
`PrimeAndShoot.java`, `PrimeAndShootFixed.java`, `AimAndShoot.java`

### Steps

- [x] `Constants.java` — add:

  ```java
  public static class Sensors {
      /** DIO port of the feeder beam break. Set to -1 if not installed. */
      public static final int FeederBeamBreakDIO = -1;
  }
  ```

- [x] In `Shooter` (the feeder lives there): add a `DigitalInput` created only when the
      port is `>= 0`; expose:

  ```java
  /** True when a ball blocks the feeder beam break. Returns false if no sensor. */
  public boolean feederHasBall() {
      return beamBreak != null && !beamBreak.get();   // beam breaks read LOW when blocked; verify polarity on-robot
  }
  public boolean hasBallSensor() { return beamBreak != null; }
  ```

      Publish `Shooter/Feeder Has Ball` in `periodic()`.
- [x] Shot counting: in `periodic()`, detect falling edges of `feederHasBall()` while the
      feeder is commanded, increment `Shooter/Balls Shot` on the dashboard, and expose
      `getTimeSinceLastBallSeconds()` (a `Timer` restarted on every edge/presence).
- [x] Shoot-until-empty: in `PrimeAndShoot`/`PrimeAndShootFixed`/`AimAndShoot` `isFinished()`
      (for the two auto commands; `AimAndShoot` stays hold-to-run), add an early-exit:

  ```java
  // Early exit once feeding has begun and no ball has been seen for 0.5 s
  if (shooter.hasBallSensor()
      && timer.get() > primeTime + 0.5
      && shooter.getTimeSinceLastBallSeconds() > 0.5) {
      return true;
  }
  ```

      The existing `primeTime + shootTime` timeout remains as the fallback — with the sensor
      installed, `shootTime` becomes a ceiling instead of the actual duration.
- [ ] Verify build + sim (flag off = behavior identical). Once hardware exists: set the DIO
      port, verify polarity, then **[HW-TEST]** a 3-ball auto — it should end early and move on.

---

## Fix 8 — Dashboard-tunable shot constants [SIM-OK]

**Problem:** shot powers are hard-coded across `RobotContainer` (55/60/65, inline 54) and
command bodies (80/90 feeder). Pit retunes require redeploys.

**Approach:** WPILib `Preferences` — persisted on the roboRIO, editable live from
Shuffleboard/Elastic's NetworkTables view under `Preferences/`, read at command start.

### Steps

- [x] Create `src/main/java/frc/robot/util/TunableShots.java`:

  ```java
  package frc.robot.util;

  import edu.wpi.first.wpilibj.Preferences;

  /** Live-tunable shot values. Edit under NetworkTables Preferences/ — persists on the RIO. */
  public final class TunableShots {
      private TunableShots() {}

      static {
          Preferences.initDouble("Shots/AutonomousRPS", 55);
          Preferences.initDouble("Shots/TrenchRPS", 60);
          Preferences.initDouble("Shots/SwipeRPS", 65);
          Preferences.initDouble("Shots/CenterRPS", 54);
          Preferences.initDouble("Shots/TeleopScoreRPS", 50);
          Preferences.initDouble("Shots/TeleopPassRPS", 75);
          Preferences.initDouble("Shots/FeederRPS", 80);
      }

      public static double autonomous() { return Preferences.getDouble("Shots/AutonomousRPS", 55); }
      public static double trench()     { return Preferences.getDouble("Shots/TrenchRPS", 60); }
      public static double swipe()      { return Preferences.getDouble("Shots/SwipeRPS", 65); }
      public static double center()     { return Preferences.getDouble("Shots/CenterRPS", 54); }
      public static double teleopScore(){ return Preferences.getDouble("Shots/TeleopScoreRPS", 50); }
      public static double teleopPass() { return Preferences.getDouble("Shots/TeleopPassRPS", 75); }
      public static double feeder()     { return Preferences.getDouble("Shots/FeederRPS", 80); }
  }
  ```

- [x] **Read-at-start rule:** commands must read the value in `initialize()` (or in a
      `Supplier` evaluated at schedule time), never once at construction — NamedCommands are
      constructed at boot and would freeze the value. Concretely:
      - `PrimeAndShootFixed`: change the registrations in `configureAutoCommand` to pass a
        `DoubleSupplier` (add a supplier-based constructor; resolve it in `initialize()`),
        e.g. `new PrimeAndShootFixed(shooter, intakeRoller, TunableShots::autonomous, 1, 4)`.
      - Feeder RPS in `PrimeAndShoot*`/`AimAndShoot`/the LT binding: replace literal
        `80`/`90` with `TunableShots.feeder()` read in `execute()` (cheap NT read; fine).
      - Driver 2 X/B bindings: replace `50`/`75` with `TunableShots.teleopScore()` /
        `teleopPass()` inside the existing `runOnce` lambdas (lambdas run at press time —
        already correct).
- [x] Delete the now-unused fields `autonomousPower`, `trenchPower`, `swipePower` from
      `RobotContainer` **after** every use is migrated (`grep -n "Power" RobotContainer.java`).
- [x] Verify: `./gradlew simulateJava` → change `Preferences/Shots/TeleopScoreRPS` in the
      sim NT viewer → press X → `Shooter/Setpoint (rps)` reflects the new value without redeploy.

---

## Fix 9 — ShotCalculator (shoot-on-the-move) integration [HW-TEST, stretch goal]

**Do not start until Fixes 1–6 are merged and validated on the robot.** This is the highest
ceiling and the highest risk; keep it on a separate branch until proven.

**Files:** `frc/firecontrol/*` (existing), new command, `Shooter.java`, `RobotContainer.java`

### Phase 9a — Build a trustworthy LUT

- [ ] Read `frc/firecontrol/GenerateLookUpTable.java` and `ProjectileSimulator.java` — the
      generator runs offline (it has a `main`-style entry). Configure it with the robot's
      real launch height/angle and wheel-speed→exit-velocity ratio, generate a
      distance→(RPM, TOF) table.
- [ ] **Empirically verify** at ≥4 distances on the practice field: command the LUT's RPM at
      a measured distance and record make/miss. Adjust the simulator's exit-velocity
      coefficient until LUT RPM matches the proven `10.818*ln(d)+38.335` curve within ~5%
      at the distances where the log-fit is known-good. Store the final table as a constant
      array in a new file `frc/firecontrol/ShooterLUT.java` (no runtime generation on the RIO).

### Phase 9b — Wire the solver

- [ ] Instantiate `ShotCalculator` in `RobotContainer` per the usage javadoc at the top of
      `ShotCalculator.java` (measure `launcherOffsetX/Y` from CAD; load every reachable LUT
      entry via `loadLUTEntry`).
- [ ] Create `AimAndShootMoving` as a **copy of `AimAndShoot`** (Fix 6) with the aim/power
      section replaced: build `ShotCalculator.ShotInputs` from
      `drivetrain.getState().Pose`, field/robot velocities (`getState().Speeds` — convert to
      field frame for the field-velocity argument), hub center from `TagUtil`, and call
      `calc.calculate(inputs)`. When `result.isValid() && result.confidence() > 50`, use
      `result.rpm()` for `setUpperPower` (convert RPM→RPS: divide by 60 — **check the LUT's
      unit convention first**, `ShotCalculator` speaks RPM, `Shooter` speaks RPS) and
      `result.driveAngle()` for `withTargetDirection`. When invalid/low-confidence, fall
      back to the stationary `AimAndShoot` behavior.
- [ ] Bind to an unused button (suggest `firstDriver.povDown()`) — do not replace the
      stationary `AimAndShoot` until drivers prefer it.

### Phase 9c — Validate

- [x] Unit-test the pure math first (this package has no WPILib hardware deps): create
      `src/test/java/frc/firecontrol/ShotCalculatorTest.java` asserting (a) a stationary
      robot's solution matches the raw LUT entry, (b) a robot strafing left aims right of
      the hub, (c) convergence within 5 iterations across the LUT's distance range. Run
      with `./gradlew test`.
- [ ] **[HW-TEST]** Rolling shots at slow speed (~1 m/s) first, then game speed. Log
      commanded RPM/heading vs make rate via SignalLogger for tuning.

---

## Fix 10 — Hub-active tracker + driver rumble cue [SIM-OK; rumble is HW-nice-to-have]

**Independent of Fixes 1–9 — can be done at any time.** Source analysis: `FRC3566Design.md` §11.3.

**Problem:** in 2026 REBUILT, during Shifts 1–4 only one alliance's HUB is active at a
time — fuel shot into an inactive hub is **wasted**. Which hub is inactive first is decided
by who scored more fuel in AUTO, and FMS tells robot code the answer:
`DriverStation.getGameSpecificMessage()` returns `"B"` or `"R"` at teleop start (the
alliance that won AUTO; that alliance's hub is inactive for Shift 1, then it alternates
every shift; both hubs are active during the Transition shift and Endgame).
`Robot.setTeleopShifts()` already computes shift names but **not** hub state — drivers
must remember the alternation themselves.

**Files:** `Robot.java`, `RobotContainer.java`

### Steps

- [x] In `RobotContainer`, add a rumble passthrough (the controllers are private fields —
      search for `firstDriver`):

  ```java
  /** Rumble both driver-1 grips; value 0..1, 0 stops. Legal robot→driver channel (FMS/HID). */
  public void setDriverRumble(double value) {
      firstDriver.getHID().setRumble(edu.wpi.first.wpilibj.GenericHID.RumbleType.kBothRumble, value);
  }
  ```

- [x] In `Robot.java`, add fields and a `setHubStatus()` method (call it from
      `teleopPeriodic()` right next to the existing `setTeleopShifts()` call):

  ```java
  private boolean lastHubActive = true;
  private double rumbleEndTime = 0;

  /** Publishes whether OUR hub is active this shift. GSM ("B"/"R") = alliance that won
   *  AUTO; their hub is INACTIVE for Shift 1, alternating each shift. Both hubs active
   *  in Transition and Endgame. */
  public void setHubStatus() {
      String gsm = DriverStation.getGameSpecificMessage();
      var alliance = DriverStation.getAlliance();
      double t = DriverStation.getMatchTime();

      boolean ourHubActive = true; // default: transition, endgame, or unknown
      boolean known = (gsm.equals("B") || gsm.equals("R")) && alliance.isPresent() && t >= 0;
      if (known && t <= 130 && t > 30) {
          int shift = (t > 105) ? 1 : (t > 80) ? 2 : (t > 55) ? 3 : 4;
          boolean weWonAuto =
              (alliance.get() == DriverStation.Alliance.Blue) == gsm.equals("B");
          // auto winner sits out odd shifts (1,3); auto loser sits out even shifts (2,4)
          ourHubActive = !(weWonAuto == (shift % 2 == 1));
      }

      SmartDashboard.putBoolean("Teleop/Our Hub Active", ourHubActive);
      SmartDashboard.putString("Teleop/Strategy", ourHubActive ? "SHOOT" : "STOCKPILE / PASS");

      // 0.3 s rumble pulse on every hub-state flip
      double now = Timer.getFPGATimestamp();
      if (ourHubActive != lastHubActive) {
          rumbleEndTime = now + 0.3;
          lastHubActive = ourHubActive;
      }
      m_robotContainer.setDriverRumble(now < rumbleEndTime ? 1.0 : 0.0);
  }
  ```

- [x] **Gotchas for whoever implements this:**
      - `getMatchTime()` returns **-1** with no FMS/practice-mode DS attached — the `t >= 0`
        guard above keeps hub state defaulting to *active* in the shop. Never use this
        value for control decisions, display/strategy only.
      - `getGameSpecificMessage()` is `""` during AUTO and until FMS sends the byte — same
        default-active path.
      - Do **not** gate the shooter on `ourHubActive` in code — referees/HUB lights are
        ground truth; this is a driver cue, not an interlock.
- [x] Verify in sim: `./gradlew simulateJava` → sim GUI **DS → Game Data** field, type `B`,
      set alliance Blue, enable Teleop with the sim match timer running → confirm
      `Teleop/Our Hub Active` flips at 105/80/55/30 s and is `false` during Shift 1
      (Blue won auto → Blue inactive first).
- [ ] **[Non-code, pit checklist]** R704 bandwidth audit: with all three PhotonVision
      cameras (RAY/DINGYI/LEO) connected, open each camera's PhotonVision UI and cap the
      dashboard **stream** resolution/FPS so combined radio traffic stays well under
      **7.0 Mbps** (check live usage on the FMS/DS bandwidth graph at an event or with
      the radio's status page). Detection resolution is unaffected — only the MJPEG
      stream settings matter.

---

## Second-pass fixes (added 2026-12-19, see `FRC3566Design.md` §7.7)

Found in a second review against `f617070`. Independent of Fixes 1–10 and can be done
first; 11 and 12 are small, high-impact, and recommended **before** Fix 1.

## Fix 11 — Stop re-fusing stale vision poses [SIM-OK + HW-TEST]

**Problem:** `Vision.Cameras.getEstimatedGlobalPose()` returns the cached
`estimatedRobotPose` when there are no unread results, so the same old measurement is
added to the Kalman filter every loop. Inside `updateEstimatedGlobalPose`, a trailing result
with no estimate overwrites an earlier valid one.

**File:** `src/main/java/frc/robot/subsystems/Vision.java`

- [x] In `getEstimatedGlobalPose(...)`, reset `estimatedRobotPose = Optional.empty()` before
      reading unread results, so a loop with no new frames produces no measurement.
- [x] In `updateEstimatedGlobalPose(...)`, keep the **latest non-empty** estimate across the
      result batch (and compute std devs for that one), instead of the last result's output.
- [x] Verify (sim): with `simulateJava`, drive in view of tags, then remove a camera from the
      `VisionSystemSim` / stop updating it → `Vision/<CAM>/Pose Estimation Available` goes
      false and the pose no longer gets pulled.
- [ ] Verify (HW): unplug one camera mid-teleop while driving → pose stays smooth on odometry
      + remaining cameras.

## Fix 12 — `HeadToAngle` red-alliance translation inversion [SIM-OK + HW-TEST]

**Problem:** request uses `ForwardPerspectiveValue.BlueAlliance` but stick inputs are
operator-perspective. On red, translation is reversed while RT / Y / X is held.

**File:** `src/main/java/frc/robot/commands/vision/HeadToAngle.java`

- [x] Switch to `ForwardPerspectiveValue.OperatorPerspective` (matches the default drive and
      `TurnToHub`).
- [x] In `OperatorPerspective`, `TargetDirection` is relative to the operator's forward, so the
      `+180` for red must be removed: target = `degree` for both alliances. Compute
      `isFinished` against the field-frame heading (`degree` + operator forward).
- [x] Verify (sim): set alliance Red in the sim DS, hold RT and push stick forward → robot moves
      away from the red driver station while rotating to the same field-relative heading as
      on blue mirrored.

## Fix 13 — `DriveToPoseNew` must require the drivetrain [SIM-OK + HW-TEST]

**Problem:** inner pathfinding command is driven manually and never scheduled; the outer
command has no requirements, so the default drive command (and `TurnToHub`) run alongside it.

- [x] Replace the class body (or the bindings) with
      `Commands.defer(() -> AutoBuilder.pathfindToPose(target.get(), CONSTRAINTS, 0.0), Set.of(drivetrain))`
      and keep the dashboard/`vision` side effects via `.beforeStarting/.finallyDo`.
- [x] Update the 4 bindings in `RobotContainer` (LB/RB/POV-L/POV-R) to pass `drivetrain`.
- [x] Verify: while holding LB, `Scheduler` widget shows the drivetrain default command
      **not** running; pressing A during pathfind interrupts it cleanly.

## Fix 14 — Use PathPlanner feedforwards [HW-TEST]

**Problem:** `CommandSwerveDrivetrain.configureAuto` discards `feedforwards`; `ApplyRobotSpeeds`
runs open-loop with no wheel-force feedforward.

- [x] Use CTRE's template: `ApplyRobotSpeeds().withSpeeds(speeds)
      .withWheelForceFeedforwardsX(ff.robotRelativeForcesXNewtons())
      .withWheelForceFeedforwardsY(ff.robotRelativeForcesYNewtons())`, with
      `DriveRequestType.Velocity`.
- [x] Keep `driveRobotRelative/stop` (used by `Shuffle`) on a separate request object.
- [ ] Verify: log PathPlanner target vs actual pose on each auto; end-of-path error should
      drop; re-check PID (5/0/0) afterwards.

## Fix 15 — `HeadToAngle` settles short and never finishes [SIM-OK + HW-TEST]

**Problem (found by the Fix 12 sim validation; pre-existing):** with
`DriveRequestType.OpenLoopVoltage` and heading P = 2, the open-loop wheel voltage near the
target (~11.7 V per rad of heading error, from 0.486 m module radius and 12 V ↔ 3.79 m/s) drops
below drive static friction (~0.2 V; SysId kS is also 0.2 V) at ~3.7°. The robot stalls a few
degrees short, never reaches the 1.5° `isFinished` tolerance, and the command keeps running
while RT / Y / X is held.

**File:** `src/main/java/frc/robot/commands/vision/HeadToAngle.java`

- [x] Switch the request to `DriveRequestType.Velocity` so the drive closed loop applies kS
      (`TunerConstants.driveGains`) and small rotation commands still beat friction.
- [x] Keep heading P = 2 (P = 4 measured as an optional speed-up, not applied — see log).
- [x] Verify (sim): opt-in test check `F15` — heading within 1.5° and command finished, red and blue.
- [ ] Verify (HW): hold RT/Y/X from a ~90° offset → robot settles and stick driving resumes;
      watch for chatter around the target (kS dither) and for any change in translation feel
      while the button is held (translation is now closed-loop during the command).

---

## Completion checklist

| Fix | Description | Status |
|-----|-------------|--------|
| 1 | Motor configs applied in code | ◐ code done behind `ApplyCodeConfigs=false`; flash snapshot + HW test pending |
| 2 | Real velocity + at-speed feed gate | ◐ sim ✔, HW tuning pending |
| 3 | AutoPrime spins flywheel; dup registration removed | ◐ sim ✔, HW timing test pending |
| 4 | IntakeArm/IntakeRoller split + requirements | ◐ sim ✔, HW sanity pending |
| 5 | Vision in auto + real filters | ◐ sim ✔ (ambiguity rule revised), HW test pending |
| 6 | AimAndShoot supercommand | ◐ sim ✔, HW test pending |
| 7 | Beam break (flagged, HW-blocked) | ◐ code + sim ✔ behind DIO −1; needs sensor + HW test |
| 8 | Tunable shot constants | ◐ sim ✔, verify Preferences on RIO |
| 9 | Shoot-on-the-move (stretch) | ◐ 9c unit tests ✔; 9a/9b wait for Fixes 1–6 on robot |
| 10 | Hub-active tracker + rumble cue + bandwidth audit | ◐ code + sim ✔; bandwidth audit (pit) pending |
| 11 | Stop re-fusing stale vision poses | ◐ sim ✔, HW test pending |
| 12 | HeadToAngle red-alliance translation | ◐ sim ✔, HW test pending |
| 13 | DriveToPoseNew requires drivetrain | ◐ sim ✔, HW test pending |
| 14 | PathPlanner feedforwards | ◐ sim neutral, HW test decides |
| 15 | HeadToAngle settle shortfall | ◐ sim ✔, HW test pending |

**Final regression pass after all merged:** `./gradlew build && ./gradlew test`, sim-boot
every auto in the chooser without exceptions, then a full field run: every driver-2 binding,
every driver-1 binding, one full auto per starting position.

---

## Bug-fix status log

Running record of every fix attempt: what changed, how it was verified, and what is still
open. Newest entry first. Status key: ☐ not started · ◐ code done, validation pending ·
☑ validated on robot · ✖ reverted. "boot ✔" = `simulateJava` starts with no exceptions
from robot code; it does not exercise the behavior.

### Status summary

| Fix | Bug | Status | Code | Build | Sim | Robot |
|-----|-----|--------|------|-------|-----|-------|
| 11 | Stale vision poses re-fused every loop | ◐ | ✔ 2026-12-19 | ✔ | ✔ A/B | ☐ |
| 12 | `HeadToAngle` red-alliance translation inverted | ◐ | ✔ 2026-12-19 | ✔ | ✔ A/B | ☐ |
| 13 | `DriveToPoseNew` doesn't require drivetrain | ◐ | ✔ 2026-12-19 | ✔ | ✔ A/B | ☐ |
| 14 | PathPlanner feedforwards discarded | ◐ | ✔ 2026-12-19 | ✔ | ~ neutral | ☐ |
| 15 | `HeadToAngle` stalls short, never finishes | ◐ | ✔ 2026-12-19 | ✔ | ✔ A/B | ☐ |
| — | `Rotation2d` zero error from 4 `.path` files | ☑ | ✔ 2026-12-19 | ✔ | boot ✔ (no errors) | n/a |
| 3 | `AutoPrime` never spins the flywheel; duplicate `SwipePrimeAndShoot` | ◐ | ✔ 2026-12-19 | ✔ | ✔ A/B | ☐ |
| 4 | `Intake` split into `IntakeArm`/`IntakeRoller` + requirements | ◐ | ✔ 2026-12-19 | ✔ | ✔ A/B | ☐ |
| 8 | Shot speeds hard-coded (now `Preferences/Shots/*`) | ◐ | ✔ 2026-12-19 | ✔ | ✔ A/B | ☐ |
| — | **NEW:** LeftNeutral/RightNeutral autos cancelled by `TrigArmDown` (0.07 s) and `TrigPrimeAndShoot` (5.5) markers | ⏸ **deferred** — team + mentor to choose an option (see 2026-12-20 entry) | — | — | reproduced | ☐ |
| — | **NEW:** 4 autos run past 15 s in sim | ☐ open — review paths | — | — | reproduced | ☐ |
| 10 | No hub-active cue for drivers (hub alternation) | ◐ | ✔ 2026-12-20 | ✔ | ✔ | ☐ |
| 2 | Fake flywheel velocity (duty × 100); timer-only feeding | ◐ | ✔ 2026-12-20 | ✔ | ✔ | ☐ |
| 1 | Motor configs never applied from code | ◐ gated off | ✔ 2026-12-20 | ✔ | ✔ boot (flag on & off) | ☐ needs flash snapshot |
| 5 | No vision in auto; filters that never reject | ◐ | ✔ 2026-12-20 | ✔ | ✔ A/B | ☐ |
| 6 | Shot needs 3 inputs across 2 drivers | ◐ | ✔ 2026-12-20 | ✔ | ✔ | ☐ |
| 7 | No ball sensing; fixed shoot durations | ◐ gated (DIO −1) | ✔ 2026-12-20 | ✔ | ✔ (fake sensor) | ☐ needs sensor |
| 9 | Shoot-on-the-move solver untested | ◐ 9c only | ✔ tests 2026-12-20 | ✔ | n/a (unit) | ☐ 9a/9b later |

### 2026-12-20 — No-robot pass: tunable gates (Fixes 2/6), Fix 7, Fix 9 tests, test-day prep

Work that doesn't need the robot. Uncommitted at the time of writing. `./gradlew build` passes.
New unit tests: `BallCounterTest` and `ShotCalculatorTest`. The full opt-in sim suite passes
(6 classes, 36 checks) with only the known Neutral-auto issue reported.

**Dashboard settings for Fixes 2 and 6.** The gate tolerances moved from code constants to
`TunableShots` Preferences. They are read live every loop, so they apply without a redeploy.

| Preference | Default | Used by |
|---|---|---|
| `Shots/AtSpeedTolFloorRPS` | 2.0 | `Shooter.isUpperAtSpeed()` (LT feed, PrimeAndShoot*, AimAndShoot) |
| `Shots/AtSpeedTolFraction` | 0.05 | same |
| `Shots/AimStartTolDeg` | 2.0 | AimAndShoot: start feeding below this heading error |
| `Shots/AimHoldTolDeg` | 3.0 | AimAndShoot: keep feeding below this (hysteresis) |

`Shooter.AT_SPEED_TOLERANCE_*` and `AimAndShoot.FEED_*_TOL_DEG` were removed.
Sim: with a floor of 100, "at speed" reads true at once; with an aim start tolerance of 0,
AimAndShoot never feeds.

**Fix 7: beam break + shoot-until-empty (behind `Constants.Sensors.FeederBeamBreakDIO = -1`).**
- `Constants.Sensors`: `FeederBeamBreakDIO`, `FeederBeamBreakBlockedIsLow` (true; verify on
  the robot), `ShootUntilEmptyTimeoutS` (0.5).
- `Shooter(int beamBreakDio)`. The no-arg constructor uses the constant; the port parameter
  lets sim tests attach a fake sensor.
  - Exposes `feederHasBall()`, `hasBallSensor()`, `getBallsShot()` and
    `getTimeSinceLastBallSeconds()`.
  - Publishes `Shooter/Has Ball Sensor`, `Feeder Has Ball` and `Balls Shot`.
- Pure logic lives in `util/BallCounter` (unit-tested).
- `PrimeAndShoot`/`PrimeAndShootFixed.isFinished()` end early once the feeder has run and no
  ball has been seen for 0.5 s. `primeTime + shootTime` stays as the ceiling. AimAndShoot stays
  hold-to-run.
- **Two departures from the plan, both found in sim:**
  1. The early exit counts from when the feeder **first actually ran**, not from
     `primeTime + 0.5`. With the Fix 2 gate, feeding can start as late as 2 × primeTime, so
     the plan's version could end the command before a single ball was fed.
  2. A ball leaving the beam counts as a shot if the feeder ran within the last **0.25 s**,
     not only while it is commanded. Otherwise a ball that coasts out just after the at-speed
     gate pauses the feeder would be missed.
- New `SimBeamBreakTest` (fake sensor on DIO 5, 3 balls that move only while the feeder runs):
  - `PrimeAndShootFixed(55 rps, prime 1, shoot 10)` ended at **2.67 s** and counted 3 balls.
  - Without a sensor, `(prime 1, shoot 2)` ran 3.02 s, i.e. unchanged.
- Still open: the sensor hardware, the DIO port, a polarity check, and the 3-ball HW-TEST.

**Fix 9, Phase 9c only.** New `src/test/java/frc/firecontrol/ShotCalculatorTest`, a pure-math
test on a synthetic LUT. It checks that:
- a stationary shot matches the raw LUT (0 iterations, straight aim);
- strafing left aims right, and the result is mirror-symmetric;
- driving toward the hub lowers RPM;
- the solver converges in 1–5 iterations from a cold start across 1–4.5 m and 7 velocity
  vectors;
- shots out of range, too fast, or from behind the hub are rejected.

All pass. Phases 9a (real LUT from field data) and 9b (wiring, `AimAndShootMoving`) wait until
Fixes 1–6 are validated on the robot, as the plan requires.

**Test-day prep:**
- **Fix 1:**
  - New `docs/motor-flash-snapshot-TEMPLATE.md`: every setting per device, with the current code
    value next to it, plus an arm-travel check and blocks for the raw JSON exports.
  - Per-motor inversion constants `Constants.Motors.*Inverted` (placeholders).
  - New safety lock `Constants.Motors.InversionFromSnapshot = false`:
    `PhoenixUtil.codeConfigsEnabled()` refuses to apply configs, and reports a DS error, until
    the inversion values come from the snapshot, even if `ApplyCodeConfigs` is true.
  - Shooter, IntakeRoller and IntakeArm apply per-motor inversion through it.
- **Fix 5:**
  - New `util/ShotLog`. PrimeAndShoot/PrimeAndShootFixed record the pose and the distance to
    the hub front-center tag at every shot start, in `ShotLog/Entries`, `ShotLog/Last`,
    `ShotLog/Last Distance (m)` and the .hoot log. The log is cleared at each auto start.
    This gives the tape-measure comparison its numbers.
  - Vision tuning Preferences, both no-ops by default:
    - `Vision/TranslationStdDevScale` (1.0) multiplies the vision x/y std devs;
    - `Vision/MaxSpeedForUpdateMps` (0 = off) rejects vision while the robot moves faster than
      the limit.
  - Sim: with a 0.05 m/s limit, driving produced "Moving too fast" rejections.
- **Test isolation:** the sim persists Preferences in `networktables.json`. An interrupted run
  leaked `AimStartTolDeg = 0` into the next one and failed F6. `SimHarness` now resets every
  tunable to its code default at boot; verified by deliberately corrupting the file and
  re-running.
- **The same applies on the robot:** Preferences survive reboots on the roboRIO.
  `testCheckListStMarksRobotic.md` now checks them at the start of the session and records the
  final tuned values, to be copied back into the code defaults.

> **Note (saved settings on the robot):** dashboard settings (WPILib Preferences) are saved on
> the roboRIO and survive reboots and redeploys. A value changed during testing stays until
> someone changes it back. On the robot, the checklist now has you check the settings at the
> start of the session and write down final values so they can be copied into the code
> defaults. See `testCheckListStMarksRobotic.md` §2 for the start-of-session table and §6 for
> the final-values table.

- `testCheckListStMarksRobotic.md` also gained: the tolerance settings in §3.1/§3.2, the ShotLog
  and vision settings in §3.5, the Fix 1 template and safety-lock steps in §5, and a
  `Has Ball Sensor` = false check.

### 2026-12-20 — Fixes 10, 2, 1, 5 & 6 (code side)

#### Departures from the original plan (summary)

The detailed reasons and measurements are in the per-fix notes below.

| Fix | Plan said | Implemented instead | Why |
|---|---|---|---|
| 5 | Reject a frame if **any** used target is above the ambiguity threshold | Single-tag solve: reject if its **best** target is ≥ 0.15. Multi-tag solve: reject only if **every** target is ≥ 0.25 (the pre-fix behavior). The misleading `EstimatedRobotPose` rebuild is removed. | In sim the plan's rule rejected almost every frame, even in teleop. Multi-tag frames see 4–11 tags and nearly always include one above 0.25. Per-tag ambiguity measures single-tag flip risk, which a multi-tag solve doesn't have. |
| 5 | Multi-tag-only = `targetsUsed.size() >= 2` | Multi-tag-only = `strategy == MULTI_TAG_PNP_ON_COPROCESSOR` | With several tags visible, the estimator can still fall back to a single-tag (`LOWEST_AMBIGUITY`) solve, so a tag count would let single-tag poses through. |
| 2 | Fallback: feed anyway once `timer > 2 × primeTime` | `FeedGate`: never before 0.5 × prime; feed while at speed; if never at speed, fall back after 2 × prime; once it has been at speed, fall back after 0.5 s out of tolerance | The plan's fallback becomes permanently true after 2 s, which turns off the between-ball pause (the main accuracy gain) for the rest of the shot. |
| 6 | Red alliance: target heading `+180°`; error = target − pose; `OpenLoopVoltage`; power and aim both from the hub center | Operator-relative target via `getOperatorForwardDirection()`, with the error in the field frame; `DriveRequestType.Velocity`; power from the hub **front-center tag**, aim at the hub center; 2°/3° feed hysteresis | The plan's error read about 180° on red (Fix 12 caveat). Open-loop control stalls 2–4° short, right at the 2° gate (Fix 15). `getAutoPower` was fitted to the front-center-tag distance. Hysteresis prevents feeder chatter at the edge. |
| 1 | Snapshot the flash, reconcile, then enable the applies | Code written, but every `apply()` is behind `Constants.Motors.ApplyCodeConfigs = false` | Step 1.1 needs the robot. The plan says to keep the applies disabled until the snapshot exists. The code configs don't yet include motor inversion. |

#### Things to know

- **Fix 1 is OFF on purpose.** Do not set `ApplyCodeConfigs = true` until the Tuner X
  snapshot is reconciled, including **inversion** for the shooter, indexer and roller.
  Otherwise those motors reset to the default direction.
- **Fix 5 rotation gate (35°):** if odometry heading is more than 35° wrong, all vision
  corrections are rejected, translation included. This happens when teleop is enabled without
  running auto and without `seedFieldCentric` facing downfield. Make sure the heading is right
  at the start of practice sessions.
- **Fix 5 in auto:** only multi-tag solves are accepted. Cameras that see one tag (e.g. LEFT at
  many poses) contribute nothing during auto. That is intended.
- **Fix 2 sim timings are indicative only.** `Shooter.simulationPeriodic()` is a stand-in model
  (first-order, tau 0.3 s, 12 % dip per simulated ball), not tuned physics. If the real feeder
  chatters, widen `Shooter.AT_SPEED_TOLERANCE_FLOOR_RPS` from 2.0 to 3.0.
- **Driver controls changed:**
  - **Driver-1 A** is now `AimAndShoot` (hold to aim, spin up and auto-feed). `TurnToHub` is
    kept as a commented-out alternative binding.
  - **Driver-1 LT** now feeds only when the flywheel is at speed (before: duty cycle > 10 %).
  - Driver-2 X/B/Y remain the manual power fallback.
- **Fix 10** is a driver cue only. Referees and HUB lights are ground truth. With no FMS data
  (shop, matchTime −1) the hub always reads *active*.


Implemented in the order the user asked for: 10, 2, 1, 5, 6. All uncommitted on `dcmp-beta-ma`.
`./gradlew build` passes, with new unit tests `HubShiftTest` and `FeedGateTest`. The full
opt-in sim suite `./gradlew test -PsimTests` passes (4 classes, ~4.4 min), with only the
known Neutral-auto issue reported.

**Fix 10: hub-active tracker + rumble.**
- `frc.robot.util.HubShift.isOurHubActive(gsm, alliance, matchTime)` is a pure function, so
  it can be unit-tested.
- `Robot.setHubStatus()` runs in `teleopInit`/`teleopPeriodic`. It publishes
  `Teleop/Our Hub Active` and `Teleop/Strategy` ("SHOOT" or "STOCKPILE / PASS"), and pulses
  driver-1 rumble for 0.3 s on every flip. The rumble is turned off in `teleopExit` and
  `disabledInit`.
- `RobotContainer.setDriverRumble()` is the passthrough.
- Unknown data (no game message, no alliance, matchTime −1) defaults to *active*.
- It is a display cue only; it is not an interlock.
- Sim, with Blue winning auto:

  | Period | Transition | Shift 1 | Shift 2 | Endgame | Red, Shift 1 | No data |
  |---|---|---|---|---|---|---|
  | Our hub active | yes | no | yes | yes | yes | yes |

  Rumble read 1.0 at the flip, 0 half a second later, and 1.0 again at the next flip.
- Still open: the R704 bandwidth audit, a non-code pit task.

**Fix 2: real flywheel velocity + at-speed feed gate.**
- `Shooter` changes:
  - tracks `upperSetpointRps`;
  - `getUpperVelocity()` now returns `ShooterRight.getVelocity()` (it was `ShooterLeft.get() * 100`,
    which is duty cycle, not velocity);
  - new `getUpperSetpoint()` and `isUpperAtSpeed()` (5 % of setpoint, floor 2 RPS);
  - new dashboard keys `Shooter/At Speed`, `Shooter/Setpoint (rps)` and
    `Shooter/Measured Velocity (rps)`.
- The driver-1 LT feed now requires `isUpperAtSpeed()`.
- `PrimeAndShoot`/`PrimeAndShootFixed` feed through the new `frc.robot.util.FeedGate`.
- **Deviation from the plan:** the plan's fallback (`timer > 2 × primeTime`) becomes
  permanently true after 2 s, which turns off the between-ball pause for the rest of the shot.
  `FeedGate` instead:
  - never feeds before 0.5 × primeTime;
  - feeds while the flywheel is at speed;
  - falls back to feeding if the wheel has never been at speed after 2 × primeTime;
  - once it has been at speed, falls back to feeding if it stays out of tolerance for more
    than 0.5 s.
- **Sim-only flywheel plant** in `Shooter.simulationPeriodic()`: first-order, tau 0.3 s, and a
  12 % speed dip every 0.5 s while feeding. It lets the gate be tested. It is not a tuned
  physics model, so the times below are indicative only.
- Sim results:
  - Driver-2 X (50 RPS) with LT held: at speed after 0.82 s, and the feeder paused 4 times in
    3 s of shooting.
  - `RightPrimeAndShoot` first feed: 0.80 s from a stopped wheel, and **0.51 s after an
    AutoPrime pre-spin**. Before it was always a fixed 1.00 s. This is where Fix 3 pays off.
  - Auto feeder start, before → after Fix 2: CenterShoot 2.60 → 2.11 s, LeftShoot 2.29 → 1.78,
    LeftShootDepot 5.40 → 4.91, RightShoot 2.97 → 2.47, RightShootHuman 2.97 → 2.49.
    Left/RightSingleSwipe now feed at 6.8 s, just before the auto ends (before: never).
- **[HW-TEST]** On the robot:
  - Watch `Shooter/At Speed`.
  - If the feeder chatters, widen `Shooter.AT_SPEED_TOLERANCE_FLOOR_RPS` from 2.0 to 3.0.
  - Confirm `getVelocity()` units match: if `SensorToMechanismRatio` ≠ 1 in flash, the
    setpoint and the measured velocity are both in mechanism units, so they still agree.

**Fix 1: apply motor configs from code (code side only, gated OFF).**
- New `frc.robot.util.PhoenixUtil.tryUntilOk` (5 retries; reports errors to the DS).
- New `Constants.Motors.ApplyCodeConfigs = false`. Shooter, IntakeArm and IntakeRoller call
  `apply()` only when it is true. `Config/Shooter Code Configs Applied` shows its state.
- Deliberate changes, as the plan specified:
  - flywheel and indexer use **Coast**;
  - arm uses Brake and has **soft limits enabled** [−0.05, 0.45];
  - 40 A supply limit on the arm and roller;
  - the roller now has a full `TalonFXConfiguration` (it was only an unapplied `Slot0Configs`);
  - the stale `//TODO: DO NOT USE VALUES` comment is replaced.
- **Why it stays OFF:** Step 1.1, the Tuner X flash snapshot, needs the robot. The code
  configs do not yet include motor **inversion**, so turning the flag on now would reset the
  shooter, indexer and roller to the default direction.
- Sim check: with the flag temporarily set to `true`, boot was clean, there were no
  "Config apply FAILED" messages, and `SimShooterIntakeTest` passed. The flag was then set
  back to `false`.
- Open: Steps 1.1, 1.2 (snapshot + reconcile, including inversion), then set the flag to
  `true` and run the 1.5 HW-TEST.

**Fix 5: vision in auto + filtering.**
- Per-camera `longDistancePoseCount`; `filterPose` now takes the `Cameras` enum.
- `maximumRotationDifferenceDeg` changed from 180 to 35.
- `setMultiTagOnly()`: on in `autonomousInit`, off in `teleopInit`.
- `autonomousPeriodic` now calls `updatePoseEstimation`. Fix 11 makes this safe.
- **Two deviations, both found in sim and measured:**
  1. **The plan's "reject the frame if ANY target is above the ambiguity threshold" rejected
     almost every frame.**
     - At 7 blue-side poses, multi-tag frames (4–11 tags) nearly always contained one tag
       above 0.25. Teleop acceptance fell to about 0–6 per 60 samples per camera, from
       about 0–59 before.
     - Per-tag ambiguity measures single-tag planar-flip risk, which a multi-tag PnP solve
       doesn't have.
     - Revised rule:
       - a single-tag solve is rejected if its best (lowest) ambiguity is ≥ 0.15;
       - a multi-tag solve is rejected only if every tag is ≥ 0.25;
       - both match the pre-fix behavior.
     - The misleading `EstimatedRobotPose` rebuild was removed. It changed nothing, because
       the pose and std devs always came from all targets.
  2. **Multi-tag-only now checks the solve that was used**
     (`strategy == MULTI_TAG_PNP_ON_COPROCESSOR`), not `targetsUsed.size() < 2`. With several
     tags visible, the estimator can still fall back to a single-tag `LOWEST_AMBIGUITY` solve.
- New dashboard key `Vision/<cam>/Multi-Tag Solve`.
- A/B results (samples with an estimate that passed the filter, out of about 60):

  | Pose (blue) | Before, teleop | After, teleop | Before, auto | After, auto |
  |---|---|---|---|---|
  | (3.0, 5.5, −30°) FRONT | 59/63 | 58/64 | 0 (vision off) | 58/63 |
  | (3.0, 2.5, 30°) FRONT | 57/63 | 56/63 | 0 | 55/59 |
  | (2.0, 4.0, 0°) FRONT / RIGHT | 34 / 17 | 33 / 19 | 0 / 0 | 33 / 27 |

  Single-tag-only cameras (e.g. LEFT) are correctly rejected in auto ("MultiTagOnly: single tag").
- **Watch item:** with the 35° rotation gate, vision is rejected whenever odometry heading is
  more than 35° wrong. This happens if the robot is enabled in teleop without running auto and
  without `seedFieldCentric` facing downfield. Vision cannot fix the heading either way,
  because the heading std dev is 360°, but this gate now also blocks its **translation**
  corrections.
- **[HW-TEST]** as in Step 5.4: tape-measure the distance at the auto shot stops, and watch for
  pose jumps mid-path.

**Fix 6: AimAndShoot.**
- New `commands/shooter/AimAndShoot`, which requires drivetrain, shooter and roller. Driver-1
  **A** now runs it; `TurnToHub` stays in the code as a commented-out alternative binding.
- Behavior: aims at the hub center while the driver keeps translation, sets flywheel power from
  the distance to the hub front-center tag, and feeds the feeder (`TunableShots.feeder()`) and
  roller (70) when aimed and `isUpperAtSpeed()`.
- Deviations from the plan's draft:
  - **operator-relative heading** via `getOperatorForwardDirection()`, with the error computed
    in the field frame. This avoids the draft's ~180° error reading on red (the Fix 12 caveat);
  - **`DriveRequestType.Velocity`**, because open-loop control stalls 2–4° short (Fix 15),
    which is right at the 2° gate;
  - the power distance uses the hub **front-center tag**, the same target the
    `getAutoPower` fit was tuned with;
  - feed hysteresis: start feeding at < 2°, keep feeding while < 3°.
- Sim, starting 2.5 m from the hub facing 90° away:

  | Alliance | Aimed after | Heading error | Ready (at speed) | Driver-2 A cancels | Releasing A stops the flywheel |
  |---|---|---|---|---|---|
  | Blue | 1.19 s | 0.60° | immediately after aim | yes | yes |
  | Red | 1.14 s | 0.38° | immediately after aim | yes | yes |

- Manual fallback is unchanged: driver-2 X/B/Y set power and driver-1 LT feeds.
- **[HW-TEST]** Step 6.3: shoot from three positions, then check grouping and heading on red.

**Test changes:**
- New `SimAssistTest` (Fixes 10, 2, 5, 6).
- `SimFixesTest` F13 now accepts `AimAndShoot` or `TurnToHub` as the command that takes over
  on A.
- `SimShooterIntakeTest` F8b samples the maximum feeder reference over a window, because the
  feeder now pauses between balls.

### 2026-12-20 — DECISION PENDING: LeftNeutral / RightNeutral auto cancellation

**Status: ⏸ deferred.** No code or path changes have been made. The team and mentor will
choose an option. Until then, `SimAutosTest` reports these two autos as `KNOWN ISSUE`
(`KNOWN_CANCELLED`).

**Symptom:** both autos are cancelled at the start of their first path. The robot sits still
for the rest of autonomous. This happened before Fixes 3/4/8 and still happens after them.

**Why WPILib cancels them.** Two scheduler rules combine:
1. A `PathPlannerAuto` requires every subsystem used by the commands inside it. For the Neutral
   autos that is drivetrain, arm, roller and shooter, held for the whole auto.
2. An `EventTrigger` command (`RobotContainer.configureAutoCommand()`) is not part of the auto.
   It is scheduled as a separate command. If it requires a subsystem the running auto holds,
   the scheduler cancels the **whole auto**.

`LeftNeutral.auto`, for example:

```
ArmDown                                    ← ArmToSetpoint (requires arm)
race(LeftNeutralFirst path, AutoPrime)
race(TrenchPrimeAndShoot, wait 2.5 → ArmUpAndDown)
PrimeAndShoot
race(LeftNeutralSecondShoot path, AutoPrime)
race(TrenchPrimeAndShoot, wait 2.5 → ArmUpAndDown)
```

`RightNeutral` uses `RightNeutralFirst`, then `RightNeutralSecond`.

| Marker | Path(s) / position | Trigger schedules | Requires | Conflicts with the Neutral autos? |
|---|---|---|---|---|
| `TrigArmDown` | `Left/RightNeutralFirst` @ 0 | `ArmToSetpoint(Down)` | arm | **Yes**: cancels the auto at about 0.07 s. Also redundant, since the auto's first step `ArmDown` does the same. |
| `TrigRollerIn` | several @ 0.5 / 2.25 | `runOnce(rollerIn(50))` | none | No |
| `TrigPrimeAndShoot` | `Left/RightNeutralFirst` @ 5.5, `Left/RightNeutralSecondShoot` @ 4.75 | race(`PrimeAndShoot`, wait 2.5 → `ArmUpAndDown`) | shooter, roller, arm | **Yes, since Fix 4.** Before Fix 4 these commands required nothing. Hidden today because the first cancel comes earlier. |

**Critical constraint: the paths are shared with the Swipe autos.** `Left/RightSingleSwipe`
and `Left/RightDoubleSwipe` contain no commands, only `Left/RightNeutralFirst` (plus
`wait 3` and `Left/RightNeutralSecondShoot` for Double).
- All of their arm-down, intake and shooting comes from these markers. In sim, the Swipe
  flywheel start at 5.9 s is the `TrigPrimeAndShoot` marker at 5.5.
- They are not cancelled because they require only the drivetrain.
- **Deleting the markers from the shared paths would leave the Swipe autos driving the route
  without lowering the arm or shooting.**

Path usage: `LeftNeutralFirst` (LeftNeutral, LeftSingleSwipe, LeftDoubleSwipe),
`LeftNeutralSecondShoot` (LeftNeutral, LeftDoubleSwipe), `RightNeutralFirst` (RightNeutral,
RightSingleSwipe, RightDoubleSwipe), `RightNeutralSecondShoot` (RightDoubleSwipe),
`RightNeutralSecond` (RightNeutral; only `TrigRollerIn`, harmless).

**Accuracy note:** path tracking is identical under every option below. None of them changes
the path follower, the drivetrain or vision. They differ only in which command owns the arm,
roller and shooter, and therefore in how predictable the auto is.

#### Option A — Move the marker work into the auto itself (team's choice of sub-variant)

The auto owns every subsystem action, so there is one owner per subsystem and the timing is
written in the `.auto` file. Because the paths are shared, A comes in two forms:

- **A1: Neutral-only path copies (recommended).**
  - Copy `LeftNeutralFirst`, `LeftNeutralSecondShoot` and `RightNeutralFirst` to new paths
    without `TrigArmDown`/`TrigPrimeAndShoot`, keeping `TrigRollerIn`.
  - Point only `LeftNeutral`/`RightNeutral` at the copies. Swipe autos stay as they are.
  - Pros: small and low risk; fixes both cancellation points.
  - Cons: route edits have to be made in two places (and both need flipping with `flip_paths.py`).
  - Behavior change: LeftNeutral loses the shot that began at 5.5 while still moving. The
    `TrenchPrimeAndShoot` right after the path still shoots.
  - To keep the moving shot instead: split the copied path at about 5.5 into two paths. The
    auto becomes `race(part 1, AutoPrime)`, then `race(part 2, shoot)`.
- **A2: Convert the Swipe autos to explicit commands, then delete the markers everywhere.**
  - Rewrite the Swipe autos as `ArmDown`, `race(path, AutoPrime)`, shoot, and so on.
  - Pros: cleanest end state; no `EventTrigger`s with requirements left.
  - Cons: changes the Swipe autos' timing (they currently shoot while moving), which needs
    re-checking on the robot.
- **Not recommended within A: attaching named commands to the markers in PathPlanner.** The
  path command would inherit shooter/roller/arm. It is raced with `AutoPrime` (roller), so the
  race fails to build (`IllegalArgumentException` at boot). Marker commands are also cancelled
  when the path ends.

#### Option B — Make the trigger commands require nothing

Keep the markers, but write each trigger's command with no requirements, like `TrigRollerIn`:

```java
new EventTrigger("TrigArmDown").onTrue(
    Commands.runOnce(() -> intakeArm.setArmPosition(Constants.Arm.DownSetpointRotations)));
```

`TrigPrimeAndShoot` would need trigger-only versions of `PrimeAndShoot`/`ArmUpAndDown` that
call the subsystem methods without requiring them.

- Pros: smallest change; paths and Swipe autos untouched. A one-shot `TrigArmDown` is safe,
  because the Motion Magic target holds.
- Cons:
  - Undoes Fix 4 for these commands. The trigger's shooter and roller writes would run
    alongside `AutoPrime`/`TrenchPrimeAndShoot`, and whichever writes last each loop wins.
  - Driver-2 **A** no longer cancels them, so they can keep running into teleop.
  - No command finishes when the arm arrives, so nothing can wait on it.
- Verdict: acceptable for `TrigArmDown`, poor for `TrigPrimeAndShoot`.

#### Option C — Keep the auto from requiring those subsystems (`.asProxy()`)

Register the auto's named commands as proxies, e.g.
`NamedCommands.registerCommand("ArmDown", new ArmToSetpoint(...).asProxy())`. The
`PathPlannerAuto` then requires only the drivetrain. A conflicting trigger cancels only the
proxied inner command, and the auto keeps running.

- Pros: no path edits; markers keep working for all autos.
- Cons:
  - **Cuts the path short.** At 5.5, `TrigPrimeAndShoot` takes the roller from the proxied
    `AutoPrime`. The proxy ends, so `race(path, AutoPrime)` ends and the robot stops following
    `LeftNeutralFirst` before its end. Fixing that means changing the races to
    `deadline(path, AutoPrime)` in the `.auto` files, which is as much work as Option A.
  - Affects every auto, because named commands are shared.
  - Conflicts show up as steps quietly ending early instead of a visible cancel, which is
    harder to debug.
- Verdict: **not** the most accurate or best-controlled option. Path accuracy is the same as
  the others, and it gives the least predictable control.

#### Recommendation (for discussion)

Option A1 first, as a small change that is safe at competition. Consider A2 in the off-season
as the clean end state. Avoid C.

**When a decision is made:**
1. Apply the chosen option.
2. Run `./gradlew test -PsimTests`.
3. Remove `LeftNeutral`/`RightNeutral` from `KNOWN_CANCELLED` in `SimAutosTest`.
4. Confirm both autos run to the end and that the Swipe autos still command the flywheel and
   feeder at the same times as before (about 5.9 s / 6.9 s).
5. **[HW-TEST]** Run each changed auto on the field.

### 2026-12-19 — Fixes 3, 4 & 8: AutoPrime, Intake split, tunable shot speeds

**Code changes (uncommitted on `dcmp-beta-ma`):**

- **Fix 3:** `AutoPrime(Shooter, IntakeRoller, DoubleSupplier speedRps)` sets the flywheel in
  `initialize()` when the speed is > 0. It deliberately does not stop the flywheel in `end()`,
  because the PrimeAndShoot* command that follows takes it over. It requires only the roller.
  The unused `int timeOut` constructor is gone. `"AutoPrime"` is registered with
  `TunableShots::autonomous` (55). The duplicate `"SwipePrimeAndShoot"` registration is deleted.
- **Fix 4:** `Intake.java` is replaced by `IntakeArm` (arm TalonFX, CANcoder, Motion Magic) and
  `IntakeRoller` (roller TalonFX). Method names, CAN IDs and `Intake/*` dashboard keys are
  unchanged. `RobotContainer` now exposes `intakeArm` and `intakeRoller`.
  - Requirements: `PrimeAndShoot` → (shooter, roller), new. `PrimeAndShootFixed` → (shooter,
    roller). `AutoPrime` → (roller), new. `ArmUpAndDown` → (arm), new. `ArmToSetpoint` and
    `ArmSwitch` → (arm), unchanged.
  - `TestCommands.java` (from the plan) no longer exists, so there was nothing to update.
- **Fix 8:** new `frc.robot.util.TunableShots` with WPILib Preferences under `Shots/`:
  `AutonomousRPS` 55, `TrenchRPS` 60, `SwipeRPS` 65, `CenterRPS` 54, `TeleopScoreRPS` 50,
  `TeleopPassRPS` 75, `FeederRPS` 80.
  - **Deviation from the plan:** added `FixedFeederRPS` 90, because `PrimeAndShootFixed` fed at 90
    while `PrimeAndShoot` and driver-1 LT fed at 80. One shared key would have changed one of them.
  - Values are read when a command starts or a button is pressed (`PrimeAndShootFixed` takes a
    `DoubleSupplier`). The hard-coded fields `autonomousPower`/`trenchPower`/`swipePower` and the
    literal 54 are gone. Driver 2 X/B read `teleopScore()`/`teleopPass()`.
  - Defaults apply only when a key is absent on the RIO. After the first boot, tune from the
    dashboard, not by editing the defaults.
  - The roller duty cycles (65/70/50) are not shot speeds and stay hard-coded.

**Tests (opt-in, `./gradlew test -PsimTests`, ~3.7 min, each class in its own JVM):**

- The sim tests now share `SimHarness`.
- New `SimShooterIntakeTest` covers Fixes 3/4/8.
- New `SimAutosTest` runs all 11 autos on blue.
- `SimFixesTest` (Fixes 11–15) still passes after the refactor.

A/B results for `SimShooterIntakeTest` (baseline = `40f69ed` + test files only):

| Check | Before (`40f69ed`) | After | |
|---|---|---|---|
| F3: `AutoPrime` → flywheel reference | 0.0 rps, flag false | 55.0 rps | ✔ |
| F4a: driver-2 A while `PrimeAndShoot` runs | keeps running | interrupted | ✔ |
| F4b: driver-2 LB (ArmUpAndDown), then POV-up (ArmToSetpoint) | both ran at once | ArmUpAndDown interrupted by ArmToSetpoint | ✔ |
| F8a: `TeleopScoreRPS`=47, then press X | 50.0 rps | 47.0 rps | ✔ |
| F8b: `AutonomousRPS`=52, then `RightPrimeAndShoot` | 55.0 rps / feeder 90 | 52.0 rps / feeder 90 | ✔ |

`SimAutosTest`: flywheel first commanded (s from auto start), before → after. There were no new
cancellations, and no composition errors at boot.

| Auto | End | Flywheel before → after | Feeder |
|---|---|---|---|
| CenterShoot | 6.6 s | 1.60 → **0.05** | 2.6 |
| LeftShoot | 12.3 s | 1.29 → **0.03** | 2.3 |
| LeftShootDepot | 15.4 s ⚠ | 4.41 → **0.03** | 5.4 |
| RightShoot | 7.0 s | 1.96 → **0.03** | 3.0 |
| RightShootHuman | 21.3 s ⚠ | 1.95 → **0.04** | 3.0 |
| Left/RightDoubleSwipe | 18.8 / 18.6 s ⚠ | 5.9 → 5.9 (no AutoPrime) | 6.9 |
| Left/RightSingleSwipe | 6.9 s | 5.9 → 5.9 (no AutoPrime) | never |
| Left/RightNeutral | **cancelled 0.07 s** | — | never |

The sim feeder time is not earlier, because `PrimeAndShootFixed` still waits a fixed `primeTime`.
Turning the earlier flywheel start into an earlier first shot needs Fix 2 (an at-speed feed gate)
or a shorter `primeTime`. **[HW-TEST]** Check the real flywheel is at speed when the feeder starts.

**New findings (pre-existing, NOT fixed — need a team decision):**

1. **LeftNeutral / RightNeutral are cancelled about 0.07 s after starting**, on both the old and
   new code.
   - Cause: their first path has a `TrigArmDown` event marker. That `EventTrigger` schedules
     `ArmToSetpoint`, which requires the intake arm. The running `PathPlannerAuto` also requires
     the arm, because those autos contain arm commands. WPILib therefore cancels the whole auto.
   - **Superseded:** see the 2026-12-20 entry for the full analysis. Options as first written: (a) replace the marker with a `NamedCommand` inside the path or auto, so the auto
     owns it; (b) make the trigger's command not require the arm (it then fights any other arm
     command); (c) restructure the auto so no arm-requiring command is in the composition.
   - `SimAutosTest` lists these two autos as `KNOWN_CANCELLED`, so they report KNOWN ISSUE
     instead of failing. Remove them from that list once they are fixed.
2. **Four autos run past the 15 s autonomous period in sim:** LeftDoubleSwipe 18.8 s,
   RightDoubleSwipe 18.6 s, RightShootHuman 21.3 s, LeftShootDepot 15.4 s. The real match
   disables them at 15 s, so their last actions never happen. Shorten the paths or the
   shoot/wait times, or confirm the cut-off is intended.

### 2026-12-19 — Fix 15: `HeadToAngle` settle shortfall

**Root cause confirmed by measurement** (blue, 90° turn, heading error vs. time from the RT
press, sim; drivetrain command shows whether `HeadToAngle` finished):

| Config | t=1.1 s | t=1.6 s | t=2.1 s | t≥3.1 s | Finishes? |
|--------|---------|---------|---------|---------|-----------|
| OpenLoopVoltage, P=2 (before) | 11.5° | 6.1° | 4.5° | **3.90° — stalled** | never |
| **Velocity, P=2 (applied)** | 9.3° | 2.8° | 1.35° | 1.35° | at **1.9 s** |
| Velocity, P=4 (not applied) | 1.2° | — | — | 1.2° | at 1.1 s |
| OpenLoopVoltage, P=4 (control) | — | — | 1.95° | — | never |

- The open-loop stall point (3.9°) matches the friction estimate (~3.7°). Raising P alone does
  not fix it (P=4 open-loop still stalls at 1.95°); closed-loop Velocity does.
- **Applied:** `DriveRequestType.Velocity` only; heading P stays 2. P=4 would settle ~0.8 s
  faster with no overshoot in sim (same P as `TurnToHub`) — a one-line follow-up if the drivers
  want a snappier turn after the robot test.
- **Side effect:** while RT / Y / X is held, stick translation is also closed-loop velocity
  (the default drive stays open-loop). Check on the robot that it doesn't feel different.
- **Test:** opt-in sim test gained check `F15` (heading within 1.5° and `HeadToAngle` no longer
  owning the drivetrain 3.0 s after the press, red and blue); the Fix 12 heading INFO line was
  replaced by it, and its settle window widened 2.1 → 3.0 s.
- **Verified:** `./gradlew clean build` ✔; `./gradlew test -PsimTests` 2/2 runs all PASS
  (F15 final error 1.34–1.39°).
- Note: `TurnToHub` uses the same open-loop request type (P=4, D=0.1), so it likely has a smaller
  (~2°) residual of the same kind. Not changed; check on the robot.

### 2026-12-19 — Opt-in sim regression test committed

- `src/test/java/frc/simcheck/SimFixesTest.java`, tagged `@Tag("sim")`. **Run with**
  `./gradlew test -PsimTests` (~60–75 s real time; close any `simulateJava`/sim GUI first —
  they share the NetworkTables ports). `./gradlew build` / `./gradlew test` exclude it
  (`build.gradle` `test { useJUnitPlatform { excludeTags 'sim' } }` unless `-PsimTests`).
- **Fails the build** if a Fix 11, 12 (red/blue) or 13 check fails. Fix 14 path-tracking errors
  and the `HeadToAngle` final heading are printed as `RESULT … INFO` lines only.
- Change from the first validation run: the Fix 11 camera-availability checks now sample a 1 s
  window (the per-camera flag is true only on loops that receive a new frame, so a single
  instant was flaky — one opt-in run failed on that precondition alone).
- Verified: default `./gradlew clean build` runs 0 tests (6 s). `-PsimTests` on the fixed code:
  2/2 runs PASS. Same test on pre-fix `f617070`: fails exactly `[F11, F12 RED, F13]` — it
  catches each regression.
- To get an A/B baseline against an older commit:
  `git worktree add --detach /tmp/base <commit>`, copy the test file in, and run
  `./gradlew test --tests frc.simcheck.SimFixesTest -i` there.

### 2026-12-19 — Simulation validation of Fixes 11–14 (A/B vs. pre-fix `f617070`)

**Method:** a temporary headless JUnit harness booted the real `Robot` (all subsystems, Phoenix 6
swerve sim, PhotonVision `VisionSystemSim`), drove the DS and driver-1 Xbox controller through
`DriverStationSim` in real time, and measured pose / scheduled commands. The identical test ran
on the fixed code (`f2f55c3`, twice) and on the pre-fix commit `f617070` (baseline, in a
temporary git worktree). The harness is now committed as an **opt-in** test — see the next
entry above.

| Fix | Check | Pre-fix `f617070` | Fixed `f2f55c3` | Result |
|-----|-------|-------------------|-----------------|--------|
| 11 | Camera estimate reported 1 s after all sim cameras removed | `true` (stale) | `false` | ✔ |
| 11 | Pose reset 2 m away after cameras removed; drift after 2 s | **2.11 m** — yanked back to the last vision pose | **0.000 m** | ✔ |
| 12 | Red: stick forward, default drive → dx | −0.87 m | −0.87 m | — |
| 12 | Red: stick forward **holding RT** → dx | **+0.82 m (inverted)** | −0.82 m | ✔ |
| 12 | Blue: holding RT → dx (regression check) | +0.82 m | +0.81 m | ✔ unchanged |
| 12 | Final field heading holding RT (target red −90°, blue 90°) | −95.1° / 84.8° | −95.1° / 85.0° | unchanged (see note) |
| 13 | Drivetrain's command while LB held | `RunCommand` (default drive), default **scheduled** | `DriveToPoseNew`, default not scheduled | ✔ |
| 13 | Distance to left trench pose, 0 → 2.6 s | 4.23 → 0.95 m | 4.23 → 0.94 m | — |
| 13 | Press A while LB held | `TurnToHub` runs **alongside** DriveToPoseNew | DriveToPoseNew interrupted, `TurnToHub` owns drivetrain | ✔ |

**Fix 14 path tracking** (blue, autonomous mode, PathPlanner target-pose vs. actual; two runs of
the fixed code shown as run1 / run2):

| Path | Mean err pre-fix | Mean err fixed | Max err pre-fix | Max err fixed | End err pre-fix | End err fixed |
|------|------|------|------|------|------|------|
| CenterBack | 0.013 m | 0.005 / 0.005 | 0.028 | 0.014 / 0.013 | 0.007 | 0.003 / 0.004 |
| LeftDepotToShoot | 0.015 | 0.010 / 0.009 | 0.072 | 0.070 / 0.070 | 0.005 | 0.003 / 0.010 |
| LeftNeutralSecond | 0.021 | 0.022 / 0.014 | **0.084** | **0.161 / 0.163** | 0.007 | 0.005 / 0.005 |
| RightNeutralSecondShoot | 0.017 | 0.018 / 0.012 | 0.048 | 0.054 / 0.040 | 0.008 | 0.004 / 0.003 |

- Mean and end-of-path error are equal or lower with feedforwards; end error is a few mm either
  way (within run-to-run jitter).
- **Watch item:** peak error on `LeftNeutralSecond` roughly doubles (0.08 → 0.16 m), repeatably.
  That path has a fast 0°→90° rotation target (pos 2.0 → 2.25) mid-path. Check this section
  first on the robot; if it shows up there, lower that rotation's rate or re-tune the
  PathPlanner rotation PID.
- Sim physics is idealized (no slip, nominal mass/MOI), so sim is **neutral** on Fix 14; the
  robot test decides. Rollback is one line (see Fix 14 entry).

**Pre-existing issue found (not caused by Fix 12; identical before/after) — fixed as Fix 15:** `HeadToAngle`
settles ~5° short of its target on both alliances and so never reaches its 1.5° `isFinished`
tolerance. Likely cause: heading P = 2 with no kS — near the target the commanded rotation is
too small to overcome drive friction (sim friction 0.2 V). Check on the robot; if confirmed, raise
P or add a minimum output.

**Still pending:** all four fixes on the real robot (checks listed in each Fix section).

### 2026-12-19 — Path data fix: `Rotation2d` zero error at startup

- **Symptom:** every robot boot (sim and real) logged `x and y components of Rotation2d are
  zero` from `PathPlannerTrajectory.cosineInterpolate` while `AutoBuilder.buildAutoChooser()`
  built the autos.
- **Root cause:** four paths had a rotation target placed exactly on the path's final point
  (`waypointRelativePos` = waypoint count − 1), where the goal end state already sits.
  PathPlanner interpolates between those two at zero distance → 0/0 = NaN → invalid
  `Rotation2d` (WPILib substitutes 0°, so the trajectory heading near the end was briefly wrong).
- **Identified by** a temporary JUnit probe that loaded every `.path` via
  `PathPlannerPath.getIdealTrajectory()` with a hooked `MathSharedStore` error reporter. Exactly
  these four failed; the other nine were clean:

  | Path | Removed rotation target | Goal end rotation (unchanged) |
  |------|-------------------------|-------------------------------|
  | `LeftBack` | pos 1.0, −30° | −30° |
  | `RightBack` | pos 1.0, 27° | 27° |
  | `LeftNeutralFirst` | pos 6.0, −40° | −40° |
  | `RightNeutralFirst` | pos 6.0, 40° | 40° |

- **Fix:** removed only those redundant end targets (each duplicated the goal end rotation, so
  intended motion is unchanged). No other bytes of the `.path` files changed.
- **Verified:** probe re-run → 0 errors; `simulateJava` boot log has no errors or exceptions.
  Temporary probe test deleted afterwards.
- **Authoring rule for the team:** in the PathPlanner GUI, don't add a rotation target at the
  very end of a path — set the end heading with the goal end state instead. Applies to any
  `FLIPPED_*` paths regenerated by `flip_paths.py` as well.

### 2026-12-19 — Fixes 13 & 14 (branch `dcmp-beta-ma`)

**Fix 13 — `DriveToPoseNew.java`, `RobotContainer.java`**
- `DriveToPoseNew` is now a `WrapperCommand` around
  `Commands.defer(() -> AutoBuilder.pathfindToPose(target, CONSTRAINTS, 0), Set.of(drivetrain))`.
  The path is still built fresh at each button press; the command now **requires the
  drivetrain**, so the default drive command is suspended while it runs and `TurnToHub` (A)
  interrupts it instead of running alongside.
- Constructor gained a `drivetrain` parameter; the 4 bindings (LB / RB / POV-L / POV-R) updated.
  Dashboard keys (`DriveToPoseNew/Target Pose`, `/Running`) and the
  `vision.setPoseEstimationEnabled(true)` on end are unchanged.
- Verified: `./gradlew build` ✔; `simulateJava` boots with no exceptions from robot code.
  **Pending:** in sim, hold LB → Scheduler shows `DriveToPoseNew` only (no default drive);
  press A mid-path → it ends with `Interrupted=true`. Then on the robot.

**Fix 14 — `CommandSwerveDrivetrain.java`**
- New `m_pathApplyRobotSpeeds` request with `DriveRequestType.Velocity` (the
  `ApplyRobotSpeeds` default is `OpenLoopVoltage`, which ignores wheel-force feedforwards —
  confirmed from the Phoenix6 26.1.1 class defaults). The AutoBuilder output now passes
  `feedforwards.robotRelativeForcesX/YNewtons()`.
- Drive closed loop uses `TunerConstants.driveGains` (kP 0.1425, kS 0.2, kV 0.12, kA 0.003);
  these are applied by the swerve API in code, not from flash.
- `driveRobotRelative()` / `stop()` (used by `Shuffle`) keep the original open-loop request.
- Affects **all autos and `DriveToPoseNew`** — this changes path-following feel.
- Verified: `./gradlew build` ✔; sim boot ✔. **Pending (HW, before competition):** run each
  auto, compare PathPlanner target vs. actual pose (end-of-path error should drop); watch for
  oscillation/overshoot at path ends and re-tune translation/rotation PID (5/0/0) if needed.
  Rollback = revert the AutoBuilder output lambda to `driveRobotRelative(speeds)`.

**Noted during sim boot (pre-existing, not caused by these fixes):** PathPlanner logged
`x and y components of Rotation2d are zero` at startup — root-caused and fixed, see the
"Path data fix" entry above.

### 2026-12-19 — Fixes 11 & 12 (branch `dcmp-beta-ma`, base `f617070`)

**Build environment set up first** (dev Mac is Intel x86_64, macOS 15.7 — not the M2 in
`FRC3566Design.md` §8):
- No JDK was installed, so `./gradlew` failed ("Unable to locate a Java Runtime").
- Installed **OpenJDK 17.0.19** with `brew install openjdk@17` (headless alternative to the
  WPILib installer's bundled JDK; GradleRIO only needs a Java 17 to run).
- `JAVA_HOME` exported in `~/.bash_profile`; `org.gradle.java.home` set in
  `~/.gradle/gradle.properties` so `./gradlew` uses JDK 17 from any terminal/IDE.
- Gradle pulled WPILib 2026.2.1, Phoenix6 26.1.1, PathPlannerLib, photonlib on first build.
- Baseline `./gradlew build` on unmodified code: **SUCCESSFUL** (4 pre-existing photonlib
  deprecation warnings in `Vision.java`).
- Not installed: the WPILib GUI installer (VS Code + Glass/AdvantageScope/etc.) — needs a
  manual run of the `.dmg`; not required to build, test, simulate, or deploy.

**Fix 11 — `Vision.java`**
- `Cameras.getEstimatedGlobalPose()`: clears `estimatedRobotPose` before each read, so a loop
  with no new frames returns empty instead of re-fusing the previous pose.
- `Cameras.updateEstimatedGlobalPose()`: keeps the newest *non-empty* estimate across the
  batch of unread results, and computes std devs once for that estimate (previously std devs
  were overwritten per frame and could describe a different frame).
- Verified: `./gradlew build` ✔. **Pending:** sim check (camera removed → no more pull) and
  robot check (unplug a camera mid-teleop).

**Fix 12 — `HeadToAngle.java`**
- `ForwardPerspectiveValue.BlueAlliance` → `OperatorPerspective`; removed the manual
  `+180°` red flip (Phoenix applies the operator forward to `TargetDirection` in this mode —
  confirmed by disassembling `SwerveRequest$FieldCentricFacingAngle.apply` in Phoenix6 26.1.1).
- `isFinished()` now compares against `target.rotateBy(drivetrain.getOperatorForwardDirection())`.
- Resulting field heading is unchanged on both alliances (blue: `degree`; red: `degree+180`);
  only the red-alliance stick translation changes (now matches the default drive).
- Verified: `./gradlew build` ✔. **Pending:** sim with DS alliance = Red (hold RT, push
  forward → robot moves away from red DS) and the same check on the robot.

---

## TODO list (as of 2026-12-20 13:32 EST)

Open work after the 2026-12-20 passes. **[HW]** = needs the robot; **[TEAM]** = needs a team or
mentor decision; **[PIT]** = non-code task at an event. Follow `testCheckListStMarksRobotic.md`
on test day.

**Done without the robot (2026-12-20, see the status log):** dashboard-tunable gates for
Fixes 2 and 6; Fix 7 code behind DIO −1; Fix 9 Phase 9c unit tests; test-day prep (Fix 1
snapshot template + inversion safety lock, Fix 5 ShotLog + vision tuning settings, updated
checklist).

**Robot validation of code-done fixes**
- [ ] **[HW]** Fix 1: fill in `docs/motor-flash-snapshot-TEMPLATE.md` (copy it per date) for
      TalonFX 50–53, 40, 42 and CANcoder 41, including arm travel (Step 1.1).
- [ ] Fix 1, off the robot after the snapshot: copy the inversion values into
      `Constants.Motors.*Inverted` and reconcile the other configs (Step 1.2). Then set
      `InversionFromSnapshot = true` and `ApplyCodeConfigs = true`, deploy, and run checklist §5.
- [ ] **[HW]** Fix 2: confirm `Shooter/At Speed` on the real flywheel and the between-ball
      pauses. Tune `Shots/AtSpeedTolFloorRPS` if the feeder chatters.
- [ ] **[HW]** Fix 3: the flywheel is at speed when the feeder starts in a real auto.
- [ ] **[HW]** Fix 4: arm and roller controls behave as before.
- [ ] **[HW]** Fix 5: compare `ShotLog/Entries` distances with a tape measure at the auto shot
      stops. If paths jump, tune `Vision/TranslationStdDevScale` / `MaxSpeedForUpdateMps`.
      If the pose is accurate, consider moving the Right autos back to pose-based `PrimeAndShoot`.
- [ ] **[HW]** Fix 6: AimAndShoot from three positions, blue **and red**. Tune
      `Shots/AimStartTolDeg` / `AimHoldTolDeg` if needed.
- [ ] **[HW]** Fix 8: `Preferences/Shots/*` present and persistent on the roboRIO.
- [ ] **[HW]** Fixes 11–15: robot tests per their sections. Fix 14 (feedforwards): keep or drop.
- [ ] **[HW]** Fix 10: feel the driver-1 rumble on a hub flip (FMS or the practice timer).
- [ ] After tuning: copy the final Preference values back into the code defaults
      (`TunableShots.DEFAULT_*`, `Vision` init values), so a fresh roboRIO gets them.

**Decisions / design**
- [ ] **[TEAM]** LeftNeutral/RightNeutral auto cancellation: choose A1 / A2 / B / C (see the
      2026-12-20 "DECISION PENDING" entry). Then remove them from `KNOWN_CANCELLED`.
- [ ] **[TEAM]** Four autos run past 15 s in sim (RightShootHuman 21.3 s, LeftDoubleSwipe
      18.8 s, RightDoubleSwipe 18.7 s, LeftShootDepot 15.4 s): shorten them, or confirm the
      cut-off is intended. **Time breakdown ready:** `docs/auto-time-breakdown-2026-12-20.md`.
      Findings:
      - the DoubleSwipe second shot fires at about 17.9 s, so it never happens in a match;
      - RightShootHuman's second volley gets only about 0.8 s of feeding;
      - LeftShootDepot is fine;
      - on the robot, `ArmDown` running in parallel can delay step 1 by up to 3 s.

**Remaining original fixes**
- [ ] **[PIT]** Fix 10: R704 bandwidth audit. Cap the PhotonVision stream resolution/FPS so the
      total stays well under 7 Mbps.
- [ ] **[HW]** Fix 7: mount the beam break, set `Constants.Sensors.FeederBeamBreakDIO`, verify
      `FeederBeamBreakBlockedIsLow`, then run a 3-ball auto. It should end early and move on.
- [ ] Fix 9, Phases 9a/9b: real LUT from field data and launcher geometry from CAD, then
      `AimAndShootMoving` on a separate branch. Only after Fixes 1–6 are validated on the robot.

**Housekeeping**
- [ ] Commit `CLAUDE.md` (untracked) if the team wants it in the repo.
- [ ] Pull request `qmandev:dcmp-beta-ma` → `frc3566:dcmp-beta`, once the checklist passes and
      the team agrees. Nothing has gone to the team repo yet.
