# Motor-controller flash snapshot: TEMPLATE (PerformanceFix Fix 1, Step 1.1)

Copy this file to `docs/motor-flash-snapshot-<YYYY-MM-DD>.md` and fill it in at the robot with
**Phoenix Tuner X**. For each device: open it → *Config* tab → record every value, or use
*Export config* and paste the JSON at the bottom. Reading the config changes nothing on the robot.

Recorded by: __________  Date: __________  Robot: __________  Phoenix firmware: __________

After filling in (off the robot):
1. Copy each **Inverted** value into `Constants.Motors.*Inverted`.
2. Copy each row in the tables below whose "Code value" column differs from flash into
   `Shooter.java` / `IntakeArm.java` / `IntakeRoller.java`. Exceptions are the deliberate
   deviations: flywheel/indexer **Coast**, arm **soft limits enabled**, and 40 A arm/roller
   supply limits if flash has none.
3. Set `Constants.Motors.InversionFromSnapshot = true`, then `ApplyCodeConfigs = true`, deploy,
   and run testCheckListStMarksRobotic.md §5.

---

## Shooter: TalonFX 50 (ShooterLeft, follower) and 51 (ShooterRight, leader)

| Setting | Code value (Shooter.java) | Flash 50 | Flash 51 |
|---|---|---|---|
| MotorOutput.Inverted | `ShooterLeftInverted` / `ShooterRightInverted` = **placeholder** | | |
| MotorOutput.NeutralMode | Coast *(deliberate)* | | |
| Slot0 kP / kI / kD | 0.55 / 0 / 0 | | |
| Slot0 kS / kV / kA | 0 / 0.12 / 0 | | |
| Slot1 / Slot2 gains (if any) | — | | |
| StatorCurrentLimit (enable) | 160 A (on) | | |
| SupplyCurrentLimit (enable) | 80 A (on) | | |
| SupplyCurrentLowerLimit / LowerTime | 40 A / default | | |
| Feedback.SensorToMechanismRatio | default 1.0 | | |
| Closed/open-loop ramps | none | | |
| Voltage limits / peak output | default | | |

## Indexer: TalonFX 52 (IndexerLeft, follower) and 53 (IndexerRight, leader)

| Setting | Code value (Shooter.java) | Flash 52 | Flash 53 |
|---|---|---|---|
| MotorOutput.Inverted | `IndexerLeftInverted` / `IndexerRightInverted` = **placeholder** | | |
| MotorOutput.NeutralMode | Coast *(deliberate)* | | |
| Slot0 kP / kI / kD | 0.55 / 0 / 0 | | |
| Slot0 kS / kV / kA | 0 / 0.12 / 0 | | |
| Current limits (stator / supply) | none in code | | |
| OpenLoopRamps.DutyCycle | 0.25 s | | |
| Closed-loop ramps | none | | |
| Feedback.SensorToMechanismRatio | default 1.0 | | |

## Intake roller: TalonFX 40

| Setting | Code value (IntakeRoller.java) | Flash 40 |
|---|---|---|
| MotorOutput.Inverted | `IntakeRollerInverted` = **placeholder** | |
| MotorOutput.NeutralMode | Coast *(placeholder)* | |
| Slot0 kP / kV | 0.1 / 0.1 | |
| SupplyCurrentLimit (enable) | 40 A (on) *(added; keep if flash has none)* | |
| StatorCurrentLimit | none in code | |
| Ramps | none | |

## Intake arm: TalonFX 42 + CANcoder 41

| Setting | Code value (IntakeArm.java) | Flash 42 |
|---|---|---|
| MotorOutput.Inverted | `IntakeArmInverted` = Clockwise_Positive | |
| MotorOutput.NeutralMode | Brake | |
| Feedback.FeedbackSensorSource | RemoteCANcoder | |
| Feedback.FeedbackRemoteSensorID | 41 | |
| Feedback.SensorToMechanismRatio | 1.0 | |
| Feedback.RotorToSensorRatio | 45.0 | |
| Slot0 kP / kI / kD / kV | 0.5 / 0 / 0 / 0.12 | |
| Slot1 kP / kI / kD / kV | same as Slot0 | |
| MotionMagic cruise velocity / accel | 0.25 / 0.25 rot/s, rot/s² | |
| SoftLimit forward (enable / threshold) | **on** *(deliberate)* / 0.45 | |
| SoftLimit reverse (enable / threshold) | **on** *(deliberate)* / −0.05 | |
| SupplyCurrentLimit (enable) | 40 A (on) *(added)* | |

| CANcoder 41 setting | Flash |
|---|---|
| MagnetSensor.MagnetOffset | |
| MagnetSensor.SensorDirection | |
| MagnetSensor.AbsoluteSensorDiscontinuityPoint | |

**Arm travel check (needed before trusting the soft limits):** with the arm fully up, position
= ______ rot; fully down = ______ rot. Both must lie inside [−0.05, 0.45].

---

## Raw exports (paste the Tuner X JSON per device)

<details><summary>TalonFX 50</summary>

```json
```
</details>
<details><summary>TalonFX 51</summary>

```json
```
</details>
<details><summary>TalonFX 52</summary>

```json
```
</details>
<details><summary>TalonFX 53</summary>

```json
```
</details>
<details><summary>TalonFX 40</summary>

```json
```
</details>
<details><summary>TalonFX 42</summary>

```json
```
</details>
<details><summary>CANcoder 41</summary>

```json
```
</details>
