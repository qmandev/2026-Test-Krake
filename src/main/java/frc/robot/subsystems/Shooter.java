package frc.robot.subsystems;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.StrictFollower;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.util.BallCounter;
import frc.robot.util.PhoenixUtil;
import frc.robot.util.TunableShots;

public class Shooter extends SubsystemBase {
    public TalonFX ShooterLeft, ShooterRight, IndexerLeft, IndexerRight;
    public double testSpeed = 0;
    private VelocityVoltage m_velocity = new VelocityVoltage(0);

    /** Last commanded flywheel setpoint in RPS, 0 when stopped (Fix 2). */
    private double upperSetpointRps = 0;
    /** Last commanded feeder setpoint in RPS, 0 when stopped (sim model only). */
    private double lowerSetpointRps = 0;
    


    /** Feeder beam break (Fix 7); null when not installed (Constants.Sensors.FeederBeamBreakDIO = -1). */
    private final DigitalInput beamBreak;
    private final BallCounter ballCounter = new BallCounter(Timer.getFPGATimestamp());

    public Shooter() {
        this(Constants.Sensors.FeederBeamBreakDIO);
    }

    /**
     * @param beamBreakDio feeder beam-break DIO port, or -1 for none. Normal code uses
     *                     {@link #Shooter()}; the port parameter lets sim tests attach a fake sensor.
     */
    public Shooter(int beamBreakDio) {
        beamBreak = beamBreakDio >= 0 ? new DigitalInput(beamBreakDio) : null;
        SmartDashboard.putBoolean("Shooter/Has Ball Sensor", beamBreak != null);
        ShooterLeft = new TalonFX(Constants.Motors.ShooterLeft);
        ShooterRight = new TalonFX(Constants.Motors.ShooterRight);
        IndexerLeft = new TalonFX(Constants.Motors.IndexerLeft);
        IndexerRight = new TalonFX(Constants.Motors.IndexerRight);

        var upperConfig = new Slot0Configs();
        var lowerConfig = new Slot0Configs();

        // Fix 1: complete device descriptions, applied only when Constants.Motors.ApplyCodeConfigs
        // is true. Until then motor-controller flash is the source of truth; reconcile these
        // values with the Tuner X snapshot (docs/motor-flash-snapshot-<date>.md) before enabling.
        // Per-motor Inverted settings come from Constants.Motors.*Inverted (placeholders until the
        // snapshot; the InversionFromSnapshot interlock blocks applying until then).

        upperConfig.kP = 0.55;
        upperConfig.kV = 0.12;

        lowerConfig.kP = 0.55;
        lowerConfig.kV = 0.12;

        var upperMotorConfig = new TalonFXConfiguration();
        upperMotorConfig.Slot0 = upperConfig;
        upperMotorConfig.CurrentLimits.StatorCurrentLimit = 160;
        upperMotorConfig.CurrentLimits.StatorCurrentLimitEnable = true;
        upperMotorConfig.CurrentLimits.SupplyCurrentLimit = 80;
        upperMotorConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
        upperMotorConfig.CurrentLimits.SupplyCurrentLowerLimit = 40;
        // Deliberate deviation from flash (Fix 1): Coast — braking a flywheel dumps its energy
        // into the belt and motor.
        upperMotorConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;

        var lowerMotorConfig = new TalonFXConfiguration();
        lowerMotorConfig.Slot0 = lowerConfig;
        lowerMotorConfig.OpenLoopRamps.DutyCycleOpenLoopRampPeriod = 0.25;
        lowerMotorConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast; // Fix 1: Coast, as above

        boolean applyConfigs = PhoenixUtil.codeConfigsEnabled("Shooter");
        if (applyConfigs) {
            // Per-motor inversion from Constants.Motors (copied from the flash snapshot). The shared
            // config object is mutated between applies; each apply() sends a full snapshot of it.
            // Followers must be set AFTER the applies.
            upperMotorConfig.MotorOutput.Inverted = Constants.Motors.ShooterLeftInverted;
            PhoenixUtil.tryUntilOk(() -> ShooterLeft.getConfigurator().apply(upperMotorConfig), "ShooterLeft");
            upperMotorConfig.MotorOutput.Inverted = Constants.Motors.ShooterRightInverted;
            PhoenixUtil.tryUntilOk(() -> ShooterRight.getConfigurator().apply(upperMotorConfig), "ShooterRight");
            lowerMotorConfig.MotorOutput.Inverted = Constants.Motors.IndexerLeftInverted;
            PhoenixUtil.tryUntilOk(() -> IndexerLeft.getConfigurator().apply(lowerMotorConfig), "IndexerLeft");
            lowerMotorConfig.MotorOutput.Inverted = Constants.Motors.IndexerRightInverted;
            PhoenixUtil.tryUntilOk(() -> IndexerRight.getConfigurator().apply(lowerMotorConfig), "IndexerRight");
        }
        SmartDashboard.putBoolean("Config/Shooter Code Configs Applied", applyConfigs);
        // agitatorMotor = new TalonFX(Constants.Motors.Agitator);

        ShooterLeft.setControl(new StrictFollower(ShooterRight.getDeviceID()));
        IndexerLeft.setControl(new StrictFollower(IndexerRight.getDeviceID()));
        
        SmartDashboard.putBoolean("Shooter/Flywheel", false);
        SmartDashboard.putBoolean("Shooter/Feeder", false);
        SmartDashboard.putBoolean("AutoPower/Enabled", false);
        SmartDashboard.putNumber("AutoPower/Distance to Target (m)", 0);
        SmartDashboard.putNumber("AutoPower/Target Flywheel Speed (RPS)", 0);
    }

    /**
     * @param power The power to set both shooter motors to. 
     *      Value should be in the range [-1, 1] where 1 is full speed forward.
     *      Invert the motors in the constructor if behavior is not as described above.
     */

   
    public void setLowerPower(double rps) {
        lowerSetpointRps = rps;
        IndexerRight.setControl(m_velocity.withVelocity(rps));
        SmartDashboard.putBoolean("Shooter/Feeder", true);
    }

    public void stopLower() {
        lowerSetpointRps = 0;
        IndexerRight.stopMotor();
        SmartDashboard.putBoolean("Shooter/Feeder", false);
    }

    // PID-based, better consistency
    public void setUpperPower(double rps) {
        upperSetpointRps = rps;
        ShooterRight.setControl(m_velocity.withVelocity(rps));
        // ShooterRight.set(rps/100);
        SmartDashboard.putBoolean("Shooter/Flywheel", true);
    }

    public void stopUpper() {
        upperSetpointRps = 0;
        ShooterRight.stopMotor();
        SmartDashboard.putBoolean("Shooter/Flywheel", false);
    }

    public void addTestSpeed(double increment) {
        testSpeed = MathUtil.clamp(testSpeed+increment, 0.0, 1.0);
        System.out.println("Test Speed: " + testSpeed);
    }

    /* Sets flywheel speed based on distance in meters to target */
    public void autoPower(double distance){
        // 15.1 = one-shot sampled value, adjust as necessary
        // double distFeet = Units.metersToFeet(distance);
        double rps = getAutoPower(distance);
        SignalLogger.writeDouble("Shooter/AutoPower/DistanceMeters", distance, "m");
        SignalLogger.writeDouble("Shooter/AutoPower/TargetRPS", rps, "rps");
        setUpperPower(rps);
    }

    public double getAutoPower(double distance){
        // 15.1 = one-shot sampled value, adjust as necessary
        // double distFeet = Units.metersToFeet(distance);
        // double rps = 39.7+ 0.0417 * distFeet + 0.137 * Math.pow(distFeet,2)-4;
        // TODO: Redo the equation
        // double rps = -1.3664 * Math.pow(distance,2) + 10.591*distance + 28.047;
        double rps = 10.818*Math.log(distance) + 38.335;
        return Math.min(100,rps);
    }

    /**
     * Measured flywheel velocity in rotations per second, from the leader motor (Fix 2).
     * Previously returned {@code ShooterLeft.get() * 100}, which is duty cycle, not velocity.
     */
    public double getUpperVelocity(){
        return ShooterRight.getVelocity().getValueAsDouble();
    }

    // ------------------------------------------------------------------
    // Fix 7: beam break / shot counting
    // ------------------------------------------------------------------

    /** True when a ball blocks the feeder beam break. Always false with no sensor. */
    public boolean feederHasBall() {
        if (beamBreak == null) return false;
        boolean raw = beamBreak.get();
        return Constants.Sensors.FeederBeamBreakBlockedIsLow ? !raw : raw;
    }

    public boolean hasBallSensor() {
        return beamBreak != null;
    }

    /** Balls counted leaving the beam while the feeder ran, since boot. */
    public int getBallsShot() {
        return ballCounter.getBallsShot();
    }

    /** Seconds since a ball was last at the beam (or left it). */
    public double getTimeSinceLastBallSeconds() {
        return ballCounter.getTimeSinceLastBall(Timer.getFPGATimestamp());
    }

    /** Last commanded flywheel setpoint in RPS (0 when stopped). */
    public double getUpperSetpoint() {
        return upperSetpointRps;
    }

    /**
     * True when a nonzero flywheel setpoint is commanded and the measured velocity is within
     * tolerance of it. Tolerance = max(floor, fraction × setpoint), live-tunable from the
     * dashboard: {@code Preferences/Shots/AtSpeedTolFloorRPS} (default 2.0) and
     * {@code Shots/AtSpeedTolFraction} (default 0.05). If the feeder chatters on the robot, raise
     * the floor to 3.0.
     */
    public boolean isUpperAtSpeed() {
        if (upperSetpointRps <= 0) return false;
        double tol = Math.max(TunableShots.atSpeedTolFloorRps(), TunableShots.atSpeedTolFraction() * upperSetpointRps);
        return Math.abs(getUpperVelocity() - upperSetpointRps) <= tol;
    }

    @Override
    public void periodic() {
        SmartDashboard.putNumber("Shooter/Flywheel Velocity (rps)", ShooterLeft.getVelocity().getValueAsDouble());
        SmartDashboard.putNumber("Shooter/Feeder Velocity (rps)", IndexerLeft.getVelocity().getValueAsDouble());
        SmartDashboard.putNumber("Shooter/Flywheel Power", ShooterLeft.get());
        SmartDashboard.putNumber("Shooter/Feeder Power", IndexerLeft.get());
        SmartDashboard.putNumber("Shooter/Flywheel Supply Current (A)", ShooterLeft.getSupplyCurrent().getValueAsDouble());
        SmartDashboard.putNumber("Shooter/Feeder Supply Current (A)", IndexerLeft.getSupplyCurrent().getValueAsDouble());
        SignalLogger.writeDouble("Shooter/UpperVelocityRPS", ShooterLeft.getVelocity().getValueAsDouble(), "rps");
        if (beamBreak != null) {
            ballCounter.update(Timer.getFPGATimestamp(), feederHasBall(), lowerSetpointRps > 0);
            SmartDashboard.putBoolean("Shooter/Feeder Has Ball", feederHasBall());
            SmartDashboard.putNumber("Shooter/Balls Shot", ballCounter.getBallsShot());
        }
        SmartDashboard.putBoolean("Shooter/At Speed", isUpperAtSpeed());
        SmartDashboard.putNumber("Shooter/Setpoint (rps)", upperSetpointRps);
        SmartDashboard.putNumber("Shooter/Measured Velocity (rps)", getUpperVelocity());
    }

    // ------------------------------------------------------------------
    // Simulation-only plant (Fix 2 testing). NOT a tuned physics model.
    // ------------------------------------------------------------------
    /** First-order spin-up time constant of the simulated flywheel/feeder. */
    private static final double SIM_TAU_S = 0.3;
    /** Each simulated ball drawn through the flywheel costs this fraction of its speed. */
    private static final double SIM_BALL_SPEED_LOSS = 0.12;
    /** Seconds between simulated balls while the feeder runs. */
    private static final double SIM_BALL_INTERVAL_S = 0.5;
    private double simFlywheelRps = 0, simFeederRps = 0, simFeedTimeS = 0;

    @Override
    public void simulationPeriodic() {
        final double dt = 0.02;
        simFlywheelRps += (upperSetpointRps - simFlywheelRps) * dt / SIM_TAU_S;
        simFeederRps += (lowerSetpointRps - simFeederRps) * dt / SIM_TAU_S;
        if (lowerSetpointRps > 0) {
            simFeedTimeS += dt;
            if (simFeedTimeS >= SIM_BALL_INTERVAL_S) {   // a ball passes: velocity dip
                simFeedTimeS = 0;
                simFlywheelRps *= (1.0 - SIM_BALL_SPEED_LOSS);
            }
        } else {
            simFeedTimeS = 0;
        }
        ShooterRight.getSimState().setRotorVelocity(simFlywheelRps);
        ShooterLeft.getSimState().setRotorVelocity(simFlywheelRps);
        IndexerRight.getSimState().setRotorVelocity(simFeederRps);
        IndexerLeft.getSimState().setRotorVelocity(simFeederRps);
    }
}