// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.HootAutoReplay;

import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.firecontrol.FuelPhysicsSim;
import frc.robot.subsystems.Vision;
import frc.robot.util.HubShift;
import frc.robot.util.ShotLog;

public class Robot extends TimedRobot {
    private Command m_autonomousCommand;
    private  FuelPhysicsSim ballSim;


    private final RobotContainer m_robotContainer;

    // Fix 10: hub-active tracker state
    private boolean lastHubActive = true;
    private double rumbleEndTime = 0;
    /** Length of the driver-1 rumble pulse on every hub active/inactive flip. */
    private static final double HUB_FLIP_RUMBLE_SECONDS = 0.3;

    /* log and replay timestamp and joystick data */
    private final HootAutoReplay m_timeAndJoystickReplay = new HootAutoReplay()
        .withTimestampReplay()
        .withJoystickReplay();

    public Robot() {
        m_robotContainer = new RobotContainer();
    }

    @Override
    public void robotPeriodic() {
        m_timeAndJoystickReplay.update();
        SmartDashboard.putNumber("Robot Velocity X (m/s)", m_robotContainer.drivetrain.getState().Speeds.vxMetersPerSecond);
        SmartDashboard.putNumber("Robot Velocity Y (m/s)", m_robotContainer.drivetrain.getState().Speeds.vyMetersPerSecond);
        SmartDashboard.putNumber("Robot Angular Rate (rads)", m_robotContainer.drivetrain.getState().Speeds.omegaRadiansPerSecond);
        CommandScheduler.getInstance().run(); 
    }

    @Override
    public void disabledInit() {
        m_robotContainer.setDriverRumble(0);
        m_robotContainer.intakeArm.stopArm();
        m_robotContainer.shooter.stopUpper();
        m_robotContainer.shooter.stopLower();
    }


    @Override
    public void disabledPeriodic() {

        // m_robotContainer.vision.updatePoseEstimation(m_robotContainer.drivetrain);

    }

    @Override
    public void disabledExit() {}

    @Override
    public void autonomousInit() {
        SmartDashboard.putNumber("Auto Time", DriverStation.getMatchTime());
        m_robotContainer.drivetrain.seedFieldCentric();
        m_robotContainer.vision.setMultiTagOnly(true);   // Fix 5: vision in auto, multi-tag only
        ShotLog.clear();                                 // Fix 5 test prep: fresh log per auto

        m_autonomousCommand = m_robotContainer.getAutonomousCommand();

        if (m_autonomousCommand != null) {
            CommandScheduler.getInstance().schedule(m_autonomousCommand);
        }
    }

    @Override
    public void autonomousPeriodic() {
        m_robotContainer.vision.updatePoseEstimation(m_robotContainer.drivetrain);   // Fix 5
        SmartDashboard.putNumber("Auto Time", DriverStation.getMatchTime());
    }

    @Override
    public void autonomousExit() {
        m_robotContainer.intakeArm.setArmPosition(Constants.Arm.DownSetpointRotations);
        m_robotContainer.vision.updatePoseEstimation(m_robotContainer.drivetrain);
    }

    @Override
    public void teleopInit() {
        m_robotContainer.vision.setMultiTagOnly(false);   // Fix 5
        lastHubActive = true;   // pre-shift default: both hubs active
        rumbleEndTime = 0;
        setTeleopShifts();
        setHubStatus();
        if (m_autonomousCommand != null) {
            CommandScheduler.getInstance().cancel(m_autonomousCommand);
        }
    }

    @Override
    public void teleopPeriodic() {
        m_robotContainer.vision.updatePoseEstimation(m_robotContainer.drivetrain);
        setTeleopShifts();
        setHubStatus();
        SmartDashboard.putNumber("Match Time", DriverStation.getMatchTime());
    }

    @Override
    public void teleopExit() {
        m_robotContainer.setDriverRumble(0);
    }

    @Override
    public void testInit() {
        CommandScheduler.getInstance().cancelAll();
    }

    @Override
    public void testPeriodic() {}

    @Override
    public void testExit() {}

    @Override
    public void simulationInit() {
        // ballSim = new FuelPhysicsSim("Sim/Fuel");
        // ballSim.enable();
        // ballSim.placeFieldBalls();  // spawns all the game pieces

        // // tell it about your robot
        // ballSim.configureRobot(0.82, 0.92, 0.1143,
        //     () -> m_robotContainer.drivetrain.getState().Pose, () -> m_robotContainer.drivetrain.getState().Speeds);
    }

    @Override
    public void simulationPeriodic() {
        Vision.visionSim.update(m_robotContainer.drivetrain.getState().Pose);
        // ballSim.tick();  // runs physics, publishes ball positions to NT

        // when you shoot
        // ballSim.launchBall(new Translation3d(m_robotContainer.drivetrain.getState().Pose.getTranslation()), new Translation3d(10, 10, 10), 20);


    }

    // public void setFieldRobotPose(){
    //     // var pose = m_robotContainer.drivetrain.getState().Pose;
    //     // var pose = m_robotContainer.vision.getEstimatedGlobalPose();
    //     // var wrappedRotation = Rotation2d.fromRadians(
    //     //     Math.IEEEremainder(pose.getRotation().getRadians(), 2 * Math.PI)
    //     // );

    //     // field.setRobotPose(
    //     //     new Pose2d(pose.getTranslation(), wrappedRotation)
    //     // );
    //     SmartDashboard.putData(field);
    // }

    /** Publishes whether our hub is active this shift and pulses driver-1 rumble on every flip. */
    public void setHubStatus() {
        boolean ourHubActive = HubShift.isOurHubActive(
            DriverStation.getGameSpecificMessage(), DriverStation.getAlliance(), DriverStation.getMatchTime());

        SmartDashboard.putBoolean("Teleop/Our Hub Active", ourHubActive);
        SmartDashboard.putString("Teleop/Strategy", ourHubActive ? "SHOOT" : "STOCKPILE / PASS");

        double now = Timer.getFPGATimestamp();
        if (ourHubActive != lastHubActive) {
            rumbleEndTime = now + HUB_FLIP_RUMBLE_SECONDS;
            lastHubActive = ourHubActive;
        }
        m_robotContainer.setDriverRumble(now < rumbleEndTime ? 1.0 : 0.0);
    }

    public void setTeleopShifts(){
        String shift = "";
        double shiftTime = 0;
        double currentTime =DriverStation.getMatchTime();
        if(currentTime > 130){
            shift = "TRANSITION SHIFT";
            shiftTime = currentTime-130;

        } else if(currentTime > 105){
            shift = "SHIFT 1";
            shiftTime = currentTime-105;
        } else if(currentTime > 80){
            shift = "SHIFT 2";
            shiftTime = currentTime-80;
        } else if(currentTime > 55){
            shift = "SHIFT 3";
            shiftTime = currentTime-55;
        }
        else if(currentTime > 30){
            shift = "SHIFT 4";
            shiftTime = currentTime-30;
        } else {
            shift = "END GAME";
            shiftTime = currentTime;
        }
         SmartDashboard.putString("Teleop Shift", shift);
         SmartDashboard.putNumber("Teleop Shift Time", shiftTime);

        // Flash at ~5 Hz during the last 5 seconds of each shift.
        // shiftTime counts down to 0 at every shift boundary, so this
        // condition fires universally regardless of which shift we're in.
        // When a new shift starts, shiftTime jumps back up and flashing stops automatically.
        boolean shiftWarning = shiftTime > 0 && shiftTime < 5.0
            && (long)(Timer.getFPGATimestamp() * 5) % 2 == 0;
        SmartDashboard.putBoolean("Teleop/Shift Warning", shiftWarning);
    }

}

