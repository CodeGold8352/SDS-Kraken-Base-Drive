// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.FollowPathCommand;
import com.pathplanner.lib.path.PathConstraints;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;

import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.Vision;

public class RobotContainer {
    private double MaxSpeed = 1.0 * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed
    private double MaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond); // 3/4 of a rotation per second max angular velocity

    /* Setting up bindings for necessary control of the swerve drive platform */
    private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1) // Add a 10% deadband
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive motors
    private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
    private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt();

    private final Telemetry logger = new Telemetry(MaxSpeed);

    private final CommandXboxController joystick = new CommandXboxController(0);

    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();

    /* Limelight AprilTag corrections to the drivetrain's position estimate */
    private final Vision vision = new Vision(drivetrain);

    /*
     * Auto picker on the dashboard; lists every auto in src/main/deploy/pathplanner/autos.
     * That includes Choreo autos (PathPlanner's "Choreo" auto folder): they run .traj files
     * from src/main/deploy/choreo through the same path follower, PID, and red-side flipping.
     * See docs/CHOREO.md.
     */
    private final SendableChooser<Command> autoChooser;

    /* Drive-to-spot target: the Square Test start, (2, 3) m facing 0° (blue side; mirrored on red) */
    private final Pose2d squareStartPose = new Pose2d(2.0, 3.0, Rotation2d.kZero);

    /*
     * Speed limits for drive-to-spot, kept slow for first tests:
     * 1.5 m/s and 3 m/s² (same top speed as the Square Test), 1 turn/s and 2 turns/s².
     */
    private final PathConstraints driveToSpotConstraints = new PathConstraints(
        1.5, 3.0, RotationsPerSecond.of(1.0).in(RadiansPerSecond), RotationsPerSecond.of(2.0).in(RadiansPerSecond));

    public RobotContainer() {
        // Named commands let PathPlanner autos call our code. They must be registered
        // BEFORE the autos are built, or PathPlanner won't find them.
        NamedCommands.registerCommand("Vision On", vision.setEnabledCommand(true));
        NamedCommands.registerCommand("Vision Off", vision.setEnabledCommand(false));

        // Default selection is the Square Test; pick others (PathPlanner or Choreo) from the "Auto Mode" chooser
        autoChooser = AutoBuilder.buildAutoChooser("Square Test");
        SmartDashboard.putData("Auto Mode", autoChooser);

        configureBindings();

        // Warm up PathPlanner's path-following code so the first auto doesn't stutter
        CommandScheduler.getInstance().schedule(FollowPathCommand.warmupCommand());
    }

    private void configureBindings() {
        // Note that X is defined as forward according to WPILib convention,
        // and Y is defined as to the left according to WPILib convention.
        drivetrain.setDefaultCommand(
            // Drivetrain will execute this command periodically
            drivetrain.applyRequest(() ->
                drive.withVelocityX(-joystick.getLeftY() * MaxSpeed) // Drive forward with negative Y (forward)
                    .withVelocityY(-joystick.getLeftX() * MaxSpeed) // Drive left with negative X (left)
                    .withRotationalRate(-joystick.getRightX() * MaxAngularRate) // Drive counterclockwise with negative X (left)
            )
        );

        // Idle while the robot is disabled. This ensures the configured
        // neutral mode is applied to the drive motors while disabled.
        final var idle = new SwerveRequest.Idle();
        RobotModeTriggers.disabled().whileTrue(
            drivetrain.applyRequest(() -> idle).ignoringDisable(true)
        );

        joystick.a().whileTrue(drivetrain.applyRequest(() -> brake));
        joystick.b().whileTrue(drivetrain.applyRequest(() ->
            point.withModuleDirection(new Rotation2d(joystick.getLeftY(), -joystick.getLeftX()))
        ));

        // Run SysId routines when holding back/start and X/Y.
        // Note that each routine should be run exactly once in a single log.
        joystick.back().and(joystick.y()).whileTrue(drivetrain.sysIdDynamic(Direction.kForward));
        joystick.back().and(joystick.x()).whileTrue(drivetrain.sysIdDynamic(Direction.kReverse));
        joystick.start().and(joystick.y()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kForward));
        joystick.start().and(joystick.x()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kReverse));

        // Reset the field-centric heading on left bumper press.
        joystick.leftBumper().onTrue(drivetrain.runOnce(drivetrain::seedFieldCentric));

        // Hold right bumper: PathPlanner plans a path from where we are to the Square Test start
        // and drives it. Let go to stop and take back control.
        joystick.rightBumper().whileTrue(
            AutoBuilder.pathfindToPoseFlipped(squareStartPose, driveToSpotConstraints)
        );

        // An auto may have turned vision off; always drive teleop with vision on
        RobotModeTriggers.teleop().onTrue(vision.setEnabledCommand(true));

        drivetrain.registerTelemetry(logger::telemeterize);
    }

    public Command getAutonomousCommand() {
        /* Run the auto selected in the "Auto Mode" chooser (built in PathPlanner) */
        return autoChooser.getSelected();
    }
}
