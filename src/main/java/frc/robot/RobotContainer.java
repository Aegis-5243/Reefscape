// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import java.util.Set;
import java.util.function.BooleanSupplier;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.PathPlannerAuto;

import edu.wpi.first.math.filter.Debouncer.DebounceType;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Preferences;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.shuffleboard.BuiltInWidgets;
import edu.wpi.first.wpilibj.shuffleboard.Shuffleboard;
import edu.wpi.first.wpilibj.shuffleboard.ShuffleboardTab;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.ConditionalCommand;
import edu.wpi.first.wpilibj2.command.DeferredCommand;
import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.arm.Arm;
import frc.robot.arm.ArmHw;
import frc.robot.controllers.ButtonPadControls;
import frc.robot.controllers.DriverControls;
import frc.robot.controllers.ProConControls;
import frc.robot.controllers.XBoxControls;
import frc.robot.intake.HomeCoral;
import frc.robot.intake.Intake;
import frc.robot.intake.IntakeHw;
import frc.robot.intake.Intake.CoralStates;
import frc.robot.mecanumdrive.DriveSubsystem;
import frc.robot.util.ScoringPositions;
import frc.robot.vision.Vision;
import frc.robot.vision.Vision.Poles;
import frc.robot.elevator.Elevator;
import frc.robot.elevator.ElevatorHw;

/**
 * This class is where the bulk of the robot should be declared. Since
 * Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in
 * the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of
 * the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {
    Field2d field = new Field2d();

    DriveSubsystem driveSubsystem = new DriveSubsystem(field);

    Vision vision;
    Elevator elevator;
    Arm arm;
    Intake intake;

    DriverControls driver;
    ButtonPadControls buttonPad;

    SendableChooser<Command> autoChooser;

    BooleanSupplier isCoralSupplier;

    Zones targetZone;
    boolean isTargetZone;

    ScoringPositions currentPosition;
    ScoringPositions targetPosition;

    /**
     * The container for the robot. Contains subsystems, OI devices, and commands.
     */
    public RobotContainer() {

        elevator = new ElevatorHw();
        arm = new ArmHw();
        intake = new IntakeHw();

        vision = new Vision(driveSubsystem);
        driveSubsystem.setVisionSubsystem(vision);

        vision.enableAprilTags();

        /*
         * The bot will align with the center of the reef (to take off algae) instead of
         * to the sides (to place coral)
         * whenever it is in zone D
         */
        isCoralSupplier = () -> targetZone != Zones.ZoneD;
        vision.addCoralModeSupplier(isCoralSupplier);

        NamedCommands.registerCommand("FineDriveA", driveSubsystem.fineDrivetoPole(Poles.PoleA));
        NamedCommands.registerCommand("ScoreL2or3A", driveAndScoreL2And3Command(Poles.PoleA));
        NamedCommands.registerCommand("ScoreL4A", driveAndScoreL4Command(Poles.PoleA));
        NamedCommands.registerCommand("FineDriveB", driveSubsystem.fineDrivetoPole(Poles.PoleB));
        NamedCommands.registerCommand("ScoreL2or3B", driveAndScoreL2And3Command(Poles.PoleB));
        NamedCommands.registerCommand("ScoreL4B", driveAndScoreL4Command(Poles.PoleB));
        NamedCommands.registerCommand("FineDriveC", driveSubsystem.fineDrivetoPole(Poles.PoleC));
        NamedCommands.registerCommand("ScoreL2or3C", driveAndScoreL2And3Command(Poles.PoleC));
        NamedCommands.registerCommand("ScoreL4C", driveAndScoreL4Command(Poles.PoleC));
        NamedCommands.registerCommand("FineDriveD", driveSubsystem.fineDrivetoPole(Poles.PoleD));
        NamedCommands.registerCommand("ScoreL2or3D", driveAndScoreL2And3Command(Poles.PoleD));
        NamedCommands.registerCommand("ScoreL4D", driveAndScoreL4Command(Poles.PoleD));
        NamedCommands.registerCommand("FineDriveE", driveSubsystem.fineDrivetoPole(Poles.PoleE));
        NamedCommands.registerCommand("ScoreL2or3E", driveAndScoreL2And3Command(Poles.PoleE));
        NamedCommands.registerCommand("ScoreL4E", driveAndScoreL4Command(Poles.PoleE));
        NamedCommands.registerCommand("FineDriveF", driveSubsystem.fineDrivetoPole(Poles.PoleF));
        NamedCommands.registerCommand("ScoreL2or3F", driveAndScoreL2And3Command(Poles.PoleF));
        NamedCommands.registerCommand("ScoreL4F", driveAndScoreL4Command(Poles.PoleF));
        NamedCommands.registerCommand("FineDriveG", driveSubsystem.fineDrivetoPole(Poles.PoleG));
        NamedCommands.registerCommand("ScoreL2or3G", driveAndScoreL2And3Command(Poles.PoleG));
        NamedCommands.registerCommand("ScoreL4G", driveAndScoreL4Command(Poles.PoleG));
        NamedCommands.registerCommand("FineDriveH", driveSubsystem.fineDrivetoPole(Poles.PoleH));
        NamedCommands.registerCommand("ScoreL2or3H", driveAndScoreL2And3Command(Poles.PoleH));
        NamedCommands.registerCommand("ScoreL4H", driveAndScoreL4Command(Poles.PoleH));
        NamedCommands.registerCommand("FineDriveI", driveSubsystem.fineDrivetoPole(Poles.PoleI));
        NamedCommands.registerCommand("ScoreL2or3I", driveAndScoreL2And3Command(Poles.PoleI));
        NamedCommands.registerCommand("ScoreL4I", driveAndScoreL4Command(Poles.PoleI));
        NamedCommands.registerCommand("FineDriveJ", driveSubsystem.fineDrivetoPole(Poles.PoleJ));
        NamedCommands.registerCommand("ScoreL2or3J", driveAndScoreL2And3Command(Poles.PoleJ));
        NamedCommands.registerCommand("ScoreL4J", driveAndScoreL4Command(Poles.PoleJ));
        NamedCommands.registerCommand("FineDriveK", driveSubsystem.fineDrivetoPole(Poles.PoleK));
        NamedCommands.registerCommand("ScoreL2or3K", driveAndScoreL2And3Command(Poles.PoleK));
        NamedCommands.registerCommand("ScoreL4K", driveAndScoreL4Command(Poles.PoleK));
        NamedCommands.registerCommand("FineDriveL", driveSubsystem.fineDrivetoPole(Poles.PoleL));
        NamedCommands.registerCommand("ScoreL2or3L", driveAndScoreL2And3Command(Poles.PoleL));
        NamedCommands.registerCommand("ScoreL4L", driveAndScoreL4Command(Poles.PoleL));
        NamedCommands.registerCommand("FineDriveIntakeL", driveSubsystem.driveToClosestCoralSupply());
        NamedCommands.registerCommand("ElevatorL1Coral", setScoringPosition(ScoringPositions.L1Coral));
        NamedCommands.registerCommand("ElevatorL2Coral", setScoringPosition(ScoringPositions.L2Coral));
        NamedCommands.registerCommand("ElevatorL3Coral", setScoringPosition(ScoringPositions.L3Coral));
        NamedCommands.registerCommand("ElevatorL4Coral", setScoringPosition(ScoringPositions.L4Coral));
        NamedCommands.registerCommand("ElevatorL2Algae", setScoringPosition(ScoringPositions.L2Algae));
        NamedCommands.registerCommand("ElevatorL3Algae", setScoringPosition(ScoringPositions.L3Algae));
        NamedCommands.registerCommand("ElevatorLoading", setScoringPosition(ScoringPositions.LoadingPosition));
        NamedCommands.registerCommand("BackupCoral", intake.backupCoralCommand());
        NamedCommands.registerCommand("RemoveAlgaeWithArm", removeAlgaeWithArmCommand());
        NamedCommands.registerCommand("Intake", new HomeCoral(intake));
        NamedCommands.registerCommand("SourceAndIntakeLeft", fullIntakeWithPathCommand(false));
        NamedCommands.registerCommand("SourceAndIntakeRight", fullIntakeWithPathCommand(true));
        NamedCommands.registerCommand("HomeCoral", new HomeCoral(intake));
        // NamedCommands.registerCommand("HomeCoral", intake.homeCoralCommand());
        NamedCommands.registerCommand("Outtake", intake.outtakeCommand());

        autoChooser = AutoBuilder.buildAutoChooser();
        SmartDashboard.putData("Auto Chooser", autoChooser);

        supplyTelemetry();

        configureBindings();
    }

    private void supplyTelemetry() {
        ShuffleboardTab tab = Shuffleboard.getTab("Teleoperated");
        /* driveSubsystem adds the field (0,0) 6x3 */

        tab.addDouble("Voltage", RobotController::getBatteryVoltage)
                .withWidget(BuiltInWidgets.kVoltageView);

        tab.add("Auto Chooser", autoChooser);

        tab.addBoolean("Has Coral", intake::hasCoral);

        tab.addNumber("Match time", () -> DriverStation.getMatchTime());

        tab.addString("Current Zone", () -> getCurrentZone().name());
        tab.addString("Target Zone", () -> isTargetZone ? targetZone.name() : "none");
        tab.addString("Current Scoring Position", () -> currentPosition != null ? currentPosition.name() : "none");
        tab.addString("Target Scoring Position", () -> targetPosition != null ? targetPosition.name() : "none");

        // Shuffleboard.getTab("Teleoperated").add("Chum Bucket", new Sendable() {
        // @Override
        // public void initSendable(SendableBuilder builder) {
        // builder.setSmartDashboardType("ChumBucket");
        // builder.addDoubleProperty("Elevator Position", () -> elevator.getPosition(),
        // null);
        // builder.addDoubleProperty("Elevator Velocity", () -> elevator.getVelocity(),
        // null);
        // builder.addDoubleProperty("Arm Angle", () -> arm.getAngle(), null);
        // builder.addDoubleProperty("Arm Velocity", () -> arm.getVelocity(), null);
        // builder.addDoubleProperty("Intake Velocity", () -> intake.getVelocity(),
        // null);
        // builder.addBooleanProperty("Intake TOF 1", () -> intake.detectingCoral1(),
        // null);
        // builder.addBooleanProperty("Intake TOF 2", () -> intake.detectingCoral2(),
        // null);
        // }
        // });

        Shuffleboard.getTab("Preferences").add("Reset All Preferences",
                Commands.runOnce(() -> Preferences.removeAll()).ignoringDisable(true));
    }

    boolean pluh = false;

    private void configureBindings() {
        // driver = new ProConControls();
        driver = new XBoxControls();
        buttonPad = new ButtonPadControls();

        Command driveDefaultCommand = driveSubsystem.driveCommandRobotCentric(driver::getDriveX, driver::getDriveY,
                driver::getTurn);
        // BooleanSupplier useMt2Supplier = () ->
        // !CommandScheduler.getInstance().isScheduled(driveDefaultCommand);

        // vision.addMt2Supplier(useMt2Supplier);

        driveSubsystem.setDefaultCommand(driveDefaultCommand);
        elevator.setDefaultCommand(elevator.holdElevator());
        arm.setDefaultCommand(arm.holdArm());
        intake.setDefaultCommand(intake.stopIntakeCommand());

        driver.macroTrigger().whileTrue(
                driveSubsystem.fineDriveToClosestPole(-0.07));
        new Trigger(driver::getIntake).whileTrue(new HomeCoral(intake, true));

        /*
         * Right trigger takes off algae when arm is in algae zone
         * or it outtakes when arm is not in intake zone
         */

        new Trigger(driver::getOuttake).whileTrue(
                new ConditionalCommand(
                        intake.reverseOuttakeCommand(),
                        new ConditionalCommand(
                                new ConditionalCommand(
                                        intake.outtakeCommand(),
                                        Commands.none(),
                                        () -> currentPosition == null
                                                || currentPosition.getType() != ScoringPositions.Type.Algae),
                                removeAlgaeCommand(),
                                isCoralSupplier),
                        () -> currentPosition == ScoringPositions.L1Coral).withName("Outtaking right now"));
        // driver.resetOdo().onTrue(driveSubsystem.resetPoseCommand(new Pose2d(5.7, 6.2,
        // Rotation2d.fromDegrees(-60))));
        Trigger odoTrigger = driver.resetOdo();
        vision.addMt2Supplier(() -> !odoTrigger.getAsBoolean());
        // driver.macroIntakeTrigger().whileTrue(driveSubsystem.driveToPose(new
        // Pose2d(2, 4, new Rotation2d(0))));
        // driver.macroIntakeTrigger().whileTrue(driveSubsystem.driveToClosestCoralSupply());
        driver.macroIntakeTrigger().whileTrue(intake.setPowerCmd(-0.1));

        driver.autoTestTrigger().onTrue(driveSubsystem.resetPoseCommand(new Pose2d(0, 0, Rotation2d.fromDegrees(0))));

        createMacroWithPosition(new Trigger(driver::getL1Command), ScoringPositions.L1Coral);
        createMacroWithPosition(new Trigger(driver::getL2Command), ScoringPositions.L2Coral);
        createMacroWithPosition(new Trigger(driver::getL3Command), ScoringPositions.L3Coral);
        createMacroWithPosition(new Trigger(driver::getL4Command), ScoringPositions.L4Coral);
        createMacroWithPosition(new Trigger(driver::getL2AlgaeCommand), ScoringPositions.L2Algae);
        createMacroWithPosition(new Trigger(driver::getL3AlgaeCommand), ScoringPositions.L3Algae);
        createMacroWithPosition(new Trigger(driver::getLoadingPositionCommand), ScoringPositions.LoadingPosition);

        vision.addForcePoleSupplier(buttonPad.getSideSupplier());
        vision.addForcePoleDirSupplier(buttonPad.getDirSupplier());
    }

    private void createMacroWithPosition(Trigger trigger, ScoringPositions position) {
        trigger.onTrue(setScoringPosition(position));
        trigger.debounce(0.2, DebounceType.kRising).whileTrue(macroWithPosition(position));
    }

    private Command macroWithPosition(ScoringPositions position) {
        return new DeferredCommand(() -> macroWithPositionDeferred(position), Set.of(driveSubsystem, intake))
                .withName("Macro pos " + position.name());
    }

    private Command macroWithPositionDeferred(ScoringPositions position) {
        /* I LOVE WPILIB COMMANDS 🎉🎉🎉 */
        Command result;
        // need to handle set scoring position already called a moment ago

        if (position == ScoringPositions.LoadingPosition) {
            result = new SequentialCommandGroup(
                    driveSubsystem.fineDriveToClosestCoralSupply(),
                    new HomeCoral(intake, true));
        } else if (position == ScoringPositions.L4Coral) {
            // result = Commands.none();
            result = new SequentialCommandGroup(
                    new ParallelCommandGroup(
                            driveSubsystem.fineDriveToClosestPole(0.15)),
                    Commands.waitUntil(() -> currentPosition == position),
                    intake.backupCoralCommand(),
                    driveSubsystem.fineDriveToClosestPole(-0.1),
                    intake.outtakeCommand());

        } else if (position == ScoringPositions.L1Coral) {
            result = new SequentialCommandGroup(
                    driveSubsystem.fineDriveToClosestPole(Units.inchesToMeters(12)),
                    Commands.waitUntil(() -> currentPosition == position),
                    intake.reverseOuttakeCommand());
        } else if (position.getType() == ScoringPositions.Type.Coral) {
            result = new SequentialCommandGroup(
                    driveSubsystem.fineDriveToClosestPole(-0.07),
                    Commands.waitUntil(() -> currentPosition == position),
                    intake.outtakeCommand());
        } else if (position.getType() == ScoringPositions.Type.Algae) {
            result = new SequentialCommandGroup(
                    driveSubsystem.fineDriveToClosestPole(-0.5),
                    Commands.waitUntil(() -> currentPosition == position),
                    removeAlgaeCommand()
                            .alongWith(driveSubsystem.fineDriveToClosestPole(-0.16))
                            .withDeadline(Commands.waitSeconds(3)));
        } else {
            result = Commands.none();
        }

        result.setName("Macro with SSP " + position.name());
        return result;
    }

    private Command driveAndScoreL2And3Command(Poles pole) {
        return driveSubsystem.fineDriveToPole(pole, -0.07)
                .andThen(intake.outtakeCommand())
                .andThen(driveSubsystem.fineDriveToPole(pole, 0.15));
    }

    private Command driveAndScoreL4Command(Poles pole) {
        return new SequentialCommandGroup(
                driveSubsystem.fineDriveToPole(pole, 0.15),
                intake.backupCoralCommand(),
                driveSubsystem.fineDriveToPole(pole, -0.07)
                        .withDeadline(new WaitCommand(3.0)),
                intake.outtakeCommand(),
                driveSubsystem.fineDriveToPole(pole, 0.15));
    }

    private Command fullIntakeWithPathCommand(boolean isRight) {
        return driveSubsystem.fineDriveToCoralSupply(isRight)
                .alongWith(setScoringPosition(ScoringPositions.LoadingPosition))
                .andThen(intake.homeCoralCommand());
    }

    private boolean isCoralUnsafe() {
        return intake.getCoralState() == CoralStates.INWARD || intake.getCoralState() == CoralStates.OUTWARD;
    }

    enum Zones {
        ZoneA, ZoneB, ZoneC, ZoneD, ZoneE, ZoneF
    }

    private Zones getZone(double height, double angle) {
        // Zone A - Intake area with elevator down
        // Zone B - Intake area with elevator up, need to go down to A
        // Zone C - Elevator movement area
        // Zone D - Algae removal
        // Zone E - The positions to be scored from; the arm is potentially
        // ........ intersecting the elevator check intersections on cad
        // ........ before making edits
        // Zone F - The arm definitely intersects the elevator
        if (angle >= 100) {
            return Zones.ZoneD;
        } else if (angle >= 58) {
            return Zones.ZoneC;
        } else if (height < 2 && angle <= 25) {
            return Zones.ZoneA;
        } else if (height < 7 && angle <= 25) {
            return Zones.ZoneB;
        } else if (angle >= 40) {
            return Zones.ZoneE;
        } else {
            return Zones.ZoneF;
        }
    }

    private Zones getCurrentZone() {
        return getZone(elevator.getPosition(), arm.getAngle());
    }

    /*
     * Potential implementations
     * - better approach to detecting coral
     * . - currently using a single sensor within the arm
     * with a refresh period of 24ms
     * 
     * - avoid getting close to the coral recieving zone
     * when not in intake position (Zone A)
     * 
     */

    private Command setScoringPosition(ScoringPositions position) {
        return setScoringPosition(position, true);
    }

    private Command setScoringPosition(ScoringPositions position, boolean isFirst) {
        return new DeferredCommand(() -> setScoringPositionDeferred(position, isFirst), Set.of(elevator, arm))
                .withName("SSP deferred " + position.name());
    }

    private Command setScoringPositionDeferred(ScoringPositions position, boolean isFirst) {
        // state machine like logic from
        // https://github.com/FRC2832/Robot2832-2025Njord/blob/a11e334a0eab59214d62ff34fd51ab5178f034c5/src/main/java/frc/robot/RobotContainer.java#L405
        Zones currZone = getCurrentZone();
        Zones destZone = getZone(elevator.getSetPosition(position), arm.getSetPosition(position));

        Command result = null;

        if (isFirst) {
            if ((destZone != Zones.ZoneA && destZone != Zones.ZoneD) && currentPosition == position) {
                result = Commands.none();
                return result;
            }
            isTargetZone = true;
            targetZone = destZone;
            currentPosition = null;
        }

        if (currZone == Zones.ZoneE || currZone == Zones.ZoneF) { // E or F to C initially since E and F cannot
            result = arm.setAngleCmd(65)
                    .until(() -> arm.getAngle() > 60)
                    .andThen(setScoringPosition(position, false));
        } else if (currZone == destZone) { // Already in the correct zone, no potential collisions
            result = new ParallelCommandGroup(arm.setAngleCmd(position),
                    elevator.setPositionCmd(position));
        } else if (currZone == Zones.ZoneD) { // D to C with elevator then repeat
            result = arm.setAngleCmd(60)
                    .alongWith(elevator.setPositionCmd(position))
                    .until(() -> arm.getAngle() < 65)
                    .andThen(setScoringPosition(position, false));
        } else if (currZone == Zones.ZoneB) { // B to A or C
            if (destZone == Zones.ZoneA) { // B to A
                result = new ParallelCommandGroup(
                        arm.setAngleCmd(position),
                        elevator.setPositionCmd(position));
            } else { // B to A then repeat
                result = new ParallelCommandGroup(
                        elevator.setPositionCmd(0),
                        new HomeCoral(intake).onlyIf(() -> intake.getCoralState() == CoralStates.INWARD))
                                .andThen(setScoringPosition(position, false));
            }
        } else if (currZone == Zones.ZoneA) { // A to B or C
            if (destZone == Zones.ZoneB) { // A to B
                result = new ParallelCommandGroup(
                        arm.setAngleCmd(position),
                        elevator.setPositionCmd(position));
            } else { // A to C then repeat
                if (intake.getCoralState() == CoralStates.INWARD) {
                    result = new HomeCoral(intake).andThen(setScoringPosition(position, false));
                } else {
                    result = arm.setAngleCmd(65)
                            .until(() -> arm.getAngle() > 60)
                            .andThen(setScoringPosition(position, false));
                }
            }
        } else if (currZone == Zones.ZoneC) { // C to A, B, D, or E
            if (destZone == Zones.ZoneB) { // C to B
                if (intake.getCoralState() == CoralStates.INWARD) {
                    result = new HomeCoral(intake).andThen(setScoringPosition(position, false));
                } else {
                    result = elevator.setPositionCmd(0)
                            .andThen(arm.setAngleCmd(position))
                            .andThen(elevator.setPositionCmd(position));
                }
            } else if (destZone == Zones.ZoneA) {
                if (intake.getCoralState() == CoralStates.INWARD) {
                    result = new HomeCoral(intake).andThen(setScoringPosition(position, false));
                } else {
                    result = elevator.setPositionCmd(position)
                            .andThen(arm.setAngleCmd(position));
                }
            } else if (destZone == Zones.ZoneD) {
                result = new ParallelCommandGroup(
                        arm.setAngleCmd(position),
                        elevator.setPositionCmd(position));
            } else if (destZone == Zones.ZoneE) {
                result = elevator.setPositionCmd(position)
                        .andThen(arm.setAngleCmd(position));
            } else {
                result = Commands.none();
            }
        }
        if (result != null) {
            if (isFirst) {
                targetPosition = position;
                result = result.finallyDo(() -> currentPosition = position);
            }
        } else {
            System.out.println("Invalid zones called: " + currZone.name() + " to " + destZone.name());
            isTargetZone = false;
            result = Commands.none();
        }

        result.setName("SSP " + position.name() + " from " + currZone.name() + " to " + position.name());

        return result;
    }

    /**
     * Spins intake and moves elevator up to remove algae
     * Assumes the arm is in algae zone already
     */
    private Command removeAlgaeCommand() {
        return new ParallelCommandGroup(
                new ConditionalCommand( // Only use rollers for algae when no coral is in the arm
                        Commands.none(),
                        intake.setPowerCmd(-0.3),
                        () -> intake.hasCoral())
        // elevator.setPowerCommand(0.1)
        );
    }

    /** For auton, assumes arm is under algae (already driven forward) */
    private Command removeAlgaeWithArmCommand() {
        return new ConditionalCommand(new ParallelCommandGroup(
                // intake.setPowerCmd(-0.3), // maybe maybe not
                // elevator.setPowerCommand(0.1),
                arm.setAngleCmd(80),
                driveSubsystem.driveCommandRobotCentric(() -> -0.05, () -> 0, () -> 0)), Commands.none(),
                () -> getCurrentZone() == Zones.ZoneD);
    }

    public void reset() {
        CommandScheduler.getInstance().cancelAll();

        elevator.stopElevator();
        arm.stopArm();
        intake.stopIntake();
        driveSubsystem.driveCartesian(0, 0, 0);
    }

    /**
     * Use this to pass the autonomous command to the main {@link Robot} class.
     *
     * @return the command to run in autonomous
     */
    public Command getAutonomousCommand() {
        // An example command will be run in autonomous
        // Command auton = m_chooser.getSelected();
        // if (auton == null) auton = Autos.moveForward(5, m_driveSubsystem);
        return autoChooser.getSelected();
    }

}
