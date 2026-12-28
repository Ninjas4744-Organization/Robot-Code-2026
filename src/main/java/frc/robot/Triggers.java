package frc.robot;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.lib.NinjasLib.loggedcontroller.LoggedCommandController;
import frc.robot.constants.FieldConstants;
import frc.robot.constants.PositionsConstants;

public class Triggers {
    private static LoggedCommandController driverController;
    private static LoggedCommandController operatorController;
    
    public static void setControllers(LoggedCommandController driverController, LoggedCommandController operatorController) {
        Triggers.driverController = driverController;
        Triggers.operatorController = operatorController;
    }

    public static void configureTriggers() {
        new Trigger(() -> FieldConstants.atAllianceZone() && RobotContainer.getVision().isResettedPose() && DriverStation.isTeleopEnabled()).onTrue(Commands.runOnce(() -> {
            RobotState.setShootingMode(ShootingMode.HUB);
        }));

        new Trigger(() -> FieldConstants.atNeutralZone() && RobotContainer.getVision().isResettedPose() && DriverStation.isTeleopEnabled()).onTrue(Commands.runOnce(() -> {
            RobotState.setShootingMode(ShootingMode.DELIVERY);
        }));
    }

    public static void configureBindings() {
        driverController.L1().onTrue(notTest(Commands.runOnce(() -> {
            RobotContainer.getSwerve().stop();
            RobotContainer.stopShooting();
        })));

        driverController.R2().onTrue(notTest(Commands.runOnce(() -> {
            if (RobotContainer.isShooting())
                RobotContainer.requestPump();
            else
                RobotContainer.shoot(RobotState.getShootingMode());
        })));

        driverController.R3().onTrue(notTest(Commands.runOnce(() ->
            RobotContainer.getStateMachine().changeState(States.SNAP_ANGLE)
        )));

        driverController.cross().onTrue(notTest(Commands.runOnce(() -> RobotState.setShootingMode(ShootingMode.HUB))));
        driverController.square().onTrue(notTest(Commands.runOnce(() -> RobotState.setShootingMode(ShootingMode.DELIVERY))));

        driverController.povDown().onTrue(Commands.runOnce(() -> RobotState.get().resetGyro(RobotContainer.getVision().getMegaTag1Pose() == null ? Rotation2d.kZero : RobotContainer.getVision().getMegaTag1Pose().getRotation())));
        driverController.povLeft().onTrue(Commands.runOnce(() -> RobotState.get().resetGyro(Rotation2d.kZero)));

        driverController.povRight().onTrue(notTest(Commands.runOnce(() -> RobotContainer.resetStatemachines(true))));

        driverController.L2().onTrue(notTest(Commands.runOnce(() -> RobotContainer.shootNow())));



        operatorController.triangle().whileTrue(notTest(Commands.startEnd(
            () -> RobotContainer.getIntakeRail().setPercent(0.5),
            () -> RobotContainer.getIntakeRail().setPercent(0)
        )));
        operatorController.cross().onTrue(notTest(Commands.runOnce(() -> RobotContainer.getStateMachine().changeStateForce(States.CLOSED))));

        operatorController.R1().onTrue(notTest(Commands.runOnce(() -> RobotContainer.getStateMachine().changeState(States.INTAKE))));
        operatorController.L1().onTrue(notTest(Commands.runOnce(() -> RobotContainer.getStateMachine().changeState(States.IDLE))));

        operatorController.povRight().onTrue(notTest(Commands.runOnce(() -> RobotContainer.resetStatemachines(true))));

        operatorController.circle().onTrue(notTest(Commands.runOnce(() -> RobotContainer.unjam())));

        operatorController.square().onTrue(notTest(Commands.runOnce(() -> {
            RobotContainer.getIntakeRail().setEncoder(PositionsConstants.IntakeRail.kOpen.get());
        })));
    }

    private static Command inTest(Command command) {
        return command.onlyIf(DriverStation::isTest);
    }

    private static Command notTest(Command command) {
        return command.unless(DriverStation::isTest);
    }

    public static void configureTestBindings() {
        driverController.L1().toggleOnTrue(inTest(Commands.startEnd(() -> RobotContainer.getVision().setEnabled(false), () -> RobotContainer.getVision().setEnabled(true))));
        driverController.L2().onTrue(inTest(Commands.runOnce(() -> RobotState.get().setOdometryOnlyRobotPose(RobotContainer.getVision().getLastVisionPose()))));

        driverController.circle().whileTrue(inTest(Commands.startEnd(
            () -> RobotContainer.getIntakeRail().setPercent(0.5),
            () -> RobotContainer.getIntakeRail().setPercent(0)
        )));

        driverController.square().whileTrue(inTest(Commands.startEnd(
            () -> RobotContainer.getIntakeRail().setPercent(-0.5),
            () -> RobotContainer.getIntakeRail().setPercent(0)
        )));

        driverController.R2().whileTrue(inTest(Commands.startEnd(
            () -> {
                RobotContainer.getShooter().setVelocity(20);
                RobotContainer.getAccelerator().setVelocity(PositionsConstants.Accelerator.kAccelerate.get());
                RobotContainer.getIndexer().setVelocity(PositionsConstants.Indexer.kIndex.get());
                RobotContainer.getIntake().setVelocity(PositionsConstants.Intake.kIntake.get());
            },
            () -> {
                RobotContainer.getShooter()    .stop();
                RobotContainer.getAccelerator().stop();
                RobotContainer.getIndexer()    .stop();
                RobotContainer.getIntake()     .stop();
            }
        )));
    }
}
