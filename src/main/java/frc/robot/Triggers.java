package frc.robot;

import java.lang.Thread.State;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.lib.NinjasLib.loggedcontroller.LoggedCommandController;
import frc.robot.constants.PositionsConstants;

public class Triggers {
    private static LoggedCommandController driverController;
    
    public static void setControllers(LoggedCommandController driverController, LoggedCommandController operatorController) {
        Triggers.driverController = driverController;
    }

   

    public static void configureBindings() {
        driverController.L1().onTrue(StateMachine.changeStateCommand(States.IDLE));

        driverController.L2().onTrue(StateMachine.changeStateCommand(States.PREPARE_DELIVERY));
        driverController.R2().onTrue(StateMachine.changeStateCommand(States.PREPARE_HUB));
        driverController.square().onTrue(StateMachine.changeStateCommand(States.UNJAM_DELIVERY));
        driverController.povDown().onTrue(Commands.runOnce(() -> RobotState.get().resetGyro(RobotContainer.getVision().getMegaTag1Pose() == null ? Rotation2d.kZero : RobotContainer.getVision().getMegaTag1Pose().getRotation())));
        driverController.povLeft().onTrue(Commands.runOnce(() -> RobotState.get().resetGyro(Rotation2d.kZero)));

        driverController.povRight().onTrue(notTest(Commands.runOnce(() -> RobotContainer.resetStatemachines(true))));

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
