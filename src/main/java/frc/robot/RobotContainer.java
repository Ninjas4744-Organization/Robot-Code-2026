package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.lib.NinjasLib.commands.DetachedCommand;
import frc.lib.NinjasLib.loggedcontroller.LoggedCommandController;
import frc.lib.NinjasLib.loggedcontroller.LoggedCommandControllerIO;
import frc.lib.NinjasLib.loggedcontroller.LoggedCommandControllerIOPS5;
import frc.lib.NinjasLib.statemachine.RobotStateBase;
import frc.lib.NinjasLib.statemachine.StateMachineBase;
import frc.lib.NinjasLib.swerve.Swerve;
import frc.lib.NinjasLib.swerve.SwerveSpeeds;
import frc.robot.constants.GeneralConstants;
import frc.robot.constants.SubsystemConstants;
import frc.robot.subsystems.*;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

import java.util.List;

import static frc.robot.States.*;

public class RobotContainer {
    private static SwerveSubsystem swerveSubsystem;
    private static VisionSubsystem visionSubsystem;
    private static Intake intake;
    private static IntakeRail intakeRail;
    private static Indexer indexer;
    private static Shooter shooter;
    private static Accelerator accelerator;
    private static StateMachineBase<States> stateMachine;

    private LoggedCommandController driverController;
    private LoggedCommandController operatorController;
    private static LoggedDashboardChooser<Command> autoChooser;
    private ShootCalculator shootCalculator;
    private NinjasTimebar timebar;
    private Field2d logField = new Field2d();

    public RobotContainer() {
        if (!GeneralConstants.kRobotMode.isReplay()) {
            driverController = new LoggedCommandController("Driver", new LoggedCommandControllerIOPS5(GeneralConstants.kDriverControllerPort));
            operatorController = new LoggedCommandController("Operator", new LoggedCommandControllerIOPS5(GeneralConstants.kOperatorControllerPort));
        } else {
            driverController = new LoggedCommandController("Driver", new LoggedCommandControllerIO() {});
            operatorController = new LoggedCommandController("Operator", new LoggedCommandControllerIO() {});
        }

        swerveSubsystem = new SwerveSubsystem(true, false, driverController::getLeftX, driverController::getLeftY, driverController::getRightX, driverController::getRightY);
        RobotStateBase.set(new RobotState(SubsystemConstants.kSwerve.chassis.kinematics));
        visionSubsystem = new VisionSubsystem();
        shootCalculator = new ShootCalculator();

        intake = new Intake(true);
        intakeRail = new IntakeRail(true);
        indexer = new Indexer(true);
        shooter = new Shooter(true);
        accelerator = new Accelerator(true);

        createStateMachine();

        configureAuto();
        Triggers.setControllers(driverController, operatorController);
        Triggers.configureBindings();
        Triggers.configureTestBindings();
        Triggers.configureTriggers();

        if (GeneralConstants.kRobotMode.isSim()) {
            Simulation.setup();
        }

        timebar = new NinjasTimebar("Timebar");
    }

    public static SwerveSubsystem getSwerve() { return swerveSubsystem; }
    public static VisionSubsystem getVision() { return visionSubsystem; }
    public static Intake getIntake() { return intake; }
    public static IntakeRail getIntakeRail() { return intakeRail; }
    public static Indexer getIndexer() { return indexer; }
    public static Shooter getShooter() { return shooter; }
    public static Accelerator getAccelerator() { return accelerator; }
    public static StateMachineBase<States> getStateMachine() { return stateMachine; }

    private static void createStateMachine() {
        stateMachine = new StateMachineBase<>(States.class);
        stateMachine.setName("Robot");
        defineEdges();
        List.<StateSubsystem>of(swerveSubsystem, intake, intakeRail, indexer, shooter, accelerator)
            .forEach(subsystem -> subsystem.defineStates(stateMachine));
        stateMachine.printGraph();
    }

    /** Which states can follow which. What happens in them is in the subsystems. */
    private static void defineEdges() {
        stateMachine.addEdge(UNKNOWN, List.of(RESET, DEPLOY));
        stateMachine.addEdge(RESET, INTAKE);
        stateMachine.addEdge(DEPLOY, List.of(INTAKE, IDLE));

        stateMachine.addEdge(IDLE, INTAKE);
        stateMachine.addEdge(INTAKE, IDLE);
        stateMachine.addEdge(INTAKE, SNAP_ANGLE);
        stateMachine.addEdge(SNAP_ANGLE, INTAKE);

        stateMachine.addEdge(List.of(IDLE, INTAKE, DEPLOY, SNAP_ANGLE, PREPARE_HUB, HUB, UNJAM_HUB,
            PREPARE_DELIVERY, DELIVERY, UNJAM_DELIVERY, UNJAM, REVERSE_BALLS), CLOSED);
        stateMachine.addEdge(CLOSED, List.of(INTAKE, IDLE));

        stateMachine.addEdge(List.of(IDLE, INTAKE, CLOSED, DEPLOY, REVERSE_BALLS), List.of(PREPARE_HUB, PREPARE_DELIVERY));
        stateMachine.addEdge(PREPARE_HUB, HUB);
        stateMachine.addEdge(PREPARE_DELIVERY, DELIVERY);
        stateMachine.addEdge(List.of(PREPARE_HUB, PREPARE_DELIVERY, UNJAM_HUB, UNJAM_DELIVERY, UNJAM, REVERSE_BALLS), INTAKE);

        stateMachine.addEdge(HUB, List.of(UNJAM_HUB, REVERSE_BALLS));
        stateMachine.addEdge(UNJAM_HUB, HUB);
        stateMachine.addEdge(DELIVERY, List.of(UNJAM_DELIVERY, REVERSE_BALLS));
        stateMachine.addEdge(UNJAM_DELIVERY, DELIVERY);

        stateMachine.addEdge(List.of(IDLE, INTAKE, CLOSED, DEPLOY, PREPARE_HUB, PREPARE_DELIVERY), UNJAM);
    }

    /** The state the robot is in, or on its way to. */
    private static States heading() {
        return stateMachine.isTransitioning() ? stateMachine.getTargetState() : stateMachine.getCurrentState();
    }

    public static boolean isShooting() {
        States heading = heading();
        return heading == PREPARE_HUB || heading == HUB || heading == PREPARE_DELIVERY || heading == DELIVERY;
    }

    public static boolean isFeeding() {
        return stateMachine.isInStates(HUB, DELIVERY);
    }

    /** Start shooting according to the shooting mode. */
    public static void shoot(ShootingMode mode) {
        if (!isShooting())
            intakeRail.clearPumpRequest();

        stateMachine.changeStateForce(mode == ShootingMode.HUB ? PREPARE_HUB : PREPARE_DELIVERY);
    }

    /** Hard pump the intake rail, while preparing or shooting. */
    public static void requestPump() {
        if (isShooting())
            intakeRail.requestPump();
    }

    /** Shoot without waiting for the shooter to be ready. */
    public static void shootNow() {
        if (stateMachine.getCurrentState() == PREPARE_HUB)
            stateMachine.changeState(HUB);
        else if (stateMachine.getCurrentState() == PREPARE_DELIVERY)
            stateMachine.changeState(DELIVERY);
    }

    public static void stopShooting() {
        States heading = heading();
        stateMachine.changeStateForce(heading == HUB || heading == DELIVERY ? REVERSE_BALLS : INTAKE);
    }

    public static void unjam() {
        switch (heading()) {
            case HUB -> stateMachine.changeState(UNJAM_HUB);
            case DELIVERY -> stateMachine.changeState(UNJAM_DELIVERY);
            default -> stateMachine.changeState(UNJAM);
        }
    }

    private void configureAuto() {
        AutoBuilder.configure(
            RobotState.get()::getRobotPose,
            RobotState.get()::setRobotPose,
            Swerve.getInstance()::getSpeeds,
            swerveSubsystem::setAutoInput,
            SubsystemConstants.kAutonomyConfig,
            SubsystemConstants.kSwerve.special.robotConfig,
            () -> false
        );

        NamedCommands.registerCommand("Shoot", new DetachedCommand(Commands.sequence(
            Commands.runOnce(() -> shoot(ShootingMode.HUB)),
            Commands.waitSeconds(1.5),
            Commands.runOnce(() -> requestPump())
        )));

        NamedCommands.registerCommand("Stop", Commands.sequence(
            swerveSubsystem.stopCmd(),
            Commands.runOnce(() -> stopShooting())
        ));

        autoChooser = new LoggedDashboardChooser<>("Auto Chooser", AutoBuilder.buildAutoChooser());
    }

    public void controllerPeriodic() {
        driverController.periodic();
        operatorController.periodic();
    }

    public void periodic() {
        SwerveSpeeds robotVel = Swerve.getInstance().getSpeeds();

        Logger.recordOutput("Robot Speed", robotVel.getSpeed());
        Logger.recordOutput("Robot Acceleration", swerveSubsystem.getAcceleration());

        Logger.recordOutput("Hub Active", RobotState.isHubActive());
        Logger.recordOutput("Shift Time", Math.ceil(RobotState.timeUntilShiftChange()));

        logField.setRobotPose(RobotState.get().getRobotPose());
        logField.getObject("Target").setPose(new Pose2d(ShootCalculator.getShootParams().virtualTarget(), Rotation2d.kZero));
        SmartDashboard.putData("Field", logField);

//        if ((DriverStation.isAutonomousEnabled() && (RobotController.getFPGATime() - Robot.autoStartTime) / 1000000.0 > 19.5)
//            || (DriverStation.isTeleopEnabled() && (RobotController.getFPGATime() - Robot.teleopStartTime) / 1000000.0 > 139.5)) {
//            shootMachine.changeStateForce(ShootMachine.ShootState.IDLE);
//            intake.changeStateForce(Intake.IntakeStates.IDLE);
//        }

        if(GeneralConstants.kRobotMode.isSim()) {
            Simulation.periodic();
        }

        timebar.update();
    }

    public static Command getAutonomousCommand() {
        return autoChooser.get();
    }

    public void reset() {
        if (GeneralConstants.kRobotMode.isSim())
            Simulation.reset();

        RobotState.setShootingMode(ShootingMode.HUB);

        if (DriverStation.isTeleop()) {
            if (GeneralConstants.kRobotMode.isComp()) {
                resetStatemachines(false);
                Swerve.getInstance().setMaxSkidAcceleration(SubsystemConstants.kSwerve.limits.maxSkidAcceleration);
                Swerve.getInstance().setMaxForwardAcceleration(SubsystemConstants.kSwerve.limits.maxForwardAcceleration);
            } else {
                resetStatemachines(true);
                Swerve.getInstance().setMaxSkidAcceleration(SubsystemConstants.kSwerve.limits.maxSkidAcceleration);
                Swerve.getInstance().setMaxForwardAcceleration(SubsystemConstants.kSwerve.limits.maxForwardAcceleration);
            }
        } else {
            resetStatemachines(false);
            Swerve.getInstance().setMaxSkidAcceleration(Double.MAX_VALUE);
            Swerve.getInstance().setMaxForwardAcceleration(Double.MAX_VALUE);
        }
    }

    public static void resetStatemachines(boolean resetIntakeRail) {
        intakeRail.clearPumpRequest();
        stateMachine.assumeState(UNKNOWN);
        stateMachine.changeStateForce(resetIntakeRail ? RESET : DEPLOY);

        swerveSubsystem.reset();
    }
}
