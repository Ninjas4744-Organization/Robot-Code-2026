package frc.robot.subsystems;

import frc.robot.States;
import frc.lib.NinjasLib.statemachine.StateMachineBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.lib.NinjasLib.controllers.Controller;
import frc.lib.NinjasLib.controllers.ControllerIOInputsAutoLogged;
import frc.lib.NinjasLib.subsystem.IO;
import frc.robot.constants.GeneralConstants;
import frc.robot.constants.PositionsConstants;
import frc.robot.constants.SubsystemConstants;
import org.littletonrobotics.junction.Logger;

import static frc.robot.States.*;

public class Intake extends SubsystemBase implements StateSubsystem {
    private IO.All<ControllerIOInputsAutoLogged> io;
    private final ControllerIOInputsAutoLogged inputs = new ControllerIOInputsAutoLogged();
    private boolean enabled;

    private int highCurrentFrames = 0;
    private static final int kHighCurrentThreshold = 75;
    private static final int kHighCurrentThresholdFrames = 6;

    public Intake(boolean enabled) {
        this.enabled = enabled;

        if (enabled) {
            if (!GeneralConstants.kRobotMode.isReplay())
                this.io = new IO.BasicIOController(Controller.ControllerType.TalonFX, SubsystemConstants.kIntake);
            else
                this.io = new IO.All<>(){};
            io.setup();
        }
    }

    @Override
    public void periodic() {
        if (!enabled)
            return;

        io.periodic();

        if (Math.abs(inputs.StatorCurrent) >= kHighCurrentThreshold)
            highCurrentFrames++;
        else
            highCurrentFrames = 0;

        io.updateInputs(inputs);
        Logger.processInputs("Intake", inputs);
    }

    /** Runs the intake, spitting out for a moment whenever it jams. Never finishes. */
    public Command collect() {
        return Commands.sequence(
            Commands.runOnce(() -> {
                highCurrentFrames = 0;
                setVelocity(PositionsConstants.Intake.kIntake.get());
            }),
            Commands.waitUntil(() -> highCurrentFrames >= kHighCurrentThresholdFrames),
            setVelocityCmd(PositionsConstants.Intake.kOuttake.get()),
            Commands.waitSeconds(0.1)
        ).repeatedly();
    }

    public void setVelocity(double velocity) {
        if (!enabled)
            return;

        io.setVelocity(velocity);
    }

    public Command setVelocityCmd(double velocity) {
        return Commands.runOnce(() -> setVelocity(velocity));
    }

    public double getVelocity() {
        if (!enabled)
            return 0;

        return inputs.Velocity;
    }

    public void stop() {
        if (!enabled)
            return;

        io.stopMotor();
    }

    public Command stopCmd() {
        return Commands.runOnce(this::stop);
    }

    @Override
    public void defineStates(StateMachineBase<States> machine) {
        machine.addStateCommand(IDLE, stopCmd());

        machine.addStateCommand(RESET, collect());
        machine.addStateCommand(DEPLOY, collect());
        machine.addStateCommand(INTAKE, collect());
        machine.addStateCommand(CLOSED, collect());
        machine.addStateCommand(SNAP_ANGLE, collect());
        machine.addStateCommand(PREPARE_HUB, collect());
        machine.addStateCommand(HUB, collect());
        machine.addStateCommand(UNJAM_HUB, collect());
        machine.addStateCommand(PREPARE_DELIVERY, collect());
        machine.addStateCommand(DELIVERY, collect());
        machine.addStateCommand(UNJAM_DELIVERY, collect());
        machine.addStateCommand(UNJAM, collect());
        machine.addStateCommand(REVERSE_BALLS, collect());
    }
}
