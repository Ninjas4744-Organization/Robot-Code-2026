package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Seconds;
import frc.robot.States;
import frc.lib.NinjasLib.statemachine.StateMachineBase;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.lib.NinjasLib.commands.LoopCommand;
import frc.lib.NinjasLib.controllers.Controller;
import frc.lib.NinjasLib.controllers.ControllerIOInputsAutoLogged;
import frc.lib.NinjasLib.subsystem.IO;
import frc.robot.constants.GeneralConstants;
import frc.robot.constants.PositionsConstants;
import frc.robot.constants.SubsystemConstants;
import org.littletonrobotics.junction.Logger;

import static frc.robot.States.*;

public class IntakeRail extends SubsystemBase implements StateSubsystem {
    private IO.All<ControllerIOInputsAutoLogged> io;
    private final ControllerIOInputsAutoLogged inputs = new ControllerIOInputsAutoLogged();
    private boolean enabled;
    private boolean pumpRequested;

    public IntakeRail(boolean enabled) {
        this.enabled = enabled;

        if (enabled) {
            if (!GeneralConstants.kRobotMode.isReplay())
                this.io = new IO.BasicIOController(Controller.ControllerType.TalonFX, SubsystemConstants.kIntakeRail);
            else
                this.io = new IO.All<>() {};

            io.setup();
        }
    }

    @Override
    public void periodic() {
        if (!enabled)
            return;

        io.periodic();

        io.updateInputs(inputs);
        Logger.processInputs("Intake Rail", inputs);
    }

    /** Drives into the closed limit switch */
    public Command home() {
        return setPercentCmd(-0.25);
    }

    public Command open() {
        return Commands.runOnce(() -> setPosition(PositionsConstants.IntakeRail.kOpen.get()));
    }

    public Command close() {
        return Commands.runOnce(() -> setPosition(PositionsConstants.IntakeRail.kClose.get()));
    }

    /** Opening at the start of a match */
    public Command deploy() {
        return Commands.sequence(
            Commands.runOnce(this::resetVirtualLimits),
            Commands.waitSeconds(0.5),
            open()
        );
    }

    /** Pumps three times, then stays low */
    public Command hardPump() {
        return Commands.sequence(
            new LoopCommand(
                Commands.sequence(
                    setPercentCmd(0.25),
                    Commands.waitUntil(() -> getPosition() > PositionsConstants.IntakeRail.kHardPumpHighThresh.get())
                        .withTimeout(0.7),
                    setPercentCmd(-0.25),
                    Commands.waitUntil(() -> getPosition() < PositionsConstants.IntakeRail.kHardPumpLowThresh.get() || isReset())
                        .withTimeout(0.7)
                ),
                3
            ),
            Commands.runOnce(() -> setPosition(PositionsConstants.IntakeRail.kHardPumpLowThresh.get()))
        );
    }

    /** Never finishes */
    public Command softPump() {
        return Commands.repeatingSequence(
            setPercentCmd(0.15),
            Commands.waitUntil(() -> getPosition() > PositionsConstants.IntakeRail.kSoftPumpHighThresh.get())
                .withTimeout(0.7),
            setPercentCmd(-0.15),
            Commands.waitUntil(() -> getPosition() < PositionsConstants.IntakeRail.kSoftPumpLowThresh.get() || isReset())
                .withTimeout(0.7)
        );
    }

    public boolean isHomed() {
        return isReset();
    }

    private boolean isReset() {
        return !enabled || inputs.LimitSwitches[0];
    }

    public boolean isOpen() {
        return !enabled || inputs.LimitSwitches[1] || isNear(PositionsConstants.IntakeRail.kOpen.get());
    }

    public boolean isClosed() {
        return !enabled || inputs.LimitSwitches[0] || isNear(PositionsConstants.IntakeRail.kClose.get());
    }

    private boolean isNear(double position) {
        return Math.abs(inputs.Position - position) < SubsystemConstants.kIntakeRail.real.control.positionGoalTolerance;
    }

    private void resetVirtualLimits() {
        if (enabled)
            io.resetVirtualLimits();
    }

    public void setPercent(double percent) {
        if (!enabled)
            return;

        io.setPercent(percent);
    }

    public Command setPercentCmd(double percent) {
        return Commands.runOnce(() -> setPercent(percent));
    }

    private double getPosition() {
        if (!enabled)
            return 0;

        return inputs.Position;
    }

    private void setPosition(double position) {
        if (!enabled)
            return;

        io.setPosition(position);
    }

    public void setEncoder(double position) {
        io.setEncoder(position);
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
        machine.addStateCommand(RESET, home());
        machine.addAtState(RESET, this::isHomed);
        // Keep pushing into the switch a bit after it clicks
        machine.addStateEnd(RESET, Seconds.of(0.2), INTAKE);

        machine.addStateCommand(DEPLOY, deploy());
        machine.addStateEnd(DEPLOY, this::isOpen, INTAKE);

        machine.addStateCommand(CLOSED, close());
        machine.addAtState(CLOSED, this::isClosed);

        machine.addStateCommand(IDLE, open());
        machine.addStateCommand(INTAKE, open());
        machine.addStateCommand(SNAP_ANGLE, open());
        machine.addStateCommand(UNJAM, open());
        machine.addStateCommand(REVERSE_BALLS, open());

        machine.addStateCommand(PREPARE_HUB, pumpOnRequest());
        machine.addStateCommand(PREPARE_DELIVERY, pumpOnRequest());
        machine.addStateCommand(HUB, pumpWhileShooting());
        machine.addStateCommand(DELIVERY, pumpWhileShooting());
        machine.addStateCommand(UNJAM_HUB, softPump());
        machine.addStateCommand(UNJAM_DELIVERY, softPump());
    }

    /** Hard pump the next time the current state allows it */
    public void requestPump() {
        pumpRequested = true;
    }

    public void clearPumpRequest() {
        pumpRequested = false;
    }

    private Command pumpOnRequest() {
        return Commands.sequence(
            open(),
            Commands.waitUntil(() -> pumpRequested),
            Commands.runOnce(this::clearPumpRequest),
            hardPump()
        );
    }

    /** Soft pumps while shooting, with a hard pump whenever asked to */
    private Command pumpWhileShooting() {
        return Commands.sequence(
            open(),
            Commands.waitSeconds(0.8).until(() -> pumpRequested),
            Commands.sequence(
                softPump().until(() -> pumpRequested),
                Commands.runOnce(this::clearPumpRequest),
                hardPump(),
                Commands.waitUntil(DriverStation::isTeleopEnabled)
            ).repeatedly()
        );
    }
}
