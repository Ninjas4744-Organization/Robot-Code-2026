package frc.robot.subsystems;

import static edu.wpi.first.units.Units.Seconds;
import frc.robot.States;
import frc.lib.NinjasLib.statemachine.StateSubsystem;
import frc.robot.constants.PositionsConstants;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.lib.NinjasLib.controllers.Controller;
import frc.lib.NinjasLib.controllers.ControllerIOInputsAutoLogged;
import frc.lib.NinjasLib.subsystem.IO;
import frc.lib.NinjasLib.subsystem.ISubsystem;
import frc.robot.constants.GeneralConstants;
import frc.robot.constants.SubsystemConstants;
import org.littletonrobotics.junction.Logger;

import static frc.robot.States.*;

public class Indexer extends StateSubsystem<States> implements
    ISubsystem.Resettable,
    ISubsystem.VelocityControlled,
    ISubsystem.PercentControlled,
    ISubsystem.Stoppable
{
    private IO.All<ControllerIOInputsAutoLogged> io;
    private final ControllerIOInputsAutoLogged inputs = new ControllerIOInputsAutoLogged();
    private boolean enabled;

    public Indexer(boolean enabled) {
        this.enabled = enabled;
        if (enabled) {
            if (!GeneralConstants.kRobotMode.isReplay())
                this.io = new IO.BasicIOController(Controller.ControllerType.TalonFX, SubsystemConstants.kIndexer);
            else
                this.io = new IO.All<>(){};
            io.setup();
        }

        addStateCommand(RESET, stopCmd());
        addStateCommand(IDLE, stopCmd());
        addStateCommand(INTAKE, stopCmd());
        addStateCommand(CLOSED, stopCmd());
        addStateCommand(PREPARE_HUB, stopCmd());
        addStateCommand(PREPARE_DELIVERY, stopCmd());

        addStateCommand(HUB, setVelocityCmd(PositionsConstants.Indexer.kIndex.get()));
        addStateCommand(DELIVERY, setVelocityCmd(PositionsConstants.Indexer.kIndex.get()));

        addStateCommand(UNJAM, setVelocityCmd(PositionsConstants.Indexer.kIndexBack.get()));
        addStateCommand(UNJAM_HUB, setVelocityCmd(PositionsConstants.Indexer.kIndexBack.get()));
        addStateCommand(UNJAM_DELIVERY, setVelocityCmd(PositionsConstants.Indexer.kIndexBack.get()));

        addAtState(UNJAM, this::isReversed);
        addAtState(UNJAM_HUB, this::isReversed);
        addAtState(UNJAM_DELIVERY, this::isReversed);

        addStateEnd(UNJAM, Seconds.of(0.5), INTAKE);
        addStateEnd(UNJAM_HUB, Seconds.of(0.5), HUB);
        addStateEnd(UNJAM_DELIVERY, Seconds.of(0.5), DELIVERY);
    }

    @Override
    public void periodic() {
        if (!enabled) return;
        io.periodic();
        io.updateInputs(inputs);
        Logger.processInputs("Indexer", inputs);
    }

    @Override
    public void setVelocity(double velocity) {
        if (!enabled) return;
        io.setVelocity(velocity);
    }

    @Override
    public Command setVelocityCmd(double velocity) {
        return Commands.runOnce(() -> setVelocity(velocity));
    }

    @Override
    public double getVelocity() {
        return enabled ? inputs.Velocity : 0;
    }

    @Override
    public void stop() {
        if (!enabled) return;
        io.stopMotor();
    }

    @Override
    public Command stopCmd() {
        return Commands.runOnce(this::stop);
    }

    @Override
    public boolean isReset() {
        return !enabled || Math.abs(inputs.Velocity) < 5;
    }

    @Override
    public Command reset() {
        return stopCmd();
    }

    @Override
    public void setPercent(double percent) {
        if (!enabled) return;
        io.setPercent(percent);
    }

    @Override
    public Command setPercentCmd(double percent) {
        return Commands.runOnce(() -> setPercent(percent));
    }

    @Override
    public double getOutput() {
        return enabled ? inputs.Output : 0;
    }

    private boolean isReversed() {
        return getVelocity() < 20;
    }
}
