package frc.robot.subsystems;

import frc.lib.NinjasLib.commands.StateEndCommand;
import frc.robot.States;
import frc.lib.NinjasLib.statemachine.StateSubsystem;
import frc.robot.constants.PositionsConstants;
import frc.robot.RobotContainer;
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

public class Accelerator extends StateSubsystem<States> implements
        ISubsystem.Resettable,
        ISubsystem.VelocityControlled,
        ISubsystem.GoalOriented<Double>,
        ISubsystem.Stoppable
{
    private IO.All<ControllerIOInputsAutoLogged> io;
    private final ControllerIOInputsAutoLogged inputs = new ControllerIOInputsAutoLogged();
    private boolean enabled;
    private static final double kJamCurrent = 82;

    public Accelerator(boolean enabled) {
        this.enabled = enabled;

        if (enabled) {
            if (!GeneralConstants.kRobotMode.isReplay())
                this.io = new IO.BasicIOController(Controller.ControllerType.TalonFX, SubsystemConstants.kAccelerator);
            else
                this.io = new IO.All<>(){};
            io.setup();
        }

        addStateCommand(RESET, stopCmd());
        addStateCommand(IDLE, stopCmd());
        addStateCommand(INTAKE, stopCmd());
        addStateCommand(CLOSED, stopCmd());
        addStateCommand(UNJAM, stopCmd());
        addStateCommand(UNJAM_HUB, stopCmd());
        addStateCommand(UNJAM_DELIVERY, stopCmd());

        addStateCommand(PREPARE_HUB, Commands.waitUntil(() -> RobotContainer.getSwerve().atGoal()).andThen(accelerate()));
        addStateCommand(PREPARE_DELIVERY, Commands.waitUntil(() -> RobotContainer.getSwerve().atGoal()).andThen(accelerate()));
        addStateCommand(HUB, accelerate());
        addStateCommand(DELIVERY, accelerate());

        // A current spike means a jam
        addStateEnd(HUB, () -> getCurrent() > kJamCurrent, UNJAM_HUB);
        addStateEnd(DELIVERY, () -> getCurrent() > kJamCurrent, UNJAM_DELIVERY);
    }

    @Override
    public void periodic() {
        if (!enabled)
            return;

        io.periodic();
        io.updateInputs(inputs);
        Logger.processInputs("Accelerator", inputs);
    }

    @Override
    public void setVelocity(double velocity) {
        if (!enabled)
            return;

        io.setVelocity(velocity);
    }

    @Override
    public Command setVelocityCmd(double velocity) {
        return Commands.runOnce(() -> setVelocity(velocity));
    }

    @Override
    public double getVelocity() {
        if (!enabled)
            return 0;

        return inputs.Velocity;
    }

    @Override
    public void stop() {
        if (!enabled)
            return;

        io.stopMotor();
    }

    @Override
    public Command stopCmd() {
        return Commands.runOnce(this::stop);
    }

    @Override
    public boolean isReset() {
        if (!enabled)
            return true;

        return Math.abs(inputs.Velocity) < 5;
    }

    @Override
    public Command reset() {
        return stopCmd();
    }

    @Override
    public boolean atGoal() {
        if (!enabled)
            return true;

        return inputs.AtGoal;
    }

    @Override
    public Double getGoal() {
        if (!enabled)
            return 0.0;

        return inputs.Goal;
    }

    public double getCurrent() {
        return inputs.StatorCurrent;
    }

    private Command accelerate() {
        return setVelocityCmd(PositionsConstants.Accelerator.kAccelerate.get());
    }
}
