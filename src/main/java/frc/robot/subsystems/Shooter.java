package frc.robot.subsystems;

import frc.robot.RobotState;
import frc.robot.States;
import frc.lib.NinjasLib.statemachine.StateSubsystem;
import frc.robot.RobotContainer;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.lib.NinjasLib.controllers.Controller;
import frc.lib.NinjasLib.controllers.ControllerIOInputsAutoLogged;
import frc.lib.NinjasLib.subsystem.IO;
import frc.lib.NinjasLib.subsystem.ISubsystem;
import frc.robot.ShootCalculator;
import frc.robot.constants.GeneralConstants;
import frc.robot.constants.PositionsConstants;
import frc.robot.constants.SubsystemConstants;
import org.littletonrobotics.junction.Logger;

import static frc.robot.States.*;

public class Shooter extends StateSubsystem<States> implements
        ISubsystem.Resettable,
        ISubsystem.VelocityControlled,
        ISubsystem.GoalOriented<Double>,
        ISubsystem.Stoppable
{
    private IO.All<ControllerIOInputsAutoLogged> io;
    private final ControllerIOInputsAutoLogged inputs = new ControllerIOInputsAutoLogged();
    private boolean enabled;

    public Shooter(boolean enabled) {
        this.enabled = enabled;

        if (enabled) {
            if (!GeneralConstants.kRobotMode.isReplay())
                this.io = new IO.BasicIOController(Controller.ControllerType.TalonFX, SubsystemConstants.kShooter);
            else
                this.io = new IO.All<>(){};
            io.setup();
        }

        addStateCommand(RESET, stopCmd());
        addStateCommand(IDLE, stopCmd());
        addStateCommand(INTAKE, stopCmd());
        addStateCommand(CLOSED, stopCmd());

        // UNJAM states have no command, so the wheel keeps its speed while the indexer backs off
        addStateCommand(PREPARE_HUB, Commands.waitUntil(() -> RobotContainer.getSwerve().atGoal()).andThen(autoVelocity(false)));
        addStateCommand(PREPARE_DELIVERY, Commands.waitUntil(() -> RobotContainer.getSwerve().atGoal()).andThen(autoVelocity(true)));
        addStateCommand(HUB, autoVelocity(false));
        addStateCommand(DELIVERY, autoVelocity(true));

        addStateEnd(PREPARE_HUB, RobotState::isShootReady, HUB);
        addStateEnd(PREPARE_DELIVERY, RobotState::isShootReady, DELIVERY);
    }

    @Override
    public void periodic() {
        if (!enabled)
            return;

        io.periodic();
        io.updateInputs(inputs);
        Logger.processInputs("Shooter", inputs);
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
    public boolean atGoal(){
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
        if (!enabled)
            return Commands.none();

        return stopCmd();
    }

    double minDelivery = 55;
    double maxDelivery = 58;
    double deliveryTime = 3;
    private Timer deliveryTimer = new Timer();
    public Command autoVelocity(boolean isDelivery) {
        if (!enabled)
            return Commands.none();

        return Commands.sequence(
            Commands.runOnce(() -> {
                if (isDelivery)
                    deliveryTimer.restart();
            }),
            Commands.run(() -> {
                double speed;
                double virtualDist = ShootCalculator.getShootParams().virtualDist();

                if (isDelivery)
//                    speed = PositionsConstants.Shooter.getDeliverySpeed(virtualDist);
                    speed = MathUtil.clamp(maxDelivery - deliveryTimer.get() * (maxDelivery - minDelivery) / deliveryTime, minDelivery, maxDelivery);
                else
                    speed = PositionsConstants.Shooter.getShootSpeed(virtualDist);

                io.setVelocity(MathUtil.clamp(speed, 0, 95));
            })
        );
    }

    
}
