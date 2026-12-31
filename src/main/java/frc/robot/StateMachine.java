package frc.robot;

import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.lib.NinjasLib.commands.StateEndCommand;
import java.util.List;
import java.util.function.BooleanSupplier;

/** Robot-specific, type-safe access to the shared state machine. */
public final class StateMachine {
    private StateMachine() {}

    /** While transitioning, returns the state being left. */
    public static States getCurrentState() {
        return frc.lib.NinjasLib.statemachine.StateMachine.getCurrentState(States.class);
    }
    /** The state being entered, or null. */
    public static States getTargetState() {
        return frc.lib.NinjasLib.statemachine.StateMachine.getTargetState(States.class);
    }
    public static States getPathTarget() {
        return frc.lib.NinjasLib.statemachine.StateMachine.getPathTarget(States.class);
    }
    public static List<States> getCurrentPath() {
        return frc.lib.NinjasLib.statemachine.StateMachine.getCurrentPath(States.class);
    }
    public static boolean isTransitioning() { return frc.lib.NinjasLib.statemachine.StateMachine.isTransitioning(); }
    public static boolean isRunningPath() { return frc.lib.NinjasLib.statemachine.StateMachine.isRunningPath(); }
    public static boolean isInStates(States... states) { return frc.lib.NinjasLib.statemachine.StateMachine.isInStates(states); }
    public static boolean canTransitionTo(States state) { return frc.lib.NinjasLib.statemachine.StateMachine.canTransitionTo(state); }
    public static boolean canTransitionTo(States start, States end) { return frc.lib.NinjasLib.statemachine.StateMachine.canTransitionTo(start, end); }

    public static void addEdge(States start, States end) { frc.lib.NinjasLib.statemachine.StateMachine.addEdge(start, end); }
    public static void addEdge(List<States> start, List<States> end) { frc.lib.NinjasLib.statemachine.StateMachine.addEdge(start, end); }
    public static void addEdge(List<States> start, States end) { frc.lib.NinjasLib.statemachine.StateMachine.addEdge(start, end); }
    public static void addEdge(States start, List<States> end) { frc.lib.NinjasLib.statemachine.StateMachine.addEdge(start, end); }
    public static void addBiEdge(States first, States second) { frc.lib.NinjasLib.statemachine.StateMachine.addBiEdge(first, second); }
    public static void addBiEdge(List<States> first, List<States> second) { frc.lib.NinjasLib.statemachine.StateMachine.addBiEdge(first, second); }
    public static void addBiEdge(List<States> first, States second) { frc.lib.NinjasLib.statemachine.StateMachine.addBiEdge(first, second); }
    public static void addBiEdge(States first, List<States> second) { frc.lib.NinjasLib.statemachine.StateMachine.addBiEdge(first, second); }
    public static void addOmniEdge(States end) { frc.lib.NinjasLib.statemachine.StateMachine.addOmniEdge(end); }
    public static void addStateCommand(SubsystemBase subsystem, States state, Command command) { frc.lib.NinjasLib.statemachine.StateMachine.addStateCommand(subsystem, state, command); }
    public static void addAtState(SubsystemBase subsystem, States state, BooleanSupplier condition) { frc.lib.NinjasLib.statemachine.StateMachine.addAtState(subsystem, state, condition); }
    public static void addStateAction(SubsystemBase subsystem, States state, Command command) { frc.lib.NinjasLib.statemachine.StateMachine.addStateAction(subsystem, state, command); }
    public static void addStateEnd(SubsystemBase subsystem, States state, BooleanSupplier condition, States next) { frc.lib.NinjasLib.statemachine.StateMachine.addStateEnd(subsystem, state, condition, next); }
    public static void addStateEnd(SubsystemBase subsystem, States state, Time time, States next) { frc.lib.NinjasLib.statemachine.StateMachine.addStateEnd(subsystem, state, time, next); }
    public static void addStateEnd(SubsystemBase subsystem, States state, StateEndCommand command, States next) { frc.lib.NinjasLib.statemachine.StateMachine.addStateEnd(subsystem, state, command, next); }
    public static void changeState(States state) { frc.lib.NinjasLib.statemachine.StateMachine.changeState(state); }
    public static void changeStateForce(States state) { frc.lib.NinjasLib.statemachine.StateMachine.changeStateForce(state); }
    public static void forceState(States state) { frc.lib.NinjasLib.statemachine.StateMachine.forceState(state); }
    public static void assumeState(States state) { frc.lib.NinjasLib.statemachine.StateMachine.assumeState(state); }
    public static void runStatesPath(States state) { frc.lib.NinjasLib.statemachine.StateMachine.runStatesPath(state); }
    public static Command changeStateCommand(States state) { return frc.lib.NinjasLib.statemachine.StateMachine.changeStateCommand(state); }
    public static Command changeStateForceCommand(States state) { return frc.lib.NinjasLib.statemachine.StateMachine.changeStateForceCommand(state); }
    public static Command forceStateCommand(States state) { return frc.lib.NinjasLib.statemachine.StateMachine.forceStateCommand(state); }
    public static void printGraph() { frc.lib.NinjasLib.statemachine.StateMachine.printGraph(); }
}
