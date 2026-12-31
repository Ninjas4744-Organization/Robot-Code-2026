package frc.lib.NinjasLib.statemachine;

import edu.wpi.first.hal.HAL;
import frc.robot.States;
import org.junit.jupiter.api.Test;
import static org.junit.jupiter.api.Assertions.*;

class StateMachineTypeTest {
    enum Wrong { VALUE }
    @Test void robotGetterIsTypedAndWrongEnumIsRejected() {
        assertTrue(HAL.initialize(500, 0));
        StateMachineBase.resetInstance();
        StateMachine.addEdge(States.UNKNOWN, States.RESET);
        assertEquals(States.UNKNOWN, frc.robot.StateMachine.getCurrentState());
        assertNull(frc.robot.StateMachine.getTargetState());
        assertThrows(IllegalStateException.class, () -> StateMachine.getCurrentState(Wrong.class));
        assertThrows(IllegalStateException.class, () -> StateMachine.getTargetState(Wrong.class));
        assertThrows(IllegalStateException.class, () -> StateMachine.getCurrentPath(Wrong.class));
        assertThrows(IllegalStateException.class, () -> StateMachine.getPathTarget(Wrong.class));
    }
}
