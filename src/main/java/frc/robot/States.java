package frc.robot;

/** The states of the whole robot. */
public enum States {
    UNKNOWN,
    /** Homes the intake rail against its limit switch */
    RESET,
    /** Driving, intake open and stopped */
    IDLE,
    /** Driving, intake open and collecting */
    INTAKE,
    /** Intake rail closed */
    CLOSED,
    PREPARE_HUB,
    HUB,
    UNJAM_HUB,
    PREPARE_DELIVERY,
    DELIVERY,
    UNJAM_DELIVERY,
    /** Unjam while not shooting */
    UNJAM,

}
