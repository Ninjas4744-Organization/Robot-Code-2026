package frc.robot;

/** The states of the whole robot. */
public enum States {
    UNKNOWN,
    /** Homes the intake rail against its limit switch */
    RESET,
    /** Opens the intake rail at the start of a match */
    DEPLOY,
    /** Driving, intake open and stopped */
    IDLE,
    /** Driving, intake open and collecting */
    INTAKE,
    /** Intake rail closed */
    CLOSED,
    SNAP_ANGLE,
    PREPARE_HUB,
    HUB,
    UNJAM_HUB,
    PREPARE_DELIVERY,
    DELIVERY,
    UNJAM_DELIVERY,
    /** Unjam while not shooting */
    UNJAM,
    /** Empties the indexer after shooting */
    REVERSE_BALLS,
}
