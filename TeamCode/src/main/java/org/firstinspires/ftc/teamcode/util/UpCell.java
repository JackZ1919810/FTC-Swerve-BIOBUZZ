package org.firstinspires.ftc.teamcode.util;

/** Which of our CELLS faces up; driver-set, UNKNOWN at start. */
public enum UpCell {
    UNKNOWN, AUDIENCE, REAR;

    /** CELL on the driver's right / left (red: audience on the right; blue: on the left). */
    public static UpCell onDriversSide(boolean red, boolean right) {
        return right == red ? AUDIENCE : REAR;
    }
}
