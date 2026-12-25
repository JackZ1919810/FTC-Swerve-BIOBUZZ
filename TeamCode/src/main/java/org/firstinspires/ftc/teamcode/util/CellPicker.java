package org.firstinspires.ftc.teamcode.util;

import org.firstinspires.ftc.teamcode.constants.FieldConstants;

/**
 * Picks the CELL on the robot's side of the HIVE: +X = audience, -X = rear. The other one opens away from us.
 * Does NOT know which CELL is up: the driver goes to the upward side.
 */
public class CellPicker {
    private boolean picked = false;
    private boolean audience = false;

    /** True = audience CELL. Switches only CellSwitchIn past the middle, so it can't flicker there. */
    public boolean pickAudience(Translation2d pivot) {
        double xIn = pivot.getX() / Pose2d.METERS_PER_INCH;
        if (!picked) {
            audience = xIn >= 0;
            picked = true;
        } else if (audience && xIn < -FieldConstants.CellSwitchIn) {
            audience = false;
        } else if (!audience && xIn > FieldConstants.CellSwitchIn) {
            audience = true;
        }
        return audience;
    }
}
