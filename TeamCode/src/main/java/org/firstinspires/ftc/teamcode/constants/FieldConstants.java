package org.firstinspires.ftc.teamcode.constants;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.teamcode.util.FieldMath;
import org.firstinspires.ftc.teamcode.util.Pose2d;
import org.firstinspires.ftc.teamcode.util.Rotation2d;
import org.firstinspires.ftc.teamcode.util.Translation2d;

/*
 * BIOBUZZ (2026-2027), FTC field frame, inches:
 *   origin = field center, +Y = away from the Red Wall (toward Blue),
 *   +X = toward the AUDIENCE (red is on the audience's left, so X points at the audience),
 *   heading = degrees counterclockwise from +X (90 = facing away from the Red Wall).
 * Pose2d stores meters, so the helpers below convert.
 */
@Config
public class FieldConstants {
    // ----- HIVE (Competition Manual 9.6, Figures 9-9, 9-10, 9-11, 9-17) -----
    // The HIVE Structure is at the field center. Each alliance has one HIVE: a seesaw along X with a CELL
    // at each end. Only the upward-facing CELL scores. Its opening is the CELL's outer end, so it faces
    // away from the center: the audience CELL opens toward +X, the rear CELL toward -X (tilted 30 deg up).
    public static double CellXIn = 17;          // opening center, distance from the field center along X (estimate, +/-1.5: MEASURE)
    public static double HiveYIn = 13;         // HIVE center line, distance from the field center along Y (25.5 / 2)
    public static double CellOpeningZIn = 58.3;   // opening center height above the TILES (for shooter RPM / hood later)
    public static double MaxApproachDeg = 60;     // farther than this off the opening's facing direction = wrong side

    // ----- Auto start poses: the robot center (the point the OTOS tracks). MEASURE these on the field -----
    // G304: start touching the perimeter wall, fully on your own side (red: Y < 0, blue: Y > 0),
    // not in the LOADING ZONE and not touching a FLOWER. The walls are about 70.5 in from the center.
    // Red: against the audience wall, in line with the red HIVE, front facing the red wall.
    // The heading must match how the robot really sits: TeleOp's field-centric drive and the turret aim use it
    public static double RedStartXIn = 65.75;
    public static double RedStartYIn = -12.5;
    public static double RedStartHeadingDeg = -90;     // front facing the red wall (-Y)
    public static double BlueStartXIn = -65.75;        // blue = red turned 180 deg about the field center
    public static double BlueStartYIn = 12.5;
    public static double BlueStartHeadingDeg = 90;      // front facing the blue wall (+Y)

    // ----- Wait-shoot-park auto start: next to the FLOWER beside our parking zone. PLACEHOLDER: MEASURE -----
    // Same G304 rules as above. The guess: touching the rear wall (center 6.25 in off it), between the
    // rear-wall FLOWER (about Y -24.5) and the parking corner, front facing the rear wall (-X).
    // Can be set in Dashboard before INIT (read when INIT is pressed)
    // The turret angle and RPM in RedAutoWaitShootPark / BlueAutoWaitShootPark are worked out from this pose:
    // redo them when it changes
    public static double RedParkStartXIn = -64.25;
    public static double RedParkStartYIn = -40;
    public static double RedParkStartHeadingDeg = 180;
    public static double BlueParkStartXIn = 64.25;      // blue = red turned 180 deg about the field center
    public static double BlueParkStartYIn = 40;
    public static double BlueParkStartHeadingDeg = 0;

    // ----- TeleOp field reset (gamepad 1 Square): the corner next to our parking zone -----
    // Robot pushed into the corner, touching both walls. It's 12.5 x 12.5 in, so its center is 6.25 in
    // from each wall. A square robot fits the corner 4 ways: the heading says which way it must face.
    // Red: the rear / red-wall corner, back against the rear wall, front facing the audience (+X)
    public static double RedStartXInTele = -65.75;
    public static double RedStartYInTele = -65.75;
    public static double RedStartHeadingDegTele = 0;

    // Blue = red turned 180 deg about the field center (like the start poses): the audience / blue-wall
    // corner, back against the audience wall, front facing the rear wall (-X)
    public static double BlueStartXInTele = 65.75;
    public static double BlueStartYInTele = 65.75;
    public static double BlueStartHeadingDegTele = 180;

    // ----- TeleOp field reset 2 (gamepad 1 Circle): the other corner on our own wall -----
    // Same rules as above: pushed into the corner touching both walls, facing the heading below.
    // Red: the audience / red-wall corner, back against the audience wall, front facing the rear wall (-X)
    public static double RedStartXInTeleCircle = 65.75;
    public static double RedStartYInTeleCircle = -65.75;
    public static double RedStartHeadingDegTeleCircle = 180;

    // Blue = red turned 180 deg about the field center: the rear / blue-wall corner,
    // back against the rear wall, front facing the audience (+X)
    public static double BlueStartXInTeleCircle = -65.75;
    public static double BlueStartYInTeleCircle = 65.75;
    public static double BlueStartHeadingDegTeleCircle = 0;

    // OTOS sensor measured from the robot center: forward and left are positive. MEASURE
    public static double OtosForwardIn = 0;
    public static double OtosLeftIn = 0;

    // Turret pivot measured from the robot center: forward and left are positive. MEASURE
    public static double TurretPivotForwardIn = 0;
    public static double TurretPivotLeftIn = 0;

    public static double AimTrimDeg = 0;          // added to every aim angle: + aims further left (CCW)
    public static double MinAimDistanceIn = 12;   // closer than this, keep the last target

    // TeleOp: the field heading each driver calls "forward" (they stand behind their own wall)
    public static double RedDriverForwardDeg = 90;
    public static double BlueDriverForwardDeg = -90;

    /** Center of a CELL opening. Red HIVE at -Y, blue at +Y; audience CELL at +X, rear CELL at -X. */
    public static Translation2d cell(boolean red, boolean audienceCell) {
        return FieldMath.inches(audienceCell ? CellXIn : -CellXIn, red ? -HiveYIn : HiveYIn);
    }

    /** Field direction a CELL opening faces: 0 deg (+X, audience) or 180 deg (-X, rear). */
    public static double cellFacingDeg(boolean audienceCell) {
        return audienceCell ? 0 : 180;
    }

    public static Pose2d startPose(boolean red) {
        return red ? Pose2d.fromInches(RedStartXIn, RedStartYIn, Rotation2d.fromDegrees(RedStartHeadingDeg))
                   : Pose2d.fromInches(BlueStartXIn, BlueStartYIn, Rotation2d.fromDegrees(BlueStartHeadingDeg));
    }

    /** Wait-shoot-park auto start: next to the FLOWER beside this alliance's parking zone. */
    public static Pose2d parkStartPose(boolean red) {
        return red ? Pose2d.fromInches(RedParkStartXIn, RedParkStartYIn, Rotation2d.fromDegrees(RedParkStartHeadingDeg))
                   : Pose2d.fromInches(BlueParkStartXIn, BlueParkStartYIn, Rotation2d.fromDegrees(BlueParkStartHeadingDeg));
    }

    /** TeleOp field reset spot (gamepad 1 Square): this alliance's corner next to its parking zone. */
    public static Pose2d teleResetPose(boolean red) {
        return red ? Pose2d.fromInches(RedStartXInTele, RedStartYInTele, Rotation2d.fromDegrees(RedStartHeadingDegTele))
                   : Pose2d.fromInches(BlueStartXInTele, BlueStartYInTele, Rotation2d.fromDegrees(BlueStartHeadingDegTele));
    }

    /** TeleOp field reset spot 2 (gamepad 1 Circle): the other corner on this alliance's wall. */
    public static Pose2d teleResetPoseCircle(boolean red) {
        return red ? Pose2d.fromInches(RedStartXInTeleCircle, RedStartYInTeleCircle,
                             Rotation2d.fromDegrees(RedStartHeadingDegTeleCircle))
                   : Pose2d.fromInches(BlueStartXInTeleCircle, BlueStartYInTeleCircle,
                             Rotation2d.fromDegrees(BlueStartHeadingDegTeleCircle));
    }

    public static Rotation2d driverForward(boolean red) {
        return Rotation2d.fromDegrees(red ? RedDriverForwardDeg : BlueDriverForwardDeg);
    }
}
