package org.firstinspires.ftc.teamcode.constants;

import com.acmerobotics.dashboard.config.Config;

/*
 * Theseus-style hood: one Axon MINI aims, no blocking. PLACEHOLDER = set it on the real hood.
 *
 *   hood deg:   0 = all the way up (steepest shot), + = down (flatter), HoodMaxDeg = all the way down
 *   launch deg: angle the ball leaves at, from the floor = HoodUpLaunchDeg - hood deg
 */
@Config
public class HoodConstants {
    // Config name of the hood servo. ShooterSubsystem needs a "blocker" in the config to start,
    // so the hood uses that name and port; nothing here uses it as a blocker
    public static String HoodServoName = "blocker";

    // Hood deg -> servo pos
    public static double HoodGearRatio = 55.0 / 19.0;   // servo deg per hood deg (CAD: 19T pinion, 55T sector)
    public static double HoodServoRangeDeg = 355;       // PLACEHOLDER: travel pos 0 -> 1, set in the Axon programmer
    public static double HoodUpPos = 0.30;              // PLACEHOLDER: servo pos with the hood at 0 deg
    public static boolean HoodReversed = false;         // PLACEHOLDER: true if a higher pos moves the hood up
    public static double HoodMaxDeg = 14;               // CAD: Theseus's travel
    public static double HoodStepDeg = 0.3;             // skip smaller changes: no jitter from a noisy distance

    // By pivot-to-CELL distance (in, ascending). Start values = Theseus, from match video (+-3 deg)
    public static double[] HoodTableDistIn    = {28, 37, 45, 50, 56, 61, 68};
    public static double[] HoodTableLaunchDeg = {74, 73, 72, 69.5, 65.5, 64, 64};
    // Rise with distance = their ball speed. The 3400 level is an estimate: PLACEHOLDER, trim it first
    public static double[] HoodTableRPM       = {3400, 3400, 3400, 3550, 3550, 3600, 3700};

    public static double HoodUpLaunchDeg = 74.5;        // PLACEHOLDER: launch deg with the hood at 0
    public static double HoodDefaultLaunchDeg = 69.5;   // no distance (no pose / CELL not set)

    // HoodSample only
    public static double SampleDistanceIn = 45;         // tape-measured distance, type it in Dashboard
    public static double HoodTrimStep = 0.5;            // deg per d-pad press
}
