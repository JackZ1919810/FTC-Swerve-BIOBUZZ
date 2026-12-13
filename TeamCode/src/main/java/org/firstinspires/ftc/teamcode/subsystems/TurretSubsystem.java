package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.constants.SubsystemConstants;

import java.util.Arrays;
import java.util.Locale;

import dev.nextftc.core.commands.Command;
import dev.nextftc.core.commands.utility.NullCommand;
import dev.nextftc.core.subsystems.Subsystem;

public class TurretSubsystem implements Subsystem {

    private static final PwmControl.PwmRange AxonPWMRange = SubsystemConstants.AxonPWMRange;
    private final HardwareMap hardwareMap;
    private ServoImplEx turretLeft, turretRight;
    private AnalogInput feedbackLeft, feedbackRight;
    private double leftMaxVolts, rightMaxVolts;
    private Command defaultCommand = new NullCommand();
    private boolean isInitialized = false;
    private double targetDeg = Double.NaN;
    private double lastLeftPos = Double.NaN;
    private double lastRightPos = Double.NaN;
    private double measuredLeftPos = Double.NaN;
    private double measuredRightPos = Double.NaN;

    private double lastDirectionDeg = Double.NaN;
    private int lastCandidateCount = 0;
    private int unwindCount = 0;

    public TurretSubsystem(HardwareMap hardwareMap) {
        this.hardwareMap = hardwareMap;
    }
    @Override
    public Command getDefaultCommand() {
        return defaultCommand;
    }
    public void setDefaultCommand(Command defaultCommand) {
        this.defaultCommand = defaultCommand;
    }

    @Override
    public void initialize(){
        turretLeft = hardwareMap.get(ServoImplEx.class, "turretLeft");
        turretRight = hardwareMap.get(ServoImplEx.class, "turretRight");

        // no signal until the first setPosition
        turretLeft.setPwmRange(AxonPWMRange);
        turretRight.setPwmRange(AxonPWMRange);

        turretLeft.setDirection(ServoImplEx.Direction.REVERSE);
        turretRight.setDirection(ServoImplEx.Direction.REVERSE);

        feedbackLeft = hardwareMap.get(AnalogInput.class, "turretEncoderL");
        feedbackRight = hardwareMap.get(AnalogInput.class, "turretEncoderR");
        leftMaxVolts = feedbackLeft.getMaxVoltage();
        rightMaxVolts = feedbackRight.getMaxVoltage();

        targetDeg = Double.NaN;
        lastLeftPos = Double.NaN;
        lastRightPos = Double.NaN;
        lastDirectionDeg = Double.NaN;
        lastCandidateCount = 0;
        unwindCount = 0;
        isInitialized = true;
    }

    @Override
    public void periodic(){
        if (!isInitialized) return;

        readFeedback();   // telemetry only

        if (Double.isNaN(targetDeg)) return;   // servos limp until the first command

        double leftPos = degToPos(targetDeg);

        if (leftPos != lastLeftPos){
            turretLeft.setPosition(leftPos);
            lastLeftPos = leftPos;
        }

        // same gear: right follows left
        double rightPos = Range.clip(leftPos + rightTrim(), 0.0, 1.0);

        if (rightPos != lastRightPos){
            turretRight.setPosition(rightPos);
            lastRightPos = rightPos;
        }
    }

    // ----- feedback (telemetry and calibration only) -----

    private void readFeedback() {
        measuredLeftPos = feedbackToPos(feedbackLeft.getVoltage(), leftMaxVolts,
                SubsystemConstants.TurretLeftFeedbackCenterDeg, SubsystemConstants.TurretLeftFeedbackReversed);
        measuredRightPos = feedbackToPos(feedbackRight.getVoltage(), rightMaxVolts,
                SubsystemConstants.TurretRightFeedbackCenterDeg, SubsystemConstants.TurretRightFeedbackReversed);
    }

    /** Feedback volts -> servo pos: angle = V / Vmax * 360; pos = 0.5 + wrap(angle - center) / range. */
    public static double feedbackToPos(double volts, double maxVolts, double centerDeg, boolean reversed) {
        double angle = volts / maxVolts * 360.0;
        double fromCenter = normalizeDeg(angle - centerDeg);
        if (reversed) fromCenter = -fromCenter;
        return 0.5 + fromCenter / SubsystemConstants.TurretServoRangeDeg;
    }

    /** Left pos, turret forward. */
    public static double centerPos() {
        return SubsystemConstants.TurretCenterPos;
    }

    /** Right pos - left pos. */
    public static double rightTrim() {
        return SubsystemConstants.TurretRightTrim;
    }

    /** Turret deg per full servo travel (355 * 1.0 = 355). */
    private static double degPerPos() {
        return SubsystemConstants.TurretServoRangeDeg * SubsystemConstants.TurretGearRatio;
    }

    /** Lowest reachable angle: limit or servo travel. */
    public static double minDeg() {
        double lowestLeftPos = Math.max(0.0, -rightTrim());      // keeps right >= 0
        return Math.max(SubsystemConstants.TurretMinDeg, (lowestLeftPos - centerPos()) * degPerPos());
    }

    /** Highest reachable angle: limit or servo travel. */
    public static double maxDeg() {
        double highestLeftPos = Math.min(1.0, 1.0 - rightTrim()); // keeps right <= 1
        return Math.min(SubsystemConstants.TurretMaxDeg, (highestLeftPos - centerPos()) * degPerPos());
    }

    /** e.g. "-172.5 to 172.5 deg, blind 15 deg around 180". */
    public static String reachStatus() {
        double lo = minDeg();
        double hi = maxDeg();
        String reach = String.format(Locale.US, "%.1f to %.1f deg", lo, hi);
        double blind = 360.0 - (hi - lo);
        if (blind <= 0) return reach + ", full circle";
        return reach + String.format(Locale.US, ", blind %.0f deg around %.0f", blind, normalizeDeg((lo + hi) / 2 + 180));
    }

    // ----- math -----

    public static double clipToLimits (double deg){
        double lo = minDeg();
        double hi = Math.max(lo, maxDeg());   // never inside out
        return Range.clip(deg, lo, hi);
    }

    public static double normalizeDeg (double deg){
        return deg - 360 * Math.ceil((deg-180)/360);
    }

    private double degToPos(double turretDeg){
        double pos = centerPos() + turretDeg / degPerPos();
        return Range.clip(pos, 0, 1);
    }

    /** Angles for a direction (a - 360, a, a + 360) within [minDeg, maxDeg]. */
    public static double[] reachablePositions(double directionDeg, double minDeg, double maxDeg){
        double a = normalizeDeg(directionDeg);

        double[] found = new double[3];
        int count = 0;

        double[] candidates = {a - 360.0, a, a + 360.0};

        for (int i = 0; i < candidates.length; i++){
            double candidate = candidates[i];
            if (candidate >= minDeg && candidate <= maxDeg) {
                found[count] = candidate;
                count = count + 1;
            }
        }

        return Arrays.copyOf(found,count);
    }

    // ----- setting positions -----

    /** Direct angle, no wrapping. */
    public void setTargetDeg (double deg){
        if (Double.isNaN(deg)) return;
        targetDeg = clipToLimits(deg);
    }

    /** Direction -> closest reachable angle (math note, part 7). */
    public void setTargetDirection(double directionDeg){
        if (Double.isNaN(directionDeg)) return;

        double direction = normalizeDeg(directionDeg);
        double current = getTargetDeg();
        double[] candidates = reachablePositions(directionDeg, minDeg(), maxDeg());

        lastDirectionDeg = direction;
        lastCandidateCount = candidates.length;

        if (candidates.length == 0) {
            // blind spot: the limit on the side we're on (no flip-flop when the aim jitters across 180)
            double lo = minDeg();
            double hi = maxDeg();
            double toHi = Math.abs(hi - current);
            double toLo = Math.abs(current - lo);
            if (toHi == toLo) {   // e.g. centered: the angularly closer limit
                toHi = Math.abs(normalizeDeg(direction - hi));
                toLo = Math.abs(normalizeDeg(direction - lo));
            }
            setTargetDeg(toHi <= toLo ? hi : lo);
            return;
        }

        double best = candidates[0];
        for (int i = 0; i < candidates.length; i++){
            double candidate = candidates[i];
            if(Math.abs(candidate - current) < Math.abs(best - current)){
                best = candidate;
            }
        }

        if(Math.abs(best - current) > 180.0) unwindCount++;

        setTargetDeg(best);
    }

    public void center(){
        setTargetDeg(0.0);
    }

    // ----- reading -----

    public double getTargetDeg(){
        return Double.isNaN(targetDeg) ? 0.0 : targetDeg;
    }

    public double getCommandPos(){
        return lastLeftPos;
    }

    public double getRightCommandPos(){
        return lastRightPos;
    }

    /** From the feedback wire, this loop. */
    public double getMeasuredLeftPos(){
        return measuredLeftPos;
    }

    /** From the feedback wire, this loop. */
    public double getMeasuredRightPos(){
        return measuredRightPos;
    }

    public double getLastLDirectionDeg(){
        return lastDirectionDeg;
    }

    public int getLastCandidateCount(){
        return lastCandidateCount;
    }

    public int getUnwindCount(){
        return unwindCount;
    }
}
