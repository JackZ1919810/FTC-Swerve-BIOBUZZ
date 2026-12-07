package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.constants.SubsystemConstants;

import java.util.Arrays;

import dev.nextftc.core.commands.Command;
import dev.nextftc.core.commands.utility.NullCommand;
import dev.nextftc.core.subsystems.Subsystem;

public class TurretSubsystem implements Subsystem {

    private static final PwmControl.PwmRange AxonPWMRange = SubsystemConstants.AxonPWMRange;
    private static final double ZERO_FILTER = 0.2;   // 0..1, zero smoothing during INIT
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

    // Hand-set zero: static, survives Auto -> TeleOp, reset on power cycle.
    // Locked at the first command (Axons hold from then on)
    private static boolean zeroLocked = false;
    private static double zeroCenterPos = Double.NaN;   // left pos, turret forward
    private static double zeroRightTrim = Double.NaN;   // right pos - left pos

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

        // servos limp until the first command: reading = hand-set forward
        readFeedback();
        if (!zeroLocked) updateZero();

        if (Double.isNaN(targetDeg)) return;

        zeroLocked = true;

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

    // ----- hand-set zero -----

    private void readFeedback() {
        measuredLeftPos = feedbackToPos(feedbackLeft.getVoltage(), leftMaxVolts,
                SubsystemConstants.TurretLeftFeedbackCenterDeg, SubsystemConstants.TurretLeftFeedbackReversed);
        measuredRightPos = feedbackToPos(feedbackRight.getVoltage(), rightMaxVolts,
                SubsystemConstants.TurretRightFeedbackCenterDeg, SubsystemConstants.TurretRightFeedbackReversed);
    }

    /** Low-pass filtered zero. */
    private void updateZero() {
        double trim = measuredRightPos - measuredLeftPos;
        if (Double.isNaN(zeroCenterPos)) {
            zeroCenterPos = measuredLeftPos;
            zeroRightTrim = trim;
        } else {
            zeroCenterPos += ZERO_FILTER * (measuredLeftPos - zeroCenterPos);
            zeroRightTrim += ZERO_FILTER * (trim - zeroRightTrim);
        }
    }

    /** Feedback volts -> servo pos: angle = V / Vmax * 360; pos = 0.5 + wrap(angle - center) / range. */
    public static double feedbackToPos(double volts, double maxVolts, double centerDeg, boolean reversed) {
        double angle = volts / maxVolts * 360.0;
        double fromCenter = normalizeDeg(angle - centerDeg);
        if (reversed) fromCenter = -fromCenter;
        return 0.5 + fromCenter / SubsystemConstants.TurretServoRangeDeg;
    }

    /** Left pos, turret forward: hand-set zero or constant. */
    public static double centerPos() {
        return useZero() ? zeroCenterPos : SubsystemConstants.TurretCenterPos;
    }

    /** Right pos - left pos: hand-set zero or constant. */
    public static double rightTrim() {
        return useZero() ? zeroRightTrim : SubsystemConstants.TurretRightTrim;
    }

    private static boolean useZero() {
        return SubsystemConstants.TurretZeroFromFeedback && !Double.isNaN(zeroCenterPos);
    }

    /** Turret deg per full servo travel (350 * 1.3 = 455). */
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

    /** Reach covers a full circle. */
    public static boolean reachesEveryDirection() {
        return maxDeg() - minDeg() >= 360.0;
    }

    public static String getZeroStatus() {
        if (!useZero()) return "CONSTANTS (SubsystemConstants)";
        return zeroLocked ? "LOCKED (hand-set this power-on)" : "MEASURING: point the turret straight forward";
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

        if(candidates.length == 0) return;   // none reachable: hold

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
