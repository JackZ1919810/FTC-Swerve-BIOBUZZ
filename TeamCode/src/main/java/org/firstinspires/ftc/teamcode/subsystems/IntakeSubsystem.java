package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;

import dev.nextftc.core.commands.Command;
import dev.nextftc.core.subsystems.Subsystem;
import dev.nextftc.core.commands.utility.NullCommand;

/*
 * Intake motors "intakeL" / "intakeR"
 *   setPower(power, true)    left only: normal intake
 *   setPower(power)          both: outtake
 *   setPowers(left, right)   each its own: shooter feed
 */
public class IntakeSubsystem implements Subsystem{

    private DcMotorEx motorL, motorR;
    private final HardwareMap hardwareMap;
    private Command defaultCommand = new NullCommand();
    private boolean isInitialized = false;

    private double leftPower = 0.0;
    private double rightPower = 0.0;
    private double lastLeft = Double.NaN;      // last sent, NaN = nothing sent yet
    private double lastRight = Double.NaN;

    public IntakeSubsystem (HardwareMap hardwareMap) {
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
    public void initialize() {
        motorL = hardwareMap.get(DcMotorEx.class, "intakeL");
        motorR = hardwareMap.get(DcMotorEx.class, "intakeR");
        motorL.setDirection(DcMotorSimple.Direction.REVERSE);
        motorR.setDirection(DcMotorSimple.Direction.FORWARD);
        motorL.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motorR.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motorL.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motorR.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        leftPower = 0.0;
        rightPower = 0.0;
        lastLeft = Double.NaN;
        lastRight = Double.NaN;
        isInitialized = true;
    }

    @Override
    public void periodic(){
        if (!isInitialized) return;

        // send on change only
        if (leftPower != lastLeft){
            motorL.setPower(leftPower);
            lastLeft = leftPower;
        }
        if (rightPower != lastRight){
            motorR.setPower(rightPower);
            lastRight = rightPower;
        }
    }

    /** Both motors, -1..1. */
    public void setPower(double power){
        setPowers(power, power);
    }

    /** leftOnly: left at power, right stopped. */
    public void setPower(double power, boolean leftOnly){
        setPowers(power, leftOnly ? 0.0 : power);
    }

    /** Each motor its own power, -1..1. */
    public void setPowers(double left, double right){
        leftPower = Range.clip(left, -1.0, 1.0);
        rightPower = Range.clip(right, -1.0, 1.0);
    }

    public void stop(){
        setPowers(0.0, 0.0);
    }

    public double getLeftPower(){
        return leftPower;
    }

    public double getRightPower(){
        return rightPower;
    }

}
