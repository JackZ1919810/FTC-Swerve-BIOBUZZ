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
 *   setPower(power, true)   left only: normal intake
 *   setPower(power)         both: shooter feed, outtake
 */
public class IntakeSubsystem implements Subsystem{

    private DcMotorEx motorL, motorR;
    private final HardwareMap hardwareMap;
    private Command defaultCommand = new NullCommand();
    private boolean isInitialized = false;

    private double targetPower = 0.0;
    private boolean leftOnly = false;          // right motor gets 0
    private double lastPower = Double.NaN;     // NaN = nothing sent yet
    private boolean lastLeftOnly = false;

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

        targetPower = 0;
        leftOnly = false;
        lastPower = Double.NaN;
        lastLeftOnly = false;
        isInitialized = true;
    }

    @Override
    public void periodic(){
        if (!isInitialized) return;

        // resend on power or mode change (mode alone must stop the right motor)
        if (targetPower != lastPower || leftOnly != lastLeftOnly){
            motorL.setPower(targetPower);
            motorR.setPower(leftOnly ? 0.0 : targetPower);
            lastPower = targetPower;
            lastLeftOnly = leftOnly;
        }
    }

    /** Both motors, -1..1. */
    public void setPower(double power){
        setPower(power, false);
    }

    /** leftOnly: left at power, right stopped. */
    public void setPower(double power, boolean leftOnly){
        targetPower = Range.clip(power, -1.0,1.0);
        this.leftOnly = leftOnly;
    }

    public void stop(){
        setPower(0.0);
    }

    public double getPower(){
        return targetPower;
    }

    public boolean isLeftOnly(){
        return leftOnly;
    }

}
