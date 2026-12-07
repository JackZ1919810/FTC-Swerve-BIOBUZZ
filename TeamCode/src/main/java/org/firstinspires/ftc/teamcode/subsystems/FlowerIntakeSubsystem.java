package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.teamcode.constants.SubsystemConstants;

import dev.nextftc.core.commands.Command;
import dev.nextftc.core.commands.utility.NullCommand;
import dev.nextftc.core.subsystems.Subsystem;

/** Flower intake servo: holds open / closed until the next command. Silent until the first one. */
public class FlowerIntakeSubsystem implements Subsystem {
    private final HardwareMap hardwareMap;
    private Command defaultCommand = new NullCommand();
    private ServoImplEx flower;
    private boolean isInitialized = false;

    private boolean flowerCommanded = false;
    private boolean flowerOpen = false;
    private double lastFlowerPos = Double.NaN;
    private static final PwmControl.PwmRange AxonPWMRange = SubsystemConstants.AxonPWMRange;

    public FlowerIntakeSubsystem (HardwareMap hardwareMap){
        this.hardwareMap = hardwareMap;
    }

    @Override
    public Command getDefaultCommand() {
        return defaultCommand;
    }

    public void setDefaultCommand(Command defaultCommand){
        this.defaultCommand = defaultCommand;
    }

    @Override
    public void initialize(){
        flower = hardwareMap.get(ServoImplEx.class, "flower");

        flower.setPwmRange(AxonPWMRange);

        flower.setDirection(Servo.Direction.REVERSE);

        flowerCommanded = false;
        flowerOpen = false;
        lastFlowerPos = Double.NaN;

        isInitialized = true;
    }

    @Override
    public void periodic(){
        if (!isInitialized) return;

        updateFlower();
    }

    /** Sends on change only; picks up Dashboard edits live. */
    private void updateFlower() {
        if (!flowerCommanded) return;
        double pos = flowerOpen ? SubsystemConstants.FlowerOpenPos : SubsystemConstants.FlowerClosedPos;
        if (pos != lastFlowerPos) {
            flower.setPosition(pos);
            lastFlowerPos = pos;
        }
    }

    // ----- for commands -----

    public void setOpen(boolean open) {
        flowerOpen = open;
        flowerCommanded = true;
    }

    /** First toggle opens. */
    public void toggle() {
        setOpen(!isOpen());
    }

    public boolean isOpen() {
        return flowerCommanded && flowerOpen;
    }
}
