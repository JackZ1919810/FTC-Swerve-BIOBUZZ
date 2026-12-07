package org.firstinspires.ftc.teamcode.commands;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

import dev.nextftc.core.commands.Command;

import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;

/** Intake follows the supplier's power every loop. Never ends; default command. leftOnly = left motor only. */
public class IntakeFollowPower extends Command {
    private final IntakeSubsystem intake;
    private final DoubleSupplier power;
    private final BooleanSupplier leftOnly;

    /** Both motors. */
    public IntakeFollowPower(IntakeSubsystem intake, DoubleSupplier power) {
        this(intake, power, () -> false);
    }

    public IntakeFollowPower(IntakeSubsystem intake, DoubleSupplier power, BooleanSupplier leftOnly) {
        this.intake = intake;
        this.power = power;
        this.leftOnly = leftOnly;
        addRequirements(intake);
    }

    @Override
    public void update() {
        intake.setPower(power.getAsDouble(), leftOnly.getAsBoolean());
    }

    @Override
    public boolean isDone() {
        return false;
    }

    @Override
    public void stop(boolean interrupted) {
        intake.stop();
    }
}
