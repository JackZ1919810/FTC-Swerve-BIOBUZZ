package org.firstinspires.ftc.teamcode.commands;

import java.util.function.DoubleSupplier;

import dev.nextftc.core.commands.Command;

import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;

/** Intake follows the suppliers' power every loop. Never ends; default command. */
public class IntakeFollowPower extends Command {
    private final IntakeSubsystem intake;
    private final DoubleSupplier leftPower;
    private final DoubleSupplier rightPower;

    /** Both motors. */
    public IntakeFollowPower(IntakeSubsystem intake, DoubleSupplier power) {
        this(intake, power, power);
    }

    /** Each motor its own power. */
    public IntakeFollowPower(IntakeSubsystem intake, DoubleSupplier leftPower, DoubleSupplier rightPower) {
        this.intake = intake;
        this.leftPower = leftPower;
        this.rightPower = rightPower;
        addRequirements(intake);
    }

    @Override
    public void update() {
        intake.setPowers(leftPower.getAsDouble(), rightPower.getAsDouble());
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
