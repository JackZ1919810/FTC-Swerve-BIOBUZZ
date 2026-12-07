package org.firstinspires.ftc.teamcode.commands;

import dev.nextftc.core.commands.Command;

import org.firstinspires.ftc.teamcode.subsystems.FlowerIntakeSubsystem;

/** Toggles the flower. Instant; for a TeleOp button. */
public class FlowerToggle extends Command {
    private final FlowerIntakeSubsystem flower;

    public FlowerToggle(FlowerIntakeSubsystem flower) {
        this.flower = flower;
        addRequirements(flower);
    }

    @Override
    public void start() {
        flower.toggle();
    }

    @Override
    public boolean isDone() {
        return true;
    }
}
