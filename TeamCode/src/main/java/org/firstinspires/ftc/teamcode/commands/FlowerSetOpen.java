package org.firstinspires.ftc.teamcode.commands;

import dev.nextftc.core.commands.Command;

import org.firstinspires.ftc.teamcode.subsystems.FlowerIntakeSubsystem;

/** Flower open (true) / closed (false). Instant; for Auto (explicit state, unlike FlowerToggle). */
public class FlowerSetOpen extends Command {
    private final FlowerIntakeSubsystem flower;
    private final boolean open;

    public FlowerSetOpen(FlowerIntakeSubsystem flower, boolean open) {
        this.flower = flower;
        this.open = open;
        addRequirements(flower);
    }

    @Override
    public void start() {
        flower.setOpen(open);
    }

    @Override
    public boolean isDone() {
        return true;
    }
}
