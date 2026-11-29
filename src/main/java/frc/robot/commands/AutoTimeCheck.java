package frc.robot.commands;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;

public class AutoTimeCheck extends Command {
    private final Timer timer = new Timer();
    private final double targetSeconds;

    public AutoTimeCheck(double targetSeconds) {
        this.targetSeconds = targetSeconds;
    }

    @Override
    public void initialize() {
        timer.restart(); // 命令被调度时开始计时
    }

    @Override
    public boolean isFinished() {
        return timer.hasElapsed(targetSeconds);
    }
}