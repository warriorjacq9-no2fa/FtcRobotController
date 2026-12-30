package org.firstinspires.ftc.teamcode.mechbots.commands;

import androidx.annotation.NonNull;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.commands.Command;

import java.util.Locale;

public class ShootCommand extends Command {
    private static final double SHOOTER_SPEED = (4500.0 / 60) * 28;
    private final DcMotorEx shooter;
    private final DcMotorEx sGate;
    private final ElapsedTime shootTimer = new ElapsedTime();
    private ShootState state;

    public ShootCommand(DcMotorEx shooter, DcMotorEx sGate) {
        this.shooter = shooter;
        this.sGate = sGate;
        this.state = ShootState.SPIN;
    }

    @Override
    public void run() {
        switch (state) {
            case SPIN:
                shooter.setVelocity(SHOOTER_SPEED);
                shootTimer.reset();
                state = ShootState.SHOOTING;
                break;
            case SHOOTING:
                if (shootTimer.seconds() > 1) {
                    sGate.setPower(0.5);
                } else if (shootTimer.seconds() > 2) {
                    shooter.setVelocity(0);
                    sGate.setPower(0);
                    state = ShootState.DONE;
                }
                break;
            case DONE:
                done = true;
                break;
        }
    }

    @NonNull
    public String toString() {
        return String.format(Locale.ENGLISH, "ShootCommand(): %s",
                this.state.toString());
    }

    private enum ShootState {
        SPIN,
        SHOOTING,
        DONE
    }
}
