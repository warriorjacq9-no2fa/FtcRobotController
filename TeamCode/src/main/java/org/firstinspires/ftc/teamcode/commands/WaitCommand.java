package org.firstinspires.ftc.teamcode.commands;

import androidx.annotation.NonNull;

import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.Locale;

public class WaitCommand extends Command {
    private final double seconds;
    private final ElapsedTime timer = new ElapsedTime();
    private WaitState state;

    public WaitCommand(double seconds) {
        this.seconds = seconds;
        this.state = WaitState.INIT;
    }

    @Override
    public void run() {
        switch (state) {
            case INIT:
                timer.reset();
                state = WaitState.RUN;
                break;

            case RUN:
                if (timer.seconds() >= seconds)
                    done = true;
                break;
        }
    }

    @NonNull
    public String toString() {
        return String.format(Locale.ENGLISH, "WaitCommand(%f): %s",
                this.seconds, this.state.toString());
    }

    private enum WaitState {
        INIT,
        RUN
    }
}
