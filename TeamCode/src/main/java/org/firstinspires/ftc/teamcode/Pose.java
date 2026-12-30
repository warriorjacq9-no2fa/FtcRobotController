package org.firstinspires.ftc.teamcode;

import androidx.annotation.NonNull;

import java.util.Locale;

/**
 * Class to hold position and heading
 * Position is:
 * +x = forward
 * +y = left
 * Heading is 0-centered, with +heading as CCW
 */
public class Pose {
    public final double x, y, heading;

    public Pose(double x, double y, double heading) {
        this.x = x;
        this.y = y;
        this.heading = heading;
    }

    @NonNull
    public String toString() {
        return String.format(Locale.ENGLISH, "Pose(%f, %f, %f)",
                this.x, this.y, this.heading);
    }
}
