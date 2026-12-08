package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

public class TeleopDisplay  {
    public static String convert(double FL, double FR, double BL, double BR, String Type) {
        String FRONT = "na";
        String BACK = "na";
        String Movement = "na";

        if ((FL > 0 && FR > 0 && BL > 0 && BR > 0) || (FL < 0 && FR < 0 && BL < 0 && BR < 0)) {
            if ((FL + FR + BL + BR) > 0) {
                FRONT = "(^)^(^)";
                BACK = "(^)^(^)";
                Movement = "F"; /* Forward */
            } else {
                FRONT = "(v)^(v)";
                BACK = "(v)v(v)";
                Movement = "B"; /* Backward */
            }
        } else if (FL > FR) { /* Rightward Movement */
            if (BL > BR) {
                FRONT = "(^)-(v)";
                BACK = "(^)-(v)";
                Movement = "ROT-R"; /* Rotating Clockwise */
            } else if ((FL + BR) > (FR + BL)) {
                if ((FL + BR > 0) && (FR + BL < 0)) {
                    FRONT = "(^)>(v)";
                    BACK = "(v)>(^)";
                    Movement = "STA-R"; /* Strafing Right */
                } else if ((FL + BR) > 0) {
                    FRONT = "(o)/(^)";
                    BACK = "(^)/(o)";
                    Movement = "DIA-U-R"; /* Diagonal Up right */
                } else {
                    FRONT = "(o)/(v)";
                    BACK = "(v)/(o)";
                    Movement = "DIA-D-R"; /* Diagonal Down right */
                }
            }
        } else if (FL < FR) { /* Leftward Movement */
            if (BL < BR) {
                FRONT = "(v)-(^)";  /* forward */
                BACK = "(v)-(^)";
                Movement = "ROT-L"; /* Rotating CounterClockwise */
            } else if ((FL + BR) < (FR + BL)) {
                if ((FL + BR < 0) && (FR + BL > 0)) {
                    FRONT = "(v)<(^)";
                    BACK = "(^)<(v)";
                    Movement = "STR-L"; /* Strafing Left */
                } else if ((FR + BL) > 0) {
                    FRONT = "(^)/(o)";
                    BACK = "(o)/(^)";
                    Movement = "DIA-U-L"; /* Diagonal Up Left */
                } else {
                    FRONT = "(^)/(o)";
                    BACK = "(o)/(^)";
                    Movement = "DIA-D-L"; /* Diagonal down Left */
                }
            }
        }

        if (Type.equals("FRONT")) {
            return FRONT;
        } else if (Type.equals("BACK")) {
            return BACK;
        } else {
            return Movement;
        }

    }
    public static void animate(double FL, double FR, double BL, double BR) {
        String FRONT = TeleopDisplay.convert(FL,FR,BL,BR,"FRONT");
        String BACK = TeleopDisplay.convert(FL,FR,BL,BR,"BACK");
        String MOVE = TeleopDisplay.convert(FL,FR,BL,BR,"MOVE");

        int Part = 0;
        if (MOVE.equals("F")) {

        }


    }
}
/* else if ( (FL > 0 && BR > 0) || (FR < 0 && BL < 0) ) {
        return "Strafing Right"; */

/*
Status:
        (o)=(o)
        (o)=(o)
Wheel Directions: Actions:
               |
 ^ (o)=(o) ^   |   (o)^(o)
 ^ (o)=(o) ^   |   (o)^(o)
               |
*/