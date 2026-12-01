package org.firstinspires.ftc.teamcode;
import java.util.Scanner;
public class main {
    private static void main(String[] args) {

        Scanner input = new Scanner(System.in);
        double FL = input.nextDouble();
        double FR = input.nextDouble();
        double BL = input.nextDouble();
        double BR = input.nextDouble();
        System.out.print(TeleopDisplay.convert((FL, FR, BL, BR)));
    }

