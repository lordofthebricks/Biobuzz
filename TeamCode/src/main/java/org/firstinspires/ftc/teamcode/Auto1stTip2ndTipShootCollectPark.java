package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

// From the 1st tip: shoot preloads, turn 180 (IMU), collect up to 4 pollen, cross to the hive, shoot, park.
// Init: gamepad1 A = 5 s start delay, B = no delay. Shared driving/mechanism code is in BiobuzzAutoBase.
@Autonomous(name = "1st+2nd Tip Shoot-Collect-Shoot-Park", group = "Dharma")
public class Auto1stTip2ndTipShootCollectPark extends BiobuzzAutoBase {

    // ---------- Catapult / intake ----------
    static final int CATAPULT_SHOTS = 4;
    static final long CATAPULT_PAUSE_MS = 250;     // Pause between shots.
    static final double CATAPULT_FEED_POWER = 0.0; // Intake power while firing (0 = off, as in the original).
    static final double INTAKE_POWER = 0.8;

    // ---------- Path distances (inches). Positive strafe = old strafeLeft() direction. ----------
    static final double SHOOT_POSITION_FORWARD_IN = 7;
    static final double GARDEN_STRAFE_MAX_IN = 58;  // Max garden strafe; normally the wall sensor stops it first.
    static final double GARDEN_WALL_STOP_IN = 2.0;  // Garden: stop this far from the wall (original value).
    static final double GARDEN_APPROACH_IN = 10;
    static final double GARDEN_EXIT_IN = -10;
    static final double CROSS_ALIGN_STRAFE_IN = -10;
    static final double CROSS_FIELD_IN = -105;
    static final double HIVE_ALIGN_STRAFE_IN = -33;
    static final double PARK_ALIGN_FORWARD_IN = 5;
    static final double PARK_STRAFE_MAX_IN = 51;    // Max park strafe; normally the wall sensor stops it first.
    static final double PARK_WALL_STOP_IN = 3.0;    // Park: stop this far from the wall.

    @Override
    protected void runPath() {
        // ---- Shoot preloads at the 1st tip ----
        driveStraight(0.9, SHOOT_POSITION_FORWARD_IN, 5);
        fireCatapult(CATAPULT_SHOTS, CATAPULT_PAUSE_MS, CATAPULT_FEED_POWER);

        // ---- Turn around (clockwise, same direction as the old encoder turn) ----
        turnToHeading(-90);
        turnToHeading(-180);

        // ---- Go to the garden wall and collect pollen (intake stops at MAX_BALLS) ----
        strafeToWall(GARDEN_STRAFE_MAX_IN, GARDEN_WALL_STOP_IN);
        driveStraight(0.8, GARDEN_APPROACH_IN, 5);
        intakeUntilFull(INTAKE_POWER, 1.5);

        // ---- Cross the field to the hive (2nd tip) and shoot ----
        driveStraight(0.8, GARDEN_EXIT_IN, 5);
        strafe(1.0, CROSS_ALIGN_STRAFE_IN);
        driveStraight(0.8, CROSS_FIELD_IN, 5);
        strafe(0.6, HIVE_ALIGN_STRAFE_IN);
        fireCatapult(CATAPULT_SHOTS, CATAPULT_PAUSE_MS, CATAPULT_FEED_POWER);

        // ---- Park (wall sensor stops the strafe) ----
        driveStraight(1.0, PARK_ALIGN_FORWARD_IN, 5);
        strafeToWall(PARK_STRAFE_MAX_IN, PARK_WALL_STOP_IN);
    }
}
