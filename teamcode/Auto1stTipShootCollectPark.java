package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

// From the 1st tip: shoot preloads, collect pollen, then: NOT tipped -> shoot the 1st tip again; tipped -> shoot
// the 2nd-tip hive; no time/pollen -> just park. Init: gamepad1 A = 5 s start delay, B = no delay.
@Autonomous(name = "1st Tip Shoot-Collect-Park", group = "Dharma")
public class Auto1stTipShootCollectPark extends BiobuzzAutoBase {

    // ---------- Catapult / intake ----------
    static final int CATAPULT_SHOTS = 4;
    static final long CATAPULT_PAUSE_MS = 325;     // Pause between shots.
    static final double CATAPULT_FEED_POWER = 0.8; // Intake power while firing.
    static final double INTAKE_POWER = 0.7;

    // ---------- Tip check (Limelight sees the tip's AprilTag = NOT tipped) ----------
    // TIP_PIPELINES: AprilTag pipelines to try, in order. The first is the normal one. Add a second pipeline
    // set up for dim light (higher exposure + gain) as a backup, e.g. {3, 5}. Find good ones with TipCheckTest.
    static final int[] TIP_PIPELINES = {3};        // CONFIRM: AprilTag pipeline(s) for this start.
    static final int TIP_TAG_ID = 33;              // CONFIRM: AprilTag ID on the 1st tip.
    static final long TIP_SETTLE_MS = 300;         // Let the tip settle after shooting before checking.
    static final double TAG_CHECK_TIMEOUT_S = 1.0; // Per pipeline.
    // No fresh Limelight frames at all = we can't tell. false = assume NOT tipped: that route re-checks
    // the tag before shooting again, so it won't fire at a tip that is actually down.
    static final boolean NO_CAMERA_MEANS_TIPPED = false;

    // ---------- Branch time estimates (seconds). Measure on the robot and tune. ----------
    static final double RETURN_SHOOT_PARK_EST_S = 16.0; // From the 1st grab: back to tip, shoot, park.
    static final double HIVE2_SHOOT_PARK_EST_S = 12.0;  // From the garden exit: cross, shoot at 2nd tip, park.

    // ---------- Path distances (inches). Positive strafe = old strafeLeft() direction. ----------
    static final double SHOOT_POSITION_FORWARD_IN = 4;
    static final double GARDEN_STRAFE_IN = 58;
    static final double GARDEN_APPROACH_IN = 13;
    static final double FIRST_BACKOFF_IN = -1;
    static final double SECOND_PICK_STRAFE_IN = 3;
    static final double SECOND_PICK_FORWARD_IN = 4;
    static final double GARDEN_EXIT_IN = -10;
    static final double CROSS_ALIGN_STRAFE_IN = -13;    // Garden exit -> crossing lane (both park routes use it).
    static final double CROSS_FIELD_IN = -76;
    static final double PARK_STRAFE_MAX_IN = 25;        // Max park strafe; normally the wall sensor stops it first.
    static final double PARK_WALL_STOP_IN = 3.0;        // Park: stop this far from the wall.

    // ---------- 2nd-tip hive (same lane, hive spot and park as the Tip1+2 auto) ----------
    static final double HIVE2_CROSS_FIELD_IN = -114;    // Tip1+2 reaches the hive 112" past start; exit is 2" behind.
    static final double HIVE2_ALIGN_STRAFE_IN = -33;
    static final double HIVE2_PARK_ALIGN_FORWARD_IN = 5;
    static final double HIVE2_PARK_STRAFE_MAX_IN = 51;

    // Park-from-1st-tip legs, derived from the moves above so they stay in sync when tuned.
    static final double EXIT_TO_TIP_BACK_IN =
            -(GARDEN_APPROACH_IN + FIRST_BACKOFF_IN + SECOND_PICK_FORWARD_IN + GARDEN_EXIT_IN);
    static final double PARK_LANE_FROM_TIP_IN = GARDEN_STRAFE_IN + SECOND_PICK_STRAFE_IN + CROSS_ALIGN_STRAFE_IN;
    static final double PARK_CROSS_FROM_TIP_IN = CROSS_FIELD_IN - EXIT_TO_TIP_BACK_IN;

    @Override
    protected void runPath() {
        startLimelight(TIP_PIPELINES[0]);

        // ---- Shoot preloads, then check whether the tip went over ----
        driveStraight(0.6, SHOOT_POSITION_FORWARD_IN, 5);
        fireCatapult(CATAPULT_SHOTS, CATAPULT_PAUSE_MS, CATAPULT_FEED_POWER);
        sleep(TIP_SETTLE_MS);
        TagCheck tip = checkTag(TIP_TAG_ID, TAG_CHECK_TIMEOUT_S, TIP_PIPELINES);
        boolean tipped = tip == TagCheck.NOT_SEEN || (tip == TagCheck.NO_CAMERA && NO_CAMERA_MEANS_TIPPED);

        // ---- Turn around (clockwise, same direction as the old encoder turn) ----
        turnToHeading(-90);
        turnToHeading(-180);

        // ---- First grab in the garden (intake stops at MAX_BALLS) ----
        strafe(0.9, GARDEN_STRAFE_IN);
        driveStraight(1.0, GARDEN_APPROACH_IN, 2);
        intakeUntilFull(INTAKE_POWER, 1.5);

        // NOT tipped: skip the second grab and go straight back to shoot the 1st tip again.
        if (!tipped && ballCount > 0 && hasTimeFor(RETURN_SHOOT_PARK_EST_S)) {
            returnToTipAndShoot();
            parkFromTip();
            return;
        }

        // ---- Second grab: always drive it so the rest of the path lines up; intake only if not full ----
        driveStraight(1.0, FIRST_BACKOFF_IN, 1);
        strafe(0.6, SECOND_PICK_STRAFE_IN);
        driveStraight(0.8, SECOND_PICK_FORWARD_IN, 1);
        intakeUntilFull(INTAKE_POWER, 1.0);
        driveStraight(0.8, GARDEN_EXIT_IN, 2);

        // Tipped: use the spare time to shoot the 2nd-tip hive. Otherwise just park.
        if (tipped && ballCount > 0 && hasTimeFor(HIVE2_SHOOT_PARK_EST_S)) {
            shootHive2AndPark();
        } else {
            routeNote = (tipped ? "Tipped" : "Not tipped") + ", " + (ballCount == 0 ? "no pollen" : "no time")
                    + " - parked";
            parkFromGarden();
        }
    }

    // From the first-grab spot: retrace out of the garden to the shooting spot, face the tip, fire if not tipped.
    private void returnToTipAndShoot() {
        driveStraight(0.8, -GARDEN_APPROACH_IN, 2);
        strafe(0.9, -GARDEN_STRAFE_IN);
        turnToHeading(-90);
        turnToHeading(0);

        if (checkTag(TIP_TAG_ID, TAG_CHECK_TIMEOUT_S, TIP_PIPELINES) == TagCheck.SEEN) {
            routeNote = "Not tipped - shot 1st tip again";
            fireCatapult(CATAPULT_SHOTS, CATAPULT_PAUSE_MS, CATAPULT_FEED_POWER);
        } else {
            routeNote = "Tipped while returning - no second shot";
        }
    }

    // From the shooting spot: turn around, move into the crossing lane, cross the field, strafe to the wall.
    private void parkFromTip() {
        turnToHeading(-90);
        turnToHeading(-180);
        strafe(0.9, PARK_LANE_FROM_TIP_IN);
        driveStraight(0.8, PARK_CROSS_FROM_TIP_IN, 5);
        strafeToWall(PARK_STRAFE_MAX_IN, PARK_WALL_STOP_IN);
    }

    // From the garden exit: cross to the 2nd-tip hive, fire, then park there (Tip1+2 auto's park).
    private void shootHive2AndPark() {
        routeNote = "Tipped - shot 2nd tip hive";
        strafe(1.0, CROSS_ALIGN_STRAFE_IN);
        driveStraight(0.8, HIVE2_CROSS_FIELD_IN, 5);
        strafe(0.6, HIVE2_ALIGN_STRAFE_IN);
        fireCatapult(CATAPULT_SHOTS, CATAPULT_PAUSE_MS, CATAPULT_FEED_POWER);
        driveStraight(1.0, HIVE2_PARK_ALIGN_FORWARD_IN, 5);
        strafeToWall(HIVE2_PARK_STRAFE_MAX_IN, PARK_WALL_STOP_IN);
    }

    // The original park: from the garden exit, cross the field and strafe to the wall.
    private void parkFromGarden() {
        strafe(1.0, CROSS_ALIGN_STRAFE_IN);
        driveStraight(0.8, CROSS_FIELD_IN, 5);
        strafeToWall(PARK_STRAFE_MAX_IN, PARK_WALL_STOP_IN);
    }
}
