package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.hardware.Servo;

import java.util.Locale;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Superstructure;
import org.firstinspires.ftc.teamcode.subsystems.Windmill;

/*
 * BioBuzz V2: copy of BioBuzzFieldCentricTeleop (Limelight aim) for the V2 robot.
 * Difference: left_intake_servo and right_intake_servo are now POSITION servos that lift the flower
 * mechanism up and down (A = down, Y = up) instead of continuous intake servos.
 * In the robot configuration both must be set to "Servo" (not "Continuous Rotation Servo").
 * Find the exact positions with the "Servo Ayar" OpMode, then write them below (or tune live in Panels).
 *
 * Field-centric version of BioBuzzStarterbotTeleopMecanum.
 *
 * The drivetrain is driven by Pedro Pathing's Follower, so motor names and directions come from
 * Constants.drivetrainConfig, and the robot heading comes from the Pinpoint localizer.
 * Intake and launcher behave exactly like the robot-centric teleop.
 *
 * Field-centric means pushing the left stick forward always drives the robot away from the driver,
 * no matter which way the robot is facing. The heading is 0 when the OpMode starts, so place the
 * robot facing away from the driver, or press START while it is facing away to reset.
 *
 * Holding R1 (shoot) spins up the launcher and turns the robot onto the AprilTag: the Limelight gives
 * the target heading and the Pinpoint turns the robot to it, and keeps it on the tag while you drive
 * with the left stick (±30° sweep until the tag is first seen). The windmill only feeds while the robot
 * is aligned (tag visible, |tx| within tolerance, robot turning with the target) AND the launcher is up
 * to speed. Aim gains are tunable live in Panels > Superstructure.
 */
@Configurable
// Not listed on the Driver Station by itself: run BioBuzz RED Teleop or BioBuzz BLUE Teleop,
// which are this teleop with their own AprilTag groups.
public class BioBuzzV2Teleop extends OpMode {

    /**
     * AprilTag groups to aim at. Each group is one target (the robot aims at the middle of the group);
     * groups are separated by ';'. The robot aims at the group with the most visible tags and stays
     * on it while R1 is held. Overridden by BioBuzzRedTeleop and BioBuzzBlueTeleop.
     */
    protected String tagGroups() {
        return "38,39,40,41";
    }

    /**
     * false: no Limelight at all. R1 only spins the launcher and feeds once it is up to speed; the driver aims
     * with the right stick. Overridden by BioBuzzManualTeleop.
     */
    protected boolean useLimelight() {
        return true;
    }

    // Flower servo positions (0.0 - 1.0). The servos are mirrored, so the right one is REVERSED in code:
    // the same number moves both the same way. RIGHT_SERVO_TRIM fixes a small left/right mismatch.
    // Tuned on the robot. Re-tune with the "Servo Ayar" OpMode if the mechanism changes.
    // Live tuning: Panels (192.168.43.1:8001) > Configurables > BioBuzzV2Teleop.
    public static double SERVO_DOWN = 0.57;
    public static double SERVO_UP = 0;
    public static double RIGHT_SERVO_TRIM = 0.0;
    // The two servos drive the SAME bar, so they must turn the bar the same way or they lock against each
    // other (and get hot). Find the right value with "Servo Ayar" (X flips it there).
    public static boolean RIGHT_SERVO_REVERSED = true;

    /** Sets mirrored flower servos (right one must be REVERSED) to a position; used by teleop and auto. */
    public static void setFlowerServos(Servo left, Servo right, double position) {
        left.setPosition(Math.max(0.0, Math.min(1.0, position)));
        right.setPosition(Math.max(0.0, Math.min(1.0, position + RIGHT_SERVO_TRIM)));
    }

    private Follower follower;
    private DcMotorEx launcher = null;
    private DcMotor intake = null;
    private Servo leftFlowerServo = null;
    private Servo rightFlowerServo = null;
    // A puts the flower servos down, Y lifts them up. They start up.
    boolean flowerServosDown = false;
    // BACK toggles the long tuning telemetry
    boolean showDetails = false;
    // Feeds balls to the launcher in steps (turn, pause, turn...) instead of spinning non-stop
    private Windmill windmill = null;

    // Launcher speed in ticks/s (28 ticks per rev) and aim offset, chosen from the AprilTag distance:
    //   tag seen, distance <= FAR_DISTANCE_CM                 -> NEAR_LAUNCHER_VELOCITY,     NEAR_AIM_TRIM_DEG
    //   tag seen, FAR_DISTANCE_CM < d <= FAR2_DISTANCE_CM      -> FAR_LAUNCHER_VELOCITY,      FAR_AIM_TRIM_DEG
    //   tag seen, FAR2_DISTANCE_CM < d <= VERY_FAR_DISTANCE_CM -> FAR2_LAUNCHER_VELOCITY,     FAR_AIM_TRIM_DEG
    //   tag seen, distance >  VERY_FAR_DISTANCE_CM           -> VERY_FAR_LAUNCHER_VELOCITY, VERY_FAR_AIM_TRIM_DEG
    //   no tag (or no Limelight)                             -> NO_TAG_LAUNCHER_VELOCITY,   no aim offset
    // D-pad right/left adds a driver trim of LAUNCHER_STEP on top (kept for the whole match).
    // The windmill only feeds once the launcher is within LAUNCHER_FEED_MARGIN of the target.
    // Live tuning: Panels > Configurables > BioBuzzV2Teleop.
    public static int NEAR_LAUNCHER_VELOCITY = 1290;
    public static int FAR_LAUNCHER_VELOCITY = 1330;   // 150-160 cm
    public static int FAR2_LAUNCHER_VELOCITY = 1350;  // 160-175 cm
    public static int NO_TAG_LAUNCHER_VELOCITY = 1290;
    public static int VERY_FAR_LAUNCHER_VELOCITY = 1400;
    public static double FAR_DISTANCE_CM = 150.0;
    public static double FAR2_DISTANCE_CM = 160.0;
    public static double VERY_FAR_DISTANCE_CM = 175.0;
    // Aim this many degrees LEFT of the tag-group middle (+ = left, - = right)
    public static double NEAR_AIM_TRIM_DEG = 0.0;
    public static double FAR_AIM_TRIM_DEG = 2.8;  // was 3.5 before the 2 cm camera offset was set
    public static double VERY_FAR_AIM_TRIM_DEG = 1.4; // was 2.0 before the 2 cm camera offset was set
    public static double FAR_DISTANCE_HYSTERESIS_CM = 3.0; // no flicker when standing right at a limit
    public final int DEFAULT_LAUNCHER_VELOCITY = NO_TAG_LAUNCHER_VELOCITY;
    // Distance band: -1 no tag, 0 near, 1 far, 2 far2, 3 very far (frozen while shooting)
    int shotBand = -1;
    public final int LAUNCHER_STEP = 10;
    // A ball is only fed when the launcher speed has been within LAUNCHER_FEED_MARGIN of the target
    // (above or below) for LAUNCHER_STABLE_SEC without a break. A speed that only briefly passes the
    // target while still speeding up does not count.
    public static int LAUNCHER_FEED_MARGIN = 20;
    public static double LAUNCHER_STABLE_SEC = 0.15;
    final ElapsedTime launcherInRangeTimer = new ElapsedTime();
    boolean launcherInRange = false;
    public final int MIN_LAUNCHER_VELOCITY = 800;
    public final int MAX_LAUNCHER_VELOCITY = 2600;
    int launcherTargetVelocity = DEFAULT_LAUNCHER_VELOCITY;
    double tableLauncherVelocity = DEFAULT_LAUNCHER_VELOCITY;
    int launcherTrim = 0;
    boolean launcherReady = false;

    // PRE-SPIN: the launcher keeps spinning while R1 is NOT held, so a shot does not wait for spin-up.
    // X toggles it on/off. LAUNCHER_IDLE_FRACTION = idle speed as a fraction of the target speed
    // (1.0 = full speed, shots start immediately; e.g. 0.7 = less battery, shorter but not zero wait).
    // Live tuning: Panels > Configurables > BioBuzzV2Teleop.
    public static boolean LAUNCHER_PRESPIN_DEFAULT = false;
    public static double LAUNCHER_IDLE_FRACTION = 0.7;
    boolean launcherPrespin = LAUNCHER_PRESPIN_DEFAULT;

    // L1 runs the windmill slowly and the launcher at full power backwards, e.g. to free a stuck ball.
    public final double WINDMILL_SLOW_REVERSE_POWER = -0.3;

    // Teleop windmill feeding while shooting:
    //   WINDMILL_CONTINUOUS = true  -> spins non-stop at WINDMILL_SHOOT_POWER while the launcher is ready
    //   WINDMILL_CONTINUOUS = false -> steps (turn ADIM_DERECE, wait, turn...) like the autonomous does
    // Panels > Configurables > BioBuzzV2Teleop.
    public static boolean WINDMILL_CONTINUOUS = true;
    public static double WINDMILL_SHOOT_POWER = 0.6;
    // Launcher power while L1 is held (-1.0 = full power backwards, to clear a jammed ball). Panels-tunable.
    public static double LAUNCHER_REVERSE_POWER = -1.0;

    // Drive speed as a fraction of full power. D-pad up/down changes it by SPEED_STEP.
    public final double DEFAULT_DRIVE_SPEED = 0.7;
    public final double SPEED_STEP = 0.1;
    public final double MIN_DRIVE_SPEED = 0.2;
    public final double MAX_DRIVE_SPEED = 1.0;
    double driveSpeed = DEFAULT_DRIVE_SPEED;

    double intakePower;

    // True while R1 is held and the robot is on the tag right now.
    boolean aligned = false;
    // Set when the first shot starts (aligned + launcher up to speed), cleared when R1 is released.
    // While shooting the heading and launcher speed are frozen, so the robot does not re-align mid-burst.
    boolean shooting = false;

    // TRACK WHILE SHOOTING (defense): if the driver moves the robot (left stick) while R1 is held and shooting,
    // the heading lock is released and the robot keeps turning onto the tag; balls are only fed while it is
    // aligned. When the stick is released the heading locks again (once aligned), so a standing robot does
    // not swing while shooting. Panels > Configurables > BioBuzzV2Teleop.
    public static boolean TRACK_WHILE_SHOOTING = true;
    public static double MOVING_STICK_DEADBAND = 0.1;
    boolean trackingWhileShooting = false;

    @Override
    public void init() {
        // Creates the drivetrain, Pinpoint localizer and Foresight from pedro/Constants.java
        follower = Constants.create(hardwareMap);

        intake = hardwareMap.get(DcMotor.class, "intake");
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        windmill = new Windmill(hardwareMap);
        leftFlowerServo = hardwareMap.get(Servo.class, "left_intake_servo");
        rightFlowerServo = hardwareMap.get(Servo.class, "right_intake_servo");
        rightFlowerServo.setDirection(RIGHT_SERVO_REVERSED ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);

        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));


        // Limelight ("limelight" in the robot configuration) + tag aim
        // Which AprilTag groups to aim at (RED / BLUE teleops override tagGroups())
        if (useLimelight()) {
            Superstructure.TARGET_TAG_GROUPS = tagGroups();
            Superstructure.init(hardwareMap);
            Superstructure.reset();
            Superstructure.vision.LL3.pipelineSwitch(0);
        }

        telemetry.addData("Status", "Initialized");
    }

    @Override
    public void start() {
        // Pinpoint keeps its pose from the previous OpMode (PinpointConfig only recalibrates the IMU),
        // so zero it here: the direction the robot faces at START becomes "forward".
        follower.setPose(new Pose(0, 0, 0));
        follower.update();

        // Flower servos start up (they only move after START)
        flowerServosDown = false;
        setFlowerServos();
    }

    void setFlowerServos() {
        setFlowerServos(leftFlowerServo, rightFlowerServo, flowerServosDown ? SERVO_DOWN : SERVO_UP);
    }

    @Override
    public void loop() {
        if (useLimelight()) {
            Superstructure.read();
            Superstructure.periodic();
        }

        if (gamepad1.dpadUpWasPressed()) {
            driveSpeed = Math.min(MAX_DRIVE_SPEED, driveSpeed + SPEED_STEP);
        }
        if (gamepad1.dpadDownWasPressed()) {
            driveSpeed = Math.max(MIN_DRIVE_SPEED, driveSpeed - SPEED_STEP);
        }

        // Pedro uses +strafe = left and +turn = counterclockwise, so the X sticks are negated
        // (same mapping as Pedro's own Driving test).
        double turnInput = -gamepad1.right_stick_x * driveSpeed;

        // R1 held: the Limelight takes over rotation, the left stick still translates.
        // If the tag drops out after it was seen, the robot holds the last target heading.
        // Without the Limelight the right stick always turns: the driver aims.
        if (useLimelight() && gamepad1.right_bumper) {
            turnInput = Superstructure.updateTargetLockOrSweep(
                    follower.pose().heading(), follower.velocity().omega,
                    Math.hypot(follower.velocity().vx, follower.velocity().vy));
        } else if (useLimelight()) {
            // Reset so the next R1 press starts with a fresh target and sweep.
            Superstructure.stopAim();
        }

        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y * driveSpeed,
                -gamepad1.left_stick_x * driveSpeed,
                turnInput,
                follower.pose().heading()
        );
        follower.manual(powers);

        // Point the robot away from the driver and press START (OPTIONS on PlayStation) to reset heading.
        if (gamepad1.startWasPressed()) {
            follower.setPose(follower.pose().withHeading(0));
            // The aim target and heading history were in the old heading frame
            if (useLimelight()) Superstructure.stopAim();
        }

        follower.update();

        if (gamepad1.dpadRightWasPressed()) {
            launcherTrim += LAUNCHER_STEP;
        }
        if (gamepad1.dpadLeftWasPressed()) {
            launcherTrim -= LAUNCHER_STEP;
        }

        // Distance band (near / far / very far / no tag) -> launcher speed and aim offset, frozen while shooting
        double tagDistance = useLimelight() && Superstructure.vision.tv ? Superstructure.getTagDistanceCm() : 0;
        if (!shooting) {
            shotBand = tagDistance > 0 ? distanceBand(tagDistance, Math.max(shotBand, 0)) : -1;
        }
        tableLauncherVelocity = shotBand == 3 ? VERY_FAR_LAUNCHER_VELOCITY
                : shotBand == 2 ? FAR2_LAUNCHER_VELOCITY
                : shotBand == 1 ? FAR_LAUNCHER_VELOCITY
                : shotBand == 0 ? NEAR_LAUNCHER_VELOCITY
                : NO_TAG_LAUNCHER_VELOCITY;
        // Aim a bit to the left when far (applied to the Limelight tx from the next loop on)
        if (useLimelight()) {
            Superstructure.extraAimTrimDeg = shotBand == 3 ? VERY_FAR_AIM_TRIM_DEG
                    : shotBand >= 1 ? FAR_AIM_TRIM_DEG
                    : shotBand == 0 ? NEAR_AIM_TRIM_DEG : 0.0;
        }
        launcherTargetVelocity = (int) Math.max(MIN_LAUNCHER_VELOCITY,
                Math.min(MAX_LAUNCHER_VELOCITY, Math.round(tableLauncherVelocity) + launcherTrim));

        intakePower = gamepad1.right_trigger - gamepad1.left_trigger;

        // Without the Limelight the driver does the aiming, so R1 counts as aligned
        aligned = gamepad1.right_bumper
                && (!useLimelight() || Superstructure.isAligned(follower.velocity().omega));
        boolean inRange = gamepad1.right_bumper
                && Math.abs(launcher.getVelocity() - launcherTargetVelocity) <= LAUNCHER_FEED_MARGIN;
        if (inRange && !launcherInRange) launcherInRangeTimer.reset();
        launcherInRange = inRange;
        launcherReady = inRange && launcherInRangeTimer.seconds() >= LAUNCHER_STABLE_SEC;
        if (gamepad1.right_bumper && !shooting && aligned && launcherReady) {
            // First shot: lock the heading, no more re-aligning until R1 is released
            shooting = true;
            if (useLimelight()) Superstructure.freezeAim(follower.pose().heading());
        }
        if (!gamepad1.right_bumper) {
            shooting = false;
        }

        // Moving while shooting: keep tracking the tag; standing still: lock the heading again once aligned
        boolean driverMoving = Math.hypot(gamepad1.left_stick_x, gamepad1.left_stick_y) > MOVING_STICK_DEADBAND;
        if (useLimelight() && shooting && TRACK_WHILE_SHOOTING) {
            if (driverMoving) {
                Superstructure.unfreezeAim();
            } else if (!Superstructure.isAimFrozen() && aligned) {
                Superstructure.freezeAim(follower.pose().heading());
            }
        }
        trackingWhileShooting = useLimelight() && shooting && !Superstructure.isAimFrozen();

        launch();

        intake.setPower(intakePower);

        // Flower servos: A = down, Y = up. Set every loop so Panels changes apply right away.
        if (gamepad1.aWasPressed()) {
            flowerServosDown = true;
        }
        if (gamepad1.yWasPressed()) {
            flowerServosDown = false;
        }
        setFlowerServos();
        // X: launcher pre-spin on/off
        if (gamepad1.xWasPressed()) {
            launcherPrespin = !launcherPrespin;
        }

        if (useLimelight()) Superstructure.write();

        Pose pose = follower.pose();

        // Driver view: 5 lines. BACK (SHARE on PlayStation) shows the tuning details too.
        if (gamepad1.backWasPressed()) {
            showDetails = !showDetails;
        }
        if (useLimelight()) {
            double tagDistanceCm = Superstructure.getTagDistanceCm();
            telemetry.addData("Aim", "%s   tx %.1f°", !gamepad1.right_bumper ? "MANUAL"
                    : shooting ? (trackingWhileShooting ? "SHOOTING + TRACKING (moving)" : "SHOOTING (heading locked)")
                    : aligned ? "ALIGNED"
                    : Superstructure.hasAimTarget() ? "ALIGNING" : "SEARCHING", Superstructure.vision.tx);
            telemetry.addData("Tag", !Superstructure.vision.tv ? "no target tag"
                    : tagDistanceCm <= 0 ? "no distance (Limelight Full 3D off?)"
                    : String.format(Locale.US, "%.0f cm   tags %s", tagDistanceCm, Superstructure.vision.tagIds));
        } else {
            telemetry.addData("Shoot", "%s   (driver aims, no Limelight)", !gamepad1.right_bumper ? "-"
                    : shooting ? "SHOOTING" : "SPINNING UP");
        }
        telemetry.addData("Launcher", "%d / %.0f %s  trim %+d (D-pad L/R)   pre-spin %s (X)",
                launcherTargetVelocity, launcher.getVelocity(), launcherReady ? "READY" : "spinning up",
                launcherTrim, launcherPrespin ? "ON" : "OFF");
        telemetry.addData("Flower servos", "%s   (A down / Y up)", flowerServosDown ? "DOWN" : "UP");
        telemetry.addData("Windmill", windmill.durumYazisi());
        telemetry.addData("Drive speed", "%.0f%%   (D-pad up/down)", driveSpeed * 100);

        if (showDetails) {
            telemetry.addLine("--- details (BACK to hide) ---");
            if (useLimelight()) {
            telemetry.addData("Limelight sees tags", "%s  (targets: %s)", Superstructure.vision.allTagIds,
                    Superstructure.TARGET_TAG_GROUPS);
            telemetry.addData("Aim parts (deg)", "camera %.1f | 2D mid %.1f | 3D mid %.1f | box %.1f | trim %.1f",
                    Superstructure.vision.txCamera, Superstructure.vision.txCenter2D, Superstructure.vision.txCenter3D,
                    Superstructure.vision.tx + Superstructure.totalAimTrimDeg(), Superstructure.totalAimTrimDeg());
            telemetry.addData("Box view angle", Superstructure.vision.boxOffsetApplied
                    ? String.format(Locale.US, "%.0f°  (box offset on)", Superstructure.vision.boxViewAngleDeg)
                    : "box offset off");
            telemetry.addData("ty", "%.1f°", Superstructure.vision.ty);
            }
            telemetry.addData("Launcher base", "%.0f  (%s)", tableLauncherVelocity,
                    shotBand == 3 ? "very far > " + (int) VERY_FAR_DISTANCE_CM + " cm"
                    : shotBand == 2 ? "far " + (int) FAR2_DISTANCE_CM + "-" + (int) VERY_FAR_DISTANCE_CM + " cm"
                    : shotBand == 1 ? "far " + (int) FAR_DISTANCE_CM + "-" + (int) FAR2_DISTANCE_CM + " cm"
                    : shotBand == 0 ? "near" : "no tag");
            telemetry.addData("Turn power / speed / target drift", "%.2f / %.0f°/s / %.0f°/s", turnInput,
                    Math.toDegrees(follower.velocity().omega),
                    useLimelight() ? Math.toDegrees(Superstructure.getTargetRate()) : 0.0);
            telemetry.addData("Servo positions", "L %.2f  R %.2f",
                    leftFlowerServo.getPosition(), rightFlowerServo.getPosition());
            telemetry.addData("Pose", "X %.1f in  Y %.1f in  heading %.1f°",
                    pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        } else {
            telemetry.addLine("(BACK: details)");
        }
    }

    // Which distance band a tag distance is in. Hysteresis: a limit must be passed by
    // FAR_DISTANCE_HYSTERESIS_CM before the band changes, so standing right at 150 / 175 cm does not flicker.
    int distanceBand(double d, int current) {
        double[] limits = {FAR_DISTANCE_CM, FAR2_DISTANCE_CM, VERY_FAR_DISTANCE_CM};
        int band = current;
        while (band < limits.length && d > limits[band] + FAR_DISTANCE_HYSTERESIS_CM) band++;
        while (band > 0 && d < limits[band - 1] - FAR_DISTANCE_HYSTERESIS_CM) band--;
        return band;
    }

    void launch() {
        if (gamepad1.right_bumper) {
            launcher.setVelocity(launcherTargetVelocity);
        } else if (gamepad1.left_bumper) {
            launcher.setPower(LAUNCHER_REVERSE_POWER);
        } else if (launcherPrespin) {
            launcher.setVelocity(launcherTargetVelocity * LAUNCHER_IDLE_FRACTION);
        } else {
            launcher.setVelocity(0);
        }

        // Only feed once the robot was aligned when shooting started. The windmill feeds in steps;
        // a new step only starts while the launcher is up to speed.
        if (shooting) {
            // While tracking (robot moving) only feed when the robot is on target
            boolean feedOk = launcherReady && (!trackingWhileShooting || aligned);
            if (WINDMILL_CONTINUOUS) {
                windmill.elle(feedOk ? WINDMILL_SHOOT_POWER : 0.0);
            } else {
                windmill.besle(true, feedOk);
            }
            if (feedOk) intakePower += 0.5;
        } else if (gamepad1.left_bumper) {
            windmill.elle(WINDMILL_SLOW_REVERSE_POWER);
        } else {
            windmill.besle(false, launcherReady); // finishes a started step, then stops
        }
    }
}
