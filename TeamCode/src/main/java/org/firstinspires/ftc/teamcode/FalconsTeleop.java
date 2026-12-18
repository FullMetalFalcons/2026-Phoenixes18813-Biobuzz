package org.firstinspires.ftc.teamcode;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import java.util.List;

// ONE OPMODE, TWO CONTROL MODES. Press START + Y on gamepad1 to switch between them:
//
//   1. TWO CONTROLLERS (default, use this at comp)
//        gamepad1 (A): left stick = drive, right stick X = turn, bumpers = intake
//        gamepad2 (B): right stick X = turret, triggers = shooter
//
//   2. SOLO (only gamepad1 does EVERYTHING at once, for testing alone)
//        left stick = drive, right stick X = turn
//        left bumper = intake in, right bumper = spit out
//        triggers = shooter (right = close, left = far)
//        DPAD LEFT / RIGHT = turret
//
//   LIMELIGHT AUTO-AIM (both modes): HOLD the A button on the turret/shooter controller
//        (gamepad2 in two-controller mode, gamepad1 in solo mode).
//        If the Limelight sees the AprilTag, the turret turns toward it by itself.
//        If it can't see the tag, you still have normal manual turret control.
//        Press B to switch which tags it aims at: ANY -> RED -> BLUE (fill in RED_TAG_IDS / BLUE_TAG_IDS first).
//
//   MATCH LOADER ARMS (both modes): press X on the turret/shooter controller to toggle the two arm servos.
//        D-pad UP / DOWN nudges the arms' current position a little (for tuning). Copy the numbers into the constants.
@TeleOp(name = "Falcons Teleop")
public class FalconsTeleop extends OpMode {

    // ================= DRIVE MOTORS =================
    DcMotorEx motorLF, motorRF, motorLB, motorRB;

    // ================= MECHANISM MOTORS =================
    // The shooter and turret are OPTIONAL right now. If they are not in the hub config,
    // they stay null and the code just skips them instead of crashing.
    DcMotorEx intakeMotor;    // first shaft, brings balls up the ramp
    DcMotorEx shooterMotor;   // one motor: spins the flywheel AND the transfer shaft (connected by chain)
    DcMotorEx turretMotor;    // rotates the turret left and right
    Limelight3A limelight;    // camera that looks for the AprilTag (mounted ON the turret)
    ServoImplEx loaderLeft;   // match loader arm servos (they point outward, so one is reversed)
    ServoImplEx loaderRight;  // goBILDA 25-2 Torque dual mode servos

    // ================= TUNING VALUES (change these on the real robot) =================
    // Intake power (-1 to 1)
    static final double INTAKE_IN_POWER  = 0.83;
    static final double INTAKE_OUT_POWER = -1.0;

    // This season's shooter motor is a goBILDA 6000 RPM motor: 28 ticks per rev, max about 2800 ticks/sec.
    // 1000 ticks/s is about 2140 motor RPM and 1600 is about 3430 motor RPM. These are starting points, tune them.
    // Raise in steps of about 200. Keep targets under about 2400 so the motor can actually hold the speed.
    // LEFT trigger = FAR, RIGHT trigger = CLOSE. Press all the way down for the full number.
    static final double SHOOTER_TICKS_PER_REV  = 28.0;
    static final double CLOSE_SHOOTER_VELOCITY = 1000;
    static final double FAR_SHOOTER_VELOCITY   = 1600;

    // Turret max speed and optional safety limits (so the turret can't spin too far and wrap cables)
    static final double  TURRET_POWER          = 0.3;
    static final boolean TURRET_LIMITS_ENABLED = false;  // turn this on once you know your real limits
    static final int     TURRET_MIN_TICKS      = -500;
    static final int     TURRET_MAX_TICKS      = 500;

    // ================= LIMELIGHT AUTO-AIM TUNING =================
    static final int    LIMELIGHT_PIPELINE = 0;     // the AprilTag pipeline number on the Limelight
    // Tag IDs for each alliance's hive. Empty {} = aim at ANY tag it sees (that side works but doesn't filter).
    // Fill these in from section 9.9 / figure 9-17 of the manual, like {38, 39, 40, 41}.
    // The driver station shows "Tag IDs in view", so you can also point the camera at a tag and read its ID off the screen.
    static final int[]  RED_TAG_IDS        = {};
    static final int[]  BLUE_TAG_IDS       = {};
    static final double AIM_KP             = 0.015; // turret power per degree of error. Raise if it's too slow, lower if it wobbles.
    static final double AIM_MAX_POWER      = 0.4;   // fastest the turret can turn while auto-aiming
    static final double AIM_MIN_POWER      = 0.06;  // smallest power that still moves the turret (beats friction)
    static final double AIM_TOLERANCE_DEG  = 1.0;   // close enough, turret stops when error is smaller than this
    static final double AIM_DIRECTION      = 1.0;   // set to -1.0 if the turret turns AWAY from the tag

    // ================= MATCH LOADER ARMS (servos) =================
    // 0.0 to 1.0 covers the servo's full 300 degrees, so 0.1 is about 30 degrees of arm movement.
    // POS_A = rest position (arms up), where they start.  POS_B = lowest position, where they go when you press X.
    // Tuned on the real robot: rest is 1.00 and the lowest the arms should ever go is 0.19.
    static final double LOADER_POS_A = 1.00;
    static final double LOADER_POS_B = 0.19;
    // Safety limits for the D-pad tuning, so you can't nudge past where the arms physically stop.
    static final double LOADER_MIN_POS = 0.19;
    static final double LOADER_MAX_POS = 1.00;
    // The servos face outward, so one has to be reversed to move together.
    // If the arms move in OPPOSITE directions, flip which one is true (make the other one true instead).
    static final boolean LOADER_REVERSE_LEFT  = false;
    static final boolean LOADER_REVERSE_RIGHT = true;
    static final double  LOADER_NUDGE         = 0.03;   // how much D-pad UP / DOWN moves the arms per press (0.03 is about 9 degrees)

    // ================= CONTROL MODE STATE =================
    boolean soloMode = false;      // false = two controllers, true = gamepad1 does everything
    boolean lastCombo = false;     // remembers if START+Y was held last loop so it only switches once per press

    // Which alliance's tags the auto-aim looks for: 0 = ANY, 1 = RED, 2 = BLUE. Press B to cycle.
    int aimTeam = 0;
    boolean lastAimToggle = false;

    // Match loader arms: false = POS_A (rest), true = POS_B. Press X to toggle.
    boolean loaderOut = false;
    boolean lastLoaderToggle = false;

    // The live positions. They start at the constants above, and D-pad UP / DOWN changes them while you test.
    double loaderPosA = LOADER_POS_A;
    double loaderPosB = LOADER_POS_B;
    boolean lastLoaderUp = false;
    boolean lastLoaderDown = false;

    @Override
    public void init() {
        // The names for each motor are taken from the driveConstants in the Constants file
        motorLF = (DcMotorEx) hardwareMap.dcMotor.get( Constants.drivetrainConfig.frontLeftName.get() );
        motorLB = (DcMotorEx) hardwareMap.dcMotor.get( Constants.drivetrainConfig.backLeftName.get() );
        motorRF = (DcMotorEx) hardwareMap.dcMotor.get( Constants.drivetrainConfig.frontRightName.get() );
        motorRB = (DcMotorEx) hardwareMap.dcMotor.get( Constants.drivetrainConfig.backRightName.get() );

        // Mechanism motors. Names in the hub config must match these exactly (all lowercase).
        intakeMotor  = hardwareMap.tryGet(DcMotorEx.class, "intake");
        shooterMotor = hardwareMap.tryGet(DcMotorEx.class, "shooter");
        turretMotor  = hardwareMap.tryGet(DcMotorEx.class, "turret");

        // Limelight. The name in the hub config must be exactly "limelight". Skipped safely if it isn't there.
        limelight = hardwareMap.tryGet(Limelight3A.class, "limelight");
        if (limelight != null) {
            limelight.pipelineSwitch(LIMELIGHT_PIPELINE);
            limelight.start();
        }

        // Match loader servos. Names in the hub config must be exactly "loaderLeft" and "loaderRight".
        loaderLeft  = hardwareMap.tryGet(ServoImplEx.class, "loaderLeft");
        loaderRight = hardwareMap.tryGet(ServoImplEx.class, "loaderRight");
        // These servos support a 500 to 2500 microsecond pulse range (300 degrees). The default range is narrower,
        // so this unlocks the full travel. Position 0.0 to 1.0 now covers the whole 300 degrees.
        if (loaderLeft != null) {
            loaderLeft.setPwmRange(new PwmControl.PwmRange(500, 2500));
        }
        if (loaderRight != null) {
            loaderRight.setPwmRange(new PwmControl.PwmRange(500, 2500));
        }
        if (loaderLeft != null && LOADER_REVERSE_LEFT) {
            loaderLeft.setDirection(Servo.Direction.REVERSE);
        }
        if (loaderRight != null && LOADER_REVERSE_RIGHT) {
            loaderRight.setDirection(Servo.Direction.REVERSE);
        }

        // Directions come from Constants so teleop and auto match
        motorLF.setDirection( Constants.drivetrainConfig.frontLeftDirection.get() );
        motorLB.setDirection( Constants.drivetrainConfig.backLeftDirection.get() );
        // Front right was spinning the wrong way, so its direction is flipped here (teleop only).
        // If it ever spins right again, delete the flip and use Constants.drivetrainConfig.frontRightDirection.get() directly.
        DcMotorSimple.Direction rfDirection = Constants.drivetrainConfig.frontRightDirection.get();
        motorRF.setDirection( rfDirection == DcMotorSimple.Direction.FORWARD
                ? DcMotorSimple.Direction.REVERSE
                : DcMotorSimple.Direction.FORWARD );
        motorRB.setDirection( Constants.drivetrainConfig.backRightDirection.get() );

        // TODO: If a mechanism spins the wrong way on the real robot, reverse it here, for example:
        //shooterMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        // (you would also need: import com.qualcomm.robotcore.hardware.DcMotorSimple;)

        // This resets the encoder values when the code is initialized
        motorLF.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        motorLB.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        motorRF.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        motorRB.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        if (turretMotor != null) {
            turretMotor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        }

        // Wheels tense up and hold position when not moving
        motorLF.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        motorLB.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        motorRF.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        motorRB.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        if (turretMotor != null) {
            turretMotor.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);  // turret holds its spot when you let go
        }

        // This lets you look at encoder values while the OpMode is active
        // If you have a STOP_AND_RESET_ENCODER, make sure to put this below it
        motorLF.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motorLB.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motorRF.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motorRB.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        if (turretMotor != null) {
            turretMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }

        // The intake doesn't need an encoder
        if (intakeMotor != null) {
            intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        // The shooter needs RUN_USING_ENCODER so that setVelocity() works
        // (the shooter motor's encoder cable must be plugged in)
        if (shooterMotor != null) {
            shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }

        telemetry.addLine("Falcons TeleOp - Ready");
        telemetry.addData("Intake found",  intakeMotor  != null);
        telemetry.addData("Shooter found", shooterMotor != null);
        telemetry.addData("Turret found",  turretMotor  != null);
        telemetry.addLine("START + Y (gamepad1) = switch TWO CONTROLLERS / SOLO");
        telemetry.addLine("TWO CONTROLLERS: A = drive + intake, B = turret (right stick) + shooter");
        telemetry.addLine("SOLO: gamepad1 does it all, turret on DPAD LEFT / RIGHT");
        telemetry.update();
    }

    @Override
    public void start() {
        // When PLAY is pressed, put the loader arms at their rest spot
        if (loaderLeft != null)  loaderLeft.setPosition(loaderPosA);
        if (loaderRight != null) loaderRight.setPosition(loaderPosA);
    }

    @Override
    public void loop() {

        // ================= CONTROL MODE SWITCH (START + Y) =================
        boolean comboNow = gamepad1.start && gamepad1.y;
        if (comboNow && !lastCombo) {
            soloMode = !soloMode;
        }
        lastCombo = comboNow;

        // padA does drive + intake. padB does turret + shooter.
        // In SOLO mode both are gamepad1.
        Gamepad padA = gamepad1;
        Gamepad padB = soloMode ? gamepad1 : gamepad2;

        // ================= DRIVE =================
        // Signs are flipped from the old code because the controls were coming out reversed.
        // If turning ends up backwards but driving is right, put the minus back on powerAng.
        double powerX = -padA.left_stick_x;    // strafing           (-1 to 1)
        double powerY = padA.left_stick_y;     // forward/backward   (-1 to 1)
        double powerAng = padA.right_stick_x;  // turning            (-1 to 1)

        // Perform vector math to determine the desired powers for each wheel
        double powerLF = powerX + powerY - powerAng;
        double powerLB = -powerX + powerY - powerAng;
        double powerRF = -powerX + powerY + powerAng;
        double powerRB = powerX + powerY + powerAng;

        // Determine the greatest wheel power and set it to max
        double max = Math.max(1.0, Math.abs(powerLF));
        max = Math.max(max, Math.abs(powerRF));
        max = Math.max(max, Math.abs(powerLB));
        max = Math.max(max, Math.abs(powerRB));

        // Scale all power variables so that setPower will accept them
        powerLF /= max;
        powerLB /= max;
        powerRF /= max;
        powerRB /= max;

        motorLF.setPower(powerLF);
        motorLB.setPower(powerLB);
        motorRF.setPower(powerRF);
        motorRB.setPower(powerRB);

        // ================= INTAKE =================
        // The transfer shaft is chained to the shooter motor, so it only moves when the shooter is spinning.
        // To shoot: spin up the shooter with a trigger, then run the intake to push balls in.
        double intakePower = 0.0;
        if (padA.left_bumper) {
            intakePower = INTAKE_IN_POWER;
        } else if (padA.right_bumper) {
            intakePower = INTAKE_OUT_POWER;
        }
        if (intakeMotor != null) {
            intakeMotor.setPower(intakePower);
        }

        // ================= SHOOTER =================
        // Velocity scales with how far you press the trigger.
        double shooterVelocity = 0.0;
        if (padB.left_trigger > 0.01) {
            shooterVelocity = padB.left_trigger * FAR_SHOOTER_VELOCITY;
        } else if (padB.right_trigger > 0.01) {
            shooterVelocity = padB.right_trigger * CLOSE_SHOOTER_VELOCITY;
        }
        if (shooterMotor != null) {
            shooterMotor.setVelocity(shooterVelocity);
        }

        // ================= TURRET =================
        // TWO CONTROLLERS: gamepad2 right stick X (push harder = faster)
        // SOLO: DPAD LEFT / RIGHT on gamepad1 (the right stick is busy turning the robot)
        // TODO: If the turret goes the wrong way, flip the signs below.
        double turretInput = 0.0;
        if (soloMode) {
            if (gamepad1.dpad_left) {
                turretInput = -1.0;
            } else if (gamepad1.dpad_right) {
                turretInput = 1.0;
            }
        } else {
            if (Math.abs(gamepad2.right_stick_x) > 0.05) {   // tiny deadzone so it doesn't creep
                turretInput = gamepad2.right_stick_x;
            }
        }
        double turretPower = turretInput * TURRET_POWER;

        // ================= LIMELIGHT AUTO-AIM =================
        // Hold A on the turret/shooter controller. The turret turns until the tag is centered.
        // tx = how many degrees the tag is to the RIGHT (+) or LEFT (-) of the camera's center.
        // Press B to cycle which tags to aim at: ANY -> RED -> BLUE -> ANY
        if (padB.b && !lastAimToggle) {
            aimTeam = (aimTeam + 1) % 3;
        }
        lastAimToggle = padB.b;

        boolean aimHeld = padB.a;
        boolean tagVisible = false;
        double tagTx = 0.0;
        String seenIds = "";   // every tag ID the camera sees, just for telemetry
        if (limelight != null) {
            LLResult llResult = limelight.getLatestResult();
            if (llResult != null && llResult.isValid()) {
                List<LLResultTypes.FiducialResult> tags = llResult.getFiducialResults();
                if (tags != null) {
                    for (LLResultTypes.FiducialResult tag : tags) {
                        seenIds += tag.getFiducialId() + " ";
                        if (!tagVisible && isTargetTag(tag.getFiducialId())) {
                            tagVisible = true;
                            tagTx = tag.getTargetXDegrees();
                        }
                    }
                }
            }
        }

        boolean autoAiming = aimHeld && tagVisible;
        if (autoAiming) {
            if (Math.abs(tagTx) < AIM_TOLERANCE_DEG) {
                turretPower = 0.0;   // centered, hold still
            } else {
                double aimPower = AIM_KP * tagTx * AIM_DIRECTION;
                // make sure it's strong enough to actually move, but not too fast
                if (Math.abs(aimPower) < AIM_MIN_POWER) {
                    aimPower = Math.signum(aimPower) * AIM_MIN_POWER;
                }
                turretPower = Math.max(-AIM_MAX_POWER, Math.min(AIM_MAX_POWER, aimPower));
            }
        }

        if (turretMotor != null) {
            if (TURRET_LIMITS_ENABLED) {
                int turretPosition = turretMotor.getCurrentPosition();
                if (turretPosition <= TURRET_MIN_TICKS && turretPower < 0) turretPower = 0;
                if (turretPosition >= TURRET_MAX_TICKS && turretPower > 0) turretPower = 0;
            }
            turretMotor.setPower(turretPower);
        }

        // ================= MATCH LOADER ARMS =================
        // Press X on the turret/shooter controller to toggle the arms between POS_A and POS_B
        if (padB.x && !lastLoaderToggle) {
            loaderOut = !loaderOut;
        }
        lastLoaderToggle = padB.x;

        // TUNING: D-pad UP / DOWN nudges whichever position the arms are at right now (A at rest, B when out).
        // Watch the numbers on the driver station, then copy the final ones into LOADER_POS_A / LOADER_POS_B at the top.
        double nudge = 0.0;
        if (padB.dpad_up && !lastLoaderUp)     nudge = LOADER_NUDGE;
        if (padB.dpad_down && !lastLoaderDown) nudge = -LOADER_NUDGE;
        lastLoaderUp = padB.dpad_up;
        lastLoaderDown = padB.dpad_down;
        if (nudge != 0.0) {
            if (loaderOut) {
                loaderPosB = Math.max(LOADER_MIN_POS, Math.min(LOADER_MAX_POS, loaderPosB + nudge));
            } else {
                loaderPosA = Math.max(LOADER_MIN_POS, Math.min(LOADER_MAX_POS, loaderPosA + nudge));
            }
        }

        double loaderPos = loaderOut ? loaderPosB : loaderPosA;
        if (loaderLeft != null)  loaderLeft.setPosition(loaderPos);
        if (loaderRight != null) loaderRight.setPosition(loaderPos);

        // ================= TELEMETRY =================
        telemetry.addData("MODE", soloMode ? "SOLO (gamepad1 does everything)" : "TWO CONTROLLERS (A + B)");
        telemetry.addLine("START + Y on gamepad1 to switch");
        telemetry.addData("Shooter target (ticks/s)", "%.0f", shooterVelocity);
        if (shooterMotor != null) {
            telemetry.addData("Shooter actual (ticks/s)", "%.0f", shooterMotor.getVelocity());
            telemetry.addData("Shooter motor RPM", "%.0f", shooterMotor.getVelocity() / SHOOTER_TICKS_PER_REV * 60);
        }
        if (turretMotor != null) {
            telemetry.addData("Turret position (ticks)", turretMotor.getCurrentPosition());
        }
        telemetry.addData("Loader servos found", (loaderLeft != null) + " / " + (loaderRight != null));
        telemetry.addData("Loader arms (press X)", loaderOut ? "POS_B" : "POS_A");
        telemetry.addData("Loader POS_A / POS_B (D-pad up/down)", "%.2f / %.2f", loaderPosA, loaderPosB);
        telemetry.addData("Limelight found", limelight != null);
        telemetry.addData("Aim at (press B)", aimTeam == 0 ? "ANY tag" : (aimTeam == 1 ? "RED tags" : "BLUE tags"));
        telemetry.addData("Tag IDs in view", seenIds.isEmpty() ? "none" : seenIds);
        telemetry.addData("Tag visible (target)", tagVisible);
        telemetry.addData("Tag tx (degrees)", "%.1f", tagTx);
        telemetry.addData("Auto-aiming", autoAiming ? "YES" : (aimHeld ? "A held, no tag seen" : "no (hold A)"));
        telemetry.addData("Intake power", "%.2f", intakePower);
        telemetry.update();
    }

    // True if this tag ID is one we want to aim at (or if the target list is empty, any tag counts)
    boolean isTargetTag(int id) {
        int[] ids;
        if (aimTeam == 1) {
            ids = RED_TAG_IDS;
        } else if (aimTeam == 2) {
            ids = BLUE_TAG_IDS;
        } else {
            return true;   // ANY mode
        }
        if (ids.length == 0) return true;   // no IDs filled in yet for this alliance, so any tag counts
        for (int targetId : ids) {
            if (targetId == id) return true;
        }
        return false;
    }

    @Override
    public void stop() {
        if (limelight != null) {
            limelight.stop();
        }
    }

    // Any additional methods go here

}