package org.firstinspires.ftc.teamcode.auton;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.BallLoadingDC;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Light;
import org.firstinspires.ftc.teamcode.subsystems.Limelight3ASubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShootingSystem;
import org.firstinspires.ftc.teamcode.subsystems.UpDownSystem;

import dev.nextftc.core.components.SubsystemComponent;
import dev.nextftc.core.commands.delays.Delay;
import dev.nextftc.core.commands.delays.WaitUntil;
import dev.nextftc.core.commands.groups.SequentialGroup;
import dev.nextftc.core.commands.utility.InstantCommand;
import dev.nextftc.ftc.NextFTCOpMode;
import dev.nextftc.ftc.components.BulkReadComponent;
import dev.nextftc.hardware.impl.Direction;
import dev.nextftc.hardware.impl.IMUEx;

@Autonomous
public class VV17181Auto extends NextFTCOpMode {

    // Names for autonomous routes from the straight and side starting positions.
    private enum AutoRoute {
        ROUTE_STRAIGHT,
        ROUTE_SIDE,
        // Placeholder name until the third route is tuned.
        ROUTE_SHORT
    }

    // Cycle through routes in the order declared in AutoRoute.
    private static final AutoRoute[] ROUTES = AutoRoute.values();

    // Default to the straight route until the driver selects another during INIT.
    private AutoRoute selectedRoute = AutoRoute.ROUTE_STRAIGHT;

    // Alliance choice is selected during INIT; it does not mirror route coordinates yet.
    private enum Alliance {
        BLUE,
        RED
    }

    // Default to blue unless the driver selects red before pressing START.
    private Alliance selectedAlliance = Alliance.BLUE;

    private static double START_DELAY_SECONDS = 0.0;
    private static double SHOOTING_RUN_SECONDS = 5.0;
    private static double PICKUP_TIMEOUT_SECONDS = 5.0;
    // Countdown covers all autonomous activity, including the initial route delay.
    private static final double AUTO_DURATION_SECONDS = 30.0;
    private final ElapsedTime autoTimer = new ElapsedTime();
    // Updated each active loop and clamped at zero after the autonomous period expires.
    private double timeLeftSeconds = AUTO_DURATION_SECONDS;

    private Follower follower;
    private boolean pickupComplete;
    // Result of the latest shooting attempt; does not confirm physical ball passage.
    private boolean shootingCompleted = false;
    private ShootingSystem shootingSystem;
    private BallLoadingDC ballLoadingDC;
    private Intake intakeSystem;
    // Encoder-controlled mechanism, available for later autonomous movement commands.
    private UpDownSystem upDownSystem;
    // Limelight uses the same IMU mounting configuration as RobotCentricTeleOp.
    private final IMUEx imu = new IMUEx("imu", Direction.DOWN, Direction.FORWARD).zeroed();
    private Limelight3ASubsystem limelight3ASubsystem;
    // Displays the alliance color, with the existing Limelight yellow override.
    private Light light;
    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Active poses are assigned from the selected route before they are used.
    private Pose startPose;
    private Pose ballPose;
    private Pose ballPickPose;
    private Pose parkAlignPose;
    private Pose parkPose;

    /** Assigns inches and degrees relative to the selected route's starting position. */
    private void applySelectedRoute() {
        START_DELAY_SECONDS = 0.0; // Only ROUTE_THIRD overrides this.
        // Separate cases allow each route's poses to be tuned independently.
        switch (selectedRoute) {
            case ROUTE_STRAIGHT:
                // Straight route: coordinates relative to its starting position.
                startPose = poseFactory.of(0, 0, 0);
                ballPose = poseFactory.of(-4, -32, 0);
                ballPickPose = poseFactory.of(-1, -32, 0);
                parkAlignPose = poseFactory.of(-6, -24, 45);
                parkPose = poseFactory.of(-57, -40, 90);
                break;
            case ROUTE_SIDE:
                // Side route: intentionally identical for now; adjust these values later.
                startPose = poseFactory.of(0, 0, 0);
                ballPose = poseFactory.of(2, -16, 27);
                ballPickPose = poseFactory.of(4, -14, 27);
                parkAlignPose = poseFactory.of(-14, -10, 60);
                parkPose = poseFactory.of(-54, -50, 112);
                break;
            case ROUTE_SHORT:
                // Copy the straight route for now; tune these poses independently later.
                startPose = poseFactory.of(0, 0, 0);
                ballPose = poseFactory.of(-12, 9, 0);
                ballPickPose = poseFactory.of(-2, 9, 0);
                parkAlignPose = poseFactory.of(-9, 9, 0);
                parkPose = poseFactory.of(0, 30, 270);
                START_DELAY_SECONDS = 25.0;
                break;
        }
    }

    @Override
    public void onInit() {
        // Initialize poses before the follower reads startPose.
        applySelectedRoute();
        Scheduler.reset(); //Anuj: reset ivy schedular. This dependency ahd to be included manually

        shootingSystem = ShootingSystem.getInstance(telemetry);
        ballLoadingDC = BallLoadingDC.getInstance(telemetry);
        intakeSystem = Intake.getInstance(telemetry);
        // Record the upper reference during INIT; start with the mechanism physically raised.
        upDownSystem = UpDownSystem.getInstance(telemetry);
        upDownSystem.initialize();
        // Connect the camera to this OpMode's hardware, telemetry, and IMU during INIT.
        limelight3ASubsystem = Limelight3ASubsystem.getInstance(hardwareMap, telemetry, imu);
        // Use this run's telemetry and reset the light to the default alliance color.
        light = Light.getInstance(telemetry);
        updateAllianceLight();

        addComponents(
                new SubsystemComponent(shootingSystem),
                new SubsystemComponent(ballLoadingDC),
                new SubsystemComponent(intakeSystem),
                // Run arrival/timeout handling and mechanism telemetry each loop.
                new SubsystemComponent(upDownSystem),
                // Run camera processing and add its telemetry during INIT and autonomous.
                new SubsystemComponent(limelight3ASubsystem),
                // Update the light after Limelight has processed the latest camera result.
                new SubsystemComponent(light)//,
                // Enable manual Hub bulk caching and clear it once per loop.
                //BulkReadComponent.INSTANCE
        );

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();
    }

    @Override
    public void onWaitForStart() {
        // Move one route per press, wrapping at either end of the list.
        int index = selectedRoute.ordinal();
        if (gamepad1.dpadRightWasPressed()) {
            selectedRoute = ROUTES[(index + 1) % ROUTES.length];
        } else if (gamepad1.dpadLeftWasPressed()) {
            selectedRoute = ROUTES[(index - 1 + ROUTES.length) % ROUTES.length];
        }

        // Choose alliance independently of the left/right route selection.
        // Use gamepad 1 D-pad up for blue and D-pad down for red.
        // Remember the previous selection so the light changes only when needed.
        Alliance previousAlliance = selectedAlliance;
        if (gamepad1.dpad_up) {
            selectedAlliance = Alliance.BLUE;
        } else if (gamepad1.dpad_down) {
            selectedAlliance = Alliance.RED;
        }

        // Apply the new alliance color directly while waiting for START.
        if (selectedAlliance != previousAlliance) {
            updateAllianceLight();
        }

        // Display both choices so the driver can confirm them before pressing START.
        // START applies this final selection before scheduling autonomous commands.
        telemetry.addData("<== Select route ==>", "D-pad left: previous | right: next");
        telemetry.addData("Selected route", selectedRoute);
        telemetry.addData("Select alliance", "D-pad up: BLUE | down: RED");
        telemetry.addData("Selected alliance", selectedAlliance);
        telemetry.update();
    }

    @Override
    public void onStartButtonPressed() {
        // Start the countdown at START; time spent waiting in INIT is excluded.
        autoTimer.reset();
        timeLeftSeconds = AUTO_DURATION_SECONDS;

        // Apply the driver's final INIT selection before creating autonomous paths.
        applySelectedRoute();
        // Set localization to the selected route's starting coordinates.
        follower.setPose(startPose);

        pickupComplete = false;
        // A single timer and condition avoid NextFTC 1.0.0's parallel-group iteration bug.
        ElapsedTime startWaitTimer = new ElapsedTime();
        new SequentialGroup(
                // Start timing when the sequence actually begins.
                new InstantCommand(startWaitTimer::reset),
                // Continue on detection or when the route's start delay expires, whichever is first.
                new WaitUntil(() -> startWaitTimer.seconds() >= START_DELAY_SECONDS
                        || limelight3ASubsystem.getIdentifiedShootingPosition() != '0'),
                shootBallsIfPositionIdentified(SHOOTING_RUN_SECONDS, 9.0),
                // The short route picks from the flower only after the first shot completes.
                selectedRoute == AutoRoute.ROUTE_SHORT
                        ? new SequentialGroup(
                                new InstantCommand(() -> {
                                    // Start flower pickup only after shooting and with more than 12 seconds left.
                                    if (shootingCompleted && timeLeftSeconds > 12.0) {
                                        schedule(autoRoutinePickBallsFromFlower());
                                    } else {
                                        // Treat skipped pickup as finished so the next wait cannot block forever.
                                        pickupComplete = true;
                                    }
                                }),
                                // Continue if pickup was skipped; otherwise wait for pickup and return.
                                new WaitUntil(() -> !shootingCompleted || pickupComplete),
                                // Check Limelight again and finish this shooting step before parking.
                                shootBallsIfPositionIdentified(SHOOTING_RUN_SECONDS, 9.0)
                        )
                        : new SequentialGroup(
                                new InstantCommand(() -> schedule(autoRoutinePickBalls())),
                                new WaitUntil(() -> pickupComplete),
                                // Run the second shooting only if the hive is up, limelight can detect the AprilTag.
                                shootBallsIfPositionIdentified(SHOOTING_RUN_SECONDS, 9.0)
                        ),
                new InstantCommand(() -> {
                    schedule(sequential(
                            follow(follower, goToParkAlign()),
                            // On the short route, request Up after reaching parkAlignPose.
                            instant(() -> {
                                if (selectedRoute == AutoRoute.ROUTE_SHORT) {
                                    upDownSystem.moveUp.schedule();
                                }
                            }).requiring(upDownSystem),
                            follow(follower, park())
                    ));
                })
        ).schedule();
    }

    @Override
    public void onUpdate() {
        // Remaining time is measured from START, not from an individual command.
        timeLeftSeconds = Math.max(0.0, AUTO_DURATION_SECONDS - autoTimer.seconds());
        follower.update();
        Scheduler.execute();
        // add your other methods needed in the loop here
        // Show position and heading together in one telemetry entry.
        telemetry.addData("Robot Pose", "X: %.2f | Y: %.2f | Heading: %.2f deg", follower.pose().x(), follower.pose().y(), Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Mode", follower.mode());
        // True only after the latest timed shooting sequence finishes normally.
        telemetry.addData("Shooting completed", shootingCompleted);
        // Display seconds remaining with two decimal places.
        telemetry.addData("Auto time left", "%.2f seconds", timeLeftSeconds);
        telemetry.update();
    }

    private Command autoRoutinePickBalls() {
        return race(
                sequential(
                        instant(intakeSystem::startIntaking).requiring(intakeSystem),
                        follow(follower, goToBalls(startPose)),
                        follow(follower, goToBallPick()),
                        // Keep intake running for 1.5 seconds to collect balls bouncing off the wall.
                        waitMs(1500),
                        follow(follower, returnToStart(ballPickPose))
                ),
                waitMs(PICKUP_TIMEOUT_SECONDS * 1000)
        ).then(
                instant(() -> {
                    intakeSystem.stop();
                    pickupComplete = true;
                })
        );
    }

    /**
     * Runs two flower pickup passes with different starting poses, then returns to start.
     * Selected by ROUTE_SHORT; the overall pickup timeout still covers both passes and return.
     */
    private Command autoRoutinePickBallsFromFlower() {
        return race(
                sequential(
                        instant(intakeSystem::startIntaking).requiring(intakeSystem),
                        // The first pass begins at the autonomous starting position.
                        flowerPickupPass(startPose, true)
                        // The first pass ends at ballPickPose, where the second pass begins.
                        //flowerPickupPass(ballPickPose, false),
                        // Return to start and request raising together; motor completion is handled separately.
                        //instant(() -> upDownSystem.moveUp.schedule()).requiring(upDownSystem),
                        //follow(follower, returnToStart(ballPickPose))
                ),
                waitMs(PICKUP_TIMEOUT_SECONDS * 1000)
        ).then(
                sequential(
                        follow(follower, goToBalls(ballPickPose)),
                        // Stop collecting before beginning the return path.
                        waitMs(1000), // Give it a second for lever to get up position
                        instant(() -> upDownSystem.moveUp.schedule()).requiring(upDownSystem),
                        waitMs(1000), // Give it a second for lever to get up position
                        instant(intakeSystem::stop),
                        follow(follower, returnToStart(ballPose)),
                        // Release the main sequence for parking only after the return finishes.
                        instant(() -> pickupComplete = true)
                )
        );
    }

    /**
     * Runs one flower pickup pass from the supplied pose; intake is started by the caller.
     * Set lowerMechanism to false to skip both the half-second wait and the Down request.
     */
    private Command flowerPickupPass(Pose fromPose, boolean lowerMechanism) {
        return sequential(
                // Start driving immediately; optionally lower in parallel after half a second.
                //parallel(
                        follow(follower, goToBalls(fromPose)),
                        lowerMechanism
                                ? sequential(
                                        instant(() -> upDownSystem.moveDown.schedule()).requiring(upDownSystem),
                                        waitMs(1000)
                                )
                                // A no-op completes immediately when lowering is disabled.
                                : instant(() -> {})
                //)
                ,
                follow(follower, goToBallPick()),
                // Keep intake running for 2 seconds to collect balls before the next pass or return path.
                waitMs(3000)
        );
    }

    /**
     * Starts intake, loader, and shooter with 0.5 seconds between each start.
     * Runs all three for runSeconds after the shooter starts, then stops them.
     * Returns a NextFTC command, separate from the Ivy path commands.
     */
    private dev.nextftc.core.commands.Command shootBallsCommand(double runSeconds) {
        if (!Double.isFinite(runSeconds) || runSeconds < 0) {
            throw new IllegalArgumentException("Run duration must be finite and nonnegative");
        }

        return new SequentialGroup(
                shootingSystem.startShooting,
                intakeSystem.startIntake,
                //new Delay(0.5),
                ballLoadingDC.startLoading,
                new Delay(runSeconds),
                new InstantCommand(this::stopSubsystems)
                        .requires(shootingSystem, ballLoadingDC, intakeSystem)
        );
    }

    /**
     * Checks Limelight when this step starts, rather than when the sequence is built.
     * Avoids the constructor bug in NextFTC 1.0.0's IfElseCommand.
     * The shooting command runs inside this step so parking waits for it to finish.
     * Checks minimumTimeLeftSeconds when the command starts; insufficient time skips shooting.
     */
    private dev.nextftc.core.commands.Command shootBallsIfPositionIdentified(
            double runSeconds, double minimumTimeLeftSeconds) {
        dev.nextftc.core.commands.Command shooting = shootBallsCommand(runSeconds);
        return new dev.nextftc.core.commands.Command() {
            private boolean shouldShoot = false;

            @Override
            public void start() {
                // Clear the previous result, including when this attempt will be skipped.
                shootingCompleted = false;
                // Decide once on entry: require enough remaining time and an identified position.
                shouldShoot = timeLeftSeconds >= minimumTimeLeftSeconds
                        && limelight3ASubsystem.getIdentifiedShootingPosition() != '0';
                if (shouldShoot) shooting.start();
            }

            @Override
            public void update() {
                // Advance the existing shooting sequence without scheduling it separately.
                if (shouldShoot) shooting.update();
            }

            @Override
            public boolean isDone() {
                // Safe even before start(): no uninitialized selected command is accessed.
                return !shouldShoot || shooting.isDone();
            }

            @Override
            public void stop(boolean interrupted) {
                // Check before stop(): NextFTC resets a sequence's children when stopped.
                shootingCompleted = shouldShoot && !interrupted && shooting.isDone();
                // Forward completion or cancellation only if shooting actually started.
                if (shouldShoot) shooting.stop(interrupted);
                if (shouldShoot && interrupted) stopSubsystems();
            }
        }.setRequirements(shooting.getRequirements());
    }

    private void stopSubsystems() {
        shootingSystem.stop();
        ballLoadingDC.stop();
        intakeSystem.stop();
    }

    @Override
    public void onStop() {
        if (shootingSystem != null) shootingSystem.stop();
        if (ballLoadingDC != null) ballLoadingDC.stop();
        if (intakeSystem != null) intakeSystem.stop();
        // Remove mechanism power when autonomous ends, including an unfinished move.
        if (upDownSystem != null) upDownSystem.stop();
    }

    /** Builds a path from the supplied starting pose to ballPose without resetting localization. */
    private Path goToBalls(Pose fromPose) {
        return line(fromPose, ballPose).linear(fromPose, ballPose);
    }

    private Path goToBallPick() {
        return line(ballPose, ballPickPose).linear(ballPose, ballPickPose);
    }

    /** Builds a return path from the supplied position to the autonomous starting pose. */
    private Path returnToStart(Pose fromPose) {
        return line(fromPose, startPose).linear(fromPose, startPose);
    }

    private Path goToParkAlign() {
        return line(startPose, parkAlignPose).linear(startPose, parkAlignPose);
    }

    /** Selects the alliance color directly; Light.periodic() applies it to the hardware. */
    private void updateAllianceLight() {
        // Use absolute positions so repeated selections keep the same color.
        if (selectedAlliance == Alliance.BLUE) {
            light.selectColor(Light.SOLID_BLUE_POSITION);
        } else {
            light.selectColor(Light.SOLID_RED_POSITION);
        }
    }

    private Path park(){
        return line(parkAlignPose, parkPose).linear(parkAlignPose, parkPose);
    }
}
