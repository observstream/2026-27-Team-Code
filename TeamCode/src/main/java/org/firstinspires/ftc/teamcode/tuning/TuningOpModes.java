package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.reflection.ReflectionConfig;
import com.acmerobotics.roadrunner.MotorFeedforward;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.ftc.AngularRampLogger;
import com.acmerobotics.roadrunner.ftc.DeadWheelDirectionDebugger;
import com.acmerobotics.roadrunner.ftc.DriveType;
import com.acmerobotics.roadrunner.ftc.DriveView;
import com.acmerobotics.roadrunner.ftc.DriveViewFactory;
import com.acmerobotics.roadrunner.ftc.EncoderGroup;
import com.acmerobotics.roadrunner.ftc.EncoderRef;
import com.acmerobotics.roadrunner.ftc.ForwardPushTest;
import com.acmerobotics.roadrunner.ftc.ForwardRampLogger;
import com.acmerobotics.roadrunner.ftc.LateralPushTest;
import com.acmerobotics.roadrunner.ftc.LateralRampLogger;
import com.acmerobotics.roadrunner.ftc.LynxQuadratureEncoderGroup;
import com.acmerobotics.roadrunner.ftc.ManualFeedforwardTuner;
import com.acmerobotics.roadrunner.ftc.MecanumMotorDirectionDebugger;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManager;
import com.qualcomm.robotcore.eventloop.opmode.OpModeRegistrar;

import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMeta;
import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.ThreeDeadWheelLocalizer;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/*
 * Registers the Road Runner calibration op modes. They show up on the Driver Station
 * under TeleOp in the "calibration" group. Based on the Road Runner quickstart, trimmed
 * to this robot (mecanum drive + three dead wheel odometry pods).
 *
 * Full instructions: https://rr.brott.dev/docs/v1-0/tuning/
 * Results are viewed in a browser at http://192.168.43.1:8080/tuning/ while connected to the robot.
 *
 * Do them in this order. Each step tells you which number to change in the code.
 *
 *   1. MecanumMotorDirectionDebugger - X/A/B/Y each spin one wheel. Every wheel must spin forward.
 *                                      Fix setDirection() lines in MecanumDrive if not.
 *   2. DeadWheelDirectionDebugger    - push the robot by hand. Forward must count up on both
 *                                      parallel pods, left must count up on the perpendicular pod.
 *                                      Fix setDirection() lines in ThreeDeadWheelLocalizer if not.
 *   3. LocalizationTest              - shows the raw pod counts. Any pod stuck at 0 is unplugged
 *                                      or on the wrong port.
 *   4. ForwardPushTest               - push the robot straight a measured distance.
 *                                      inPerTick = inches moved / ticks shown. (MecanumDrive)
 *   5. LateralPushTest               - same, pushing sideways to the left. lateralInPerTick. (MecanumDrive)
 *   6. ForwardRampLogger             - robot drives forward by itself. Gives kS and kV. (MecanumDrive)
 *   7. AngularRampLogger             - robot spins in place by itself. Gives trackWidthTicks (MecanumDrive)
 *                                      and par0YTicks, par1YTicks, perpXTicks (ThreeDeadWheelLocalizer).
 *   8. LocalizationTest again        - drive around and come back to the start. x, y and heading
 *                                      should return close to 0. Spin 10 times: heading should match.
 *   9. ManualFeedforwardTuner        - tune kV and kA using the dashboard graph.
 *  10. ManualFeedbackTuner           - tune axialGain, lateralGain, headingGain. (MecanumDrive)
 *  11. SplineTest                    - final check. The robot should follow a smooth S curve.
 *
 * These are only needed for Road Runner trajectories. The routines in TeamSettings do not use
 * them: they have their own, simpler calibration programs in the "Team Calibration" group.
 * Steps 6, 7, 9, 10 and 11 make the robot move on its own: give it room.
 */
public final class TuningOpModes {
    public static final String GROUP = "calibration";
    public static final boolean DISABLED = false;

    private TuningOpModes() {}

    private static OpModeMeta metaForClass(Class<? extends OpMode> cls) {
        return new OpModeMeta.Builder()
                .setName(cls.getSimpleName())
                .setGroup(GROUP)
                .setFlavor(OpModeMeta.Flavor.TELEOP)
                .build();
    }

    @OpModeRegistrar
    public static void register(OpModeManager manager) {
        if (DISABLED) return;

        DriveViewFactory dvf = hardwareMap -> {
            MecanumDrive md = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));

            if (!(md.localizer instanceof ThreeDeadWheelLocalizer)) {
                throw new RuntimeException("unknown localizer: " + md.localizer.getClass().getName());
            }
            ThreeDeadWheelLocalizer dl = (ThreeDeadWheelLocalizer) md.localizer;

            List<EncoderGroup> encoderGroups = new ArrayList<>();
            List<EncoderRef> leftEncs = new ArrayList<>(), rightEncs = new ArrayList<>();
            List<EncoderRef> parEncs = new ArrayList<>(), perpEncs = new ArrayList<>();
            encoderGroups.add(new LynxQuadratureEncoderGroup(
                    hardwareMap.getAll(LynxModule.class),
                    Arrays.asList(dl.par0, dl.par1, dl.perp)
            ));
            parEncs.add(new EncoderRef(0, 0));
            parEncs.add(new EncoderRef(0, 1));
            perpEncs.add(new EncoderRef(0, 2));

            return new DriveView(
                    DriveType.MECANUM,
                    MecanumDrive.PARAMS.inPerTick,
                    MecanumDrive.PARAMS.maxWheelVel,
                    MecanumDrive.PARAMS.minProfileAccel,
                    MecanumDrive.PARAMS.maxProfileAccel,
                    encoderGroups,
                    Arrays.asList(
                            md.leftFront,
                            md.leftBack
                    ),
                    Arrays.asList(
                            md.rightFront,
                            md.rightBack
                    ),
                    leftEncs,
                    rightEncs,
                    parEncs,
                    perpEncs,
                    md.lazyImu,
                    md.voltageSensor,
                    () -> new MotorFeedforward(MecanumDrive.PARAMS.kS,
                            MecanumDrive.PARAMS.kV / MecanumDrive.PARAMS.inPerTick,
                            MecanumDrive.PARAMS.kA / MecanumDrive.PARAMS.inPerTick),
                    0
            );
        };

        manager.register(metaForClass(AngularRampLogger.class), new AngularRampLogger(dvf));
        manager.register(metaForClass(ForwardPushTest.class), new ForwardPushTest(dvf));
        manager.register(metaForClass(ForwardRampLogger.class), new ForwardRampLogger(dvf));
        manager.register(metaForClass(LateralPushTest.class), new LateralPushTest(dvf));
        manager.register(metaForClass(LateralRampLogger.class), new LateralRampLogger(dvf));
        manager.register(metaForClass(ManualFeedforwardTuner.class), new ManualFeedforwardTuner(dvf));
        manager.register(metaForClass(MecanumMotorDirectionDebugger.class), new MecanumMotorDirectionDebugger(dvf));
        manager.register(metaForClass(DeadWheelDirectionDebugger.class), new DeadWheelDirectionDebugger(dvf));

        manager.register(metaForClass(ManualFeedbackTuner.class), ManualFeedbackTuner.class);
        manager.register(metaForClass(SplineTest.class), SplineTest.class);
        manager.register(metaForClass(LocalizationTest.class), LocalizationTest.class);

        FtcDashboard.getInstance().withConfigRoot(configRoot -> {
            for (Class<?> c : Arrays.asList(
                    AngularRampLogger.class,
                    ForwardRampLogger.class,
                    LateralRampLogger.class,
                    ManualFeedforwardTuner.class,
                    MecanumMotorDirectionDebugger.class,
                    ManualFeedbackTuner.class
            )) {
                configRoot.putVariable(c.getSimpleName(), ReflectionConfig.createVariableFromClass(c));
            }
        });
    }
}
