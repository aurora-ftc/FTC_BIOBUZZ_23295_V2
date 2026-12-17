package org.firstinspires.ftc.teamcode.opmodes.tele;

import static org.firstinspires.ftc.teamcode.Constants.*;

import com.bylazar.configurables.PanelsConfigurables;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.Equations;
import org.firstinspires.ftc.teamcode.util.Volts;

import java.net.MalformedURLException;
import java.util.EnumMap;
import java.util.EnumSet;
import java.util.Map;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

public abstract class TeleBase extends OpMode {
    public enum Button {
        SHOOT,
        IN,
        OUT,
        AUTO_AIM,
        RESET_HEADING
    }
    public enum Axis {
        FORWARD,
        LATERAL,
        TURN
    }

    private Follower follower;
    private Volts volts;

    private final Map<Button, BooleanSupplier> buttons = new EnumMap<>(Button.class);
    private final Map<Axis, DoubleSupplier> axes = new EnumMap<>(Axis.class);
    private final EnumSet<Button> pressed = EnumSet.noneOf(Button.class);
    private final Alliance alliance;
    public TeleBase(Alliance alliance) {
        this.alliance = alliance;
    }

    public abstract void controls();
    public void bind(Button button, BooleanSupplier booleanSupplier) {
        buttons.put(button, booleanSupplier);
    }
    public void bind(Axis axis, DoubleSupplier doubleSupplier) {
        axes.put(axis, doubleSupplier);
    }
    private boolean pressed(Button button) {
        return pressed.contains(button);
    }
    private double axis(Axis axis) {
        DoubleSupplier input = axes.get(axis);
        return input == null ? 0 : Equations.smoothDrive(input.getAsDouble());
    }

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);

        volts = new Volts(hardwareMap);

        if (DEBUG) {
            PanelsConfigurables.INSTANCE.refreshClass(TeleBase.class);
            telemetry = new JoinedTelemetry(telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry());
        } else {
            telemetry.setMsTransmissionInterval(1000);
        }

        controls();
    }

    @Override
    public void loop() {
        DrivePowers powers = ManualDrive.fieldCentric(
                axis(Axis.FORWARD),
                axis(Axis.LATERAL),
                axis(Axis.TURN),
                follower.pose().heading()
        );

        ManualDrive.driveOrHold(follower, powers);

        if (pressed(Button.RESET_HEADING)) {
            follower.setHeading(alliance == Alliance.RED
                    ? Math.toRadians(0)
                    : Math.toRadians(270)
            );
            gamepad1.rumble(200);
        }

        if (DEBUG)
            debugTele();
        else
            compTele();

        follower.update();
    }

    private void debugTele() {
        telemetry.addLine("--------POSE--------");
        telemetry.addData("X (in)", follower.pose().x());
        telemetry.addData("Y (in)", follower.pose().y());
        telemetry.addData("Heading (°)", Math.toDegrees(follower.pose().heading()));

        telemetry.addLine("--------CONTROLLER--------");
        telemetry.addData("Forward [-1,1]", axis(Axis.FORWARD));
        telemetry.addData("Lateral [-1,1]", axis(Axis.LATERAL));
        telemetry.addData("Turn [-1,1]", axis(Axis.TURN));

        telemetry.addLine("--------BATTERY--------");
        telemetry.addData("Battery Voltage (V)", volts.getVoltage());

        telemetry.update();
    }

    private void compTele() {
        telemetry.addData("Forward", axis(Axis.FORWARD));
        telemetry.addData("Lateral", axis(Axis.LATERAL));
        telemetry.addData("Turn", axis(Axis.TURN));
    }

}
