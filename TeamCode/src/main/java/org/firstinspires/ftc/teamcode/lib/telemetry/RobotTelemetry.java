package org.firstinspires.ftc.teamcode.lib.telemetry;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;

public class RobotTelemetry {
    private final Telemetry telemetry;

    private final Map<String, List<Supplier<String>>> pages = new LinkedHashMap<>();
    private int page = 0;


    private final List<Alert> alerts = new ArrayList<>();
    private final List<Selector<?>> selectors = new ArrayList<>();
    private int cursor = 0;

    public RobotTelemetry(Telemetry telemetry) {
        this.telemetry = telemetry;
        telemetry.setDisplayFormat(Telemetry.DisplayFormat.HTML);
        telemetry.setMsTransmissionInterval(100);
    }

    public void add(String pageName, String label, Supplier<?> value) {
        pages.computeIfAbsent(pageName, k -> new ArrayList<>())
                .add(() -> label + ": " + value.get());
    }

    public void addSeparator(String pageName) {
        pages.computeIfAbsent(pageName, k -> new ArrayList<>())
                .add(() -> "────────────");
    }

    public void nextPage() {
        if (!pages.isEmpty()) page = (page + 1) % pages.size();
    }
    public void previousPage() {
        if (!pages.isEmpty()) page = (page - 1 + pages.size()) % pages.size();
    }

    public void addAlert(String message, BooleanSupplier condition) {
        alerts.add(new Alert(message, condition));
    }

    public void addAlert(String message, double seconds, BooleanSupplier condition) {
        ElapsedTime timer = new ElapsedTime();
        boolean[] wasTrue = {false}; // array so the lambda can change it

        addAlert(message, () -> {
            if (!condition.getAsBoolean()) {
                wasTrue[0] = false;
                return false;
            }
            if (!wasTrue[0]) { // just became true, so start timing
                wasTrue[0] = true;
                timer.reset();
            }
            return timer.seconds() > seconds;
        });
    }

    public <T> Selector<T> addSelector(String name, T[] options) {
        Selector<T> s = new Selector<>(name, options);
        selectors.add(s);
        return s;
    }

    private void menuInput(Gamepad g) {
        if (selectors.isEmpty()) return;
        if (g.dpadUpWasPressed())    cursor = Math.floorMod(cursor - 1, selectors.size());
        if (g.dpadDownWasPressed())  cursor = (cursor + 1) % selectors.size();
        if (g.dpadLeftWasPressed())  selectors.get(cursor).move(-1);
        if (g.dpadRightWasPressed()) selectors.get(cursor).move(1);
    }

    /// RENDERING
    private void renderAlerts() {
        boolean flashOn = (System.currentTimeMillis() / 300) % 2 == 0;
        for (Alert a : alerts) {
            if (a.condition.getAsBoolean()) {
                String color = flashOn ? "#FF0000" : "#FFFF00";
                telemetry.addLine("<font color='" + color + "'><b>⚠ " + a.message + "</b></font>");
            }
        }
    }

    public void updateInit(Gamepad g) {
        menuInput(g);
        renderAlerts();
        for (int i = 0; i < selectors.size(); i++) {
            Selector<?> s = selectors.get(i);
            telemetry.addLine((i == cursor ? "▶ " : "   ") + s.name + ": " + s.get());
        }
        telemetry.update();
    }

    public void update() {
        renderAlerts();
        if (!pages.isEmpty()) {
            String name = new ArrayList<>(pages.keySet()).get(page);
            telemetry.addLine("<b>--- " + name + " ---</b>");
            for (Supplier<String> line : Objects.requireNonNull(pages.get(name))) telemetry.addLine(line.get());
        }
        telemetry.update();
    }
}
