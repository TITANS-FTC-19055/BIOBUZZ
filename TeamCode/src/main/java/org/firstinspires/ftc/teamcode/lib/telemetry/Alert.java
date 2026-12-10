package org.firstinspires.ftc.teamcode.lib.telemetry;

import java.util.function.BooleanSupplier;

public class Alert {
    final String message;
    final BooleanSupplier condition;
    Alert(String message, BooleanSupplier condition) {
        this.message = message;
        this.condition = condition;
    }
}
