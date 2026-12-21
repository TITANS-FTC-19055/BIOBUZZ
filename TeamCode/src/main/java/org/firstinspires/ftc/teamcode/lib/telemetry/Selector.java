package org.firstinspires.ftc.teamcode.lib.telemetry;

public class Selector<T> {
    final String name;
    private final T[] options;
    private int index = 0;

    Selector(String name, T[] options) {
        this.name = name;
        this.options = options;
    }
    public T get() { return options[index]; }
    void move(int step) {
        index = Math.floorMod(index + step, options.length);
    }
}


//alliance = rt.addSelector("Alliance", Alliance.values());
//startPos = rt.addSelector("Start", StartPos.values());
//park     = rt.addSelector("Park", new Boolean[]{true, false});