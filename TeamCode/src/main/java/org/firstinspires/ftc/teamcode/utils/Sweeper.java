package org.firstinspires.ftc.teamcode.utils;

/**
 * Clasa care da sweep la o variabila intre center + range si center - range cu un step fixat
 */
public class Sweeper {
    public double center;
    public double range;
    public double step;
    private int steps;

    /**
     * Aceasta functie primeste valorile {@code double} center, {@code double} range si {@code double} step.
     * Seteaza center-ul, range-ul si step-ul sweeper-ului la valorile corespunzatoare.
     * @param center valoarea pentru center
     * @param range valoarea pentru range
     * @param step valoarea pentru step
     */
    public Sweeper(double center, double range, double step) {
        this.center = center;
        this.range = range;
        this.step = step;
        this.steps = 0;
    }

    /**
     * Updateaza pozitia sweeper-ului la urmatorul step.
     * @return pozitia updatata
     */
    public double update() {
        double stepsPerCycle = 4 * range / step;
        double position = steps % (int)(stepsPerCycle);
        double offset;
        if (position < stepsPerCycle / 2) {
            offset = step * position;
        } else {
            offset = step * (stepsPerCycle - position);
        }
        steps++;
        return Util.truncate(center + offset - range, 3);
    }
}
