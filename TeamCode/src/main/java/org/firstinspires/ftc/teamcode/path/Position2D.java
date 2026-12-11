package org.firstinspires.ftc.teamcode.path;

import java.util.Locale;
public class Position2D {
    private final double x;
    private final double y;
    private final double headingDegrees;
    private final double headingRadians;
    private final double cos;
    private final double sin;

    public Position2D() {
        this(0.0, 0.0, 0.0);
    }

    public Position2D(double x, double y) { // Optimized constructor for pure translation without heading change
        this.x = x;
        this.y = y;
        this.headingDegrees = 0.0;
        this.headingRadians = 0.0;
        this.cos = 1.0;
        this.sin = 0.0;
    }

    public Position2D(double x, double y, double headingDegrees) { // Primary constructor computing angle normalization and cached trig values
        this.x = x;
        this.y = y;
        this.headingDegrees = normalizeDegrees(headingDegrees);
        this.headingRadians = Math.toRadians(this.headingDegrees);
        this.cos = Math.cos(this.headingRadians);
        this.sin = Math.sin(this.headingRadians);
    }

    // Factory methods for angle unit conversions
    public static Position2D fromRadians(double x, double y, double radians) {
        return new Position2D(x, y, Math.toDegrees(radians));
    }

    public static Position2D fromDegrees(double x, double y, double degrees) {
        return new Position2D(x, y, degrees);
    }

    public double getX() {
        return x;
    }
    public double getY() {
        return y;
    }
    public double getHeadingDegrees() {
        return headingDegrees;
    }
    public double getHeadingRadians() {
        return headingRadians;
    }
    public double getCos() {
        return cos;
    }
    public double getSin() {
        return sin;
    }

    public Position2D plus(double dx, double dy) { // Translates spatial coordinates while maintaining heading
        return new Position2D(x + dx, y + dy, headingDegrees);
    }

    public Position2D plus(Position2D delta) { // Adds spatial coordinates and relative heading change
        return new Position2D(x + delta.x, y + delta.y, headingDegrees + delta.headingDegrees);
    }

    public Position2D rotateHeading(double deltaDegrees) { // Rotates heading orientation in place
        return new Position2D(x, y, headingDegrees + deltaDegrees);
    }

    public double distanceTo(Position2D target) { // Computes Euclidean distance to target
        return Math.hypot(target.x - this.x, target.y - this.y);
    }

    public double angleTo(Position2D target) { // Computes compass bearing angle to target
        return Math.toDegrees(Math.atan2(target.y - this.y, target.x - this.x));
    }

    private static double normalizeDegrees(double degrees) { // Normalizes angle to standard range (-180, 180]
        double norm = degrees % 360.0;
        if (norm > 180.0) norm -= 360.0;
        if (norm <= -180.0) norm += 360.0;
        return norm;
    }

    @Override
    public String toString() {
        return String.format(Locale.US, "Position2D(X: %.2fft, Y: %.2fft, Heading: %.1f deg)", x, y, headingDegrees);
    }
}
