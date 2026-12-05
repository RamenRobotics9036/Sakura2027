package frc.robot.general;

import java.lang.FdLibm.Pow;

public class Vector2 {
    
    // The general pattern for Java is to access class variables through getter functions
    private double x;
    private double y;

    private double magnitude;

    public Vector2(double x, double y) {
        this.x = x;
        this.y = y;

        // Pythagorean theorem.
        this.magnitude = Math.pow(Math.pow(this.x, 2) + Math.pow(this.y, 2), 1/2);
    }

    public double getX() {
        return this.x;
    }

    public double getY() {
        return this.y;
    }

    public double getMagnitude() {
        return magnitude;
    }

    public Vector2 getDirection() {
        return new Vector2(x/magnitude, y/magnitude);
    }

}
