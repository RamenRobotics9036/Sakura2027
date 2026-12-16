package frc.robot.general;

import java.lang.Math;

public class Vector2 {
    
    // The general pattern for Java is to access class variables through getter functions
    private double x;
    private double y;

    private double magnitude;

    // Easy way to get a zero vector; to match Godot for Asher and I -Ronen
    public static final Vector2 ZERO = new Vector2(0, 0);

    public Vector2(double x, double y) {
        this.x = x;
        this.y = y;

        // Pythagorean theorem.
        this.magnitude = Math.sqrt(Math.pow(this.x, 2) + Math.pow(this.y, 2));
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
