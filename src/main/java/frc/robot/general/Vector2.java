package frc.robot.general;

import java.lang.Math;

public class Vector2 {
    
    // The general pattern for Java is to access class variables through getter functions.
    // note: if you make these modifiable, you will need to update the magnitude when they are modified.
    private final double x;
    private final double y;

    //note: This gets computed only once, when the vector is created. If the Vector2 is modified, 
    //magnitude will not be updated. This is okay for now since we don't have a reason to modify it
    //but if we do implement setters, it will need to be updated
    private final double magnitude;

    // Easy way to get a zero vector; to match Godot for Asher and I -Ronen
    public static final Vector2 ZERO = new Vector2(0, 0);

    @Override
    public boolean equals(Object object) {
        if (!(object instanceof Vector2)) return false;
        // Cast object to Vector2, so that we can compare x and y
        Vector2 otherVector = (Vector2) object;
        return (
            (otherVector.getX() == this.getX()) &&
            (otherVector.getY() == this.getY())
        );
    }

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
