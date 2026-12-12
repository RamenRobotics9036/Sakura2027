package frc.robot.subsystems.vision;

/*Vision Constants DIRECTLY COPIED FROM THE OLD REPO. DO NOT USE!!!!!!*/
public final class VisionConstants {
    /**
     * Distance advantage (meters) given to MegaTag2 when comparing estimates.
     * MT2 is preferred over MT1 if its avgTagDist is within this margin of MT1's,
     * because gyro-fused rotation makes the estimate more reliable at similar range.
     */
    public static final double kMt2DistanceAdvantageMeter = 0.5;
    
    /** The angle the Limelight is mounted at relative to completely upright. */
    public static final double limelightMountAngleDegrees = 23.5; 

    /** The distance between the limelight's mount and the ground. */
    public static final double limelightLensHeightInches = 17.5; 

    /** Distance from the AprilTags on the hub to the ground. */
    public static final double goalHeightInches = 44.25; 
}
