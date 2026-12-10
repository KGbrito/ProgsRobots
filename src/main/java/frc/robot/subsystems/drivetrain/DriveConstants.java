package frc.robot.subsystems.drivetrain;
public final class DriveConstants {
    private DriveConstants() {}
    // Configure os quatro IDs após refazer a elétrica.
    public static final int LEFT_FRONT_CAN = -1, LEFT_REAR_CAN = -1;
    public static final int RIGHT_FRONT_CAN = -1, RIGHT_REAR_CAN = -1;
    public static final boolean LEFT_FRONT_INVERTED = false, LEFT_REAR_INVERTED = false;
    public static final boolean RIGHT_FRONT_INVERTED = true, RIGHT_REAR_INVERTED = true;
    public static final double FORWARD_SIGN = 1.0, TURN_SIGN = 1.0;
    public static final double NORMAL_SPEED = 0.5, TURBO_SPEED = 1.0, TURN_GAIN = 1.0, DEADBAND = 0.08;
    // Largura e encoders DIO são opcionais para a fusão de odometria no robô real.
    public static final double TRACK_WIDTH_METERS = 0.5469;
    public static final int LEFT_ENCODER_A = -1, LEFT_ENCODER_B = -1;
    public static final int RIGHT_ENCODER_A = -1, RIGHT_ENCODER_B = -1;
    public static final double LEFT_METERS_PER_PULSE = Double.NaN;
    public static final double RIGHT_METERS_PER_PULSE = Double.NaN;
    public static final boolean LEFT_ENCODER_REVERSED = false, RIGHT_ENCODER_REVERSED = false;
    public static final int CURRENT_LIMIT = 40;
}
