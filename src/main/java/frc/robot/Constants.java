
package frc.robot;

public final class Constants {
  public static class OperatorConstants {
    public static final int K_DRIVER_CONTROLLER_PORT = 0;
  }
  public static class ShoulderPivotConstants {

      public static final int K_SHOULDER = 3;
      public static final double ANGLE_TOLERANCE = 1;

      public static final double KP = 1;
      public static final double KI = 1;
      public static final double KD = 1;
      public static final double KS = 1;
      public static final double KG = 1;

      public static final double MAX_ANGLE = 1;
      public static final double MIN_ANGLE = 1;

      public static final double GEAR_RATIO = 1;


    }
  public static class ArmPivotConstants {

      public static final int K_ARM = 2;
      public static final double ANGLE_TOLERANCE = 1;

      public static final double KP = 1;
      public static final double KI = 1;
      public static final double KD = 1;
      public static final double KS = 1;
      public static final double KG = 1;

      public static final double MAX_ANGLE = 1;
      public static final double MIN_ANGLE = 1;

       public static final double GEAR_RATIO = 1;


  }
  
  public static class EndEffectorConstants{
      
      public static final int K_END_EFFECTOR = 3; 
      public static final double RPS_TOLERANCE = 1;

      public static final double MAX_RPS = 1;

      public static final double KP = 1;
      public static final double KI = 1;
      public static final double KD = 1;
      public static final double KS = 1;
      public static final double KV = 1;

  }
  public static class PresetConstants {
    public static final double END_EFFECTOR_OUTTAKE_SPEED = 1;
    public static final double END_EFFECTOR_INTAKE_SPEED = 1;
    
    /** carrying ball */
    public static final double SHOULDER_CARRY_ANGLE = 1;
    public static final double ARM_CARRY_ANGLE = 1;
    
    /** intaking ball */
    public static final double SHOULDER_INTAKE_ANGLE = 1;
    public static final double ARM_INTAKE_ANGLE = 1;

    /** outtaking low shelf */
    public static final double SHOULDER_LOW_OUTTAKE_ANGLE = 1;
    public static final double ARM_LOW_OUTTAKE_ANGLE = 1;

    /** outtaking high shelf */
    public static final double SHOULDER_HIGH_OUTTAKE_ANGLE = 1;
    public static final double ARM_HIGH_OUTTAKE_ANGLE = 1;

  }
  
}
