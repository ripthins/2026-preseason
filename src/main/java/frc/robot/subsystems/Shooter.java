package frc.robot.subsystems;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import frc.robot.generated.TunerConstants;

/**
 * The shooter: one Kraken X60 (Talon FX, CAN ID 14) driving the shooter wheel
 * through a 3:1 planetary.
 * <p>
 * Every speed in this file is WHEEL speed in RPM, not motor speed. The motor
 * spins 3x faster than the wheel.
 */
public class Shooter extends SubsystemBase {
    /* ---------------- Things you are likely to change ---------------- */

    /** CAN ID of the shooter motor. */
    private static final int kMotorId = 14;

    /** Motor turns per one wheel turn (the 3:1 planetary). */
    private static final double kGearRatio = 1.0;

    /** Flip this if the wheel spins the wrong way. */
    private static final boolean kInverted = false;

    /** Speed the shooter is set to when the robot code starts. */
    private static final double kStartRpm = 500;

    /** How much one d-pad press changes the speed. */
    public static final double kStepRpm = 50;

    /**
     * Highest speed you can ask for. A Kraken X60 tops out near 6000 RPM with
     * no load, and 6000 / 3 = 2000 at the wheel.
     */
    private static final double kMaxRpm = 2000;

    /* ---------------- Speed control gains ---------------- */
    /*
     * These are in volts per (wheel rotation per second).
     *   kS = volts just to beat friction.
     *   kV = volts needed per unit of speed. This does most of the work.
     *        Motor alone is about 0.12, times the 3:1 = 0.36.
     *   kP = extra volts for each unit of speed we are off by. Cleans up the rest.
     * They are starting estimates. If "Actual RPM" sits below "Target RPM",
     * raise kV a little. If it sits above, lower kV.
     */
    private static final double kS = 0.1;
    private static final double kV = 0.12;
    private static final double kP = 0.17;

    /* ---------------- Hardware ---------------- */

    private final TalonFX m_motor = new TalonFX(kMotorId, TunerConstants.kCANBus);

    /** "Hold this speed" request. We reuse the same one and only change the speed. */
    private final VelocityVoltage m_spinRequest = new VelocityVoltage(0);

    /** "Stop driving the motor" request. In coast mode the wheel spins down on its own. */
    private final NeutralOut m_stopRequest = new NeutralOut();

    /** The speed the shooter is set to. The d-pad changes this number. */
    private double m_targetRpm = kStartRpm;

    public Shooter() {
        var config = new TalonFXConfiguration();

        // Coast, so letting go of the trigger doesn't slam the wheel to a stop.
        config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
        config.MotorOutput.Inverted = kInverted
            ? InvertedValue.Clockwise_Positive
            : InvertedValue.CounterClockwise_Positive;

        // Tell the Talon about the gearbox so it reports wheel speed, not motor speed.
        config.Feedback.SensorToMechanismRatio = kGearRatio;

        // Keep the motor and the breaker happy during spin-up.
        config.CurrentLimits.StatorCurrentLimit = 80;
        config.CurrentLimits.StatorCurrentLimitEnable = true;
        config.CurrentLimits.SupplyCurrentLimit = 40;
        config.CurrentLimits.SupplyCurrentLimitEnable = true;

        config.Slot0.kS = kS;
        config.Slot0.kV = kV;
        config.Slot0.kP = kP;

        // Send the settings to the motor. Try a few times in case the CAN bus is still waking up.
        StatusCode status = StatusCode.StatusCodeNotInitialized;
        for (int i = 0; i < 5; i++) {
            status = m_motor.getConfigurator().apply(config);
            if (status.isOK()) {
                break;
            }
        }
        if (!status.isOK()) {
            DriverStation.reportError("Shooter motor (ID " + kMotorId + ") config failed: " + status, false);
        }
    }

    /** Runs every robot loop (50 times a second), enabled or not. */
    @Override
    public void periodic() {
        SmartDashboard.putNumber("Shooter/Target RPM", m_targetRpm);
        SmartDashboard.putNumber("Shooter/Actual RPM", getActualRpm());
    }

    /** The wheel speed the motor is measuring right now. */
    public double getActualRpm() {
        // The Talon reports rotations per SECOND, so times 60 for RPM.
        return m_motor.getVelocity().getValueAsDouble() * 60.0;
    }

    /** The speed the shooter is set to. */
    public double getTargetRpm() {
        return m_targetRpm;
    }

    /** Changes the set speed by this much (negative to slow down). Stays between 0 and max. */
    public void changeTargetRpm(double changeRpm) {
        m_targetRpm = MathUtil.clamp(m_targetRpm + changeRpm, 0, kMaxRpm);
    }

    /**
     * Spins the wheel at the set speed for as long as this command runs, then
     * lets it coast when the command ends.
     * <p>
     * It re-reads the set speed every loop, so d-pad changes take effect while
     * the wheel is already spinning.
     */
    public Command spinCommand() {
        return runEnd(
            () -> m_motor.setControl(m_spinRequest.withVelocity(m_targetRpm / 60.0)),
            () -> m_motor.setControl(m_stopRequest)
        );
    }

    /**
     * Bumps the set speed once, then keeps bumping it while the button is held.
     * <p>
     * This is built with Commands.runOnce instead of this.runOnce ON PURPOSE.
     * this.runOnce would "require" the shooter, and two commands can't use the
     * same subsystem at once, so a d-pad press would cancel the spin command.
     */
    public Command adjustSpeedCommand(double changeRpm) {
        return Commands.runOnce(() -> changeTargetRpm(changeRpm))
            .andThen(Commands.waitSeconds(0.25))
            .repeatedly()
            .ignoringDisable(true); // only changes a number, so let it work while disabled too
    }
}
