package frc.kauaibots.subsystems.batterymonitor;

import edu.wpi.first.networktables.DoublePublisher;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.DigitalOutput;
import edu.wpi.first.wpilibj.PowerDistribution;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

public class BatteryMonitorSubsystem extends SubsystemBase {
    private static final int LOW_BATTERY_DIO_CHANNEL = 0;
    private static final int POWER_DISTRIBUTION_CAN_ID = 13;
    private static final PowerDistribution.ModuleType POWER_DISTRIBUTION_MODULE_TYPE =
            PowerDistribution.ModuleType.kRev;
    private static final double LOW_BATTERY_THRESHOLD_VOLTS = 12.3;
    private static final double CONTINUOUS_ALARM_THRESHOLD_VOLTS = 11.9;
    private static final String NETWORK_TABLE_NAME = "Tuning";
    private static final String BATTERY_CURRENT_TOPIC_NAME = "BatteryCurrentAmps";
    private static final String AVERAGE_INTERNAL_RESISTANCE_TOPIC_NAME = "BatteryAverageInternalResistanceOhms";

    private final BatteryMonitorController controller;
    private final PowerDistribution powerDistribution;
    private final DigitalOutput lowBatteryOutput;
    private final DoublePublisher batteryCurrentPublisher;
    private final DoublePublisher averageInternalResistancePublisher;

    public BatteryMonitorSubsystem() {
        controller = new BatteryMonitorController(
                LOW_BATTERY_THRESHOLD_VOLTS,
                CONTINUOUS_ALARM_THRESHOLD_VOLTS);
        powerDistribution = new PowerDistribution(
                POWER_DISTRIBUTION_CAN_ID,
                POWER_DISTRIBUTION_MODULE_TYPE);
        lowBatteryOutput = new DigitalOutput(LOW_BATTERY_DIO_CHANNEL);

        NetworkTable tuningTable = NetworkTableInstance.getDefault().getTable(NETWORK_TABLE_NAME);
        batteryCurrentPublisher = tuningTable.getDoubleTopic(BATTERY_CURRENT_TOPIC_NAME).publish();
        averageInternalResistancePublisher =
                tuningTable.getDoubleTopic(AVERAGE_INTERNAL_RESISTANCE_TOPIC_NAME).publish();
        batteryCurrentPublisher.set(0.0);
        averageInternalResistancePublisher.set(0.0);
        lowBatteryOutput.set(false);
    }

    @Override
    public void periodic() {
        controller.update(
                Timer.getFPGATimestamp(),
                RobotController.getBatteryVoltage(),
                powerDistribution.getTotalCurrent());

        batteryCurrentPublisher.set(controller.getLatestTotalCurrentAmps());
        averageInternalResistancePublisher.set(controller.getAverageInternalResistanceOhms());
        lowBatteryOutput.set(controller.isAlarmOutputActive());
    }

    public double getEffectiveBatteryVoltage() {
        return controller.getEffectiveBatteryVoltage();
    }

    public double getLatestMeasuredBatteryVoltage() {
        return controller.getLatestMeasuredBatteryVoltage();
    }

    public double getLatestTotalCurrentAmps() {
        return controller.getLatestTotalCurrentAmps();
    }

    public double getAverageInternalResistanceOhms() {
        return controller.getAverageInternalResistanceOhms();
    }

    public boolean isLowBatteryAlarmActive() {
        return controller.isAlarmOutputActive();
    }

    public boolean isContinuousAlarmMode() {
        return controller.isContinuousAlarmMode();
    }
}
