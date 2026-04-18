package frc.kauaibots.subsystems.batterymonitor;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

class BatteryMonitorControllerTest {
    private static final double LOW_BATTERY_THRESHOLD_VOLTS = 12.3;
    private static final double CONTINUOUS_ALARM_THRESHOLD_VOLTS = 11.9;

    @Test
    void capturesEffectiveVoltageAndResistanceFromSeparateSamples() {
        BatteryMonitorController controller =
                new BatteryMonitorController(LOW_BATTERY_THRESHOLD_VOLTS, CONTINUOUS_ALARM_THRESHOLD_VOLTS);

        controller.update(0.0, 12.6, 0.5);
        controller.update(1.1, 11.8, 30.0);
        controller.update(2.2, 12.65, 0.5);
        controller.update(3.3, 12.71, 0.5);

        assertEquals(12.71, controller.getEffectiveBatteryVoltage(), 1e-9);
        assertEquals(12.71, controller.getLatestMeasuredBatteryVoltage(), 1e-9);
        assertEquals(0.5, controller.getLatestTotalCurrentAmps(), 1e-9);
        assertEquals((12.6 - 11.8) / 30.0, controller.getAverageInternalResistanceOhms(), 1e-9);
    }

    @Test
    void waitsForDelayThenRunsRepeatingBeepSequence() {
        BatteryMonitorController controller =
                new BatteryMonitorController(LOW_BATTERY_THRESHOLD_VOLTS, CONTINUOUS_ALARM_THRESHOLD_VOLTS);

        controller.update(0.0, 12.05, 0.5);
        controller.update(0.4, 12.05, 0.5);
        assertFalse(controller.isAlarmOutputActive());

        controller.update(0.6, 12.05, 0.5);
        assertTrue(controller.isAlarmOutputActive());

        controller.update(0.71, 12.05, 0.5);
        assertFalse(controller.isAlarmOutputActive());

        controller.update(0.81, 12.05, 0.5);
        assertTrue(controller.isAlarmOutputActive());

        controller.update(1.01, 12.05, 0.5);
        assertTrue(controller.isAlarmOutputActive());

        controller.update(1.25, 12.05, 0.5);
        assertFalse(controller.isAlarmOutputActive());

        controller.update(6.21, 12.05, 0.5);
        assertTrue(controller.isAlarmOutputActive());
    }

    @Test
    void switchesToContinuousAlarmBelowCriticalThresholdAndClearsAfterRecovery() {
        BatteryMonitorController controller =
                new BatteryMonitorController(LOW_BATTERY_THRESHOLD_VOLTS, CONTINUOUS_ALARM_THRESHOLD_VOLTS);

        controller.update(0.0, 11.8, 0.5);
        controller.update(0.6, 11.8, 0.5);
        assertTrue(controller.isAlarmOutputActive());
        assertTrue(controller.isContinuousAlarmMode());

        controller.update(0.71, 11.8, 0.5);
        assertFalse(controller.isAlarmOutputActive());
        assertTrue(controller.isContinuousAlarmMode());

        controller.update(0.81, 11.8, 0.5);
        assertTrue(controller.isAlarmOutputActive());

        controller.update(1.2, 12.4, 0.5);
        assertFalse(controller.isAlarmOutputActive());
        assertFalse(controller.isContinuousAlarmMode());
        assertEquals(12.4, controller.getEffectiveBatteryVoltage(), 1e-9);
    }
}
