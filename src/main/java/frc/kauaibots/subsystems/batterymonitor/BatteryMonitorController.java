package frc.kauaibots.subsystems.batterymonitor;

final class BatteryMonitorController {
    private static final double EFFECTIVE_BATTERY_RESET_HYSTERESIS_VOLTS = 0.1;
    private static final double MAX_BATTERY_VOLTAGE_TEST_CURRENT_AMPS = 1.0;
    private static final double MIN_RESISTANCE_TEST_CURRENT_AMPS = 20.0;
    private static final double SAMPLE_PERIOD_SECONDS = 1.0;
    private static final double LOW_BATTERY_DELAY_SECONDS = 0.5;
    private static final double BEEP_ON_SECONDS = 0.1;
    private static final double BEEP_OFF_SECONDS = 0.1;
    private static final double ALARM_REPEAT_DELAY_SECONDS = 5.0;

    private final double lowBatteryThresholdVolts;
    private final double continuousAlarmThresholdVolts;

    private double effectiveBatteryVoltage = Double.NaN;
    private double latestMeasuredBatteryVoltage = Double.NaN;
    private double latestTotalCurrentAmps = 0.0;
    private double averageInternalResistanceOhms = 0.0;
    private double lastSampleTimeSeconds = Double.NaN;
    private double accumulatedResistanceVoltageDropVolts = 0.0;
    private double accumulatedResistanceCurrentAmps = 0.0;
    private double lowVoltageStartTimeSeconds = Double.NaN;
    private double alarmCycleStartTimeSeconds = Double.NaN;
    private int alarmCycleBeeps;
    private boolean continuousAlarmMode;
    private boolean lowBatteryOutput;

    BatteryMonitorController(double lowBatteryThresholdVolts, double continuousAlarmThresholdVolts) {
        requirePositiveFinite("lowBatteryThresholdVolts", lowBatteryThresholdVolts);
        requirePositiveFinite("continuousAlarmThresholdVolts", continuousAlarmThresholdVolts);
        if (continuousAlarmThresholdVolts > lowBatteryThresholdVolts) {
            throw new IllegalArgumentException(
                    "continuousAlarmThresholdVolts must be less than or equal to lowBatteryThresholdVolts.");
        }

        this.lowBatteryThresholdVolts = lowBatteryThresholdVolts;
        this.continuousAlarmThresholdVolts = continuousAlarmThresholdVolts;
    }

    void update(double nowSeconds, double measuredBatteryVoltage, double totalCurrentAmps) {
        requireFinite("nowSeconds", nowSeconds);
        requirePositiveFinite("measuredBatteryVoltage", measuredBatteryVoltage);
        if (!Double.isFinite(totalCurrentAmps) || totalCurrentAmps < 0.0) {
            throw new IllegalArgumentException("totalCurrentAmps must be a finite non-negative number.");
        }

        if (Double.isNaN(lastSampleTimeSeconds)
                || nowSeconds - lastSampleTimeSeconds >= SAMPLE_PERIOD_SECONDS) {
            sampleBatteryState(nowSeconds, measuredBatteryVoltage, totalCurrentAmps);
        }

        if (!Double.isNaN(effectiveBatteryVoltage)
                && effectiveBatteryVoltage < lowBatteryThresholdVolts) {
            if (Double.isNaN(lowVoltageStartTimeSeconds)) {
                lowVoltageStartTimeSeconds = nowSeconds;
            }

            if (nowSeconds - lowVoltageStartTimeSeconds < LOW_BATTERY_DELAY_SECONDS) {
                lowBatteryOutput = false;
                return;
            }

            if (effectiveBatteryVoltage <= continuousAlarmThresholdVolts) {
                runContinuousAlarm(nowSeconds);
                return;
            }

            runAlarmCycle(nowSeconds, getRequiredBeeps(effectiveBatteryVoltage));
            return;
        }

        clearAlarmState();
    }

    double getEffectiveBatteryVoltage() {
        return effectiveBatteryVoltage;
    }

    double getLatestMeasuredBatteryVoltage() {
        return latestMeasuredBatteryVoltage;
    }

    double getLatestTotalCurrentAmps() {
        return latestTotalCurrentAmps;
    }

    double getAverageInternalResistanceOhms() {
        return averageInternalResistanceOhms;
    }

    boolean isAlarmOutputActive() {
        return lowBatteryOutput;
    }

    boolean isContinuousAlarmMode() {
        return continuousAlarmMode;
    }

    private void sampleBatteryState(double nowSeconds, double measuredBatteryVoltage, double totalCurrentAmps) {
        lastSampleTimeSeconds = nowSeconds;
        latestMeasuredBatteryVoltage = measuredBatteryVoltage;
        latestTotalCurrentAmps = totalCurrentAmps;

        if (totalCurrentAmps <= MAX_BATTERY_VOLTAGE_TEST_CURRENT_AMPS) {
            updateEffectiveBatteryVoltage(measuredBatteryVoltage);
        }

        if (totalCurrentAmps >= MIN_RESISTANCE_TEST_CURRENT_AMPS) {
            double referenceVoltage =
                    Double.isNaN(effectiveBatteryVoltage) ? measuredBatteryVoltage : effectiveBatteryVoltage;
            double voltageDropVolts = Math.max(0.0, referenceVoltage - measuredBatteryVoltage);
            accumulatedResistanceVoltageDropVolts += voltageDropVolts;
            accumulatedResistanceCurrentAmps += totalCurrentAmps;
            averageInternalResistanceOhms =
                    accumulatedResistanceVoltageDropVolts / accumulatedResistanceCurrentAmps;
        }
    }

    private void updateEffectiveBatteryVoltage(double measuredBatteryVoltage) {
        if (Double.isNaN(effectiveBatteryVoltage)
                || measuredBatteryVoltage < effectiveBatteryVoltage
                || measuredBatteryVoltage
                        >= effectiveBatteryVoltage + EFFECTIVE_BATTERY_RESET_HYSTERESIS_VOLTS) {
            effectiveBatteryVoltage = measuredBatteryVoltage;
        }
    }

    private void runAlarmCycle(double nowSeconds, int requiredBeeps) {
        if (continuousAlarmMode) {
            alarmCycleStartTimeSeconds = Double.NaN;
            continuousAlarmMode = false;
        }

        double sequenceDurationSeconds = alarmCycleBeeps * (BEEP_ON_SECONDS + BEEP_OFF_SECONDS);
        double fullCycleDurationSeconds = sequenceDurationSeconds + ALARM_REPEAT_DELAY_SECONDS;

        if (Double.isNaN(alarmCycleStartTimeSeconds)
                || nowSeconds - alarmCycleStartTimeSeconds >= fullCycleDurationSeconds) {
            alarmCycleStartTimeSeconds = nowSeconds;
            alarmCycleBeeps = requiredBeeps;
            sequenceDurationSeconds = alarmCycleBeeps * (BEEP_ON_SECONDS + BEEP_OFF_SECONDS);
        }

        double elapsedSeconds = nowSeconds - alarmCycleStartTimeSeconds;
        if (elapsedSeconds >= sequenceDurationSeconds) {
            lowBatteryOutput = false;
            return;
        }

        double beepWindowSeconds = BEEP_ON_SECONDS + BEEP_OFF_SECONDS;
        double timeIntoCurrentBeepSeconds =
                elapsedSeconds - Math.floor(elapsedSeconds / beepWindowSeconds) * beepWindowSeconds;
        lowBatteryOutput = timeIntoCurrentBeepSeconds < BEEP_ON_SECONDS;
    }

    private void runContinuousAlarm(double nowSeconds) {
        if (!continuousAlarmMode || Double.isNaN(alarmCycleStartTimeSeconds)) {
            alarmCycleStartTimeSeconds = nowSeconds;
            continuousAlarmMode = true;
            alarmCycleBeeps = 0;
        }

        double beepWindowSeconds = BEEP_ON_SECONDS + BEEP_OFF_SECONDS;
        double elapsedSeconds = nowSeconds - alarmCycleStartTimeSeconds;
        double timeIntoCurrentBeepSeconds =
                elapsedSeconds - Math.floor(elapsedSeconds / beepWindowSeconds) * beepWindowSeconds;
        lowBatteryOutput = timeIntoCurrentBeepSeconds < BEEP_ON_SECONDS;
    }

    private int getRequiredBeeps(double batteryVoltage) {
        return Math.max(1, (int) Math.ceil((lowBatteryThresholdVolts - batteryVoltage) * 10.0));
    }

    private void clearAlarmState() {
        lowVoltageStartTimeSeconds = Double.NaN;
        alarmCycleStartTimeSeconds = Double.NaN;
        alarmCycleBeeps = 0;
        continuousAlarmMode = false;
        lowBatteryOutput = false;
    }

    private static void requireFinite(String name, double value) {
        if (!Double.isFinite(value)) {
            throw new IllegalArgumentException(name + " must be a finite number.");
        }
    }

    private static void requirePositiveFinite(String name, double value) {
        if (!Double.isFinite(value) || value <= 0.0) {
            throw new IllegalArgumentException(name + " must be a positive finite number.");
        }
    }
}
