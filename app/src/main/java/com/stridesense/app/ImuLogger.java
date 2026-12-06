package com.stridesense.app;

import android.content.Context;
import android.hardware.Sensor;
import android.hardware.SensorEvent;
import android.hardware.SensorEventListener;
import android.hardware.SensorManager;
import java.util.ArrayList;
import java.util.List;

/**
 * Acquires and logs hardware-timestamped raw IMU streams (Accelerometer + Gyroscope)
 * synchronized on the same monotonic nanosecond clock as ARCore camera frames.
 */
final class ImuLogger implements SensorEventListener {
    static final class Sample {
        final long timestampNs;
        final long elapsedMs;
        final String type; // "ACC" or "GYRO"
        final float x, y, z;

        Sample(long timestampNs, long elapsedMs, String type, float x, float y, float z) {
            this.timestampNs = timestampNs;
            this.elapsedMs = elapsedMs;
            this.type = type;
            this.x = x;
            this.y = y;
            this.z = z;
        }
    }

    // ~100 samples/s (accelerometer + gyroscope at SENSOR_DELAY_GAME) -> 60,000 samples is about 10 minutes.
    // The old limit of 12,000 samples silently dropped everything after ~2 minutes.
    private static final int MAX_BUFFERED_SAMPLES = 60_000;

    private final SensorManager manager;
    private final Sensor accelerometer;
    private final Sensor gyroscope;
    private final List<Sample> samples = new ArrayList<>();
    private boolean running;
    private long startTimestampNs = -1L;
    private int accCount, gyroCount;
    private int droppedCount;
    private long rateWindowStartNs;
    private int rateWindowSamples;
    private volatile float currentRateHz;

    ImuLogger(Context context) {
        manager = (SensorManager) context.getSystemService(Context.SENSOR_SERVICE);
        accelerometer = manager.getDefaultSensor(Sensor.TYPE_ACCELEROMETER);
        gyroscope = manager.getDefaultSensor(Sensor.TYPE_GYROSCOPE);
    }

    boolean hasAccelerometer() { return accelerometer != null; }
    boolean hasGyroscope() { return gyroscope != null; }
    float getRateHz() { return currentRateHz; }
    int getTotalCount() { return accCount + gyroCount; }
    /** Number of samples that arrived after the buffer was full (0 means nothing was lost). */
    int getDroppedCount() { return droppedCount; }

    synchronized void start() {
        if (running) return;
        samples.clear();
        accCount = 0;
        gyroCount = 0;
        droppedCount = 0;
        startTimestampNs = -1L;
        rateWindowStartNs = 0L;
        rateWindowSamples = 0;
        currentRateHz = 0f;
        running = true;
        if (accelerometer != null) manager.registerListener(this, accelerometer, SensorManager.SENSOR_DELAY_GAME);
        if (gyroscope != null) manager.registerListener(this, gyroscope, SensorManager.SENSOR_DELAY_GAME);
    }

    synchronized void stop() {
        if (!running) return;
        running = false;
        manager.unregisterListener(this);
    }

    synchronized List<Sample> snapshot() {
        return new ArrayList<>(samples);
    }

    @Override
    public synchronized void onSensorChanged(SensorEvent event) {
        if (!running) return;
        long ts = event.timestamp;
        if (startTimestampNs < 0) startTimestampNs = ts;
        long elapsedMs = Math.max(0L, (ts - startTimestampNs) / 1_000_000L);

        if (rateWindowStartNs == 0L) rateWindowStartNs = ts;
        rateWindowSamples++;
        long dtNs = ts - rateWindowStartNs;
        if (dtNs >= 1_000_000_000L) {
            currentRateHz = (float) (rateWindowSamples * 1e9 / dtNs);
            rateWindowStartNs = ts;
            rateWindowSamples = 0;
        }

        String type;
        if (event.sensor.getType() == Sensor.TYPE_ACCELEROMETER) {
            type = "ACC";
            accCount++;
        } else if (event.sensor.getType() == Sensor.TYPE_GYROSCOPE) {
            type = "GYRO";
            gyroCount++;
        } else {
            return;
        }

        if (samples.size() < MAX_BUFFERED_SAMPLES) {
            samples.add(new Sample(ts, elapsedMs, type, event.values[0], event.values[1], event.values[2]));
        } else {
            droppedCount++;
        }
    }

    @Override
    public void onAccuracyChanged(Sensor sensor, int accuracy) { }
}
