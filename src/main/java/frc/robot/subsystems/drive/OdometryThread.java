// Copyright (c) FRC 1076 PiHi Samurai
// You may use, distribute, and modify this software under the terms of
// the license found in the root directory of this project

// The contents of this file are based off those of
// team 6328 Mechanical Advantage's Spark Swerve Template

package frc.robot.subsystems.drive;

import static frc.robot.subsystems.drive.DriveConstants.kOdometryUpdateFrequency;

import java.util.ArrayList;
import java.util.Collection;
import java.util.concurrent.ConcurrentLinkedQueue;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

import edu.wpi.first.wpilibj.Notifier;
import edu.wpi.first.wpilibj.RobotController;

/** A high-frequency odometry thread designed to work with Spark MAX motor controllers.
 *  This is a singleton class; only one instance exists at any given time. */
public class OdometryThread {
    // SHARED RESOURCES
    private final ArrayList<DoubleSupplier> signals = new ArrayList<>();
    private final ArrayList<BooleanSupplier> errorSignals = new ArrayList<>();
    private final ArrayList<ConcurrentLinkedQueue<Double>> signalQueues = new ArrayList<>();
    private final ArrayList<ConcurrentLinkedQueue<Long>> timestampQueues = new ArrayList<>();
    private final Object signalLock = new Object();

    private static OdometryThread instance = null;

    private final Notifier notifier = new Notifier(this::run);
    private boolean started = false;

    // ODOMETRY THREAD ONLY
    private final AtomicInteger samplesSinceLastPoll = new AtomicInteger(0);

    // MAIN THREAD ONLY
    public int sampleCount = 0;

    private OdometryThread() {
        notifier.setName("OdometryThread");
    }

    public static synchronized OdometryThread getInstance() {
        if (instance == null) {
            instance = new OdometryThread();
        }
        return instance;
    }

    public void start() {
        if (!started) {
            notifier.startPeriodic(1.0 / kOdometryUpdateFrequency);
            started = true;
        }
    }

    /** Registers a signal from the main thread */
    public ConcurrentLinkedQueue<Double> registerSignal(DoubleSupplier signal) {
        ConcurrentLinkedQueue<Double> queue = new ConcurrentLinkedQueue<>();
        synchronized (signalLock) {
            signals.add(signal);
            signalQueues.add(queue);
        }
        return queue;
    }

    /** Registers an error signal from the main thread. If any error signal is true,
     *  no odometry is recorded for any device during that odometry cycle */
    public void registerErrorSignal(BooleanSupplier errorSignal) {
        synchronized (signalLock) {
            errorSignals.add(errorSignal);
        }
    }

    /** Makes a timestamp queue. Timestamps are recorded in microseconds */
    public ConcurrentLinkedQueue<Long> makeTimestampQueue() {
        ConcurrentLinkedQueue<Long> queue = new ConcurrentLinkedQueue<>();
        synchronized (signalLock) {
            timestampQueues.add(queue);
        }
        return queue;
    }

    /** Runs in the odometry thread, records the latest value of every signal */
    private void run() {
        long timestamp = RobotController.getFPGATime();

        synchronized (signalLock) {
            for (BooleanSupplier errorSignal : errorSignals) {
                if (errorSignal.getAsBoolean()) {
                    return;
                }
            }
            for (int i = 0; i < signals.size(); i++) {
                signalQueues.get(i).offer(signals.get(i).getAsDouble());
            }
            for (ConcurrentLinkedQueue<Long> queue : timestampQueues) {
                queue.offer(timestamp);
            }
        }
        // All queues are guaranteed to have at least samplesSinceLastPoll elements, all correctly ordered
        samplesSinceLastPoll.incrementAndGet();
    }

    /** Must be called ONCE per main loop cycle, before any IO layer drains its queues */
    public void poll() {
        sampleCount = samplesSinceLastPoll.getAndSet(0);
    }

    /** Reads up to n elements from a queue into a collection without blocking */
    public static <T> void safeDrain(ConcurrentLinkedQueue<T> source, Collection<T> dest, int n) {
        for (int i = 0; i < n; i++) {
            T value = source.poll();
            if (value == null) {
                return;
            }
            dest.add(value);
        }
    }
}
