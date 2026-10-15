/*
 * Copyright (c) 2024 Phil Malone
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */

package org.firstinspires.ftc.teamcode.Auto;

import android.graphics.Canvas;
import android.graphics.Color;

import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.firstinspires.ftc.vision.opencv.Circle;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;
import org.firstinspires.ftc.vision.opencv.ColorRange;
import org.firstinspires.ftc.vision.opencv.ImageRegion;
import org.opencv.core.Mat;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/** FTC circle-sample detection with a synchronized, timestamped result for autonomous driving. */
public final class WebcamBallProcessor implements VisionProcessor, AutoCloseable {
    public static final class DetectionFrame {
        public final long captureTimeNanos, completedTimeNanos;
        public final List<BallSearchController.Target> targets;
        public final boolean ready;
        public final String message;

        DetectionFrame(long captureTime, List<BallSearchController.Target> targets, boolean ready, String message) {
            captureTimeNanos = captureTime;
            completedTimeNanos = System.nanoTime();
            this.targets = Collections.unmodifiableList(new ArrayList<>(targets));
            this.ready = ready;
            this.message = message;
        }
    }

    private final ColorBlobLocatorProcessor colorLocator;
    private volatile DetectionFrame latestFrame;
    private int width, height;
    private boolean closed;

    public WebcamBallProcessor(ColorRange colorRange) {
        // Exact detector settings from the supplied FTC 12.0 circle example.
        colorLocator = new ColorBlobLocatorProcessor.Builder()
                .setTargetColorRange(colorRange)
                .setContourMode(ColorBlobLocatorProcessor.ContourMode.EXTERNAL_ONLY)
                .setRoi(ImageRegion.asUnityCenterCoordinates(-0.75, 0.75, 0.75, -0.75))
                .setDrawContours(true)
                .setBoxFitColor(0)
                .setCircleFitColor(Color.rgb(255, 255, 0))
                .setBlurSize(5)
                .setDilateSize(15)
                .setErodeSize(15)
                .setMorphOperationType(ColorBlobLocatorProcessor.MorphOperationType.CLOSING)
                .build();
    }

    @Override public synchronized void init(int width, int height, CameraCalibration calibration) {
        this.width = width;
        this.height = height;
        colorLocator.init(width, height, calibration);
    }

    @Override public synchronized Object processFrame(Mat image, long captureTimeNanos) {
        if (closed) return null;
        List<BallSearchController.Target> targets = new ArrayList<>();
        Object drawContext = null;
        try {
            drawContext = colorLocator.processFrame(image, captureTimeNanos);
            List<ColorBlobLocatorProcessor.Blob> blobs = new ArrayList<>(colorLocator.getBlobs());
            ColorBlobLocatorProcessor.Util.filterByCriteria(
                    ColorBlobLocatorProcessor.BlobCriteria.BY_CONTOUR_AREA, 50, 20000, blobs);
            ColorBlobLocatorProcessor.Util.filterByCriteria(
                    ColorBlobLocatorProcessor.BlobCriteria.BY_CIRCULARITY, 0.6, 1, blobs);
            for (ColorBlobLocatorProcessor.Blob blob : blobs) {
                Circle circle = blob.getCircle();
                BallSearchController.Target target = targetFromCircle(circle.getX(), circle.getY(),
                        circle.getRadius(), blob.getContourArea(), width, height);
                if (target != null) targets.add(target);
            }
            // Fresh frames without balls are healthy: they allow the search to run.
            latestFrame = new DetectionFrame(captureTimeNanos, targets, true, "Webcam frame processed");
        } catch (RuntimeException failure) {
            latestFrame = new DetectionFrame(captureTimeNanos, targets, false,
                    "Webcam processing failed: " + failure.getClass().getSimpleName());
        }
        return drawContext;
    }

    public static BallSearchController.Target targetFromCircle(double x, double y, double radius,
            double area, int width, int height) {
        // Exact măsurătorile din exemplul FTC: pixeli, fără diametru real sau distanță.
        BallSearchController.Target target = new BallSearchController.Target("ball", x, y, radius, area, width, height);
        return target.isUsable() ? target : null;
    }

    public DetectionFrame getLatestFrame() { return latestFrame; }

    @Override public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight,
            float scaleBmpPxToCanvasPx, float scaleCanvasDensity, Object userContext) {
        if (userContext != null) colorLocator.onDrawFrame(canvas, onscreenWidth, onscreenHeight,
                scaleBmpPxToCanvasPx, scaleCanvasDensity, userContext);
    }

    @Override public synchronized void close() {
        closed = true;
    }
}
