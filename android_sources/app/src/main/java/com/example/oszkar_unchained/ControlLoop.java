package com.example.oszkar_unchained;

import android.graphics.Canvas;
import android.view.SurfaceHolder;

public class ControlLoop extends Thread {
    public static final double MAX_UPS = 100.0;
    private static final double UPS_PERIOD = 1E+3/MAX_UPS;
    private boolean isRunning = false;
    private double averageUPS;
    private double averageFPS;

    private SurfaceHolder surfaceHolder;
    private ControlSurface controlSurface;

    public ControlLoop(ControlSurface controlSurface, SurfaceHolder surfaceHolder) {
        this.controlSurface = controlSurface;
        this.surfaceHolder = surfaceHolder;
    }


    public void startLoop() {
        isRunning = true;
        start();
    }

    public double getAverageUPS() {
        return averageUPS;
    }

    public double getAverageFPS() {
        return averageFPS;
    }

    @Override
    public void run() {
        super.run();

        // Declare time and cycle count variables
        int updateCount = 0;
        int frameCount = 0;
        int bluetoothMessageCount = 0;

        long startTime;
        long elapsedTime;
        long sleepTime;

        // Game loop
        Canvas canvas = null;
        startTime = System.currentTimeMillis();
        while(isRunning) {

            // Try to update and render game
            try {
                canvas = surfaceHolder.lockCanvas();
                synchronized (surfaceHolder) {
                    controlSurface.update();
                    updateCount++;

                    controlSurface.draw(canvas);

                    // send the actual data to the device via Bluetooth:
                    bluetoothMessageCount++;
                    if(bluetoothMessageCount > 3) {
                        controlSurface.sendOutBluetoothCommand();
                        bluetoothMessageCount = 0;
                    }

                }
            } catch (IllegalArgumentException e) {
                e.printStackTrace();
            } finally {
                if(canvas != null) {
                    try {
                        surfaceHolder.unlockCanvasAndPost(canvas);
                        frameCount++;
                    } catch(Exception e) {
                        e.printStackTrace();
                    }
                }
            }

            // Pause game loop to not exceed target UPS
            elapsedTime = System.currentTimeMillis() - startTime;
            sleepTime = (long) (updateCount*UPS_PERIOD - elapsedTime);
            if(sleepTime > 0) {
                try {
                    sleep(sleepTime);
                } catch (InterruptedException e) {
                    e.printStackTrace();
                }
            }

            // Skip frames to keep up with target UPS
            while(sleepTime < 0 && updateCount < MAX_UPS-1) {
                controlSurface.update();
                updateCount++;
                elapsedTime = System.currentTimeMillis() - startTime;
                sleepTime = (long) (updateCount*UPS_PERIOD - elapsedTime);
            }

            // Calculate average UPS and FPS
            elapsedTime = System.currentTimeMillis() - startTime;
            if(elapsedTime >= 1000) {
                averageUPS = updateCount / (1E-3 * elapsedTime);
                averageFPS = frameCount / (1E-3 * elapsedTime);
                updateCount = 0;
                frameCount = 0;
                startTime = System.currentTimeMillis();
            }
        }
    }
}
