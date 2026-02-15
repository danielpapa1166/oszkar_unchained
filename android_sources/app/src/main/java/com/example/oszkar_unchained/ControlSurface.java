package com.example.oszkar_unchained;

import android.annotation.SuppressLint;
import android.app.Activity;
import android.bluetooth.BluetoothManager;
import android.content.Context;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.Rect;
import android.graphics.Typeface;
import android.os.Looper;
import android.view.MotionEvent;
import android.view.SurfaceHolder;
import android.view.SurfaceView;

import androidx.core.content.ContextCompat;
import androidx.core.content.res.ResourcesCompat;

import java.text.DecimalFormat;

public class ControlSurface extends SurfaceView implements SurfaceHolder.Callback{
    private final Context context;
    private Joystick joystick;
    private ControlLoop controlLoop;
    private final CanvasButton canvasBluetoothConnectionButton; // this button connects to the bluetooth
    private final CanvasButton canvasBluetoothSendingButton; // this button starts and suspends bluetooth sending

    private CanvasButton configBitButtonArray[] = new CanvasButton[8];
    private byte configBitButtonArrayData = 0;

    private boolean bluetoothIsConnected = false;
    private boolean bluetoothSensingSuspended = true;

    private boolean blinkFlag = false;

    private final BluetoothThreadMessageHandler bluetoothThreadMessageHandler;

    public ControlSurface(Context context, BluetoothThreadMessageHandler bluetoothThreadMessageHandler) {
        super(context);

        // get surface holder and add callback
        SurfaceHolder surfaceHolder = getHolder();// surfaceView.getHolder();  //
        surfaceHolder.addCallback(this);

        this.context = context;
        controlLoop = new ControlLoop(this, surfaceHolder);

        joystick = new Joystick(550, 2000, 140, 80);
        this.bluetoothThreadMessageHandler = bluetoothThreadMessageHandler;
        setFocusable(true);



        canvasBluetoothConnectionButton = new CanvasButton(550, 900, 100, 200);
        canvasBluetoothConnectionButton.setButtonColor(Color.GREEN); // init with disconnected color

        canvasBluetoothSendingButton = new CanvasButton(550, 1100, 100, 200);
        canvasBluetoothSendingButton.setButtonColor(Color.GREEN); // init with stopped color


        // config bit buttons:
        for(int idx = 0; idx < 8; idx++) {
            int xpos = 960 - (idx * 120); // center x pos: 120, 240, 360, ... 960
            int ypos = 1400;
            configBitButtonArray[idx] = new CanvasButton(xpos, ypos, 100, 100);
            configBitButtonArray[idx].setButtonColor(Color.RED);
        }

    }



    @Override
    public boolean onTouchEvent(MotionEvent event) {

        double touchPosX = (double)event.getX();
        double touchPosY = (double)event.getY();

        //CanvasButton canvasButton1 = new CanvasButton((int) touchPosX, (int)touchPosY);


        switch (event.getAction()) {
            case MotionEvent.ACTION_DOWN:
                if(joystick.isPressed( (double) event.getX(), (double) event.getY() )) {
                    joystick.setIsPressed(true);
                }
                else if (canvasBluetoothConnectionButton.isPressed(touchPosX, touchPosY)) {
                    // connection button pressed
                    if(!bluetoothIsConnected) {
                        bluetoothIsConnected = bluetoothThreadMessageHandler.connectBluetooth();
                        if(bluetoothIsConnected) {
                            canvasBluetoothConnectionButton.setButtonColor(Color.GRAY);
                        }
                    }
                    else {
                        // disconnect here...

                    }

                }
                else if (canvasBluetoothSendingButton.isPressed(touchPosX, touchPosY)) {
                    // sending button pressed
                    if(bluetoothSensingSuspended) {
                        // not sending:
                        bluetoothSensingSuspended = false;
                        canvasBluetoothSendingButton.setButtonColor(Color.RED); // "stop" color set
                    }
                    else {
                        // sending ongoing:
                        bluetoothSensingSuspended = true;
                        canvasBluetoothSendingButton.setButtonColor(Color.GREEN); // "start" color set
                    }
                }
                else if(isConfigButtonPressed(configBitButtonArray, touchPosX, touchPosY)) {
                    int btn_id = findPressedConfigButtonId(configBitButtonArray, touchPosX, touchPosY);
                    if(btn_id < 0 || btn_id > 7) {
                        // return, break, etc... tbd...
                    }
                    else {
                        if(((configBitButtonArrayData >> btn_id) & 0x01) == 0x01) {
                            // button was already set to high:

                            // reset flag:
                            configBitButtonArrayData &= (~( 1 << btn_id));

                            // set color to off:
                            configBitButtonArray[btn_id].setButtonColor(Color.RED);
                        }
                        else {
                            // button was off:

                            // set flag:
                            configBitButtonArrayData |= (1 << btn_id);

                            // set button color to on:
                            configBitButtonArray[btn_id].setButtonColor(Color.GREEN);

                        }
                    }
                }


                return true;
            case MotionEvent.ACTION_MOVE:
                if(joystick.getIsPressed()) {
                    joystick.setActuator((double) event.getX(), (double) event.getY());
                }
                return true;
            case MotionEvent.ACTION_UP:
                joystick.setIsPressed(false);
                joystick.resetActuator();
                return true;

        }

        return false;
    }

    @Override
    public void surfaceCreated(SurfaceHolder holder) {
        controlLoop.startLoop();
    }

    @Override
    public void surfaceChanged(SurfaceHolder holder, int format, int width, int height) {

    }

    @Override
    public void surfaceDestroyed(SurfaceHolder holder) {

    }

    @Override
    public void draw(Canvas canvas) {
        super.draw(canvas);
        // drawUPS(canvas);
        drawActuatorPosition(canvas);
        drawHeaderText(canvas);
        drawLabelTexts(canvas);
        // drawEncoderData(canvas);
        drawOdometryData(canvas);
        joystick.draw(canvas);


        drawButton(canvasBluetoothSendingButton, canvas);
        drawButton(canvasBluetoothConnectionButton, canvas);


        for(int idx = 0; idx < 8; idx++) {
            drawButton(configBitButtonArray[idx], canvas);
        }

    }


    public void drawUPS(Canvas canvas) {
        String averageUPS = Double.toString(controlLoop.getAverageUPS());
        Paint paint = new Paint();
        int color = ContextCompat.getColor(context, R.color.color1);
        paint.setColor(color);
        paint.setTextSize(50);

        canvas.drawText("UPS: " + averageUPS, 100, 200, paint);



        blinkFlag = !blinkFlag;

    }

    public void drawHeaderText(Canvas canvas) {
        Paint paint = new Paint();
        int color = ContextCompat.getColor(context, R.color.colorHead);
        paint.setColor(color);
        paint.setTextSize(100);

        Typeface typeface = ResourcesCompat.getFont(context, R.font.super_toast_font);
        paint.setTypeface(typeface);

        canvas.drawText("Oszkár unchained", 100, 150, paint);

    }

    public void drawActuatorPosition(Canvas canvas) {

        String actuatorXstring = new DecimalFormat("0.000").format(joystick.getActuatorX());
        String actuatorYstring = new DecimalFormat("0.000").format(joystick.getActuatorY());

        Paint paint = new Paint();
        int color = ContextCompat.getColor(context, R.color.color1);
        paint.setColor(color);
        paint.setTextSize(50);
        Typeface typeface = ResourcesCompat.getFont(context, R.font.consolab);
        paint.setTypeface(typeface);

        canvas.drawText("X: " + actuatorXstring, 100, 300, paint);

        canvas.drawText("Y: " + actuatorYstring, 100, 350, paint);


    }


    public void drawEncoderData(Canvas canvas) {
        int encoderDataA = bluetoothThreadMessageHandler.bt_rx_last_encoder_data_A;
        int encoderDataB = bluetoothThreadMessageHandler.bt_rx_last_encoder_data_B;

        String encoderDataStringA = Integer.toString(encoderDataA);
        String encoderDataStringB = Integer.toString(encoderDataB);

        Paint paint = new Paint();
        int color = ContextCompat.getColor(context, R.color.color2);
        paint.setColor(color);
        paint.setTextSize(50);
        Typeface typeface = ResourcesCompat.getFont(context, R.font.consolab);
        paint.setTypeface(typeface);

        canvas.drawText("Enc A: " + encoderDataStringA, 100, 400, paint);

        canvas.drawText("Enc B: " + encoderDataStringB, 100, 450, paint);

    }


    public void drawOdometryData(Canvas canvas) {

        Float x_pos = (Float)bluetoothThreadMessageHandler.bt_rx_last_x_pos;
        Float y_pos = (Float)bluetoothThreadMessageHandler.bt_rx_last_y_pos;
        Float ori = (Float)bluetoothThreadMessageHandler.bt_rx_last_ori;

        String x_pos_str = new DecimalFormat("0.000").format(x_pos);
        String y_pos_str = new DecimalFormat("0.000").format(y_pos);
        String ori_str = new DecimalFormat("0.000").format(ori);

        Paint paint = new Paint();
        int color = ContextCompat.getColor(context, R.color.color3);
        paint.setColor(color);
        paint.setTextSize(50);
        Typeface typeface = ResourcesCompat.getFont(context, R.font.consolab);
        paint.setTypeface(typeface);

        canvas.drawText("X pos: " + x_pos_str, 100, 500, paint);
        canvas.drawText("Y pos: " + y_pos_str, 100, 550, paint);
        canvas.drawText("Ori : " + ori_str, 100, 600, paint);

        // -----------

        paint.setColor(ContextCompat.getColor(context, R.color.color2));

        Float velocity = bluetoothThreadMessageHandler.bt_rx_oszkar_velocity;
        Float dt = bluetoothThreadMessageHandler.bt_rx_odo_elapsed_time;

        String velocityString = new DecimalFormat("0.000").format(velocity*1000);
        String dtString = new DecimalFormat("0.000").format(dt);

        canvas.drawText(velocityString + " mm / s", 500, 500, paint);
        canvas.drawText(dtString + " ms", 500, 550, paint);


        // -----------
        paint.setColor(Color.GREEN);

        Float setpointA = bluetoothThreadMessageHandler.bt_rx_speed_setpoint_A;
        Float setpointB = bluetoothThreadMessageHandler.bt_rx_speed_setpoint_B;

        String setpointAString = new DecimalFormat("0.000").format(setpointA);
        String setpointBString = new DecimalFormat("0.000").format(setpointB);

        canvas.drawText(setpointAString, 100, 650, paint);
        canvas.drawText(setpointBString, 100, 700, paint);


        // -----------
        paint.setColor(Color.RED);

        Float angularVelocityA = bluetoothThreadMessageHandler.bt_rx_duty_A;
        Float angularVelocityB = bluetoothThreadMessageHandler.bt_rx_duty_B;

        String angularVelocityAString = new DecimalFormat("0.000").format(angularVelocityA);
        String angularVelocityBString = new DecimalFormat("0.000").format(angularVelocityB);

        canvas.drawText(angularVelocityAString, 500, 650, paint);
        canvas.drawText(angularVelocityBString, 500, 700, paint);




    }

    public void drawLabelTexts(Canvas canvas) {

        Paint paint = new Paint();
        int color = ContextCompat.getColor(context, R.color.color3);
        paint.setColor(color);
        paint.setTextSize(50);
        Typeface typeface = ResourcesCompat.getFont(context, R.font.consolab);
        paint.setTypeface(typeface);
        paint.setColor(Color.YELLOW);

        // button labels:
        canvas.drawText("   BT conn:", 140, 910, paint);
        canvas.drawText("arm/disarm:", 140, 1110, paint);


        // --- config byte text ---

        canvas.drawText("Cfg - MSB", 50, 1300, paint);
        canvas.drawText("LSB", 950, 1300, paint);

        int config_data = Byte.toUnsignedInt(configBitButtonArrayData);
        String config_hex_string_data = Integer.toHexString(config_data);
        String res = "0x" + String.format("%1$02X", config_data);
        canvas.drawText(res, 950, 1550, paint);



    }


    public void drawButton(CanvasButton canvasButton, Canvas canvas) {

        Paint paint = new Paint();
        paint.setStrokeWidth(0);
        Rect rect = canvasButton.getRect();
        paint.setColor(canvasButton.getButtonColor());

        canvas.drawRect(
                (float)rect.left, (float)rect.top,
                (float)rect.right, (float)rect.bottom, paint);


    }


    private boolean isConfigButtonPressed(CanvasButton canvasButton[], double x_touch, double y_touch) {
        for(int idx = 0; idx < 8; idx++) {
            if(canvasButton[idx].isPressed(x_touch, y_touch)) {
                return true;
            }
        }
        return false;
    }

    private int findPressedConfigButtonId(CanvasButton canvasButton[], double x_touch, double y_touch) {
        for(int idx = 0; idx < 8; idx++) {
            if(canvasButton[idx].isPressed(x_touch, y_touch)) {
                return idx;
            }
        }
        return -1;
    }



    public void update() {
        joystick.update();
    }

    public void pause() {

    }


    public void sendOutBluetoothCommand() {
        // this function sends out the x and y position of the actuator controller

        if(this.bluetoothThreadMessageHandler == null
            || bluetoothSensingSuspended) {
            return;
        }

        this.bluetoothThreadMessageHandler.send_command(
                GlobalDefinitions.BT_TX_COMMAND_IDS.SEND_JOYSTICK_POSITION,
                (float) joystick.getActuatorX(),
                (float) joystick.getActuatorY(),
                configBitButtonArrayData
        );


    }
}
