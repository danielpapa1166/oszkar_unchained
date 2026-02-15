package com.example.oszkar_unchained;

import android.app.Activity;
import android.bluetooth.BluetoothManager;
import android.os.CountDownTimer;
import android.os.Handler;
import android.os.Looper;
import android.os.Message;
import android.provider.Settings;
import android.widget.TextView;
import android.widget.Toast;

import androidx.annotation.NonNull;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.Calendar;

public class BluetoothThreadMessageHandler extends Handler {

    private boolean bt_resend_triggered = false;
    private boolean bt_command_sent = false;
    private byte bt_tx_last_command_buffer[] = new byte[24];
    private int bt_tx_last_command_len = 0;
    private int data_fetching_exp_num_of_samples = 0;
    private int data_fetching_sample_counter = 0;

    public int bt_rx_last_encoder_data_A = 0; // todo: find proper place to define
    public int bt_rx_last_encoder_data_B = 0; // todo: find proper place to define

    public float bt_rx_last_x_pos = 0;              // general data #0  x position in meters
    public float bt_rx_last_y_pos = 0;              // general data #1  y position in meters
    public float bt_rx_last_ori = 0;                // general data #2  orientation in degrees
    public float bt_rx_oszkar_velocity = 0;         // general data #3  velocity in m/s
    public float bt_rx_duty_A = 0;                  // general data #4  duty of motor A
    public float bt_rx_duty_B = 0;                  // general data #5  duty of motor B
    public float bt_rx_speed_setpoint_A = 0;        // general data #6  speed control set point A motor
    public float bt_rx_speed_setpoint_B = 0;        // general data #7  speed control set point B motor
    public float bt_rx_odo_elapsed_time = 0;        // general data #8  elapsed time between odometry update cycles
    public float bt_rx_battery_voltage = 0;         // general data #9  voltage of the motor power supply




    private BluetoothMessageInterpreter bluetoothMessageInterpreter;

    private MyBluetoothService myBluetoothService;
    private Activity activity;
    private TextView m_txt_view;

    public BluetoothThreadMessageHandler(Looper looper,
                     BluetoothManager bluetoothManager,
                     //LineChart lineChart,
                     Activity f_activity/*,
                     TextView f_textView*/) {

        super(looper);
        this.bluetoothMessageInterpreter = new BluetoothMessageInterpreter();

        this.myBluetoothService = new MyBluetoothService(this, bluetoothManager);

        this.activity = f_activity;
        //this.m_txt_view = f_textView;

        //dataPlotter = new DataPlotter(lineChart);

    }

    public boolean connectBluetooth() {
        // check if the bluetooth is already connected:
        if(!this.myBluetoothService.isBtConnected()) { // if not connected:
            // connect to bluetooth device:
            this.myBluetoothService.connect();

            // if succeed:
            if(this.myBluetoothService.isBtConnected()) {
                // start rx thread:
                this.myBluetoothService.start();

            }
            else {

            }
        }
        else {
            // disconnect here:
            // todo implement method
        }
        return this.myBluetoothService.isBtConnected();
    }


    @Override
    public void handleMessage(@NonNull Message msg) {

        if(msg.what == MyBluetoothService.MessageConstants.MESSAGE_READ) {
            // new input message stream:
            handle_bluetooth_trx_msg(msg);
        }
        else if(msg.what == MyBluetoothService.MessageConstants.MESSAGE_WRITE) {
            // send succeeded:

        }
        else if(msg.what == MyBluetoothService.MessageConstants.MESSAGE_ERR1) {
            // error, probably init error
            Toast t = Toast.makeText(activity.getApplicationContext(),
                    "Bluetooth thread error",
                    Toast.LENGTH_SHORT);
            t.show();
        }
        else {
            // other cases
            // todo handle
        }
    }


    public void send_command(int message_id, float datX, float datY, byte config_byte) {
        /*if(!bt_command_sent) {
            bt_command_sent = true;
        }
        else {
            return; // do not send anything until a response is received
        }*/


        if(message_id == GlobalDefinitions.BT_TX_COMMAND_IDS.SEND_JOYSTICK_POSITION) {

            byte msg_arr[] = "OJxxxxyyyyb\r\n".getBytes(); // "OJ" is the header, "\r\n" is the footer
            // xxxx and yyyy are representing the four bytes of X and Y-coordinate data
            // b is the config byte

            int inBitsX = Float.floatToIntBits(datX);
            int inBitsY = Float.floatToIntBits(datY);

            for(int i = 0; i < 4; i ++) {
                // fill the X-bytes:
                msg_arr[2 + i] = (byte)(inBitsX >> (i * 8));
                // fill the Y-bytes:
                msg_arr[2 + 4 + i] = (byte)(inBitsY >> (i * 8));
            }

            msg_arr[10] = config_byte;

            myBluetoothService.write(msg_arr);


        }



    }

    public void resend_last_command() {
        if(!bt_command_sent) {
            bt_command_sent = true;
        }
        else {
            return; // do not send anything until a response is received
        }

        this.myBluetoothService.write(bt_tx_last_command_buffer);
        //bt_resend_triggered = false;
    }



    private void handle_bluetooth_trx_msg(Message msg) {
        // this function handles the messages coming from the bluetooth thread
        // containing Rx or Tx information


        bt_command_sent = false; // clear flag upon an incoming message


        int res = bluetoothMessageInterpreter.interpret_message(msg);

        // based on res
        //      - get new data sample
        //      - trigger next transaction
        //      - plot data (transaction ready)
        //      - do nothing on ack
        //      - error handling

        if(res == GlobalDefinitions.BT_INTRPRT_RES.RX_OK_NO_MORE) {
            // transaction finished, get the data
            byte rx_buf[] = bluetoothMessageInterpreter.getBt_rx_prev_data_buffer();
            int len = bluetoothMessageInterpreter.getBt_rx_prev_data_buffer_length();
            int msg_type = bluetoothMessageInterpreter.getBt_rx_response_type();

            if(msg_type == GlobalDefinitions.BT_HEADER.ENCODER_DATA_RESPONSE_ID) {
                // encoder data received:
                byte rx_buf_A[] = new byte[4];
                byte rx_buf_B[] = new byte[4];

                // OEaaaabbbb\r\n

                for (int i = 0; i < 4; i++) {
                    rx_buf_A[i] = rx_buf[2 + i];
                    rx_buf_B[i] = rx_buf[2 + 4 + i];
                }

                float data_A = ByteBuffer.wrap(rx_buf_A).order(ByteOrder.LITTLE_ENDIAN).getFloat();
                float data_B = ByteBuffer.wrap(rx_buf_B).order(ByteOrder.LITTLE_ENDIAN).getFloat();

                bt_rx_last_encoder_data_A = Math.round(data_A);
                bt_rx_last_encoder_data_B = Math.round(data_B);

                int a;
                a = 0;

            }
            else if(msg_type == GlobalDefinitions.BT_HEADER.ODO_DATA_RESPONSE_ID) {
                // odometry data received:
                // "OPxxxxyyyyoooo\r\n"

                byte rx_buf_X[] = new byte[4];
                byte rx_buf_Y[] = new byte[4];
                byte rx_buf_ori[] = new byte[4];

                for (int i = 0; i < 4; i++) {
                    rx_buf_X[i] = rx_buf[2 + i];
                    rx_buf_Y[i] = rx_buf[2 + 4 + i];
                    rx_buf_ori[i] = rx_buf[2 + 4 + 4 + i];
                }

                bt_rx_last_x_pos = ByteBuffer.wrap(rx_buf_X).order(ByteOrder.LITTLE_ENDIAN).getFloat();
                bt_rx_last_y_pos = ByteBuffer.wrap(rx_buf_Y).order(ByteOrder.LITTLE_ENDIAN).getFloat();
                bt_rx_last_ori = ByteBuffer.wrap(rx_buf_ori).order(ByteOrder.LITTLE_ENDIAN).getFloat();
            }
            else if(msg_type == GlobalDefinitions.BT_HEADER.GENERAL_DATA_RESPONSE_ID) {
                // general data received:
                // status protocol:
                //		"OS"		header			0:1
                // 		"F0"		float 0			2:5
                // 		"F1"		float 1			6:10
                // 		...			...
                // 		"Fn"		float 			(2+n*4) : (2 + (n + 1) *4)		n = BT_INTRPRT_GENERAL_STATUS_PAYLOAD_SIZE
                // 		\r\n"		footer

                float rx_float_array[] = new float[GlobalDefinitions.BT_HEADER.GENERAL_DATA_PAYLOAD_NUM_OF_VALUES];
                byte rx_temp_buf[] = new byte[4];

                for (int i = 0; i < GlobalDefinitions.BT_HEADER.GENERAL_DATA_PAYLOAD_NUM_OF_VALUES; i ++) {

                    // loop to copy the bytes:
                    for (int j = (2 + (i * 4)), k = 0;
                         j < (2 + (i * 4) + 4);
                         j++, k ++) {
                        rx_temp_buf[k] = rx_buf[j];
                    }
                    // convert bytes:
                    rx_float_array[i] = ByteBuffer.wrap(rx_temp_buf).order(ByteOrder.LITTLE_ENDIAN).getFloat();
                }

                // set received data:
                bt_rx_last_x_pos            = rx_float_array[0];
                bt_rx_last_y_pos            = rx_float_array[1];
                bt_rx_last_ori              = rx_float_array[2];
                bt_rx_oszkar_velocity       = rx_float_array[3];
                bt_rx_duty_A                = rx_float_array[4];
                bt_rx_duty_B                = rx_float_array[5];
                bt_rx_speed_setpoint_A      = rx_float_array[6];
                bt_rx_speed_setpoint_B      = rx_float_array[7];
                bt_rx_odo_elapsed_time      = rx_float_array[8];
                bt_rx_battery_voltage       = rx_float_array[9];

            }
            else {
                // undefined response type:
                Message message = new Message();
                message.what = GlobalDefinitions.VIEWMODEL_MESSAGE_TYPE.BLUETOOTH_RX_UNDEFINED;

            }
            return;

        }
        else if(res == GlobalDefinitions.BT_INTRPRT_RES.RX_OK_THERE_IS_MORE) {
            // transaction is ongoing
            // just a fragment of a single bluetooth package is received
            // do nothing, wait for the rest
            return;
        }
        else if (res == GlobalDefinitions.BT_INTRPRT_RES.RX_ACK) {
            // ACK received, do nothing
            return;
        }
        else if (res == GlobalDefinitions.BT_INTRPRT_RES.RX_ERROR) {
            // error, try to resend the message:
            /*byte rx_buf[] = bluetoothMessageInterpreter.getBt_rx_prev_data_buffer();
            int len = bluetoothMessageInterpreter.getBt_rx_prev_data_buffer_length();
            int msg_type = bluetoothMessageInterpreter.getBt_rx_response_type();

            if(len > 5) {
                this.myBluetoothService.suspend_receiving();
                // delay
                new CountDownTimer(100, 1) {
                    @Override
                    public void onTick(long millisUntilFinished) {
                        // ...
                        return ;
                    }

                    public void onFinish () {
                        resend_last_command();
                        myBluetoothService.restart_receiving();
                    }
                }.start();



            }*/

            return;
        }
        else if (res == GlobalDefinitions.BT_INTRPRT_RES.TX_OK){
            // data sent out successfully, do nothing

        }
        else {
            // should not get here
            return;
        }
    }
}
