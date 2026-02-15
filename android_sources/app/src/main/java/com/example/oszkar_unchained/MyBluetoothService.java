package com.example.oszkar_unchained;

import android.annotation.SuppressLint;
import android.bluetooth.BluetoothAdapter;
import android.bluetooth.BluetoothDevice;
import android.bluetooth.BluetoothManager;
import android.bluetooth.BluetoothSocket;
import android.os.Bundle;
import android.os.Handler;
import android.os.Message;
import android.util.Log;

import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.util.Set;
import java.util.UUID;

public class MyBluetoothService {
    private final static String TAG = "ASD";
    private final static String WATERING_SYSTEM_BLUETOOTH_NAME = "HC-05";
    private final static UUID KNOWN_SPP_UUID = UUID.fromString("00001101-0000-1000-8000-00805F9B34FB");
    private BluetoothAdapter bluetoothAdapter;
    private ConnectedThread connectedThread = null;

    private boolean btConnected = false; // flag to indicate bluetooth connection

    private Handler handler;
    private BluetoothManager mmBluetoothManager;

    private boolean ignore_rx_messages = false; // flag to suspend receiving during trigger resend

    public class MessageConstants {
        public static final int MESSAGE_TEST = -5;
        public static final int MESSAGE_READ = 0;
        public static final int MESSAGE_WRITE = 1;
        public static final int MESSAGE_TOAST = 2;
        public static final int MESSAGE_ERR1 = 3;
    }


    @SuppressLint("MissingPermission")
    public MyBluetoothService (Handler f_handler, BluetoothManager bluetoothManager) {
        handler = f_handler;
        mmBluetoothManager = bluetoothManager;


        bluetoothAdapter = mmBluetoothManager.getAdapter();

        // check whether the device has bluetooth module
        if(bluetoothAdapter == null) {
            // no bluetooth support error
            Message er_msg = handler.obtainMessage(
                    MessageConstants.MESSAGE_ERR1
            );
            er_msg.sendToTarget();
            return;
        }

        // check whether bluetooth is enabled
        // todo request to turn on
        if(!bluetoothAdapter.isEnabled()) {
            // bluetooth is disabled
            Message er_msg = handler.obtainMessage(
                    MessageConstants.MESSAGE_ERR1
            );
            er_msg.sendToTarget();
            return;
        }
    }



    @SuppressLint("MissingPermission")
    public void connect() { // this function will be executed on button click

        if(!bluetoothAdapter.isEnabled()) {
            // bluetooth is off
            Message er_msg = handler.obtainMessage(
                    MessageConstants.MESSAGE_ERR1,
                    "Turn on bluetooth"
            );
            er_msg.sendToTarget();
            return;
        }


        BluetoothDevice watering_system_bluetooth_device = null;
        @SuppressLint("MissingPermission") Set<BluetoothDevice> paired_devices
                = bluetoothAdapter.getBondedDevices();

        if(paired_devices.size() > 0) {
            for(BluetoothDevice dev : paired_devices) {
                if(dev.getName().equals(WATERING_SYSTEM_BLUETOOTH_NAME)) {
                    watering_system_bluetooth_device = dev;
                    break;
                }
            }
        }

        // todo: search for the device if cannot find in the paired devices

        // init bluetooth socket:
        BluetoothSocket tmpSocket = null;
        try {
            tmpSocket = watering_system_bluetooth_device
                    .createRfcommSocketToServiceRecord(KNOWN_SPP_UUID);
        }
        catch (IOException e) {
            // handle expection
            Message er_msg = handler.obtainMessage(
                    MessageConstants.MESSAGE_ERR1,
                    "socket_error"
            );
            er_msg.sendToTarget();
            return;
        }

        connectedThread = new ConnectedThread(tmpSocket);
        btConnected = true;
    }

    public void start() {
        if(connectedThread != null) {
            connectedThread.start();
        }
    }


    public void write(byte[] bytes) {
        if(connectedThread != null) {
            connectedThread.write(bytes);
        }
    }

    private class ConnectedThread extends Thread {
        private final BluetoothSocket mmSocket;
        private final InputStream mmInStream;
        private final OutputStream mmOutStream;
        private byte[] mmBuffer;

        @SuppressLint("MissingPermission")
        public ConnectedThread(BluetoothSocket socket) {
            mmSocket = socket;

            try {
                mmSocket.connect();
            }
            catch (IOException e) {
                // assign null to the final fields:
                mmInStream = null;
                mmOutStream = null;
                return;
            }


            InputStream tmpIn = null;
            OutputStream tmpOut = null;

            // set input stream temporary variable:
            try {
                tmpIn = socket.getInputStream();
            }
            catch (IOException e) {
                Log.e(TAG, "input stream error", e);
            }

            // set output stream temporary variable:
            try {
                tmpOut = socket.getOutputStream();
            }
            catch (IOException e) {
                Log.e(TAG, "output stream error", e);
            }

            mmInStream = tmpIn;
            mmOutStream = tmpOut;

        }

        public void run() {
            mmBuffer = new byte[1024];
            int numBytes;

            // keep listen to incoming bytes:
            while (true) {
                // read from input stream:
                try {
                    numBytes = mmInStream.read(mmBuffer);
                }
                catch (IOException e) {
                    Log.d(TAG, "input stream was disconnected");
                    break;
                }

                if((numBytes > 0)
                        && (!ignore_rx_messages) // ignore Rx messages upon command resend
                ) {
                    // send the received data to tha UI activity:
                    Message readMsg = handler.obtainMessage(
                            MessageConstants.MESSAGE_READ,
                            numBytes,
                            -1,
                            mmBuffer
                    );
                    readMsg.sendToTarget();
                }



            }
        }

        public void write(byte[] bytes) {
            try {
                mmOutStream.write(bytes);

                Message writtenMsg = handler.obtainMessage(
                        MessageConstants.MESSAGE_WRITE,
                        bytes.length,
                        -1,
                        mmBuffer
                );
                writtenMsg.sendToTarget();
            }
            catch (IOException e) {
                Log.e(TAG, "Error occurred when sending data", e);

                // Send a failure message back to the activity.
                Message writeErrorMsg =
                        handler.obtainMessage(MessageConstants.MESSAGE_TOAST);

                Bundle bundle = new Bundle();
                bundle.putString("toast",
                        "Couldn't send data to the other device");
                writeErrorMsg.setData(bundle);
                handler.sendMessage(writeErrorMsg);
            }
        }


        public void cancel() {
            try {
                mmSocket.close();
            }
            catch (IOException e) {
                Log.e(TAG, "Could not close the connect socket", e);
            }
        }

    }


    public boolean isBtConnected() {
        return btConnected;
    }

    public void suspend_receiving() {
        ignore_rx_messages = true;
    }

    public void restart_receiving() {
        ignore_rx_messages = false;
    }

}
