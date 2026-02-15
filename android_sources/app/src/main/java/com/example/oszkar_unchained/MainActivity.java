package com.example.oszkar_unchained;

import androidx.activity.result.ActivityResultLauncher;
import androidx.activity.result.contract.ActivityResultContracts;
import androidx.annotation.RequiresApi;
import androidx.appcompat.app.AppCompatActivity;

import android.Manifest;
import android.bluetooth.BluetoothManager;
import android.os.Build;
import android.os.Bundle;
import android.os.Looper;
import android.view.SurfaceView;

public class MainActivity extends AppCompatActivity {
    private ControlSurface controlSurface;
    private SurfaceView surfaceView;
    private BluetoothThreadMessageHandler bluetoothThreadMessageHandler;

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);        
        
        bluetoothThreadMessageHandler = new BluetoothThreadMessageHandler(
                Looper.getMainLooper(),
                getSystemService(BluetoothManager.class),
                this
        );
        setContentView(new ControlSurface(this, bluetoothThreadMessageHandler));


        // check for bluetooth permission:
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) {
            this.request_for_bluetooth_permission();
        }
        else {
            int breakpoint = 0;
        }




        //boolean isConnected = bluetoothThreadMessageHandler.connectBluetooth();


        controlSurface = new ControlSurface(this, bluetoothThreadMessageHandler);

    }


    @RequiresApi(api = Build.VERSION_CODES.S)
    private void request_for_bluetooth_permission() {
        // this can only be called here:
        ActivityResultLauncher<String[]> bluetooth_connection_request =
                registerForActivityResult(new ActivityResultContracts
                                .RequestMultiplePermissions(), result -> {
                            Boolean bt_conn_perm_granted = result.getOrDefault(
                                    android.Manifest.permission.BLUETOOTH_CONNECT, false);

                        }
                );

        // request for bluetooth permission:
        bluetooth_connection_request.launch(new String[]{
                Manifest.permission.BLUETOOTH_CONNECT
        });
    }
}