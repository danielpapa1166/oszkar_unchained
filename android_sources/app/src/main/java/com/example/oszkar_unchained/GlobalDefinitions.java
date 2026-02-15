package com.example.oszkar_unchained;

public class GlobalDefinitions {
    public static final int TEST_GLOBAL_INT    = 42;
    public static final int MAX_NUMBER_OF_DATA_SAMPLES = 1500;

    public class BT_INTRPRT_RES {
        public static final int RX_OK_NO_MORE = 0;
        public static final int RX_OK_THERE_IS_MORE = 1;
        public static final int RX_ACK = 2;
        public static final int RX_ERROR = 3;
        public static final int TX_OK = 4;
    }

    public class BT_TX_COMMAND_IDS {
        public static final int TURN_ON_LIGHT = 0;
        public static final int TURN_OFF_LIGHT = 1;

        public static final int START_BRIGHTNESS_DATA_FETHCING  = 3;
        public static final int FETCH_NEXT_SAMPLE = 4;

        public static final int SEND_CURRENT_DATE = 5;

        public static final int SEND_JOYSTICK_POSITION = 6;
    }

    public static class BT_HEADER {
        // --- getting the number of light data samples ---
        public static final byte LIGHT_DATA_NUMBER_RESPONSE_HEADER[] = "nl".getBytes();
        public static final int LIGHT_DATA_NUMBER_RESPONSE_LEN = 6; // bytes
        public static final int LIGHT_DATA_NUMBER_RESPONSE_ID = 1;

        // --- getting a light sample ---
        public static final byte LIGHT_DATA_SAMPLE_RESPONSE_HEADER[] = "sl".getBytes();
        public static final int LIGHT_DATA_SAMPLE_RESPONSE_LEN = 15; // bytes
        public static final int LIGHT_DATA_SAMPLE_RESPONSE_ID = 2;

        // --- ACK ---
        public static final byte ACK_RESPONSE_HEADER[] = "ack\r\n".getBytes();
        public static final int ACK_RESPONSE_LEN = 5; // bytes
        public static final int ACK_RESPONSE_ID = 3;

        // --- ERROR ---
        public static final byte ERROR_RESPONSE_HEADER[] = "serr\r\n".getBytes();
        public static final int ERROR_RESPONSE_LEN = 6; // bytes
        public static final int ERROR_RESPONSE_ID = 4;


        // --- encoder data ---
        public static final byte ENCODER_DATA_RESPONSE_HEADER[] = "OE".getBytes();
        public static final int ENCODER_DATA_RESPONSE_LEN = 12; // bytes
        public static final int ENCODER_DATA_RESPONSE_ID = 5;

        // --- odometer data ---
        public static final byte ODO_DATA_RESPONSE_HEADER[] = "OP".getBytes();
        public static final int ODO_DATA_RESPONSE_LEN = 16; // bytes
        public static final int ODO_DATA_RESPONSE_ID = 6;

        // --- general status data ---
        public static final int GENERAL_DATA_PAYLOAD_NUM_OF_VALUES = 10;    // in floats
        public static final byte GENERAL_DATA_RESPONSE_HEADER[] = "OS".getBytes();
        public static final int GENERAL_DATA_RESPONSE_LEN = (4 * GENERAL_DATA_PAYLOAD_NUM_OF_VALUES) + 4; // bytes
        public static final int GENERAL_DATA_RESPONSE_ID = 7;


        public static final int UNKNOWN = -1;
        public static final int SHAKY = -2;

    }

    public static class BT_FOOTER {
        public static final byte FOOTER[] = "\r\n".getBytes();
    }




    public static class VIEWMODEL_MESSAGE_TYPE {
        public static final int BLUETOOTH_CONNECTION_REQUEST = 10;
        public static final int BLUETOOTH_DISCONNECTION_REQUEST = 11;
        public static final int BLUETOOTH_CONNECTION_SUCCEED = 12;
        public static final int BLUETOOTH_CONNECTION_FAILED = 13;

        public static final int BLUETOOTH_RX_PROTOCOL_ERROR = 14;
        public static final int BLUETOOTH_RX_UNDEFINED = 15;

        public static final int BLUETOOTH_RX_TEST_MESSAGE_RECEIVED = 16;


        // data fetching message types:
        public static final int BLUETOOTH_DATA_FETCH_START = 20;
        public static final int BLUETOOTH_DATA_FETCH_NUM_OF_SAMPLES_RECEIVED = 21;
        public static final int BLUETOOTH_DATA_FETCH_NEW_SAMPLES_RECEIVED = 22;
        public static final int BLUETOOTH_DATA_FETCH_END = 23;

    }


    /*public BT_COMM_HEADER_TYPE GET_LIGHT_DATA_NUMBER = new BT_COMM_HEADER_TYPE(
            "ln".getBytes(),
            BT_HEADER_IDS.GET_LIGHT_DATA_NUMBER_RESPONSE_ID
    );

    public BT_COMM_HEADER_TYPE GET_LIGHT_DATA_SAMPLE = new BT_COMM_HEADER_TYPE(
            "ln".getBytes(),
            BT_HEADER_IDS.GET_LIGHT_DATA_SAMPLE_RESPONSE_ID
    );


    public class BT_COMM_HEADER_TYPE {
        public BT_COMM_HEADER_TYPE (byte bytes[], int id) {
            this.HEADER_BYTES = bytes;
            this.HEADER_ID = id;
        }
        public byte HEADER_BYTES[];
        public int HEADER_ID;
    }*/





}
