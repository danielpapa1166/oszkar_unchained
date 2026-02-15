package com.example.oszkar_unchained;

import android.os.Message;

public class BluetoothMessageInterpreter {




    private byte bt_rx_buffer[] = new byte[1024];
    private int bt_rx_buffer_counter = 0;

    private byte bt_rx_prev_data_buffer[] = new byte[1024];
    private int bt_rx_prev_data_buffer_lenght = 0;
    private int bt_rx_response_type = GlobalDefinitions.BT_HEADER.UNKNOWN;



    private Boolean bt_rx_ongoing = false;
    int data_exp_len = 0;

    // --- constructor ---
    public BluetoothMessageInterpreter () {


    }

    // --- interpreter function called upon a new message ---
    public int interpret_message(Message msg) {

        // read - complex handling due to random package fragmentation... :(

        // get message:
        int msg_len = msg.arg1;
        byte[] msg_data = (byte[]) msg.obj;

        bt_rx_buffer_counter += (msg_len);

        System.arraycopy(
                msg_data,                           // source buffer
                0,                                  // source start index
                bt_rx_buffer,                       // target buffer
                (bt_rx_buffer_counter - msg_len),   // target start index
                msg_len                             // total number of data to copy
        );


        // check for command header:

        int rx_data_type = check_message_header(bt_rx_buffer, msg_len);

        if (rx_data_type == GlobalDefinitions.BT_HEADER.ENCODER_DATA_RESPONSE_ID) {
            // header found for number of light data
            data_exp_len = GlobalDefinitions.BT_HEADER.ENCODER_DATA_RESPONSE_LEN;
        }
        else if (rx_data_type == GlobalDefinitions.BT_HEADER.ODO_DATA_RESPONSE_ID) {
            data_exp_len = GlobalDefinitions.BT_HEADER.ODO_DATA_RESPONSE_LEN;
        }
        else if (rx_data_type == GlobalDefinitions.BT_HEADER.GENERAL_DATA_RESPONSE_ID) {
            data_exp_len = GlobalDefinitions.BT_HEADER.GENERAL_DATA_RESPONSE_LEN;
        }
        else {
            data_exp_len = 0;
            // clear buffer length
            bt_rx_buffer_counter = 0;
            return GlobalDefinitions.BT_INTRPRT_RES.RX_ERROR;
        }

        // if command header (or the already received part of is) is valid:

        if(bt_rx_buffer_counter < data_exp_len) { // still waiting for data:
            return GlobalDefinitions.BT_INTRPRT_RES.RX_OK_THERE_IS_MORE;
        }
        else {
            // validate message footer:
            byte l_message_footer[] = GlobalDefinitions.BT_FOOTER.FOOTER;
            if(bt_rx_buffer[data_exp_len - 2] == l_message_footer[0]
                    && bt_rx_buffer[data_exp_len - 1] == l_message_footer[1]) {

                // save the received response type:
                bt_rx_response_type = rx_data_type;

                // save the received buffer length:
                bt_rx_prev_data_buffer_lenght = bt_rx_buffer_counter;

                // clear buffer length
                bt_rx_buffer_counter = 0;

                // save and clear buffer:
                for(int i = 0; i < 1024; i++) {
                    bt_rx_prev_data_buffer[i] = bt_rx_buffer[i];
                    bt_rx_buffer[i] = 0;
                }

                // header and footer ok, new package completely received:
                return GlobalDefinitions.BT_INTRPRT_RES.RX_OK_NO_MORE;
            }
            else {
                // protocol error, should not get here
                int breakpoint = 0;
                bt_rx_buffer_counter = 0;
                return GlobalDefinitions.BT_INTRPRT_RES.RX_ERROR;
            }

        }




        /*if(bt_rx_buffer_counter < bt_rx_min_num_of_data) {
            // number of received data is not yet reached the minimum amount,
            // package probably fragmented
            // save the received data and wait for the rest

            // already saved before the if statement

            // indicate that just a fragment of the package arrived, and is expected more:
            return  GlobalDefinitions.BT_INTRPRT_RES.RX_OK_THERE_IS_MORE;
        }
        else {
            // save the received buffer length:
            bt_rx_prev_data_buffer_lenght = bt_rx_buffer_counter;

            // clear buffer length
            bt_rx_buffer_counter = 0;

            // save and clear buffer:
            for(int i = 0; i < 1024; i++) {
                bt_rx_prev_data_buffer[i] = bt_rx_buffer[i];
                bt_rx_buffer[i] = 0;
            }

            // full package arrived, return
            return GlobalDefinitions.BT_INTRPRT_RES.RX_OK_NO_MORE;
        }*/
    }


    // getter for Rx data length, called upon bluetooth transaction finished
    public int getBt_rx_prev_data_buffer_length() {
        return bt_rx_prev_data_buffer_lenght;
    }

    // getter for Rx data, called upon bluetooth transaction finished
    public byte[] getBt_rx_prev_data_buffer() {
        return bt_rx_prev_data_buffer;
    }

    public int getBt_rx_response_type() {
        return bt_rx_response_type;
    }


    private int check_message_header(byte f_rx_data[], int len) {

        if(validate_header(f_rx_data, GlobalDefinitions.BT_HEADER.ENCODER_DATA_RESPONSE_HEADER, len)) {
            // number of light data response:
            return GlobalDefinitions.BT_HEADER.ENCODER_DATA_RESPONSE_ID;
        }
        else if (validate_header(f_rx_data, GlobalDefinitions.BT_HEADER.ODO_DATA_RESPONSE_HEADER, len)) {
            return GlobalDefinitions.BT_HEADER.ODO_DATA_RESPONSE_ID;
        }
        else if (validate_header(f_rx_data, GlobalDefinitions.BT_HEADER.GENERAL_DATA_RESPONSE_HEADER, len)) {
            return GlobalDefinitions.BT_HEADER.GENERAL_DATA_RESPONSE_ID;
        }

        // check for missing first header byte:
        // check for the header of the previous shot command
        byte header_bytes[] = "  ".getBytes();
        if(bt_rx_response_type == GlobalDefinitions.BT_HEADER.ENCODER_DATA_RESPONSE_ID) {
            header_bytes = GlobalDefinitions.BT_HEADER.ENCODER_DATA_RESPONSE_HEADER;
        }
        else if (bt_rx_response_type == GlobalDefinitions.BT_HEADER.ODO_DATA_RESPONSE_ID) {
            header_bytes = GlobalDefinitions.BT_HEADER.ODO_DATA_RESPONSE_HEADER;
        }
        else if (bt_rx_response_type == GlobalDefinitions.BT_HEADER.GENERAL_DATA_RESPONSE_ID) {
            header_bytes = GlobalDefinitions.BT_HEADER.GENERAL_DATA_RESPONSE_HEADER;
        }
        // todo: other types...

        // if any of the received data header bytes are matching
        if(f_rx_data[0] == header_bytes[0] || f_rx_data[1] == header_bytes[1]) {
            return GlobalDefinitions.BT_HEADER.GENERAL_DATA_RESPONSE_ID;
        }


        return GlobalDefinitions.BT_HEADER.UNKNOWN;
    }


    private boolean validate_header(byte buf[], byte head[], int len) {
        for(int i = 0; (i < len) && (i < head.length); i ++) {
            if(head[i] != buf[i]) {
                return false;
            }
        }
        return true;
    }

}
