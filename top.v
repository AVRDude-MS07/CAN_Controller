`include "rah_rtl/rah_var_defs.vh"

module top (
/* Clocks of MIPI TX and RX parallel interfaces */
    input                       rx_pixel_clk,
    input                       tx_pixel_clk,
    input                       tx_vga_clk,

/* Signals used by the MIPI RX Interface Designer instance */
    input                       my_mipi_rx_VALID,
    input [3:0]                 my_mipi_rx_HSYNC,
    input [3:0]                 my_mipi_rx_VSYNC,
    input [63:0]                my_mipi_rx_DATA,
    input [5:0]                 my_mipi_rx_TYPE,
    input [1:0]                 my_mipi_rx_VC,
    input [3:0]                 my_mipi_rx_CNT,
    input [17:0]                my_mipi_rx_ERROR,
    input                       my_mipi_rx_ULPS_CLK,
    input [3:0]                 my_mipi_rx_ULPS,

    output                      my_mipi_rx_DPHY_RSTN,
    output                      my_mipi_rx_RSTN,
    output                      my_mipi_rx_CLEAR,
    output [1:0]                my_mipi_rx_LANES,
    output [3:0]                my_mipi_rx_VC_ENA,

/* Signals used by the MIPI TX Interface Designer instance */
    output                      my_mipi_tx_DPHY_RSTN,
    output                      my_mipi_tx_RSTN,
    output                      my_mipi_tx_VALID,
    output                      my_mipi_tx_HSYNC,
    output                      my_mipi_tx_VSYNC,
    output [63:0]               my_mipi_tx_DATA,
    output [5:0]                my_mipi_tx_TYPE,
    output [1:0]                my_mipi_tx_LANES,
    output                      my_mipi_tx_FRAME_MODE,
    output [15:0]               my_mipi_tx_HRES,
    output [1:0]                my_mipi_tx_VC,
    output [3:0]                my_mipi_tx_ULPS_ENTER,
    output [3:0]                my_mipi_tx_ULPS_EXIT,
    output                      my_mipi_tx_ULPS_CLK_ENTER,
    output                      my_mipi_tx_ULPS_CLK_EXIT,
    
/* Connections to the GPIOs */

    output                      GPIO_Read_En,
    output                      GPIO_Write_En,

// CAN CONTROLLER SIGNALS

    input                       CAN_clk, // 20 MHz working clock
    input                       PLL_Locked,
    input                       CAN_rx,
    output                      CAN_tx

   
);

    parameter RAH_PACKET_WIDTH = 48;
    parameter ACTIVE_VID_WIDTH = 320;
    parameter ACTIVE_VID_HEIGHT = 240;
    parameter TOTAL_APPS = `TOTAL_APPS + 1;

    /* Rah Decoder definition for multiple Apps */
    assign my_mipi_rx_DPHY_RSTN = 1'b1;
    assign my_mipi_rx_RSTN = 1'b1;
    assign my_mipi_rx_CLEAR = 1'b0;
    assign my_mipi_rx_LANES = 2'b11;
    assign my_mipi_rx_VC_ENA = 4'b0001;

    wire [TOTAL_APPS-1:0] rd_clk;
    wire [TOTAL_APPS-1:0] request_data;

    wire [TOTAL_APPS-1:0] data_queue_empty;
    wire [TOTAL_APPS-1:0] data_queue_almost_empty;
    wire [TOTAL_APPS-1:0] rd_error;

    wire [(TOTAL_APPS*RAH_PACKET_WIDTH)-1:0] rd_data;

    wire [RAH_PACKET_WIDTH-1:0] aligned_data;
    wire end_of_packet;

    /* Align the data for the decoding process */
    data_aligner #(
        .DATA_WIDTH(RAH_PACKET_WIDTH)
    ) da (
        .clk            (rx_pixel_clk),

        .mipi_data      (my_mipi_rx_DATA),
        .end_of_packet  (end_of_packet),
        .rx_valid       (my_mipi_rx_VALID),

        .aligned_data   (aligned_data)
    );

    /* Depacketizing the recevied data */
    rah_decoder #(
        .TOTAL_APPS(TOTAL_APPS),
        .DATA_WIDTH(RAH_PACKET_WIDTH)
    ) rd (
        /* rah raw input variables */
        .clk                        (rx_pixel_clk),

        .mipi_data                  (aligned_data),
        .mipi_rx_valid              (my_mipi_rx_VALID),

        .rd_clk                     (rd_clk),
        .request_data               (request_data),

        .end_of_packet              (end_of_packet),
        .data_queue_empty           (data_queue_empty),
        .data_queue_almost_empty    (data_queue_almost_empty),
        .rd_data                    (rd_data),
        .error                      (rd_error)
    );

    assign rd_clk[0] = rx_pixel_clk;
    assign wr_clk[0] = rx_pixel_clk;

    /* Rah Version verifier */
    rah_version_check #(
        .RAH_PACKET_WIDTH(RAH_PACKET_WIDTH)
    ) rvc (
        .clk            (rx_pixel_clk),
        .in_data        (`GET_DATA_RAH(0)),
        .q_empty        (data_queue_empty[0]),

        .request_data   (request_data[0]),
        .w_en           (write_apps_data[0]),
        .out_data       (`SET_DATA_RAH(0))
    );



    /* Send data to processor */
    wire [TOTAL_APPS-1:0] wr_clk;
    wire [(TOTAL_APPS*RAH_PACKET_WIDTH)-1:0] wr_data;
    wire [TOTAL_APPS-1:0] write_apps_data;
    wire [TOTAL_APPS-1:0] wr_fifo_full;
    wire [TOTAL_APPS-1:0] wr_almost_fifo_full;
    wire [TOTAL_APPS-1:0] wr_prog_fifo_full;

    wire vid_gen_clk;
    assign vid_gen_clk = tx_vga_clk;

    wire mipi_out_rst;
    wire mipi_valid;
    wire [RAH_PACKET_WIDTH-1:0] mipi_out_data;
    wire hsync;
    wire vsync;

    rah_encoder #(
        .TOTAL_APPS(TOTAL_APPS),
        .WIDTH(ACTIVE_VID_WIDTH),
        .HEIGHT(ACTIVE_VID_HEIGHT),
        .DATA_WIDTH(RAH_PACKET_WIDTH)
    ) re (
        .clk                    (tx_pixel_clk),
        .vid_gen_clk            (vid_gen_clk),

        .send_data              (write_apps_data),
        .wr_clk                 (wr_clk),
        .wr_data                (wr_data),

        .wr_fifo_full           (wr_fifo_full),
        .wr_almost_fifo_full    (wr_almost_fifo_full),
        .wr_prog_fifo_full      (wr_prog_fifo_full),

        .mipi_rst               (mipi_out_rst),
        .mipi_valid             (mipi_valid),
        .mipi_data              (mipi_out_data),
        .hsync_patgen           (hsync),
        .vsync_patgen           (vsync)
    );


    /* Include your module */

    // assign rd_clk[`TEST] = rx_pixel_clk;
    // assign wr_clk[`TEST] = rx_pixel_clk;
    // rah_echo #(
    //     .RAH_PACKET_WIDTH(RAH_PACKET_WIDTH)
    // ) echo_t (
    //     .clk            (rx_pixel_clk),
    //     .inp              (`GET_DATA_RAH(`TEST)),
    //     .empty          (data_queue_empty[`TEST]),
    //     .out              (`SET_DATA_RAH(`TEST)),
    //     .read_en           (request_data[`TEST]),
    //     .write_en           (write_apps_data[`TEST])
    // );

    // assign GPIO_Read_En = rx_pixel_clk;
    // assign GPIO_Write_En = tx_pixel_clk;


    /*

    CAN Controller development: 
        - Add respective GPIO pins and create PLL block. [DONE]
        - Instantiate CAN_C to top module. [DONE]
        - Create FSM to control the CAN_C. [DONE]
        - Ensure proper RAH and CAN integration. 
     
    
    */

    // they are used to establish the data signals between CAN_C and any other module.

    wire  [119:0] CAN_OUTPUT;
    wire CAN_OUT_En;

    wire [103:0] CAN_INPUT;
    wire CAN_WRITE_En;

    wire tx_busy;
    wire tx_done;

    wire CAN_BUS_STATE;

    assign GPIO_Read_En = PLL_Locked;
    assign GPIO_Write_En = PLL_Locked;


    CAN_C CAN_C_Top (
        .CAN_clk        (CAN_clk),         // 20 MHz working clock
        .CAN_locked     (PLL_Locked),     // pll stability signal from pll block

    // ── CAN Physical Interface (to SN65HVD230) ────────────────
        .can_rx_i       (CAN_rx),       // GPIOL (free pin) — from SN65HVD230 R pin
        .can_tx_o       (CAN_tx),       // GPIOL (free pin) — to SN65HVD230 D pin

    // ── User Interface ────────────────────────────────────────
    // To read received data: sample CAN_OUT when can_out_valid is high
        .CAN_OUT        (CAN_OUTPUT),        // last received CAN frame
        .can_out_valid  (CAN_OUT_En),// pulses 1 cycle when CAN_OUT is updated

    // To send a frame: load CAN_IN, then assert send_i for 1 cycle
        .CAN_IN         (CAN_INPUT),         // frame to transmit
        .send_i         (CAN_WRITE_En),         // pulse high 1 cycle to trigger TX
        .tx_busy_o        (tx_busy),      // high while a transmission is in progress
        .tx_done_o        (tx_done)       // pulses 1 cycle when TX succeeds
    );

    // NOTE: CAN BAUD RATE IS 500 kbps

    can_echo # (

        .CAN_ID_P(11'd1)

    ) INST1 (

        .c_echo_clk (CAN_clk),
        .CAN_OUT (CAN_OUTPUT),
        .CAN_OUT_En (CAN_OUT_En),

        .CAN_INP (CAN_INPUT),
        .CAN_INP_En (CAN_WRITE_En),

        .tx_done (tx_done)

    );


    assign my_mipi_tx_DPHY_RSTN = ~mipi_out_rst;
    assign my_mipi_tx_RSTN = ~mipi_out_rst;
    assign my_mipi_tx_VALID = mipi_valid;
    assign my_mipi_tx_HSYNC = hsync;
    assign my_mipi_tx_VSYNC = vsync;
    assign my_mipi_tx_DATA = mipi_out_data;
    assign my_mipi_tx_TYPE = 6'h24;
    assign my_mipi_tx_LANES = 2'b11;
    assign my_mipi_tx_FRAME_MODE = 1'b0;
    assign my_mipi_tx_HRES = ACTIVE_VID_WIDTH;
    assign my_mipi_tx_VC = 2'b00;
    assign my_mipi_tx_ULPS_ENTER = 4'b0000;
    assign my_mipi_tx_ULPS_EXIT = 4'b0000;
    assign my_mipi_tx_ULPS_CLK_ENTER = 1'b0;
    assign my_mipi_tx_ULPS_CLK_EXIT = 1'b0;

endmodule
