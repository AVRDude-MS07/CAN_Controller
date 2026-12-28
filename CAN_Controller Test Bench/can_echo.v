// can_echo.v
// Loopback module that consumes data from CAN_C and mirrors it back safely.
`timescale 1ns/10ps

module can_echo # (
    parameter [10:0] CAN_ID_P = 11'd1
)(
    input  wire         c_echo_clk,
    
    // Inbound channels from CAN_C Wrapper
    input  wire [119:0] CAN_OUT,
    input  wire         CAN_OUT_En,
    
    // Outbound channels going down to CAN_C Wrapper
    output reg  [103:0] CAN_INP,
    output reg          CAN_INP_En,
    
    // Feedback Status lines
    input  wire         tx_done
);

    // Synchronizer states 
    reg [2:0] state;
    localparam STATE_IDLE        = 3'd0,
               STATE_PREPARE_TX  = 3'd1,
               STATE_WAIT_BUSY   = 3'd2,
               STATE_WAIT_DONE   = 3'd3,
               STATE_COOLDOWN    = 3'd4;

    reg [103:0] payload_hold;

    always @(posedge c_echo_clk) begin
        case (state)
            STATE_IDLE: begin
                CAN_INP_En <= 1'b0;
                if (CAN_OUT_En) begin
                    // Safely store incoming data payload from the bus
                    payload_hold[103:93] <= CAN_ID_P;             // Assign set Echo ID 
                    payload_hold[92:89]  <= 4'd8;                 // Explicitly enforce 8-byte payload length
                    payload_hold[88:25]  <= CAN_OUT[104:41];      // Extract exact data bits [Data0 - Data7]
                    payload_hold[24:0]   <= 25'h0;                // Pad remaining reserved bits
                    state                <= STATE_PREPARE_TX;
                end
            end

            STATE_PREPARE_TX: begin
                // Map local payload to output interface bus lines safely
                CAN_INP    <= payload_hold;
                CAN_INP_En <= 1'b1; // Trigger single-cycle pulse write flag
                state      <= STATE_WAIT_BUSY;
            end

            STATE_WAIT_BUSY: begin
                CAN_INP_En <= 1'b0; // Immediately pull down to prevent multi-triggering
                state      <= STATE_WAIT_DONE;
            end

            STATE_WAIT_DONE: begin
                // Wait for high feedback from the wrapper confirming physical layer success
                if (tx_done) begin
                    state <= STATE_COOLDOWN;
                end
            end

            STATE_COOLDOWN: begin
                // Guard delay cycle ensuring full register reset transitions across components
                state <= STATE_IDLE;
            end

            default: state <= STATE_IDLE;
        endcase
    end
endmodule







// //  CAN_OUT [119:0] — received frame register
// //    [119:109] = CAN ID (11-bit)
// //    [108:105] = DLC (0-8)
// //    [104:97]  = DATA[0]
// //    [96:89]   = DATA[1]
// //    [88:81]   = DATA[2]
// //    [80:73]   = DATA[3]
// //    [72:65]   = DATA[4]
// //    [64:57]   = DATA[5]
// //    [56:49]   = DATA[6]
// //    [48:41]   = DATA[7]
// //    [40]      = RTR flag
// //    [39:33]   = reserved (zero)
// //    [32]      = VALID (1 = new frame, clear after reading)
// //    [31:0]    = reserved (zero)
// //
// //  CAN_IN [103:0] — transmit frame register
// //    [103:93]  = CAN ID (11-bit)
// //    [92:89]   = DLC (0-8)
// //    [88:81]   = DATA[0]
// //    [80:73]   = DATA[1]
// //    [72:65]   = DATA[2]
// //    [64:57]   = DATA[3]
// //    [56:49]   = DATA[4]
// //    [48:41]   = DATA[5]
// //    [40:33]   = DATA[6]
// //    [32:25]   = DATA[7]
// //    [24:0]    = reserved (zero)

// module can_echo(

//                     input wire          c_echo_clk,
//                     input wire [119:0]  CAN_OUT,
//                     input wire          CAN_OUT_En,

//                     output reg [103:0]  CAN_INP,
//                     output reg          CAN_INP_En,

//                     input wire          tx_done

// );

//     localparam IDLE = 3'b000;
//     localparam READ = 3'b001;
//     localparam WRITE = 3'b010;
//     localparam RST_Rtn = 3'b011;
//     localparam PRSC1 = 3'b100;
//     localparam PRSC2 = 3'b101;
//     localparam WAIT = 3'b110;

//     parameter CAN_ID_P = 11'd1;


//     reg [2:0] STATE = IDLE;

//     reg Read_Int = 1'b0;
//     reg Read_INT_Clr = 0;


//     // localparam CAN_Buff_size = 20;

//     // reg [119:0] CAN_Buff [0 : CAN_Buff_size-1]

//     // IN COMPLEX FSMs a FIFO needs to be created, this FSM is very simple, no. of states <  2600, therefore just a flag is sufficient.

//     reg [10:0] CAN_ID;
//     reg [7:0] CAN_D [0:7];
//     reg [3:0] CAN_DLC; //we will ignore DLC for test purposes, the transmitting node will send all 8 bytes.

//     reg [12:0] count = 0;
    

//     always @(posedge c_echo_clk) begin

//         case(STATE)

//             IDLE: begin

//                 CAN_INP_En <= 1'b0;
//                 Read_INT_Clr <= 0;

//                 if (CAN_OUT_En) begin

//                     STATE <= PRSC1;

//                 end

//             end

//             PRSC1: begin

//                 CAN_ID <= CAN_ID_P; // we only have two nodes in this test network, one to send data and the other one echo's back.
//                 CAN_DLC <= 4'd8;

//                 {CAN_D[0], CAN_D[1], CAN_D[2], CAN_D[3], CAN_D[4], CAN_D[5], CAN_D[6], CAN_D[7]} <= CAN_OUT[104:41];

//                 STATE <= PRSC2;

//                 if ((Read_Int == 0) && (Read_INT_Clr == 1)) begin

//                     Read_INT_Clr <= 0;

//                 end
                
//             end

//             PRSC2: begin

//                 CAN_INP <= {CAN_ID, CAN_DLC, CAN_D[0], CAN_D[1], CAN_D[2], CAN_D[3], CAN_D[4], CAN_D[5], CAN_D[6], CAN_D[7], 25'd0};

//                 STATE <= WRITE;

//             end

//             WRITE: begin

//                 CAN_INP_En <= 1;

//                 count <= 13'd0;

//                 STATE <= WAIT;

//             end

//             WAIT: begin

//                 CAN_INP_En <= 0;

//                 if(tx_done) begin

//                     STATE <= RST_Rtn;

//                 end

//                 else if (count > 13'd10000) begin

//                     STATE <= RST_Rtn;

//                 end

//                 else begin

//                     count <= count + 1;

//                 end

//             end

//             RST_Rtn: begin

//                 if (Read_Int) begin

//                     STATE <= PRSC1;
//                     Read_INT_Clr <= 1'b1;

//                 end

//                 else if (CAN_OUT_En) begin

//                     STATE <= PRSC1;

//                 end

//                 else begin

//                     STATE <= IDLE;

//                 end

//             end           

//         endcase

//     end


//     always@(posedge c_echo_clk) begin

//         if ((STATE != IDLE) && (STATE != RST_Rtn) && (CAN_OUT_En)) begin

//             Read_Int <= 1'b1;

//         end

//         if (Read_INT_Clr) begin
//             Read_Int <= 1'b0;
//         end

//     end


// endmodule