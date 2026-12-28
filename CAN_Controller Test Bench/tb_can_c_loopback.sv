
`timescale 1ns/1ps
//////////////////////////////////////////////////////////////////////
//
//  tb_can_c_loopback.sv
//
//  Two-node CAN_C testbench. Instantiates CAN_C TWICE (node A, node B)
//  and connects their can_tx_o/can_rx_i pins through a simple
//  open-drain wired-AND bus model -- the same electrical behavior a
//  real CAN_H/CAN_L bus with two transceivers gives you. This is the
//  only way to meaningfully test ACK behavior in simulation: a single
//  CAN_C instance can never see its own ACK slot filled, because CAN
//  requires a *receiving* node to dominant-drive the ACK bit.
//
//  Node A transmits one standard frame (ID=0x055, DLC=5, 5 data
//  bytes). Test passes if:
//    1) Node B's CAN_OUT/can_out_valid captures the exact same ID,
//       DLC, and data bytes node A sent.
//    2) Node A's tx_done_o pulses (meaning it saw a dominant ACK bit
//       driven by node B -- i.e. a real, complete CAN transaction,
//       not just "the FSM finished writing registers").
//
//  Run with Icarus Verilog (see instructions in the chat reply for
//  the exact commands). Produces tb_can_c_loopback.vcd for GTKWave.
//
//////////////////////////////////////////////////////////////////////

module tb_can_c_loopback;

// ── Clock / reset ──────────────────────────────────────────────────
reg CAN_clk;
reg CAN_locked;

initial CAN_clk = 1'b0;
always #25 CAN_clk = ~CAN_clk;   // 20 MHz (50 ns period), matches CAN_C's BTR assumption

initial begin
    CAN_locked = 1'b0;
    #200;
    CAN_locked = 1'b1;           // PLL "locks" 200 ns in
end

// ── Simulated open-drain CAN bus ───────────────────────────────────
// Both can_tx_o pins are modeled as open-drain (driving 0 = dominant,
// driving 1 = released/Hi-Z), exactly like a real transceiver's TXD->
// bus behavior. The bus net is a simple wired-AND: dominant (0) wins
// if EITHER node drives dominant. Both nodes' can_rx_i sees the same
// resulting bus level -- this is what actually exercises arbitration,
// bit-stuffing, and ACK in a way a single-node testbench cannot.
wire can_bus;
wire can_tx_a, can_tx_b;
pullup(can_bus);                 // bus idles recessive (1) via pull-up, same as a real 120R/transceiver bus
bufif0 (can_bus, 1'b0, can_tx_a); // node A drives dominant (0) onto bus when can_tx_a==0
bufif0 (can_bus, 1'b0, can_tx_b); // node B drives dominant (0) onto bus when can_tx_b==0

// ── User-side signals for each node ────────────────────────────────
wire [119:0] CAN_OUT_A, CAN_OUT_B;
wire         can_out_valid_A, can_out_valid_B;
reg  [103:0] CAN_IN_A, CAN_IN_B;
reg          send_A, send_B;
wire         tx_busy_A, tx_busy_B;
wire         tx_done_A, tx_done_B;

// CAN_IN_B / send_B are initialized in the stimulus block below (node B never transmits in this test)

// ── DUT instances ───────────────────────────────────────────────────
CAN_C node_A (
    .CAN_clk       (CAN_clk),
    .CAN_locked    (CAN_locked),
    .can_rx_i      (can_bus),
    .can_tx_o      (can_tx_a),
    .CAN_OUT       (CAN_OUT_A),
    .can_out_valid (can_out_valid_A),
    .CAN_IN        (CAN_IN_A),
    .send_i        (send_A),
    .tx_busy_o     (tx_busy_A),
    .tx_done_o     (tx_done_A)
);

CAN_C node_B (
    .CAN_clk       (CAN_clk),
    .CAN_locked    (CAN_locked),
    .can_rx_i      (can_bus),
    .can_tx_o      (can_tx_b),
    .CAN_OUT       (CAN_OUT_B),
    .can_out_valid (can_out_valid_B),
    .CAN_IN        (CAN_IN_B),
    .send_i        (send_B),
    .tx_busy_o     (tx_busy_B),
    .tx_done_o     (tx_done_B)
);

// ── Stimulus ─────────────────────────────────────────────────────────
// Frame layout expected by CAN_IN (see CAN_C.v header comment, "CAN_IN
// [103:0] -- frame to transmit"): mirrors the CAN_OUT map.
//   [103:93] = 11-bit ID
//   [92:89]  = DLC
//   [88:0]   = data bytes (byte0 first) + don't-care padding
localparam [10:0] TEST_ID  = 11'h055;
localparam [3:0]  TEST_DLC = 4'd5;
localparam [7:0]  D0 = 8'hAA, D1 = 8'hBB, D2 = 8'hCC, D3 = 8'hDD, D4 = 8'hEE;

// tx_done_A is a single-cycle pulse from CAN_C, and (after the
// send_pending race fix) it can legitimately occur BEFORE
// can_out_valid_B, since Node A's own TX-complete bookkeeping is a
// much shorter Wishbone sequence than Node B's multi-byte RX readout.
// A plain "wait(tx_done_A)" placed after the can_out_valid_B check can
// therefore miss the pulse entirely and hang. Latch it instead.
reg tx_done_A_latched;
always @(posedge CAN_clk) begin
    if (tx_done_A) tx_done_A_latched <= 1'b1;
end

initial begin
    CAN_IN_A = 104'd0;
    send_A   = 1'b0;
    CAN_IN_B = 104'd0;
    send_B   = 1'b0;
    tx_done_A_latched = 1'b0;

    // Wait for both nodes' init FSMs to finish (Reset Mode exited,
    // acceptance filters + IER programmed) before sending anything.
    wait (node_A.init_done == 1'b1);
    wait (node_B.init_done == 1'b1);
    $display("[%0t] Both nodes report init_done -- out of Reset Mode, ready.", $time);

    #500;

    CAN_IN_A = {TEST_ID, TEST_DLC, D0, D1, D2, D3, D4, 8'h00, 8'h00, 8'h00, 25'd0};
    send_A   = 1'b1;
    #50;
    send_A   = 1'b0;

    $display("[%0t] Node A: send_i pulsed. ID=0x%03h DLC=%0d data=%02h %02h %02h %02h %02h",
              $time, TEST_ID, TEST_DLC, D0, D1, D2, D3, D4);

    // Wait for node B to capture a frame
    wait (can_out_valid_B == 1'b1);
    #1;
    $display("[%0t] Node B: can_out_valid pulsed. CAN_OUT = %030h", $time, CAN_OUT_B);

    if (CAN_OUT_B[119:109] !== TEST_ID) begin
        $display("FAIL: Node B received ID = 0x%03h, expected 0x%03h", CAN_OUT_B[119:109], TEST_ID);
        $finish;
    end
    if (CAN_OUT_B[108:105] !== TEST_DLC) begin
        $display("FAIL: Node B received DLC = %0d, expected %0d", CAN_OUT_B[108:105], TEST_DLC);
        $finish;
    end
    if ({CAN_OUT_B[104:97], CAN_OUT_B[96:89], CAN_OUT_B[88:81], CAN_OUT_B[80:73], CAN_OUT_B[72:65]}
         !== {D0, D1, D2, D3, D4}) begin
        $display("FAIL: Node B data bytes mismatch. Got %02h %02h %02h %02h %02h, expected %02h %02h %02h %02h %02h",
                  CAN_OUT_B[104:97], CAN_OUT_B[96:89], CAN_OUT_B[88:81], CAN_OUT_B[80:73], CAN_OUT_B[72:65],
                  D0, D1, D2, D3, D4);
        $finish;
    end
    $display("PASS: Node B received correct ID, DLC, and data.");

    // Wait for node A to see the ACK and complete the transmission
    wait (tx_done_A_latched == 1'b1);
    $display("[%0t] Node A: tx_done_o pulsed -- frame was ACKed by Node B. Real two-node CAN transaction completed.", $time);

    #500;
    $display("ALL CHECKS PASSED.");
    $finish;
end

// ── Safety timeout ───────────────────────────────────────────────────
initial begin
    #500_000;
    $display("TIMEOUT -- simulation did not complete. Check waveform: is can_bus toggling at all? Is init_done asserting on both nodes?");
    $finish;
end

// ── Waveform dump for GTKWave ─────────────────────────────────────────
initial begin
    $dumpfile("tb_can_c_loopback.vcd");
    $dumpvars(0, tb_can_c_loopback);
end

// ── Debug monitor (diagnostic only, not part of pass/fail checks) ──
initial begin
    $monitor("[%0t] can_bus=%b can_tx_a=%b can_tx_b=%b nodeA.main_state=%0d nodeB.main_state=%0d nodeB.byte_idx=%0d",
              $time, can_bus, can_tx_a, can_tx_b, node_A.main_state, node_B.main_state, node_B.byte_idx);
end

endmodule

