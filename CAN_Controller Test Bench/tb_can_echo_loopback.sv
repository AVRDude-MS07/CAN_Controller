
`timescale 1ns/1ps
//////////////////////////////////////////////////////////////////////
//
//  tb_can_echo_loopback.sv
//
//  Extends tb_can_c_loopback.sv to exercise the FULL intended
//  hardware path: Node A (standing in for the Arduino + MCP2515 side)
//  transmits a frame; Node B is CAN_C + can_echo.v wired together
//  exactly as they will be in the real FPGA design, and is expected
//  to autonomously receive that frame and transmit it back out under
//  a different CAN ID; Node A then has to receive that echoed frame
//  and verify it.
//
//  IMPORTANT: this test intentionally sends a FULL 8-byte frame
//  (DLC=8) from Node A, matching how the real Arduino is configured.
//  can_echo.v hardcodes the echoed frame's DLC to 8 regardless of
//  what it received -- that's fine and by design as long as every
//  frame it ever sees is already DLC=8, which is the case here. This
//  test does NOT exercise (and is not meant to exercise) what happens
//  if a shorter frame comes in; see the chat discussion for that
//  caveat. Per instruction, that path is deliberately left unfixed
//  and untested here.
//
//  Node B's can_echo instance is parameterized with a DIFFERENT CAN
//  ID (ECHO_ID) than the one Node A transmits (TEST_ID), so a
//  successful test proves the frame really went out through can_echo
//  and back across the simulated bus -- not just an artifact of
//  matching IDs.
//
//  Test passes if:
//    1) Node B receives Node A's original frame correctly (same
//       sanity check as tb_can_c_loopback.sv).
//    2) Node A subsequently receives a SECOND frame -- the echo --
//       carrying ECHO_ID, DLC=8, and the same 8 data bytes Node A
//       originally sent.
//    3) Node B's tx_done_o pulses, confirming its echoed frame was
//       actually ACKed by Node A on the simulated bus (a real
//       two-way CAN transaction in both directions, not just
//       internal FSM bookkeeping).
//
//  Run with Icarus Verilog:
//    iverilog -o sim3.vvp tb_can_echo_loopback.sv CAN_C.v can_echo.v ^
//      can_top.v can_bsp.v can_btl.v can_acf.v can_crc.v can_fifo.v ^
//      can_ibo.v can_register.v can_registers.v can_register_asyn.v ^
//      can_register_asyn_syn.v can_register_syn.v
//    vvp sim3.vvp
//
//  Produces tb_can_echo_loopback.vcd for GTKWave.
//
//////////////////////////////////////////////////////////////////////

module tb_can_echo_loopback;

// ── Clock / reset ──────────────────────────────────────────────────
reg CAN_clk;
reg CAN_locked;

initial CAN_clk = 1'b0;
always #25 CAN_clk = ~CAN_clk;   // 20 MHz (50 ns period), matches CAN_C's BTR assumption

// ── Latched pulse flags ─────────────────────────────────────────────
// can_out_valid_A/B and tx_done_A/B are all single-cycle pulses from
// two independent CAN_C FSMs racing each other -- their relative
// ordering isn't guaranteed (confirmed the hard way: Node A's own
// tx_done bookkeeping can finish BEFORE Node B's longer multi-byte RX
// readout produces can_out_valid_B, even though the underlying bus
// event order is the other way round). A plain "wait(signal)" placed
// after some other blocking wait can silently miss a pulse that
// already came and went, hanging forever. Latch everything used in a
// wait() below instead of trusting relative pulse timing.
reg can_out_valid_A_latched, can_out_valid_B_latched, tx_done_B_latched;
always @(posedge CAN_clk) begin
    if (can_out_valid_A) can_out_valid_A_latched <= 1'b1;
    if (can_out_valid_B) can_out_valid_B_latched <= 1'b1;
    if (tx_done_B)       tx_done_B_latched       <= 1'b1;
end

initial begin
    CAN_locked = 1'b0;
    #200;
    CAN_locked = 1'b1;           // PLL "locks" 200 ns in
end

// ── Simulated open-drain CAN bus ───────────────────────────────────
// Same wired-AND model as tb_can_c_loopback.sv -- this is what
// actually exercises arbitration, bit-stuffing, and ACK for BOTH
// directions of traffic in this test (A->B, then B->A).
wire can_bus;
wire can_tx_a, can_tx_b;
pullup(can_bus);
bufif0 (can_bus, 1'b0, can_tx_a);
bufif0 (can_bus, 1'b0, can_tx_b);

// ── User-side signals for each node ────────────────────────────────
wire [119:0] CAN_OUT_A, CAN_OUT_B;
wire         can_out_valid_A, can_out_valid_B;
reg  [103:0] CAN_IN_A;
reg          send_A;
wire [103:0] CAN_IN_B;   // driven by can_echo, NOT by the testbench
wire         send_B;     // driven by can_echo (CAN_INP_En), NOT by the testbench
wire         tx_busy_A, tx_busy_B;
wire         tx_done_A, tx_done_B;

// ── DUT: Node A (stands in for the Arduino / MCP2515 side) ─────────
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

// ── DUT: Node B (the actual FPGA design -- CAN_C + can_echo) ───────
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

localparam [10:0] ECHO_ID = 11'h2AA;   // deliberately different from TEST_ID below

can_echo #(
    .CAN_ID_P (ECHO_ID)
) u_echo (
    .c_echo_clk (CAN_clk),          // same clock domain as CAN_C -- required, no CDC synchronizer in can_echo.v
    .CAN_OUT    (CAN_OUT_B),
    .CAN_OUT_En (can_out_valid_B),
    .CAN_INP    (CAN_IN_B),
    .CAN_INP_En (send_B),
    .tx_done    (tx_done_B)
);

// ── Stimulus ─────────────────────────────────────────────────────────
// Full 8-byte frame, matching how the real Arduino/MCP2515 side is
// configured to always send DLC=8. This is intentional -- see header
// comment: can_echo.v's forced DLC=8 is only correct as long as every
// inbound frame is already DLC=8, so that's what this test sends.
localparam [10:0] TEST_ID  = 11'h100;
localparam [3:0]  TEST_DLC = 4'd8;
localparam [7:0]  D0 = 8'h11, D1 = 8'h22, D2 = 8'h33, D3 = 8'h44,
                   D4 = 8'h55, D5 = 8'h66, D6 = 8'h77, D7 = 8'h88;

initial begin
    CAN_IN_A = 104'd0;
    send_A   = 1'b0;
    can_out_valid_A_latched = 1'b0;
    can_out_valid_B_latched = 1'b0;
    tx_done_B_latched       = 1'b0;

    wait (node_A.init_done == 1'b1);
    wait (node_B.init_done == 1'b1);
    $display("[%0t] Both nodes report init_done -- out of Reset Mode, ready.", $time);

    #500;

    // ---- Step 1: Node A sends the original 8-byte frame ----
    CAN_IN_A = {TEST_ID, TEST_DLC, D0, D1, D2, D3, D4, D5, D6, D7, 25'd0};
    send_A   = 1'b1;
    #50;
    send_A   = 1'b0;

    $display("[%0t] Node A: send_i pulsed. ID=0x%03h DLC=%0d data=%02h %02h %02h %02h %02h %02h %02h %02h",
              $time, TEST_ID, TEST_DLC, D0, D1, D2, D3, D4, D5, D6, D7);

    // ---- Step 2: Node B (CAN_C) should receive it ----
    wait (can_out_valid_B_latched == 1'b1);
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
    if ({CAN_OUT_B[104:97], CAN_OUT_B[96:89], CAN_OUT_B[88:81], CAN_OUT_B[80:73],
         CAN_OUT_B[72:65], CAN_OUT_B[64:57], CAN_OUT_B[56:49], CAN_OUT_B[48:41]}
         !== {D0, D1, D2, D3, D4, D5, D6, D7}) begin
        $display("FAIL: Node B data bytes mismatch. Got %02h %02h %02h %02h %02h %02h %02h %02h",
                  CAN_OUT_B[104:97], CAN_OUT_B[96:89], CAN_OUT_B[88:81], CAN_OUT_B[80:73],
                  CAN_OUT_B[72:65], CAN_OUT_B[64:57], CAN_OUT_B[56:49], CAN_OUT_B[48:41]);
        $finish;
    end
    $display("PASS: Node B received Node A's original frame correctly.");

    // ---- Step 3: can_echo.v inside Node B should autonomously fire
    //      off the echoed frame; Node A should receive it. ----
    wait (can_out_valid_A_latched == 1'b1);
    #1;
    $display("[%0t] Node A: can_out_valid pulsed (echo received). CAN_OUT = %030h", $time, CAN_OUT_A);

    if (CAN_OUT_A[119:109] !== ECHO_ID) begin
        $display("FAIL: Node A received echoed ID = 0x%03h, expected 0x%03h", CAN_OUT_A[119:109], ECHO_ID);
        $finish;
    end
    if (CAN_OUT_A[108:105] !== 4'd8) begin
        $display("FAIL: Node A received echoed DLC = %0d, expected 8", CAN_OUT_A[108:105]);
        $finish;
    end
    if ({CAN_OUT_A[104:97], CAN_OUT_A[96:89], CAN_OUT_A[88:81], CAN_OUT_A[80:73],
         CAN_OUT_A[72:65], CAN_OUT_A[64:57], CAN_OUT_A[56:49], CAN_OUT_A[48:41]}
         !== {D0, D1, D2, D3, D4, D5, D6, D7}) begin
        $display("FAIL: Node A echoed data bytes mismatch. Got %02h %02h %02h %02h %02h %02h %02h %02h",
                  CAN_OUT_A[104:97], CAN_OUT_A[96:89], CAN_OUT_A[88:81], CAN_OUT_A[80:73],
                  CAN_OUT_A[72:65], CAN_OUT_A[64:57], CAN_OUT_A[56:49], CAN_OUT_A[48:41]);
        $finish;
    end
    $display("PASS: Node A received the echoed frame with correct ID, DLC, and data.");

    // ---- Step 4: confirm Node B's echoed transmission was genuinely ACKed ----
    wait (tx_done_B_latched == 1'b1);
    $display("[%0t] Node B: tx_done_o pulsed -- echoed frame was ACKed by Node A. Full round trip completed.", $time);

    #500;
    $display("ALL CHECKS PASSED.");
    $finish;
end

// ── Safety timeout ───────────────────────────────────────────────────
initial begin
    #2_000_000;
    $display("TIMEOUT -- simulation did not complete. Check waveform: is can_bus toggling at all? Did can_echo ever pulse CAN_INP_En?");
    $finish;
end

// ── Waveform dump for GTKWave ─────────────────────────────────────────
initial begin
    $dumpfile("tb_can_echo_loopback.vcd");
    $dumpvars(0, tb_can_echo_loopback);
end

// ── Debug monitor (diagnostic only, not part of pass/fail checks) ──
initial begin
    $monitor("[%0t] can_bus=%b tx_a=%b tx_b=%b | A: st=%0d irq=%b busy=%b done=%b send=%b | B: st=%0d bidx=%0d irq=%b busy=%b done=%b send=%b | echo.state=%0d echo.en=%b",
              $time, can_bus, can_tx_a, can_tx_b,
              node_A.main_state, node_A.can_irq, tx_busy_A, tx_done_A, send_A,
              node_B.main_state, node_B.byte_idx, node_B.can_irq, tx_busy_B, tx_done_B, send_B,
              u_echo.state, send_B);
end

endmodule
