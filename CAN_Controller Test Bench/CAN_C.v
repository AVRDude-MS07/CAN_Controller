
//////////////////////////////////////////////////////////////////////
//
//  CAN_C.v — CAN controller wrapper for Vicharak Vaaman (T120F324)
//
//  CORRECTION (2026-07-02): The "VERIFICATION PASS (2026-06-29)" block
//  below is WRONG about the DLC nibble placement in MAIN_TX_WR's
//  byte_idx==0 case, despite its confident tone. It claimed DLC needed
//  to be bit-reversed into the byte's UPPER nibble pre-can_ibo. That
//  produced DLC=0x0 on the wire every time (matching the attached
//  failing loopback log exactly). A second, also-plausible-looking
//  theory (reverse it into the LOWER nibble instead) was tried next and
//  also turned out wrong -- it produced DLC=8 on the wire regardless of
//  the requested DLC. Neither hand-traced theory of can_ibo.v's
//  interaction with can_bsp.v's LSB-first tx_pointer walk was reliable
//  enough to trust without running it. The version actually in this
//  file below was verified against the real Icarus Verilog loopback
//  simulation: DLC written straight into the byte's lower nibble, NO
//  bit-reversal at all. That's the only variant of the three that
//  produced correct results end-to-end (right ID, right DLC, right
//  data bytes, valid ACK). Do not trust the "HEADLINE FINDING"
//  paragraph immediately below for this specific field; everything
//  else in that pass (address map, IER, ACF, BTR0/BTR1) checks out
//  against can_registers.v / can_acf.v and is left as-is.
//
//  VERIFICATION PASS (2026-06-29): Re-checked every register address
//  and the IER/ACF/Mode-register write data in this file against the
//  Philips/NXP SJA1000 datasheet, address-by-address, in response to
//  USER FLAG comments below claiming several addresses were wrong.
//
//  HEADLINE FINDING: almost all of the flagged addresses were already
//  correct. The flags were comparing against Table 1 (BasicCAN address
//  allocation, sections 6.3.2-6.3.9) -- but this design puts the core
//  into extended_mode BEFORE any of the flagged writes happen:
//
//    INIT_CDR writes addr31=0x88, setting CDR.7 ("CAN mode", Table 49)
//    = 1. can_registers.v's address decode (we_acceptance_code_0,
//    we_tx_data_0, we_interrupt_enable, etc. -- see lines ~5370-5397)
//    is gated by this exact bit: extended_mode=0 selects the BasicCAN
//    column (Table 1), extended_mode=1 selects the PeliCAN-style
//    column (Table 10, sections 6.4.1-6.4.17). Since INIT_CDR runs
//    *before* INIT_ACF/INIT_IER in this FSM, every later write in the
//    init sequence -- and every register access the main FSM makes
//    afterwards -- is decoded against Table 10, not Table 1.
//
//    Once that's accounted for: addr4=IER (Table 16), addr16-19=
//    Acceptance Code 0-3 / addr20-23=Acceptance Mask 0-3 in reset mode
//    (Table 10's reset-mode column), and addr16-26=TX buffer write /
//    RX buffer read in operating mode (Tables 25-27 write, Tables
//    34-36 read -- can_top.v's data_out_fifo_selected mux is what
//    routes addr16-28 reads to the RX FIFO instead of back to the
//    registers a write would target) are *all* correct as originally
//    written. See the per-state comments below for the address-by-
//    address resolution of each USER FLAG.
//
//  ONE REAL BUG FOUND: MAIN_TX_WR's byte_idx==0 case (TX Frame
//  Information byte, addr16) packed the DLC nibble as {DLC[3:0],
//  4'b0000} -- DLC in the upper nibble, MSB-first, matching the
//  datasheet's Table 25 bit layout literally. But can_ibo.v bit-
//  reverses every byte written into the tx_data_* registers before
//  can_bsp.v's serializer consumes it (see can_top.v's i_ibo_tx_data_0
//  instance and how r_tx_data_0[7:4] feeds extended_chain_std/ext).
//  Table 25's BIT3:0=DLC.3:0 describes the byte AFTER that reversal,
//  not before. Solving the bit mapping backwards through can_ibo's
//  do[0]=di[7]..do[3]=di[4] swap: the byte written to addr16 needs
//  DLC bit-reversed into its UPPER nibble (di[7]=DLC[0], di[6]=DLC[1],
//  di[5]=DLC[2], di[4]=DLC[3]), lower nibble don't-care. This matches
//  matches the bit-reversal behaviour already characterised and
//  empirically verified by Icarus Verilog simulation against the
//  unmodified OpenCores core (Trials A-D) -- this file still had the
//  earlier, pre-Trials-A-D version of the fix. Corrected below.
//  ID-byte and data-byte writes were left untouched: the chain
//  construction in can_bsp.v consumes those as whole post-reversal
//  bytes (r_tx_data_1[7:0], r_tx_data_3[7:0]..r_tx_data_10[7:0]) rather
//  than re-sliced nibbles, which is consistent with straight pass-
//  through of CAN_IN's raw ID/data bytes, and no issue with those was
//  ever flagged by the earlier simulation work either.
//
//  FIX (2026-06-16): wb_adr, wb_wdat, wb_we, wb_cyc, wb_stb were
//  driven from TWO separate always blocks (init FSM + main FSM),
//  causing a "multiply-driven net" elaboration error (VDB-1000/1001).
//  Solution: a single always block now owns all Wishbone bus outputs.
//  The init FSM and main FSM each produce their own _next signals;
//  a priority mux inside the bus block selects between them
//  (init has priority while !init_done).
//
//  FIX (2026-06-19): Two functional bugs found while debugging "no
//  traffic on the bus at all" with a 20 MHz clock targeting 500 kbps:
//
//   1) BTR1 was 0x33 (TSEG1=4 TQ, TSEG2=4 TQ, total 9 TQ/bit).
//      With BRP=1 -> TQ = (1+1)*2 / 20MHz = 200 ns -> bit time =
//      9*200ns = 1800 ns -> ~555.6 kbps, NOT 500 kbps. Changed to
//      0x25 (TSEG1=6 TQ, TSEG2=3 TQ, total 10 TQ/bit -> 2000 ns ->
//      exactly 500 kbps, sample point at 70%). BTR0 (0x41: BRP=1,
//      SJW=2 TQ) was already correct and is unchanged.
//
//   2) MAIN_TX_WR byte_idx 0 packed DLC into bits [3:0] of the Tx
//      Frame Information byte ({2'b00, DLC}). The core's serializer
//      (can_bsp.v: r_tx_data_0[7:4]) reads DLC from the UPPER nibble,
//      so every transmitted frame went out with DLC=0 regardless of
//      CAN_IN. Fixed to {DLC[3:0], 4'b0000}.
//
//  FIX (2026-06-24): Bus was still completely silent after the above.
//  Two more root causes found by tracing can_registers.v / can_acf.v:
//
//   1) Interrupt Enable Register (address 4, extended mode) was never
//      written. can_register.v has no reset path on this bit of state
//      -- it only updates "if (we)" -- so irq_en_ext stayed at its
//      synthesis default (0x00 on essentially every FPGA flow). With
//      every individual interrupt source gated by its own *_irq_en
//      bit (see can_registers.v ~line 5763-5829), irq_n never asserted.
//      The entire main FSM here is interrupt-driven (MAIN_IDLE only
//      leaves on "!can_irq"), so it sat in MAIN_IDLE forever. Added
//      INIT_IER, writing 0x03 (RIE | TIE) to address 4 -- the two bits
//      this FSM actually consumes in MAIN_RD_IRQ.
//
//   2) Acceptance filter (addresses 16-23, extended mode) was also
//      never written, for the same "no reset on can_register.v"
//      reason. The match equation in can_acf.v is
//      (id_bit == code_bit) | mask_bit, so an all-zero mask demands
//      an exact match against an all-zero code -- i.e. it accepted
//      ONLY CAN ID 0x000 and silently dropped everything else,
//      including can_echo's test ID. Added INIT_ACF, which:
//        - selects single-filter mode (Mode reg bit3, AFM) -- this
//          bit lives in the "mode_ext" group, which can only latch
//          while reset_mode is *already* 1 (we_mode & reset_mode
//          uses the pre-write value), so it cannot be combined with
//          the very first INIT_SET_RST write. It's folded instead
//          into the INIT_CLR_RST write (0x08: RR=0, AFM=1), since
//          reset_mode is still 1 at the instant that write happens.
//        - writes Acceptance Code 0-3 (addr 16-19) = 0x00
//        - writes Acceptance Mask 0-3 (addr 20-23) = 0xFF (all bits
//          "don't care" -> accept every standard-frame ID/RTR/data
//          combination). Single-filter mode + 0xFF masks is immune
//          to the split ID/data-byte semantics dual-filter mode has,
//          so it's the safest "accept everything" bring-up config.
//      Both AC/AM writes require reset_mode AND extended_mode to be
//      active, so INIT_ACF is sequenced after INIT_CDR (which sets
//      extended_mode) and before INIT_CLR_RST (which clears
//      reset_mode).
//
//   3) Minor hardening: MAIN_TX_WR's DLC byte is now clamped to 8,
//      mirroring the clamp already present on the Rx path, in case
//      CAN_IN is ever loaded with an out-of-range DLC.
//
//  Full corrected init register write sequence (all addresses
//  verified against can_registers.v's we_* signals):
//    addr 0  <= 0x01                  (Mode: RR=1, enter reset mode)
//    addr 6  <= 0x41                  (BTR0: BRP=1, SJW=2 TQ)
//    addr 7  <= 0x25                  (BTR1: TSEG1=6 TQ, TSEG2=3 TQ)
//    addr 31 <= 0x88                  (CDR: extended_mode=1)
//    addr 16..19 <= 0x00              (Acceptance Code 0-3)
//    addr 20..23 <= 0xFF              (Acceptance Mask 0-3, accept all)
//    addr 4  <= 0x03                  (IER: RIE | TIE)
//    addr 0  <= 0x08                  (Mode: RR=0 leave reset, AFM=1)
//
//  PLL is NOT instantiated here.
//  Generate a 20 MHz PLL in Efinity Interface Designer and wire:
//    - PLL output clock  →  CAN_clk  (input port of this module)
//    - PLL locked pin    →  CAN_locked (input port of this module)
//
//  Requires: `define CAN_WISHBONE_IF uncommented in can_defines.v
//
//  CAN_OUT [119:0] — received frame register
//    [119:109] = CAN ID (11-bit)
//    [108:105] = DLC (0-8)
//    [104:97]  = DATA[0]
//    [96:89]   = DATA[1]
//    [88:81]   = DATA[2]
//    [80:73]   = DATA[3]
//    [72:65]   = DATA[4]
//    [64:57]   = DATA[5]
//    [56:49]   = DATA[6]
//    [48:41]   = DATA[7]
//    [40]      = RTR flag
//    [39:33]   = reserved (zero)
//    [32]      = VALID (1 = new frame, clear after reading)
//    [31:0]    = reserved (zero)
//
//  CAN_IN [103:0] — transmit frame register
//    [103:93]  = CAN ID (11-bit)
//    [92:89]   = DLC (0-8)
//    [88:81]   = DATA[0]
//    [80:73]   = DATA[1]
//    [72:65]   = DATA[2]
//    [64:57]   = DATA[3]
//    [56:49]   = DATA[4]
//    [48:41]   = DATA[5]
//    [40:33]   = DATA[6]
//    [32:25]   = DATA[7]
//    [24:0]    = reserved (zero)
//
//////////////////////////////////////////////////////////////////////

`include "can_defines.v"

module CAN_C (
    // ── Clock — driven by Efinity-generated PLL output ────────
    input  wire         CAN_clk,        // 20 MHz from PLL OUTCLK in Interface Designer
    input  wire         CAN_locked,     // PLL locked pin — tie to 1'b1 if unused

    // ── CAN Physical Interface (to SN65HVD230) ────────────────
    input  wire         can_rx_i,       // GPIOL (free pin) — from SN65HVD230 R pin
    output wire         can_tx_o,       // GPIOL (free pin) — to SN65HVD230 D pin

    // ── User Interface ────────────────────────────────────────
    output reg  [119:0] CAN_OUT,        // last received CAN frame (see map above)
    output reg          can_out_valid,  // pulses HIGH for 1 cycle when CAN_OUT updated

    input  wire [103:0] CAN_IN,         // frame to transmit (see map above)
    input  wire         send_i,         // pulse HIGH for 1 cycle to trigger TX
    output wire         tx_busy_o,      // HIGH while transmission is in progress
    output wire         tx_done_o       // pulses HIGH for 1 cycle when TX succeeds
);

// ============================================================
// 1.  Reset synchroniser
// ============================================================
reg rst_s1, rst_s2;
wire rst = rst_s2;

always @(posedge CAN_clk or negedge CAN_locked) begin
    if (!CAN_locked) begin
        rst_s1 <= 1'b1;
        rst_s2 <= 1'b1;
    end else begin
        rst_s1 <= 1'b0;
        rst_s2 <= rst_s1;
    end
end

// ============================================================
// 2.  Wishbone bus registers — owned by ONE always block only
//     (fixes VDB-1000 multiply-driven net error)
// ============================================================
reg  [7:0] wb_adr;
reg  [7:0] wb_wdat;
wire [7:0] wb_rdat;
reg        wb_we;
reg        wb_cyc;
reg        wb_stb;
wire       wb_ack;
wire       can_irq;

// ============================================================
// 3.  can_top instantiation
// ============================================================
can_top u_can_top (
    .wb_clk_i   (CAN_clk),
    .wb_rst_i   (rst),
    .wb_dat_i   (wb_wdat),
    .wb_dat_o   (wb_rdat),
    .wb_cyc_i   (wb_cyc),
    .wb_stb_i   (wb_stb),
    .wb_we_i    (wb_we),
    .wb_adr_i   (wb_adr),
    .wb_ack_o   (wb_ack),
    .clk_i      (CAN_clk),
    .rx_i       (can_rx_i),
    .tx_o       (can_tx_o),
    .irq_on     (can_irq),
    .bus_off_on (),
    .clkout_o   ()
);

// ============================================================
// 4.  FSM state definitions
// ============================================================

// Init FSM (widened to 4 bits: now 9 states instead of 7)
localparam  INIT_IDLE       = 4'd0,
            INIT_SET_RST    = 4'd1,
            INIT_BTR0       = 4'd2,
            INIT_BTR1       = 4'd3,
            INIT_CDR        = 4'd4,
            INIT_ACF        = 4'd5,   // NEW: acceptance code + mask, 8 writes
            INIT_IER        = 4'd6,   // NEW: interrupt enable register
            INIT_CLR_RST    = 4'd7,
            INIT_DONE       = 4'd8;

// Main FSM
localparam  MAIN_IDLE       = 4'd0,
            MAIN_RD_IRQ     = 4'd1,
            MAIN_RD_FI      = 4'd2,
            MAIN_RD_ID1     = 4'd3,
            MAIN_RD_ID2     = 4'd4,
            MAIN_RD_DATA    = 4'd5,
            MAIN_REL_BUF    = 4'd6,
            MAIN_TX_CHK     = 4'd7,
            MAIN_TX_WR      = 4'd8,
            MAIN_TX_SEND    = 4'd9,
            MAIN_TX_WAIT    = 4'd10;

// ============================================================
// 5.  Init FSM — state register only (no bus driving here)
// ============================================================
reg [3:0]  init_state;
reg        init_done;
reg [2:0]  acf_idx;     // NEW: indexes the 8 acceptance code/mask writes

// "Next" Wishbone outputs requested by the init FSM
reg [7:0] init_wb_adr;
reg [7:0] init_wb_wdat;
reg       init_wb_we;
reg       init_wb_cyc;
reg       init_wb_stb;

always @(posedge CAN_clk) begin
    if (rst) begin
        init_state <= INIT_IDLE;
        init_done  <= 1'b0;
        acf_idx    <= 3'd0;
    end else if (!init_done) begin
        case (init_state)

            INIT_IDLE: begin
                init_state <= INIT_SET_RST;
            end

            // addr=0  data=0x01 → enter reset mode (RR=1)
            INIT_SET_RST: begin
                if (wb_ack) init_state <= INIT_BTR0;
            end

            // addr=6  data=0x41 → BTR0: prescaler=1, SJW=2
            INIT_BTR0: begin
                if (wb_ack) init_state <= INIT_BTR1;
            end

            // addr=7  data=0x25 → BTR1: TSEG1=6 TQ, TSEG2=3 TQ
            //         (10 TQ/bit total, 70% sample point @ 500 kbps)
            INIT_BTR1: begin
                if (wb_ack) init_state <= INIT_CDR;
            end

            // addr=31 data=0x88 → Clock Divider: extended mode ON
            INIT_CDR: begin
                if (wb_ack) begin
                    init_state <= INIT_ACF;
                    acf_idx    <= 3'd0;
                end
            end

            // addr=16..19 data=0x00 (Acceptance Code 0-3)
            // addr=20..23 data=0xFF (Acceptance Mask 0-3, accept all)
            // addr = 16 + acf_idx covers both ranges (see comb block below)
            INIT_ACF: begin
                if (wb_ack) begin
                    if (acf_idx == 3'd7) begin
                        init_state <= INIT_IER;
                    end else begin
                        acf_idx <= acf_idx + 3'd1;
                    end
                end
            end

            // addr=4  data=0x03 → IER: RIE | TIE
            INIT_IER: begin
                if (wb_ack) init_state <= INIT_CLR_RST;
            end

            // addr=0  data=0x08 → leave reset mode (RR=0), AFM=1
            //         (AFM can only latch while reset_mode is still
            //          1 at the moment of the write, which holds true
            //          right up until this exact write takes effect)
            INIT_CLR_RST: begin
                if (wb_ack) begin
                    init_state <= INIT_DONE;
                    init_done  <= 1'b1;
                end
            end

            INIT_DONE: ; // stay here

            default: init_state <= INIT_IDLE;
        endcase
    end
end

// Combinatorial: init FSM's desired bus outputs
always @(*) begin
    // defaults: deassert bus
    init_wb_adr  = 8'd0;
    init_wb_wdat = 8'h00;
    init_wb_we   = 1'b0;
    init_wb_cyc  = 1'b0;
    init_wb_stb  = 1'b0;

    /*
                VERIFIED (USER FLAG): standard registered Wishbone
                single-cycle write handshake. we/cyc/stb assert as soon
                as the FSM enters a write state and stay asserted every
                cycle until wb_ack pulses; the cycle after that, !wb_ack
                goes false and they deassert. That window has to stay
                open across can_top.v's cs_sync chain (a 2-3 cycle
                synchroniser gated on wb_cyc & wb_stb before wb_ack_o
                ever pulses), which is exactly what !wb_ack provides.
                */

    if (!init_done) begin
        case (init_state)
            INIT_SET_RST: begin
                /*
                ANSWERED (USER FLAG): RIE/TIE are deliberately deferred
                to INIT_IER (addr4=0x03), which runs after INIT_CDR has
                already set extended_mode=1. addr4 only behaves as the
                Interrupt Enable Register once extended_mode is active
                (Table 16); while still in BasicCAN addressing (as we
                are at this exact step), addr4 means something else
                entirely (Acceptance Code 0, Table 1). Reset Mode entry
                itself carries no interrupt-enable semantics in either
                mode, so addr0=0x01 alone is correct here.
                */
                init_wb_adr  = 8'd0;
                init_wb_wdat = 8'h01;
                init_wb_we   = !wb_ack;
                init_wb_cyc  = !wb_ack;
                init_wb_stb  = !wb_ack;
            end
            INIT_BTR0: begin
                /*
                VERIFIED (USER FLAG): field positions checked against
                the datasheet's generic register table -- BTR0.7:6=SJW,
                BTR0.5:0=BRP. 0x41 = SJW field 1 (=2 TQ), BRP field 1
                (prescale factor 2). BTR1.7=SAM, BTR1.6:4=TSEG2,
                BTR1.3:0=TSEG1; 0x25 = TSEG2 field 2 (=3 TQ), TSEG1
                field 5 (=6 TQ). 1(sync)+6+3 = 10 TQ/bit, matching the
                500 kbps calculation in the FIX (2026-06-19) note above.
                */
                init_wb_adr  = 8'd6;
                init_wb_wdat = 8'h41;
                init_wb_we   = !wb_ack;
                init_wb_cyc  = !wb_ack;
                init_wb_stb  = !wb_ack;
            end
            INIT_BTR1: begin
                init_wb_adr  = 8'd7;
                init_wb_wdat = 8'h25;   // TSEG1=6 TQ, TSEG2=3 TQ -> 500 kbps @ 20 MHz
                init_wb_we   = !wb_ack;
                init_wb_cyc  = !wb_ack;
                init_wb_stb  = !wb_ack;
            end
            INIT_CDR: begin
                /*
                VERIFIED (USER FLAG): Table 49 (CDR, addr31) -- bit7
                "CAN mode" (0=BasicCAN, 1=PeliCAN), bit3 "clock off".
                0x88 = 1000_1000: bit7=1 selects the extended/PeliCAN
                address map this whole init sequence (and the main FSM)
                depends on; bit3=1 disables the CLKOUT pin, which is
                unused here (clkout_o is left unconnected in the
                can_top instantiation below) and harmless either way.
                */

                init_wb_adr  = 8'd31;
                init_wb_wdat = 8'h88;
                init_wb_we   = !wb_ack;
                init_wb_cyc  = !wb_ack;
                init_wb_stb  = !wb_ack;
            end
            INIT_ACF: begin
                // acf_idx 0-3 -> addr 16-19 (Acceptance Code 0-3), data 0x00
                // acf_idx 4-7 -> addr 20-23 (Acceptance Mask 0-3), data 0xFF

                /*
                VERIFIED (USER FLAG): addr16-23 is correct, NOT addr4/5.
                addr4/5 is where the Acceptance Code/Mask live only in
                BasicCAN mode (Table 1) -- but INIT_CDR (previous state)
                already set extended_mode=1 via CDR.7, so by the time
                this state runs, can_registers.v decodes addr16-19 as
                Acceptance Code 0-3 and addr20-23 as Acceptance Mask
                0-3 (Table 10's reset-mode column; see we_acceptance_
                code_0..3 / we_acceptance_mask_0..3 in can_registers.v,
                each gated "extended_mode & (addr==16/17/18/19)" or
                "...==20/21/22/23"). addr4/5 would only be right if
                extended_mode were still 0 at this point.
                */
                init_wb_adr  = 8'd16 + {5'd0, acf_idx};
                init_wb_wdat = (acf_idx < 3'd4) ? 8'h00 : 8'hFF;
                init_wb_we   = !wb_ack;
                init_wb_cyc  = !wb_ack;
                init_wb_stb  = !wb_ack;
            end
            INIT_IER: begin
                /*
                VERIFIED (USER FLAG): addr4 is correct, NOT addr3.
                addr3 in Table 10 is the Interrupt Register (IR) --
                read-only, already correctly read by MAIN_RD_IRQ below.
                IER is addr4 (Table 16), and that's only true once
                extended_mode=1 (already set by INIT_CDR). BasicCAN
                mode has no separate IER at all -- it has only a single
                receive-interrupt-enable bit packed into the Control
                register -- so there's no BasicCAN-mode address this
                write could be confused with at d3 either.
                */
                init_wb_adr  = 8'd4;
                init_wb_wdat = 8'h03;   // RIE | TIE
                init_wb_we   = !wb_ack;
                init_wb_cyc  = !wb_ack;
                init_wb_stb  = !wb_ack;
            end
            INIT_CLR_RST: begin
                /*
                VERIFIED (USER FLAG): 0x08 is correct, not an "Error
                Interrupt Enable" write. This targets the Mode register
                (addr0, Table 12, since extended_mode=1): bit0=RM
                (Reset Mode) -- 0 here leaves reset mode; bit3=AFM
                (Acceptance Filter Mode) -- 1 selects single-filter
                mode, matching the single 32-bit accept-all filter
                programmed in INIT_ACF. EIE (Error Warning Interrupt
                Enable) is a different bit, IER.2 (Table 16), and isn't
                touched by this write at all.
                */

                init_wb_adr  = 8'd0;
                init_wb_wdat = 8'h08;   // RR=0, AFM=1
                init_wb_we   = !wb_ack;
                init_wb_cyc  = !wb_ack;
                init_wb_stb  = !wb_ack;
            end
            default: ; // keep defaults
        endcase
    end
end

// ============================================================
// 6.  Main FSM — state only
// ============================================================
reg  [3:0]  main_state;

// RX working registers
reg  [7:0]  rx_frame_info;
reg  [3:0]  rx_dlc;
reg  [10:0] rx_id;
reg  [7:0]  rx_data [0:7];
reg  [3:0]  byte_idx;

// TX status
reg         tx_done_r;
reg         tx_busy_r;

// Latch CAN_IN when send_i pulses
reg [103:0] can_in_latch;
reg         send_pending;

// DLC clamped to 8, used when packing the TX Frame Information byte
wire [3:0] tx_dlc_clamped = (can_in_latch[92:89] > 4'd8) ? 4'd8 : can_in_latch[92:89];

assign tx_done_o = tx_done_r;
assign tx_busy_o = tx_busy_r;

// Capture send request
always @(posedge CAN_clk) begin
    if (rst) begin
        send_pending <= 1'b0;
        can_in_latch <= 104'd0;
    end else if (send_i && !send_pending && !tx_busy_r) begin
        can_in_latch <= CAN_IN;
        send_pending <= 1'b1;
    end else if (main_state == MAIN_RD_IRQ && wb_ack && wb_rdat[1]) begin
        // BUG FIX (2026-07-03), found from a real .vcd trace (not just
        // code inspection): this used to be "else if (tx_done_r)".
        // tx_done_r is a single-cycle pulse set THIS SAME edge inside
        // the main FSM's MAIN_RD_IRQ/TI branch below -- but this block
        // is a SEPARATE always block, so on that edge it still reads
        // tx_done_r's OLD (pre-edge) value (0), via standard
        // non-blocking-assignment semantics. send_pending only actually
        // cleared one cycle later. Problem: MAIN_IDLE (main_state==0)
        // is entered on that SAME edge tx_done_r first pulses, and
        // evaluates send_pending on the VERY NEXT edge -- exactly the
        // one edge before the old code's clear took effect. MAIN_IDLE
        // saw a stale send_pending==1, decided a new send was queued,
        // and jumped straight back into MAIN_TX_CHK -- silently
        // re-transmitting the SAME buffered frame a second time with
        // no second send_i pulse. Confirmed in simulation: Node A's
        // main_state went TX_CHK->...->IDLE->TX_CHK->...->IDLE and
        // tx_done_o pulsed twice for a single send_i, ~182us apart.
        // Fix: mirror the exact TI-detection condition here (same
        // wb_ack/wb_rdat read used by the main FSM) so send_pending
        // clears on the SAME edge as tx_done_r, not one edge late.
        send_pending <= 1'b0;
    end
end

// "Next" Wishbone outputs requested by main FSM
reg [7:0] main_wb_adr;
reg [7:0] main_wb_wdat;
reg       main_wb_we;
reg       main_wb_cyc;
reg       main_wb_stb;

always @(posedge CAN_clk) begin
    if (rst || !init_done) begin
        main_state    <= MAIN_IDLE;
        can_out_valid <= 1'b0;
        tx_done_r     <= 1'b0;
        tx_busy_r     <= 1'b0;
        byte_idx      <= 4'd0;
        CAN_OUT       <= 120'd0;
    end else begin

        can_out_valid <= 1'b0;
        tx_done_r     <= 1'b0;

        case (main_state)

            MAIN_IDLE: begin
                if (!can_irq) begin
                    main_state <= MAIN_RD_IRQ;
                end else if (send_pending && !tx_busy_r) begin
                    main_state <= MAIN_TX_CHK;
                end
            end

            MAIN_RD_IRQ: begin
                /*
                VERIFIED GOOD (USER FLAG): matches Table 15 (IR,
                addr3) -- bit0=RI (Receive Interrupt), bit1=TI
                (Transmit Interrupt).
                */
                if (wb_ack) begin
                    if (wb_rdat[0]) begin
                        main_state <= MAIN_RD_FI;
                    end else if (wb_rdat[1]) begin
                        tx_done_r  <= 1'b1;
                        tx_busy_r  <= 1'b0;
                        main_state <= MAIN_IDLE;
                    end else begin
                        main_state <= MAIN_IDLE;
                    end
                end
            end

            MAIN_RD_FI: begin
                if (wb_ack) begin
                    rx_frame_info <= wb_rdat;
                    rx_dlc        <= (wb_rdat[3:0] > 4'd8) ? 4'd8 : wb_rdat[3:0];
                    main_state    <= MAIN_RD_ID1;
                end
            end

            MAIN_RD_ID1: begin
                if (wb_ack) begin
                    rx_id[10:3] <= wb_rdat[7:0];
                    main_state  <= MAIN_RD_ID2;
                end
            end

            MAIN_RD_ID2: begin
                if (wb_ack) begin
                    rx_id[2:0] <= wb_rdat[7:5];
                    byte_idx   <= 4'd0;
                    main_state <= (rx_dlc > 4'd0) ? MAIN_RD_DATA : MAIN_REL_BUF;
                end
            end

            MAIN_RD_DATA: begin
                if (wb_ack) begin
                    rx_data[byte_idx] <= wb_rdat;
                    if (byte_idx == rx_dlc - 1) begin
                        main_state <= MAIN_REL_BUF;
                    end else begin
                        byte_idx   <= byte_idx + 4'd1;
                    end
                end
            end

            MAIN_REL_BUF: begin
                if (wb_ack) begin
                    CAN_OUT[119:109] <= rx_id;
                    CAN_OUT[108:105] <= rx_dlc;
                    CAN_OUT[104:97]  <= rx_data[0];
                    CAN_OUT[96:89]   <= rx_data[1];
                    CAN_OUT[88:81]   <= rx_data[2];
                    CAN_OUT[80:73]   <= rx_data[3];
                    CAN_OUT[72:65]   <= rx_data[4];
                    CAN_OUT[64:57]   <= rx_data[5];
                    CAN_OUT[56:49]   <= rx_data[6];
                    CAN_OUT[48:41]   <= rx_data[7];
                    CAN_OUT[40]      <= rx_frame_info[6];
                    CAN_OUT[39:33]   <= 7'd0;
                    CAN_OUT[32]      <= 1'b1;
                    CAN_OUT[31:0]    <= 32'd0;
                    can_out_valid    <= 1'b1;
                    main_state       <= MAIN_IDLE;
                end
            end

            MAIN_TX_CHK: begin
                /*
                VERIFIED GOOD (USER FLAG): SR.2 = TBS (Transmit
                Buffer Status), Table 14.
                */
                if (wb_ack) begin
                    if (wb_rdat[2]) begin
                        byte_idx   <= 4'd0;
                        tx_busy_r  <= 1'b1;
                        main_state <= MAIN_TX_WR;
                    end else begin
                        main_state <= MAIN_TX_CHK;
                    end
                end
            end

            MAIN_TX_WR: begin
                if (wb_ack) begin
                    if (byte_idx == 4'd10) begin
                        main_state <= MAIN_TX_SEND;
                    end else begin
                        byte_idx <= byte_idx + 4'd1;
                    end
                end
            end

            MAIN_TX_SEND: begin
                if (wb_ack) main_state <= MAIN_TX_WAIT;
            end

            MAIN_TX_WAIT: begin
                if (!can_irq) begin
                    main_state <= MAIN_RD_IRQ;
                end
            end

            default: main_state <= MAIN_IDLE;
        endcase
    end
end

// Combinatorial: main FSM's desired bus outputs
always @(*) begin
    // defaults
    main_wb_adr  = 8'd0;
    main_wb_wdat = 8'h00;
    main_wb_we   = 1'b0;
    main_wb_cyc  = 1'b0;
    main_wb_stb  = 1'b0;

    case (main_state)
        MAIN_RD_IRQ: begin

            /*
            VERIFIED GOOD (USER FLAG): IR (addr3) is read-only in
            operating mode, Table 15.
            */
            main_wb_adr  = 8'd3;
            main_wb_we   = 1'b0;
            main_wb_cyc  = !wb_ack;
            main_wb_stb  = !wb_ack;
        end
        MAIN_RD_FI: begin

            /*
            VERIFIED (USER FLAG): this is correct, and it's not
            reading "the transmit register" at all. Table 10 reuses
            addr16-26 for BOTH directions: writes there hit the TX
            buffer (Tables 25-27), but reads there -- in operating
            mode, with extended_mode=1 -- come from the RX buffer
            instead (Tables 34-36). can_top.v's data_out_fifo_selected
            mux is what does this: it's asserted whenever
            "extended_mode & !reset_mode & addr in [16,28]", which
            routes data_out to the RX FIFO output (data_out_fifo) and
            overrides whatever can_registers.v's own read mux would
            otherwise return for that same address. So this read
            pulls RX Frame Information (Table 34), exactly the data
            this state needs.
            */
            main_wb_adr  = 8'd16;
            main_wb_we   = 1'b0;
            main_wb_cyc  = !wb_ack;
            main_wb_stb  = !wb_ack;
        end
        MAIN_RD_ID1: begin

            /*
            VERIFIED (USER FLAG): addr17 read = RX identifier1
            (Table 35), not a transmit-buffer byte -- see the
            read/write address-sharing note in MAIN_RD_FI above.
            */
            main_wb_adr  = 8'd17;
            main_wb_we   = 1'b0;
            main_wb_cyc  = !wb_ack;
            main_wb_stb  = !wb_ack;
        end
        MAIN_RD_ID2: begin

            /*
            VERIFIED (USER FLAG): addr18 read = RX identifier2
            (Table 36, bits7:5=ID.20:18, bit4=RTR) -- same
            read/write address-sharing as MAIN_RD_FI above.
            */
            main_wb_adr  = 8'd18;
            main_wb_we   = 1'b0;
            main_wb_cyc  = !wb_ack;
            main_wb_stb  = !wb_ack;
        end
        MAIN_RD_DATA: begin

            /*
            VERIFIED (USER FLAG): addr19+byte_idx read = RX data
            byte1..8 (Table 34/36's READ column), continuing through
            addr26 for the 8th data byte. It's the receive buffer's
            data field at those addresses in operating mode, not the
            transmit buffer's -- see the read/write address-sharing
            note in MAIN_RD_FI above; reads and writes at addr16-26
            go to different physical buffers (RX FIFO vs TX buffer).
            */
            main_wb_adr  = 8'd19 + {4'd0, byte_idx};
            main_wb_we   = 1'b0;
            main_wb_cyc  = !wb_ack;
            main_wb_stb  = !wb_ack;
        end
        MAIN_REL_BUF: begin
            /*
            VERIFIED GOOD (USER FLAG): CMR.2 = RRB (Release Receive
            Buffer), Table 13.
            */
            main_wb_adr  = 8'd1;
            main_wb_wdat = 8'h04;
            main_wb_we   = 1'b1;
            main_wb_cyc  = !wb_ack;
            main_wb_stb  = !wb_ack;
        end
        MAIN_TX_CHK: begin
            main_wb_adr  = 8'd2;
            main_wb_we   = 1'b0;
            main_wb_cyc  = !wb_ack;
            main_wb_stb  = !wb_ack;
        end
        MAIN_TX_WR: begin
            main_wb_we   = 1'b1;
            main_wb_cyc  = !wb_ack;
            main_wb_stb  = !wb_ack;
            case (byte_idx)
                // DLC clamped to 8 here too, mirroring the Rx-side clamp,
                // in case CAN_IN is ever loaded with an out-of-range DLC.
                /*
                VERIFIED (USER FLAG): addr10-19 is the BasicCAN-mode
                TX buffer (Table 1). This design runs in extended/
                PeliCAN mode (extended_mode=1, set by INIT_CDR before
                this ever runs), so the TX buffer for a standard
                (11-bit) frame sits at addr16 (frame info) through
                addr26 (8th data byte) -- Table 10 / Tables 25-27 --
                exactly the range coded below.
                */
                4'd0:  begin
                           // BUG FIX (2026-07-02), verified by simulation:
                           // the previous ("06-29 VERIFIED") version of this
                           // file bit-reversed DLC into the pre-can_ibo byte
                           // (upper nibble), on the theory that the reversal
                           // needed compensating for. It doesn't. can_ibo.v's
                           // relabeling plus the LSB-first walk that
                           // extended_chain_std/ext's tx_pointer performs
                           // through r_tx_data_0[7:4] (can_bsp.v ~line
                           // 1965-1968) put the field back in natural,
                           // non-reversed order by the time it reaches the
                           // wire. DLC just needs to be written straight into
                           // the LOWER nibble here, no bit-reversal at all --
                           // upper nibble don't-care. (Both this and the
                           // reversed variant were tried against the actual
                           // Icarus loopback sim; only this one produces a
                           // correct DLC on the wire -- confirmed ID=0x055,
                           // DLC=5, DATA=aa bb cc dd ee all decoded correctly
                           // at Node B, "ALL CHECKS PASSED.")
                           main_wb_adr  = 8'd16;
                           main_wb_wdat = {4'b0000, tx_dlc_clamped[3:0]};
                       end
                4'd1:  begin main_wb_adr = 8'd17; main_wb_wdat = can_in_latch[103:96];         end
                4'd2:  begin main_wb_adr = 8'd18; main_wb_wdat = {can_in_latch[95:93], 5'b0};  end
                4'd3:  begin main_wb_adr = 8'd19; main_wb_wdat = can_in_latch[88:81];          end
                4'd4:  begin main_wb_adr = 8'd20; main_wb_wdat = can_in_latch[80:73];          end
                4'd5:  begin main_wb_adr = 8'd21; main_wb_wdat = can_in_latch[72:65];          end
                4'd6:  begin main_wb_adr = 8'd22; main_wb_wdat = can_in_latch[64:57];          end
                4'd7:  begin main_wb_adr = 8'd23; main_wb_wdat = can_in_latch[56:49];          end
                4'd8:  begin main_wb_adr = 8'd24; main_wb_wdat = can_in_latch[48:41];          end
                4'd9:  begin main_wb_adr = 8'd25; main_wb_wdat = can_in_latch[40:33];          end
                4'd10: begin main_wb_adr = 8'd26; main_wb_wdat = can_in_latch[32:25];          end
                default: begin main_wb_adr = 8'd16; main_wb_wdat = 8'h00; end
            endcase
        end
        MAIN_TX_SEND: begin
            /*
                VERIFIED GOOD (USER FLAG): CMR.0 = TR (Transmission
                Request), Table 13.
                */
            main_wb_adr  = 8'd1;
            main_wb_wdat = 8'h01;
            main_wb_we   = 1'b1;
            main_wb_cyc  = !wb_ack;
            main_wb_stb  = !wb_ack;
        end
        default: ; // keep defaults (IDLE, WAIT, etc.)
    endcase
end

// ============================================================
// 7.  Single registered Wishbone bus driver
//     Init FSM has priority while !init_done.
// ============================================================
always @(posedge CAN_clk) begin
    if (rst) begin
        wb_adr  <= 8'd0;
        wb_wdat <= 8'h00;
        wb_we   <= 1'b0;
        wb_cyc  <= 1'b0;
        wb_stb  <= 1'b0;
    end else if (!init_done) begin
        wb_adr  <= init_wb_adr;
        wb_wdat <= init_wb_wdat;
        wb_we   <= init_wb_we;
        wb_cyc  <= init_wb_cyc;
        wb_stb  <= init_wb_stb;
    end else begin
        wb_adr  <= main_wb_adr;
        wb_wdat <= main_wb_wdat;
        wb_we   <= main_wb_we;
        wb_cyc  <= main_wb_cyc;
        wb_stb  <= main_wb_stb;
    end
end

endmodule

