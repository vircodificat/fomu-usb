// Fomu UART-over-USB PoC — PHY-level testbench.
// Part of ~/projects/fomu-usb (see FOMU_UART_OVER_USB_PLANv2.md §7).
// Hand-written Verilog-2005 for iverilog.
//
// Wires the BFM's pad driver straight into \usb_phy::RxPhy + \usb_rx::RxPacketCore,
// and loops the core's usb_tx_phy output back onto the same nets (via a
// tri-state driver, like the SB_IO would): BFM-sent packets must decode
// with correct PID/addr/EP/bytes/CRC, and core-sent packets must be
// captured byte-identically by the BFM's independent receiver (and by
// the core's own RX chain).  Covers stuffing edge cases (64 x 0xFF),
// max-length (64 B) packets, ZLPs, handshakes, SOF and a bad-CRC packet.
`timescale 1ns/1ps

module tb_usb_phy;
    reg clk = 0;
    always #10.416 clk = ~clk;      // 48 MHz
    reg rst = 1'b1;

    wire usb_dp, usb_dn;
    pullup(usb_dp);                  // D+ pull-up: idle J when undriven
    pulldown(usb_dn);

    integer errors = 0;

    // ------------------------------------------------------------------
    // core RX chain
    // ------------------------------------------------------------------
    // RxPhy's `rx.event` is the packet event stream, Valid[usb_phy::RxEvent],
    // packed as [5:0]: @Valid tag[1:0] (= 2'b10, same as the tk/dt
    // records), then the RxEvent payload [5:2] -- a 3-bit one-hot arm
    // tag (#Bit = 3'b001 / #Sop = 3'b010 / #Eop = 3'b100) with the
    // data bit above it ([5]).
    wire [5:0] rx_out;
    wire rx_perr, rx_breset;
    wire [3:0] rx_state;
    \usb_phy::RxPhy rxphy(
        .clock(clk), .reset(rst),
        .dp(usb_dp), .dn(usb_dn),
        .\rx.event (rx_out), .\rx.error (rx_perr),
        .state(rx_state), .bus_reset(rx_breset));

    // The one decoded-packet lane: Valid[usb_types::RxPacketInfo], a LEVEL (one
    // packet lifetime: @Valid from the packet's EOP, cleared at the next
    // SOP).  Packed as [31:0]: @Valid tag[1:0] (= 2'b10), union tag[4:2]
    // (one-hot: 001=Token / 010=Data / 100=Handshake), then pid[8:5].
    // The union variants pack from the MSB, so TokenRec (27 b) and
    // DataRec (15 b) land at DIFFERENT offsets: token crc_ok[9],
    // addr[16:10], endp[20:17], frame[31:21]; data crc_ok[16],
    // len[15:9].
    wire [31:0] pkt;
    // The registered token facts, usb_types::TokenFacts packed as
    // {endp[9:6], pid[5:2], ours[1], edge[0]}.
    wire [9:0] tok;
    wire tok_edge_r        = tok[0];
    wire tok_match_r       = tok[1];
    wire [3:0] tok_pid_r   = tok[5:2];
    wire [3:0] tok_endp_r  = tok[9:6];
    wire [6:0] dev_addr = 7'd3;    // matches the T1 SETUP token's addr
    // rx packet payload capture (off-fabric interface): flopped head
    // window + payload RAM read port; the TB drives the read address
    // (reg) and streams the RAM out into s_dt_data for the payload
    // checks (snap_dt task)
    wire [63:0] dt_head;
    wire [7:0]  dt_rd_data;
    reg  [5:0]  dt_rd_addr = 6'd0;
    \usb_rx::RxPacketCore rxpkt(
        .clock(clk), .reset(rst), .bus_reset(rx_breset),
        .dt_rd_addr(dt_rd_addr), .dev_addr(dev_addr),
        .\rx.event (rx_out), .\rx.error (rx_perr),
        .pkt(pkt),
        .tok(tok), .dat(),
        // the head bytes are also exported one-by-one; dt_head carries
        // the same bytes concatenated, so these are left unconnected
        .head0(), .head1(), .head2(), .head3(),
        .head4(), .head5(), .head6(), .head7(),
        .dt_head(dt_head), .dt_rd_data(dt_rd_data));

    // the lane is LEVEL, not pulsed: gate the captures with a rising-edge
    // detect so a stale lane value never re-triggers a wait
    reg pkt_valid_prev = 1'b0;
    always @(posedge clk) pkt_valid_prev <= (pkt[1:0] == 2'b10);
    wire pkt_new = (pkt[1:0] == 2'b10) && !pkt_valid_prev;

    wire [2:0] pkt_tag = pkt[4:2];
    wire tk_valid   = pkt_new && (pkt_tag == 3'b001);
    wire [3:0] tk_pid    = pkt[8:5];
    wire [6:0] tk_addr   = pkt[16:10];
    wire [3:0] tk_endp   = pkt[20:17];
    wire [10:0] tk_frame = pkt[31:21];
    wire       tk_crc_ok = pkt[9];
    wire dt_valid   = pkt_new && (pkt_tag == 3'b010);
    wire [3:0] dt_pid    = pkt[8:5];
    wire [6:0] dt_len    = pkt[15:9];
    wire       dt_crc_ok = pkt[16];
    wire hs_valid = pkt_new && (pkt_tag == 3'b100);
    wire [3:0] hs_pid = pkt[8:5];

    // ------------------------------------------------------------------
    // core TX, tri-stated onto the same nets (as SB_IO would)
    // ------------------------------------------------------------------
    reg tx_start = 1'b0;
    reg [3:0] tx_pid = 4'h0;
    reg [6:0] tx_len = 7'd0;
    reg [7:0] tx_bytes [0:63];
    wire [6:0] fetch_addr;
    wire [7:0] tx_byte = tx_bytes[fetch_addr[5:0]];   // tx_bytes is [0:63]
    wire tx_done, dut_dp, dut_dn, dut_oe;
    // The start record travels as pulsed Valid[TxRec], packed like the
    // tk/dt records above: tag[1:0] (@Valid = 2'b10), pid[5:2],
    // len[12:6].  @Valid is a 1-clock pulse (same contract as tk/dt):
    // held high, the packer would re-arm a packet every time the
    // engine's FSM returns to Idle.
    wire [12:0] tx_rec = tx_start ? {tx_len, tx_pid, 2'b10} : 13'd1;
    // The TX chain split, wired exactly as usb_core::UsbCore wires it:
    // TxPacket (packet record + payload fetch -> raw bit stream) above
    // TxPhy (raw bit stream -> pad drive).  raw_bit is a Valid[Bit]
    // stream packed as [2:0]: tag[1:0] (@Valid = 2'b10), bit[2].
    wire        pack_start, pack_ready, tx_consume;
    wire [2:0]  pack_raw_bit;
    \usb_tx::TxPacket packer(
        .clock(clk), .reset(rst),
        .tx_start(tx_rec),
        .\tx.ready (pack_ready), .\tx.consume (tx_consume),
        .\tx.start (pack_start), .\tx.raw_bit (pack_raw_bit),
        .\tx.done (tx_done),
        .\fetch.addr (fetch_addr), .\fetch.data (tx_byte));
    \usb_phy::TxPhy txphy(
        .clock(clk), .reset(rst),
        .\tx.start (pack_start), .\tx.raw_bit (pack_raw_bit),
        .\tx.ready (pack_ready), .\tx.consume (tx_consume),
        .\tx.done (tx_done),
        .dp(dut_dp), .dn(dut_dn), .output_enable(dut_oe));
    assign usb_dp = dut_oe ? dut_dp : 1'bz;
    assign usb_dn = dut_oe ? dut_dn : 1'bz;

    usb_host_bfm host(.clk(clk), .usb_dp(usb_dp), .usb_dn(usb_dn));

    // ------------------------------------------------------------------
    // helpers
    // ------------------------------------------------------------------
    task check(input cond, input [1023:0] msg);
    begin
        if (cond !== 1'b1) begin
            errors = errors + 1;
            $display("FAIL: %0s", msg);
        end
    end
    endtask

    // sticky capture of 1-clk pulses: pulses may land inside any wait
    // window, so every pulse is latched into a flag + shadow fields
    reg saw_tk, saw_dt, saw_cap;
    reg [3:0]  s_tk_pid, s_dt_pid;
    reg [6:0]  s_tk_addr, s_dt_len;
    reg [3:0]  s_tk_endp;
    reg [10:0] s_tk_frame;
    reg        s_tk_crc, s_dt_crc;
    reg [511:0] s_dt_data;      // streamed from the payload RAM (snap_dt)
    reg [63:0]  s_dt_head;      // flopped head window, shadowed at dt_valid
    reg [3:0]  s_cap_pid;
    reg        s_cap_is_data, s_cap_crc;
    reg [6:0]  s_cap_len;
    reg [7:0]  s_cap_bytes [0:63];

    always @(posedge clk) if (tk_valid) begin
        saw_tk <= 1'b1;
        s_tk_pid   <= tk_pid;
        s_tk_addr  <= tk_addr;
        s_tk_endp  <= tk_endp;
        s_tk_frame <= tk_frame;
        s_tk_crc   <= tk_crc_ok;
    end
    always @(posedge clk) if (dt_valid) begin
        saw_dt <= 1'b1;
        s_dt_pid  <= dt_pid;
        s_dt_len  <= dt_len;
        s_dt_crc  <= dt_crc_ok;
        s_dt_head <= dt_head;
    end
    integer cb;
    always @(posedge clk) if (host.cap_valid) begin
        saw_cap <= 1'b1;
        s_cap_pid      <= host.cap_pid;
        s_cap_is_data  <= host.cap_is_data;
        s_cap_crc      <= host.cap_crc_ok;
        s_cap_len      <= host.cap_len;
        for (cb = 0; cb < 64; cb = cb + 1)
            s_cap_bytes[cb] <= host.cap_bytes[cb];
    end

    task clear_flags;
    begin
        @(posedge clk); #1;
        saw_tk = 1'b0; saw_dt = 1'b0; saw_cap = 1'b0;
        got_dt_crc_ok = 1'b0;
    end
    endtask

    // (no 'disable' early loop exits: Verilator doesn't support them in
    // tasks; plain while loops with a done flag instead)
    task wait_tk(input integer timeout, output ok);
        integer t;
    begin
        ok = 0;
        t = 0;
        while ((t < timeout) && (ok !== 1'b1)) begin
            @(posedge clk); #1;
            if (saw_tk === 1'b1) ok = 1;
            t = t + 1;
        end
    end
    endtask
    task wait_dt(input integer timeout, output ok);
        integer t;
    begin
        ok = 0;
        t = 0;
        while ((t < timeout) && (ok !== 1'b1)) begin
            @(posedge clk); #1;
            if (saw_dt === 1'b1) ok = 1;
            t = t + 1;
        end
    end
    endtask
    task wait_cap(input integer timeout, output ok);
        integer t;
    begin
        ok = 0;
        t = 0;
        while ((t < timeout) && (ok !== 1'b1)) begin
            @(posedge clk); #1;
            if (saw_cap === 1'b1) ok = 1;
            t = t + 1;
        end
    end
    endtask

    // stream the rx packet payload RAM out into s_dt_data (the payload
    // capture is off-fabric now): present dt_rd_addr = i, sample the
    // registered read dt_rd_data one clk later
    task snap_dt;
        integer i;
        reg [5:0] ra;
    begin
        ra = 6'd0;
        for (i = 0; i < 64; i = i + 1) begin
            @(posedge clk); #1;
            dt_rd_addr = ra;
            @(posedge clk); #1;
            s_dt_data[8*i +: 8] = dt_rd_data;
            ra = ra + 6'd1;
        end
    end
    endtask

    reg ok;
    reg got_dt_crc_ok;

    // track any dt_valid with crc_ok (for the negative test)
    always @(posedge clk)
        if (dt_valid && dt_crc_ok) got_dt_crc_ok <= 1'b1;

    // fill tx_bytes with a payload pattern (8-bit running counter: an
    // 8-bit + integer ADD trips Verilator's width warnings)
    task fill_tx(input integer n, input [7:0] base);
        integer i;
        reg [7:0] pat;
    begin
        pat = base;
        for (i = 0; i < 64; i = i + 1) begin
            if (i < n) tx_bytes[i] = pat;
            else       tx_bytes[i] = 8'h00;
            pat = pat + 8'd1;
        end
    end
    endtask

    integer i;
    reg [7:0] expb;       // 8-bit expected-value temp for byte checks

    initial begin
        got_dt_crc_ok = 1'b0;
        host.host_fail = 1'b0;
        repeat (8) @(posedge clk);
        rst = 1'b0;
        host.host_idle(64);

        // ---------------------------------------------------------------
        clear_flags;
        $display("--- T1: token decode (SETUP addr=3 ep=0)");
        host.host_send_token(4'hD, 7'd3, 4'd0);
        wait_tk(4096, ok);
        check(ok, "T1: no tk_valid for SETUP token");
        if (ok) begin
            check(s_tk_pid === 4'hD, "T1: tk_pid");
            check(s_tk_addr === 7'd3, "T1: tk_addr");
            check(s_tk_endp === 4'd0, "T1: tk_endp");
            check(s_tk_crc === 1'b1, "T1: tk_crc_ok");
            // the registered shared decode: addr 3 == dev_addr, good CRC
            @(posedge clk); #1;
            check(tok_match_r === 1'b1, "T1: tok_match_r");
            check(tok_pid_r === 4'hD, "T1: tok_pid_r");
            check(tok_endp_r === 4'd0, "T1: tok_endp_r");
        end
        host.host_idle(32);

        // ---------------------------------------------------------------
        clear_flags;
        $display("--- T2: SOF decode (frame=1234)");
        host.host_sof(11'd1234);
        wait_tk(4096, ok);
        check(ok, "T2: no tk_valid for SOF");
        if (ok) begin
            check(s_tk_pid === 4'h5, "T2: SOF pid");
            check(s_tk_frame === 11'd1234, "T2: SOF frame");
            check(s_tk_crc === 1'b1, "T2: SOF crc");
        end
        host.host_idle(32);

        // ---------------------------------------------------------------
        clear_flags;
        $display("--- T3: data packet decode (8-byte request shape)");
        host.host_data_bytes[0] = 8'h80; host.host_data_bytes[1] = 8'h06;
        host.host_data_bytes[2] = 8'h00; host.host_data_bytes[3] = 8'h01;
        host.host_data_bytes[4] = 8'h00; host.host_data_bytes[5] = 8'h00;
        host.host_data_bytes[6] = 8'h40; host.host_data_bytes[7] = 8'h00;
        host.host_data_len = 7'd8;
        host.host_send_data0;
        wait_dt(4096, ok);
        check(ok, "T3: no dt_valid for DATA0");
        if (ok) begin
            check(s_dt_pid === 4'h3, "T3: dt_pid DATA0");
            check(s_dt_len === 7'd8, "T3: dt_len");
            check(s_dt_crc === 1'b1, "T3: dt_crc_ok");
            // head window (flopped bytes 0..7 — what usb_ep0::Ep0 latches)
            for (i = 0; i < 8; i = i + 1)
                check(s_dt_head[8*i +: 8] === host.host_data_bytes[i],
                      "T3: payload head byte");
            // payload RAM (streamed out via the read port)
            snap_dt;
            for (i = 0; i < 8; i = i + 1)
                check(s_dt_data[8*i +: 8] === host.host_data_bytes[i],
                      "T3: payload byte");
        end
        host.host_idle(32);

        // ---------------------------------------------------------------
        clear_flags;
        $display("--- T4: bad-CRC data packet must not pass");
        got_dt_crc_ok = 1'b0;
        host.host_data_len = 7'd8;
        host.host_send_data_corrupt(4'h3);
        host.host_idle(256);
        check(got_dt_crc_ok === 1'b0, "T4: bad-CRC packet decoded as good");
        host.host_idle(32);

        // ---------------------------------------------------------------
        clear_flags;
        $display("--- T5: tx round-trip: DATA1, 16 B");
        fill_tx(16, 8'h41);
        tx_pid = 4'hB; tx_len = 7'd16;
        @(posedge clk); tx_start = 1'b1;
        @(posedge clk); tx_start = 1'b0;
        wait_cap(8192, ok);
        check(ok, "T5: BFM captured nothing");
        if (ok) begin
            check(s_cap_is_data === 1'b1, "T5: cap_is_data");
            check(s_cap_pid === 4'hB, "T5: cap_pid DATA1");
            check(s_cap_len === 7'd16, "T5: cap_len");
            check(s_cap_crc === 1'b1, "T5: cap_crc_ok");
            expb = 8'h41;
            for (i = 0; i < 16; i = i + 1) begin
                check(s_cap_bytes[i] === expb,
                      "T5: cap byte value");
                expb = expb + 8'd1;
            end
        end
        // the core's own RX must have decoded it identically
        wait_dt(256, ok);
        check(ok, "T5: core RX saw its own TX");
        if (ok) begin
            check(s_dt_len === 7'd16, "T5: core RX len");
            check(s_dt_crc === 1'b1, "T5: core RX crc");
            check(s_dt_pid === 4'hB, "T5: core RX pid");
            snap_dt;
            expb = 8'h41;
            for (i = 0; i < 16; i = i + 1) begin
                check(s_dt_data[8*i +: 8] === expb,
                      "T5: core RX byte");
                expb = expb + 8'd1;
            end
        end
        host.host_idle(64);

        // ---------------------------------------------------------------
        clear_flags;
        $display("--- T6: tx zero-length data packet (DATA0 ZLP)");
        tx_pid = 4'h3; tx_len = 7'd0;
        @(posedge clk); tx_start = 1'b1;
        @(posedge clk); tx_start = 1'b0;
        wait_cap(8192, ok);
        check(ok, "T6: BFM captured nothing");
        if (ok) begin
            check(s_cap_is_data === 1'b1, "T6: cap_is_data");
            check(s_cap_pid === 4'h3, "T6: cap_pid DATA0");
            check(s_cap_len === 7'd0, "T6: cap_len 0");
            check(s_cap_crc === 1'b1, "T6: cap_crc_ok (empty crc)");
        end
        host.host_idle(64);

        // ---------------------------------------------------------------
        clear_flags;
        $display("--- T7: tx handshake (STALL)");
        tx_pid = 4'hE; tx_len = 7'd0;
        @(posedge clk); tx_start = 1'b1;
        @(posedge clk); tx_start = 1'b0;
        wait_cap(8192, ok);
        check(ok, "T7: BFM captured nothing");
        if (ok) begin
            check(host.cap_is_data === 1'b0, "T7: cap_is_handshake");
            check(s_cap_pid === 4'hE, "T7: cap_pid STALL");
        end
        host.host_idle(64);

        // ---------------------------------------------------------------
        clear_flags;
        $display("--- T8: tx stuffing edge: 64 x 0xFF (512 consecutive 1s)");
        for (i = 0; i < 64; i = i + 1) tx_bytes[i] = 8'hFF;
        tx_pid = 4'h3; tx_len = 7'd64;
        @(posedge clk); tx_start = 1'b1;
        @(posedge clk); tx_start = 1'b0;
        wait_cap(16384, ok);
        check(ok, "T8: BFM captured nothing");
        if (ok) begin
            check(s_cap_len === 7'd64, "T8: cap_len 64");
            check(s_cap_crc === 1'b1, "T8: cap_crc_ok");
            for (i = 0; i < 64; i = i + 1)
                check(s_cap_bytes[i] === 8'hFF, "T8: 0xFF byte");
        end
        host.host_idle(64);

        // ---------------------------------------------------------------
        clear_flags;
        $display("--- T9: tx max-length mixed pattern (64 B)");
        fill_tx(64, 8'h00);
        tx_bytes[0] = 8'h00; tx_bytes[1] = 8'h01; tx_bytes[2] = 8'h02;
        tx_bytes[3] = 8'h03; tx_bytes[4] = 8'h7F; tx_bytes[5] = 8'h80;
        tx_bytes[6] = 8'hAA; tx_bytes[7] = 8'h55;
        tx_bytes[8] = 8'hFF; tx_bytes[9] = 8'h00;
        tx_pid = 4'hB; tx_len = 7'd64;
        @(posedge clk); tx_start = 1'b1;
        @(posedge clk); tx_start = 1'b0;
        wait_cap(16384, ok);
        check(ok, "T9: BFM captured nothing");
        if (ok) begin
            check(s_cap_crc === 1'b1, "T9: cap_crc_ok");
            check(s_cap_len === 7'd64, "T9: cap_len 64");
            check(s_cap_bytes[3] === 8'h03, "T9: byte 3");
            check(s_cap_bytes[9] === 8'h00, "T9: byte 9");
            expb = 8'h0a;
            for (i = 10; i < 64; i = i + 1) begin
                check(s_cap_bytes[i] === expb, "T9: pattern byte");
                expb = expb + 8'd1;
            end
        end
        host.host_idle(64);

        // ---------------------------------------------------------------
        // summary
        // ---------------------------------------------------------------
        if (errors == 0 && host.host_fail == 1'b0)
            $display("TB_USB_PHY: ALL TESTS PASSED");
        else
            $display("TB_USB_PHY: %0d FAILURES (bfm_fail=%0d)",
                      errors, host.host_fail);
        $finish;
    end
endmodule
