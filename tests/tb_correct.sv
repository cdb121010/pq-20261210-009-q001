
`timescale 1ns/1ps
// tb_correct: verification for the bench-ruler paper-coordinate correction
// path (rtl/paper_correct.v + mask/window-aware row_segments + corrected
// coordinates in bands and page borders + code-4 coverage receipt).
module tb_correct;
    reg clk=0;
    always #5 clk=~clk;
    reg rst=1;

    // ---- DUT ports ----
    reg cfg_begin=0, cfg_valid=0, cfg_commit=0, cfg_discard=0;
    reg [4:0] cfg_col=0;
    reg [7:0] cfg_dark=0, cfg_white=0;
    wire cfg_open, cfg_complete, cfg_error, cfg_committed;
    wire [15:0] generation;
    reg page_request=0, page_abort=0;
    wire page_ready, page_busy, page_rejected;
    reg [15:0] page_tag=0;
    reg [5:0] page_width=0, page_min_ink=1, page_join_gap=0;
    reg [6:0] page_height=0, page_band_gap=0;
    reg [7:0] page_threshold=100;
    reg sample_valid=0;
    wire sample_ready;
    reg [7:0] sample_gray=0;
    reg sample_end_line=0, sample_end_page=0;
    wire stream_valid, stream_first, stream_last;
    reg stream_ready=1;
    wire [31:0] stream_data;
    reg [4:0] status_addr=0;
    wire [31:0] status_data;

    reg corr_meta_valid=0;
    wire corr_meta_ready;
    reg signed [5:0] corr_meta_dx=0;
    reg [4:0] corr_cert_lo=0, corr_cert_hi=5'd31;
    reg signed [3:0] corr_meta_dy=0;
    wire corr_error;
    wire [3:0] corr_error_code;
    wire [4:0] corr_error_col;
    wire [5:0] corr_error_row;
    wire corr_restricted;
    wire [31:0] corr_status;
    wire [15:0] corr_cert_count, corr_drop_count;

    reader_scanner dut(
        .clk(clk), .rst(rst),
        .cfg_begin(cfg_begin), .cfg_valid(cfg_valid), .cfg_col(cfg_col),
        .cfg_dark(cfg_dark), .cfg_white(cfg_white),
        .cfg_commit(cfg_commit), .cfg_discard(cfg_discard),
        .cfg_open(cfg_open), .cfg_complete(cfg_complete),
        .cfg_error(cfg_error), .cfg_committed(cfg_committed),
        .generation(generation),
        .page_request(page_request), .page_ready(page_ready),
        .page_tag(page_tag), .page_width(page_width), .page_height(page_height),
        .page_threshold(page_threshold), .page_min_ink(page_min_ink),
        .page_join_gap(page_join_gap), .page_band_gap(page_band_gap),
        .page_abort(page_abort),
        .corr_meta_valid(corr_meta_valid), .corr_meta_ready(corr_meta_ready),
        .corr_meta_dx(corr_meta_dx), .corr_cert_lo(corr_cert_lo),
        .corr_cert_hi(corr_cert_hi), .corr_meta_dy(corr_meta_dy),
        .corr_error(corr_error), .corr_error_code(corr_error_code),
        .corr_error_col(corr_error_col), .corr_error_row(corr_error_row),
        .corr_restricted(corr_restricted), .corr_status(corr_status),
        .corr_cert_count(corr_cert_count), .corr_drop_count(corr_drop_count),
        .page_busy(page_busy), .page_rejected(page_rejected),
        .sample_valid(sample_valid), .sample_ready(sample_ready),
        .sample_gray(sample_gray), .sample_end_line(sample_end_line),
        .sample_end_page(sample_end_page),
        .stream_valid(stream_valid), .stream_ready(stream_ready),
        .stream_data(stream_data), .stream_first(stream_first),
        .stream_last(stream_last),
        .status_addr(status_addr), .status_data(status_data)
    );

    // ---- Unit instance of paper_correct for buffer/handshake checks ----
    reg u_rst=1, u_cancel=0, u_page_start=0;
    reg [5:0] u_width=6'd8;
    reg u_in_valid=0;
    wire u_in_ready;
    reg [31:0] u_in_bits=0;
    reg [5:0] u_in_row=0;
    reg [5:0] u_in_low=0, u_in_high=0;
    reg u_in_last=0;
    reg u_meta_valid=0;
    wire u_meta_ready;
    reg signed [5:0] u_dx=0;
    reg [4:0] u_lo=0, u_hi=31;
    reg signed [3:0] u_dy=0;
    wire [31:0] u_out_bits;
    wire [4:0] u_out_lo, u_out_hi;
    wire signed [5:0] u_out_dx;
    wire [5:0] u_out_row, u_out_low, u_out_high, u_out_pix;
    wire u_out_last, u_out_valid;
    reg u_out_ready=0;
    wire u_err_valid;
    wire [3:0] u_err_code;
    wire [4:0] u_err_col;
    wire [5:0] u_err_row;
    wire u_restricted;
    wire [31:0] u_status;
    wire [15:0] u_cert, u_drop;
    paper_correct u_corr(
        .clk(clk), .rst(u_rst), .cancel(u_cancel), .page_start(u_page_start),
        .width(u_width),
        .in_valid(u_in_valid), .in_ready(u_in_ready), .in_bits(u_in_bits),
        .in_row(u_in_row), .in_low_clip(u_in_low), .in_high_clip(u_in_high),
        .in_last(u_in_last),
        .meta_valid(u_meta_valid), .meta_ready(u_meta_ready),
        .meta_dx(u_dx), .meta_cert_lo(u_lo), .meta_cert_hi(u_hi),
        .meta_dy(u_dy),
        .out_bits(u_out_bits), .out_cert_lo(u_out_lo), .out_cert_hi(u_out_hi),
        .out_dx(u_out_dx), .out_row(u_out_row),
        .out_low_clip(u_out_low), .out_high_clip(u_out_high),
        .out_pixels(u_out_pix), .out_last(u_out_last),
        .out_valid(u_out_valid), .out_ready(u_out_ready),
        .error_valid(u_err_valid), .error_code(u_err_code),
        .error_col(u_err_col), .error_row(u_err_row),
        .restricted(u_restricted), .status(u_status),
        .cert_count(u_cert), .drop_count(u_drop)
    );

    // ---- Packet collector ----
    integer pkt_total=0, word=0, cycle=0;
    integer max_buf=0;
    integer host_stall_cycles=0;
    reg [31:0] recv [0:8191];
    reg previous_stalled=0;
    reg [31:0] previous_data;
    reg previous_first, previous_last;
    integer verbose=1;
    integer stall_cycles=0;

    always @(negedge clk) begin
        if (rst)
            stream_ready <= 1'b1;
        else if (stall_cycles > 0) begin
            stream_ready <= 1'b0;
            stall_cycles <= stall_cycles - 1;
        end else begin
            stream_ready <= 1'b1;
        end
    end

    always @(posedge clk) begin
        if (!rst) begin
            cycle = cycle + 1;
            if (corr_status[23:21] > max_buf)
                max_buf = corr_status[23:21];
            if (previous_stalled) begin
                if (!stream_valid || stream_data !== previous_data ||
                    stream_first !== previous_first || stream_last !== previous_last)
                    $fatal(1,"stream changed while stalled");
            end
            previous_stalled = stream_valid && !stream_ready;
            if (previous_stalled) begin
                host_stall_cycles = host_stall_cycles + 1;
                previous_data = stream_data;
                previous_first = stream_first;
                previous_last = stream_last;
            end
            if (stream_valid && stream_ready) begin
                if (stream_first !== (word==0) || stream_last !== (word==5))
                    $fatal(1,"wrong first/last at packet %0d word %0d", pkt_total, word);
                recv[pkt_total*6+word] = stream_data;
                if (word==5) begin
                    if (verbose)
                        $display("PKT %0d: %08h %08h %08h %08h %08h %08h",
                                 pkt_total, recv[pkt_total*6+0], recv[pkt_total*6+1],
                                 recv[pkt_total*6+2], recv[pkt_total*6+3],
                                 recv[pkt_total*6+4], recv[pkt_total*6+5]);
                    word=0;
                    pkt_total=pkt_total+1;
                end else word=word+1;
            end
        end else begin
            previous_stalled=0; word=0;
        end
    end

    initial begin
        #50000000;
        $fatal(1,"global timeout");
    end

    task tick;
        begin @(posedge clk); #1; end
    endtask

    task check_pkt;
        input integer idx;
        input [31:0] a,b,c,d,e,f;
        begin
            if (recv[idx*6+0]!==a || recv[idx*6+1]!==b || recv[idx*6+2]!==c ||
                recv[idx*6+3]!==d || recv[idx*6+4]!==e || recv[idx*6+5]!==f)
                $fatal(1,"packet %0d mismatch\n got %08h %08h %08h %08h %08h %08h\n exp %08h %08h %08h %08h %08h %08h",
                       idx,
                       recv[idx*6+0],recv[idx*6+1],recv[idx*6+2],
                       recv[idx*6+3],recv[idx*6+4],recv[idx*6+5],
                       a,b,c,d,e,f);
        end
    endtask

    task wait_pkts;
        input integer n;
        integer to;
        begin
            to=0;
            while (pkt_total < n && to < 200000) begin tick(); to=to+1; end
            if (pkt_total < n) $fatal(1,"timeout waiting %0d packets (have %0d)",n,pkt_total);
        end
    endtask

    task wait_page_idle;
        integer to;
        begin
            to=0;
            while (page_busy && to<200000) begin tick(); to=to+1; end
            if (page_busy) $fatal(1,"page did not finish");
            repeat(8) tick();
        end
    endtask

    task read_status;
        input [4:0] addr;
        input [31:0] value;
        begin
            status_addr=addr; #1;
            if (status_data!==value)
                $fatal(1,"status %0d got %08h wanted %08h",addr,status_data,value);
        end
    endtask

    task page_begin;
        input [15:0] id;
        input [5:0] w;
        input [6:0] h;
        input [7:0] thr;
        input [5:0] minink;
        input [5:0] gap;
        input [6:0] vgap;
        begin
            @(negedge clk);
            page_tag=id; page_width=w; page_height=h; page_threshold=thr;
            page_min_ink=minink; page_join_gap=gap; page_band_gap=vgap;
            page_request=1;
            while(!page_ready) tick();
            tick();
            if (page_rejected) $fatal(1,"page %0d rejected",id);
            @(negedge clk); page_request=0;
            while(!sample_ready) @(negedge clk);
        end
    endtask

    task pixel_gray;
        input [7:0] gray;
        input line_end;
        input page_end;
        begin
            @(negedge clk);
            sample_valid=1; sample_gray=gray;
            sample_end_line=line_end; sample_end_page=page_end;
            while(!sample_ready) @(negedge clk);
            tick();
            @(negedge clk); sample_valid=0;
        end
    endtask

    // Feed one sensor row together with its ruler metadata. The metadata is
    // held until paper_correct accepts the row (corr_meta_ready).
    task row_corr;
        input [31:0] bits;
        input integer width;
        input last;
        input signed [5:0] dx;
        input [4:0] lo;
        input [4:0] hi;
        input signed [3:0] dy;
        integer x;
        integer to;
        begin
            @(negedge clk);
            corr_meta_valid=1'b1;
            corr_meta_dx=dx; corr_cert_lo=lo; corr_cert_hi=hi; corr_meta_dy=dy;
            for (x=0;x<width;x=x+1)
                pixel_gray(bits[x]?8'd20:8'd230,
                           (x==width-1), (last && x==width-1));
            to=0;
            while (corr_meta_ready!==1'b1 && to<20000) begin
                @(negedge clk); to=to+1;
            end
            if (to>=20000) $fatal(1,"meta handshake timeout");
            @(posedge clk); #1;
            @(negedge clk);
            corr_meta_valid=1'b0;
        end
    endtask

    // ---- Unit-level paper_correct checks ----
    task unit_push;
        input [31:0] bits;
        input [5:0] r;
        input last;
        input signed [5:0] dx;
        input [4:0] lo;
        input [4:0] hi;
        input signed [3:0] dy;
        integer to;
        begin
            @(negedge clk);
            u_in_bits=bits; u_in_row=r; u_in_last=last;
            u_dx=dx; u_lo=lo; u_hi=hi; u_dy=dy;
            u_meta_valid=1; u_in_valid=1;
            to=0;
            while(!u_in_ready && to<100) begin @(posedge clk); to=to+1; end
            if (!u_in_ready) $fatal(1,"unit push not ready");
            @(posedge clk); #1;
            u_in_valid=0; u_meta_valid=0;
        end
    endtask

    task unit_pop_check;
        input [31:0] exp_bits;
        input [5:0] exp_row;
        input signed [5:0] exp_dx;
        input [4:0] exp_lo, exp_hi;
        input [5:0] exp_pix;
        begin
            integer to;
            to=0;
            while(!(u_out_valid && u_out_ready) && to<200) begin
                @(negedge clk); to=to+1;
            end
            if (to>=200) $fatal(1,"unit output timeout row %0d",exp_row);
            #1;
            if (u_out_bits!==exp_bits || u_out_row!==exp_row ||
                u_out_dx!==exp_dx || u_out_lo!==exp_lo || u_out_hi!==exp_hi ||
                u_out_pix!==exp_pix)
                $fatal(1,"unit front mismatch row %0d: got bits=%08h r=%0d dx=%0d lo=%0d hi=%0d pix=%0d",
                       exp_row,u_out_bits,u_out_row,u_out_dx,u_out_lo,u_out_hi,u_out_pix);
            @(posedge clk); #1;
        end
    endtask

    initial begin : unit_tests
        integer k;
        repeat(3) tick();
        @(negedge clk); rst=0; u_rst=0;
        repeat(2) tick();

        // Coverage boundary: |dy| == 2 is still inside the agreed two-row
        // coverage (no code-4 pulse, restricted/sticky correction flagged);
        // |dy| == 3 is checked further below.
        u_out_ready=1;
        unit_push(32'h0000_0000, 6'd0, 1'b0, 6'sd0, 5'd0, 5'd31, 4'sd2);
        if (u_err_valid!==1'b0 || u_restricted!==1'b1)
            $fatal(1,"dy=+2 boundary rejected err=%b restricted=%b",u_err_valid,u_restricted);
        unit_push(32'h0000_0000, 6'd1, 1'b0, 6'sd0, 5'd0, 5'd31, -4'sd2);
        if (u_err_valid!==1'b0)
            $fatal(1,"dy=-2 boundary raised code4");
        repeat(4) tick();
        // Start a fresh unit page so the fill test sees zeroed counters.
        @(negedge clk); u_page_start=1; tick(); @(negedge clk); u_page_start=0;
        repeat(2) tick();

        // Consumer stalled: fill the three-slot buffer.
        u_out_ready=0;
        unit_push(32'h0000_000F, 6'd0, 1'b0, 6'sd1, 5'd0, 5'd7, 4'sd0);
        if (u_status[23:21]!==3'd1) $fatal(1,"unit count after push0 = %0d",u_status[23:21]);
        unit_push(32'h0000_00C0, 6'd1, 1'b0, -6'sd1, 5'd1, 5'd6, 4'sd0);
        if (u_status[23:21]!==3'd2) $fatal(1,"unit count after push1 = %0d",u_status[23:21]);
        unit_push(32'h0000_0001, 6'd2, 1'b1, 6'sd0, 5'd0, 5'd7, 4'sd0);
        if (u_status[23:21]!==3'd3) $fatal(1,"unit count after push2 = %0d",u_status[23:21]);
        // Fourth row must not be accepted: buffer bound is three rows.
        @(negedge clk);
        u_in_valid=1; u_in_bits=32'hDEAD_BEEF; u_in_row=6'd3;
        u_meta_valid=1; u_dx=0; u_lo=0; u_hi=31; u_dy=0;
        repeat(5) @(posedge clk);
        if (u_in_ready!==1'b0 || u_status[23:21]!==3'd3)
            $fatal(1,"buffer exceeded three rows ready=%b count=%0d",u_in_ready,u_status[23:21]);
        u_in_valid=0; u_meta_valid=0;

        // Drain in strict arrival order and verify payloads/counts.
        u_out_ready=1;
        unit_pop_check(32'h0000_000F, 6'd0, 6'sd1, 5'd0, 5'd7, 6'd8);
        unit_pop_check(32'h0000_00C0, 6'd1, -6'sd1, 5'd1, 5'd6, 6'd6);
        unit_pop_check(32'h0000_0001, 6'd2, 6'sd0, 5'd0, 5'd7, 6'd8);
        repeat(3) tick();
        if (u_out_valid!==1'b0 || u_cert!==16'd22)
            $fatal(1,"unit drain state valid=%b cert=%0d",u_out_valid,u_cert);
        $display("UNIT buffer-order bound=3 cert=%0d status=%08h OK",u_cert,u_status);

        // Vertical coverage overflow: |dy|=3 > 2 -> code 4 pulse.
        u_out_ready=0;
        unit_push(32'h0000_0001, 6'd7, 1'b0, 6'sd0, 5'd0, 5'd31, 4'sd3);
        begin : wait_err
            integer to; to=0;
            while(u_err_valid!==1'b1 && to<50) begin @(posedge clk); to=to+1; end
            if (u_err_valid!==1'b1) $fatal(1,"missing code-4 error pulse");
            #1;
            if (u_err_code!==4'd4 || u_err_row!==6'd7 || u_err_col!==5'd0)
                $fatal(1,"code4 payload code=%0d row=%0d col=%0d",u_err_code,u_err_row,u_err_col);
        end
        repeat(3) tick();
        if (u_status[1]!==1'b1 || u_status[9:6]!==4'd4 || u_status[15:10]!==6'd7)
            $fatal(1,"overflow status wrong %08h",u_status);
        // Flush unit for cleanliness.
        @(negedge clk); u_cancel=1; tick(); @(negedge clk); u_cancel=0;
        $display("UNIT overflow code=4 status=%08h OK",u_status);

        // Release shared reset state is already deasserted; give DUT a clean
        // page_start-less idle window.
        repeat(5) tick();
        run_scenario_a();
        run_scenario_b();
        run_scenario_c_stall();
        run_scenario_d_overflow_recovery();
        $display("CORRECT tb_correct PASS packets=%0d max_buf=%0d restricted=%0d cert=%0d drop=%0d",
                 pkt_total, max_buf, dut.corr_restricted, corr_cert_count, corr_drop_count);
        $finish;
    end

    // Scenario A: run_grouping geometry with per-row opposite/non-zero shifts.
    // Full certified windows keep pixel totals at 40; corrected coordinates
    // shift segment/bands/page-border fields exactly as derived.
    task run_scenario_a;
        integer base;
        begin
            base=pkt_total;
            verbose=1;
            page_begin(16'h60, 6'd8, 7'd5, 8'd100, 6'd2, 6'd1, 7'd1);
            row_corr(32'h0000_0017, 8, 0,  6'sd1, 5'd0, 5'd7, 4'sd0);
            row_corr(32'h0000_0000, 8, 0, -6'sd1, 5'd0, 5'd7, 4'sd0);
            row_corr(32'h0000_00c0, 8, 0, -6'sd1, 5'd0, 5'd7, 4'sd0);
            row_corr(32'h0000_0000, 8, 0,  6'sd1, 5'd0, 5'd7, 4'sd0);
            row_corr(32'h0000_0001, 8, 1,  6'sd1, 5'd0, 5'd7, 4'sd0);
            wait_pkts(base+9);
            wait_page_idle();
            check_seq_a(base, 16'h60);
            if (corr_restricted!==1'b1) $fatal(1,"A restricted flag missing");
            if (corr_cert_count!==16'd40) $fatal(1,"A cert count %0d",corr_cert_count);
            if (max_buf>3) $fatal(1,"A buffer bound violated %0d",max_buf);
            read_status(18, corr_status); // just ensure readable/stable
            $display("SCENARIO A corrected opposite-shift sequence OK");
        end
    endtask

    task check_seq_a;
        input integer base;
        input [15:0] id;
        begin
            // seg r0 sensor [0,4] ink4 + dx+1 -> [1,5]
            check_pkt(base+0, 32'h01000000, {16'd0,id}, 32'h01050004, 32'h00000000, 32'h00000000, 32'h00000000);
            // line r0
            check_pkt(base+1, 32'h02000000, {16'd0,id}, 32'h00040100, 32'h00000000, 32'h00000000, 32'h00000000);
            // line r1 blank (dx -1)
            check_pkt(base+2, 32'h02000000, {16'd0,id}, 32'h01000000, 32'h00000000, 32'h00000000, 32'h00000000);
            // seg r2 sensor [6,7] ink2 + dx-1 -> [5,6]
            check_pkt(base+3, 32'h01000000, {16'd0,id}, 32'h05060202, 32'h00000000, 32'h00000000, 32'h00000000);
            // line r2
            check_pkt(base+4, 32'h02000000, {16'd0,id}, 32'h02020100, 32'h00000000, 32'h00000000, 32'h00000000);
            // line r3 blank
            check_pkt(base+5, 32'h02000000, {16'd0,id}, 32'h03000000, 32'h00000000, 32'h00000000, 32'h00000000);
            // line r4 ink1 below min_ink
            check_pkt(base+6, 32'h02000000, {16'd0,id}, 32'h04010000, 32'h00000000, 32'h00000000, 32'h00000000);
            // one band in corrected paper coords [1,6], rows 0..2
            check_pkt(base+7, 32'h03000000, {16'd0,id}, 32'h01060002, 32'h00060002, 32'h00000002, 32'h00000000);
            // success page: flags=0x10 restricted, border L1 R6, pixels40 ink7,
            // rows5 occupied2 first0 last2, segments2 bands1
            check_pkt(base+8, 32'h04100106, {16'd0,id}, 32'h00280007, 32'h00000000,
                      32'h05020002, 32'h00020001);
        end
    endtask

    // Scenario B: partial certified windows, uncertified edge ink ignored,
    // opposite shifts align the two split halves into one overlapping band.
    task run_scenario_b;
        integer base;
        begin
            base=pkt_total;
            page_begin(16'h61, 6'd8, 7'd2, 8'd100, 6'd1, 6'd1, 7'd0);
            // r0: cert sensor cols 1..7 (col0 unmeasured but driven ink);
            // ink at x0..3 -> certified run x1..3, dx+2 -> paper [3,5].
            row_corr(32'h0000_000F, 8, 0,  6'sd2, 5'd1, 5'd7, 4'sd0);
            // r1: cert cols 2..7 (col1 unmeasured driven ink); ink x5,6 plus
            // uncertified x1; dx-2 -> paper [3,4], overlapping r0.
            row_corr(32'h0000_0062, 8, 1, -6'sd2, 5'd2, 5'd7, 4'sd0);
            wait_pkts(base+6);
            wait_page_idle();
            check_pkt(base+0, 32'h01000000, 32'h00000061, 32'h03050003, 0,0,0);
            check_pkt(base+1, 32'h02000000, 32'h00000061, 32'h00030100, 0,0,0);
            check_pkt(base+2, 32'h01000000, 32'h00000061, 32'h03040102, 0,0,0);
            check_pkt(base+3, 32'h02000000, 32'h00000061, 32'h01020100, 0,0,0);
            check_pkt(base+4, 32'h03000000, 32'h00000061, 32'h03050001, 32'h00050002,
                      32'h00000002, 0);
            check_pkt(base+5, 32'h04100305, 32'h00000061, 32'h000D0005, 0,
                      32'h02020001, 32'h00020001);
            if (corr_cert_count!==16'd13)
                $fatal(1,"B certified samples %0d expected 13 (uncert edges excluded)",corr_cert_count);
            if (corr_drop_count!==16'd0) $fatal(1,"B unexpected frame drop %0d",corr_drop_count);
            if (max_buf>3) $fatal(1,"B buffer bound violated");
            $display("SCENARIO B cert-edge exclusion + aligned one-band OK cert=%0d",corr_cert_count);
        end
    endtask

    // Scenario C: same corrected sequence as A but the host stops receiving
    // mid-page; the stream must resume in original paper order with identical
    // packet content for id 0x62.
    task run_scenario_c_stall;
        integer base;
        integer stall_before;
        begin
            base=pkt_total;
            stall_before=host_stall_cycles;
            page_begin(16'h62, 6'd8, 7'd5, 8'd100, 6'd2, 6'd1, 7'd1);
            // Feed the first two rows while the host still receives.
            row_corr(32'h0000_0017, 8, 0,  6'sd1, 5'd0, 5'd7, 4'sd0);
            row_corr(32'h0000_0000, 8, 0, -6'sd1, 5'd0, 5'd7, 4'sd0);
            // Host stops: back-pressure fills record FIFO + segmenter + the
            // three-row correction buffer + sensor capture.
            @(negedge clk); stall_cycles=600;
            row_corr(32'h0000_00c0, 8, 0, -6'sd1, 5'd0, 5'd7, 4'sd0);
            row_corr(32'h0000_0000, 8, 0,  6'sd1, 5'd0, 5'd7, 4'sd0);
            row_corr(32'h0000_0001, 8, 1,  6'sd1, 5'd0, 5'd7, 4'sd0);
            wait_pkts(base+9);
            wait_page_idle();
            check_seq_a(base, 16'h62);
            if (max_buf>3) $fatal(1,"C correction buffer exceeded three rows: max=%0d",max_buf);
            if (host_stall_cycles-stall_before < 20)
                $fatal(1,"C host back-pressure not exercised: stall cycles %0d",
                       host_stall_cycles-stall_before);
            // The stall monitor already proved stream stability while paused.
            $display("SCENARIO C stop/resume ordered recovery OK max_buf=%0d stall_cycles=%0d",
                     max_buf, host_stall_cycles-stall_before);
        end
    endtask

    // Scenario D: vertical displacement beyond two rows -> explicit code-4
    // failure receipt; already-queued row records are delivered first. Then
    // Scenario E proves the pipeline recovers with a neutral zero-offset page.
    task run_scenario_d_overflow_recovery;
        integer base;
        begin
            base=pkt_total;
            page_begin(16'h64, 6'd4, 7'd2, 8'd100, 6'd1, 6'd0, 7'd0);
            // r0 healthy identity full row, all ink -> seg + line complete.
            row_corr(32'h0000_000F, 4, 0, 6'sd0, 5'd0, 5'd31, 4'sd0);
            wait_pkts(base+2);
            repeat(20) tick();
            // r1 reports dy=+3 (>2 coverage) -> code 4 failure.
            row_corr(32'h0000_000F, 4, 1, 6'sd0, 5'd0, 5'd31, 4'sd3);
            wait_pkts(base+3);
            wait_page_idle();
            // r0 segment and line were delivered before the failure receipt.
            // r0 W=4 all ink run sensor [0,3] ink4, dx=0 -> word2 00030004.
            check_pkt(base+0, 32'h01000000, 32'h00000064, 32'h00030004, 0,0,0);
            check_pkt(base+1, 32'h02000000, 32'h00000064, 32'h00040100, 0,0,0);
            // Failure page: kind5 flags=code4, failure border code nibble 0x40,
            // pixels4 ink4, completed rows=1, error row=1 col=0, seg=1 band=0.
            check_pkt(base+2, 32'h05040040, 32'h00000064, 32'h00040004, 0,
                      32'h01010000, 32'h00010000);
            if (corr_error!==1'b0) $fatal(1,"corr_error output stuck");
            read_status(18, corr_status);
            if (corr_status[1]!==1'b1 || corr_status[9:6]!==4'd4)
                $fatal(1,"D corr status overflow not latched %08h",corr_status);
            read_status(3, 32'd1); // pages_failed accumulated across TB? see below
            $display("SCENARIO D code-4 restricted/failure receipt OK");

            run_scenario_e();
        end
    endtask

    task run_scenario_e;
        integer base;
        begin
            base=pkt_total;
            // Neutral metadata (corr_meta_valid stays 0): legacy semantics.
            page_begin(16'h65, 6'd2, 7'd1, 8'd100, 6'd1, 6'd0, 7'd0);
            row_corr(32'h0000_0003, 2, 1, 6'sd0, 5'd0, 5'd31, 4'sd0);
            wait_pkts(base+4);
            wait_page_idle();
            check_pkt(base+0, 32'h01000000, 32'h00000065, 32'h00010002, 0,0,0);
            check_pkt(base+1, 32'h02000000, 32'h00000065, 32'h00020100, 0,0,0);
            check_pkt(base+2, 32'h03000000, 32'h00000065, 32'h00010000, 32'h00020001,
                      32'h00000001, 0);
            // dense flag bit2 (ink 2 of 2 pixels -> 2*2>2), no restricted bit.
            check_pkt(base+3, 32'h04040001, 32'h00000065, 32'h00020002, 0,
                      32'h01010000, 32'h00010001);
            if (corr_restricted!==1'b0) $fatal(1,"E neutral path set restricted");
            $display("SCENARIO E neutral zero-offset recovery OK");
        end
    endtask
endmodule
