
// paper_correct: bench-ruler skew / displacement correction buffer for the
// line-read scan path.
//
// Geometry contract (documented in README.md):
//   * Sensor row r carries COLS samples x = 0..width-1 in arrival order.
//   * The bench ruler supplies, for every sensor row, a signed horizontal
//     shift dx and a certified sensor-column window [cert_lo, cert_hi].
//     Corrected paper column of sensor column x is  xp = x + dx.
//   * The per-row translation preserves distances inside the row, so the
//     segmenter scans the certified sensor columns in order and applies dx to
//     the delivered segment coordinates. Only columns inside the certified
//     window are measurements; the window endpoints are passed to
//     row_segments, which skips columns outside it, so unmeasured edges are
//     neither ink nor background.
//   * This module is a strict order-preserving FIFO of at most BUF (three)
//     sample rows. Each accepted row is written into exactly one slot and is
//     presented to row_segments exactly once; out_pixels is the number of
//     certified samples in that row, so every certified sample is counted into
//     exactly one delivered row. Host back-pressure only stalls the FIFO and
//     never reorders rows.
//   * The ruler also reports a signed vertical displacement dy (in row units).
//     The agreed correction coverage is +-VCOVER (two) rows; |dy| > VCOVER
//     raises a one-cycle error with code 4 so page_session emits an explicit
//     failure receipt instead of delivering uncorrectable coordinates.
//
// Neutral metadata (meta_valid low, or dx=dy=0 and cert window 0..COLS-1)
// reproduces the legacy uncorrected row stream and coordinates for x < width.

module paper_correct #(
    parameter COLS   = 32,
    parameter XW     = 5,
    parameter YW     = 6,
    parameter BUF    = 3,
    parameter VCOVER = 2
)(
    input  wire clk,
    input  wire rst,
    input  wire cancel,
    input  wire page_start,
    input  wire [XW:0] width,

    // Captured sensor row from line_capture
    input  wire in_valid,
    output wire in_ready,
    input  wire [COLS-1:0] in_bits,
    input  wire [YW-1:0] in_row,
    input  wire [XW:0] in_low_clip,
    input  wire [XW:0] in_high_clip,
    input  wire in_last,

    // Per-row ruler metadata sideband. It is sampled in the same cycle the row
    // is accepted (meta_ready == the row push handshake). meta_valid=0 selects
    // the identity mapping (dx=dy=0, full certified window).
    input  wire        meta_valid,
    output wire        meta_ready,
    input  wire signed [5:0] meta_dx,
    input  wire [XW-1:0] meta_cert_lo,
    input  wire [XW-1:0] meta_cert_hi,
    input  wire signed [3:0] meta_dy,

    // Buffered row presented to row_segments. out_cert_lo/hi are the certified
    // sensor-column window; out_dx is the shift added to delivered coordinates.
    output wire [COLS-1:0] out_bits,
    output wire [XW-1:0] out_cert_lo,
    output wire [XW-1:0] out_cert_hi,
    output wire signed [5:0] out_dx,
    output wire [YW-1:0] out_row,
    output wire [XW:0] out_low_clip,
    output wire [XW:0] out_high_clip,
    output wire [XW:0] out_pixels,
    output wire out_last,
    output wire out_valid,
    input  wire out_ready,

    // Coverage overflow event (feeds page_session capture error mux)
    output reg         error_valid,
    output reg  [3:0]  error_code,
    output reg  [XW-1:0] error_col,
    output reg  [YW-1:0] error_row,

    output wire        restricted,
    output wire [31:0] status,
    output reg  [15:0] cert_count,
    output reg  [15:0] drop_count
);
    localparam [2:0] BUF_C = BUF[2:0];
    localparam signed [3:0] VCOV_C = VCOVER[3:0];

    reg [COLS-1:0] slot_bits  [0:BUF-1];
    reg [XW-1:0]   slot_lo    [0:BUF-1];
    reg [XW-1:0]   slot_hi    [0:BUF-1];
    reg signed [5:0] slot_dx  [0:BUF-1];
    reg [YW-1:0]   slot_row   [0:BUF-1];
    reg [XW:0]     slot_low   [0:BUF-1];
    reg [XW:0]     slot_high  [0:BUF-1];
    reg [XW:0]     slot_pix   [0:BUF-1];
    reg            slot_last  [0:BUF-1];

    reg [1:0] head;
    reg [1:0] tail;
    reg [2:0] count;

    reg restricted_sticky;
    reg overflow_sticky;
    reg [3:0]    err_code_l;
    reg [XW-1:0] err_col_l;
    reg [YW-1:0] err_row_l;

    wire push = in_valid && in_ready;
    wire pop  = out_valid && out_ready;
    assign in_ready = count < BUF_C;
    assign meta_ready = push;
    assign out_valid = count != 3'd0;

    assign out_bits      = slot_bits[head];
    assign out_cert_lo   = slot_lo[head];
    assign out_cert_hi   = slot_hi[head];
    assign out_dx        = slot_dx[head];
    assign out_row       = slot_row[head];
    assign out_low_clip  = slot_low[head];
    assign out_high_clip = slot_high[head];
    assign out_pixels    = slot_pix[head];
    assign out_last      = slot_last[head];

    assign restricted = restricted_sticky;
    // status[0] restricted, [1] overflow, [9:6] code, [15:10] row,
    // [20:16] col, [23:21] current buffered row count.
    assign status = {8'b0,
                     count,
                     err_col_l,
                     err_row_l,
                     err_code_l,
                     4'b0,
                     overflow_sticky,
                     restricted_sticky};

    // Metadata actually applied to the incoming row.
    wire signed [5:0] dx_use = meta_valid ? meta_dx : 6'sd0;
    wire [XW-1:0]     lo_use = meta_valid ? meta_cert_lo : {XW{1'b0}};
    wire [XW-1:0]     hi_use = meta_valid ? meta_cert_hi : {XW{1'b1}};
    wire signed [3:0] dy_use = meta_valid ? meta_dy : 4'sd0;
    wire dy_overflow = meta_valid &&
                       (dy_use > VCOV_C || dy_use < -VCOV_C);

    wire meta_non_identity = meta_valid &&
        (meta_dx != 6'sd0 || meta_dy != 4'sd0 ||
         meta_cert_lo != {XW{1'b0}} || meta_cert_hi != {XW{1'b1}});

    // Certified sample count is the length of the contiguous certified window
    // clipped to the sampled width.
    wire [XW:0] width_m1 = width - 1'b1;
    wire [XW:0] eff_hi = (hi_use > width_m1) ? width_m1 : hi_use;
    wire window_valid = (lo_use <= eff_hi);
    wire [XW:0] cert_n = window_valid ? (eff_hi - lo_use + 1'b1) : {XW+1{1'b0}};

    // Count certified samples whose corrected paper coordinate falls outside
    // the 5-bit deliverable frame 0..COLS-1 (observability only; the ruler
    // certificate is the authority for on-paper validity).
    wire signed [7:0] dx_ext = $signed({{2{dx_use[5]}}, dx_use});
    wire signed [7:0] xp_lo = $signed({3'b000, lo_use}) + dx_ext;
    wire signed [7:0] xp_hi = $signed({2'b00, eff_hi}) + dx_ext;
    wire signed [7:0] neg_xp_lo = -xp_lo;
    wire signed [7:0] over_xp_hi = xp_hi - (COLS-1);
    wire [7:0] low_out = xp_lo < 0 ? neg_xp_lo[7:0] : 8'd0;
    wire [7:0] high_out = xp_hi > (COLS-1) ? over_xp_hi[7:0] : 8'd0;
    wire [7:0] drop_n = low_out + high_out;

    function [15:0] sat_add16;
        input [15:0] base;
        input [15:0] add;
        begin
            sat_add16 = (base > 16'hffff - add) ? 16'hffff : base + add;
        end
    endfunction

    always @(posedge clk) begin
        if (rst || page_start) begin
            head <= 2'd0;
            tail <= 2'd0;
            count <= 3'd0;
            error_valid <= 1'b0;
            error_code <= 4'd0;
            error_col <= {XW{1'b0}};
            error_row <= {YW{1'b0}};
            err_code_l <= 4'd0;
            err_col_l <= {XW{1'b0}};
            err_row_l <= {YW{1'b0}};
            restricted_sticky <= 1'b0;
            overflow_sticky <= 1'b0;
            cert_count <= 16'd0;
            drop_count <= 16'd0;
        end else begin
            error_valid <= 1'b0;
            if (cancel) begin
                // Page aborted/failed: drop buffered rows. Per-page diagnostic
                // latches (overflow/restricted/counters) survive until the next
                // page_start so the host/status reads keep the receipt cause.
                head <= 2'd0;
                tail <= 2'd0;
                count <= 3'd0;
            end else begin
                if (pop) begin
                    if (head == BUF-1)
                        head <= 2'd0;
                    else
                        head <= head + 2'd1;
                end

                if (push) begin
                    slot_bits[tail]  <= in_bits;
                    slot_lo[tail]    <= lo_use;
                    slot_hi[tail]    <= hi_use;
                    slot_dx[tail]    <= dx_use;
                    slot_row[tail]   <= in_row;
                    slot_low[tail]   <= in_low_clip;
                    slot_high[tail]  <= in_high_clip;
                    slot_pix[tail]   <= cert_n;
                    slot_last[tail]  <= in_last;
                    if (tail == BUF-1)
                        tail <= 2'd0;
                    else
                        tail <= tail + 2'd1;

                    cert_count <= sat_add16(cert_count, {10'b0, cert_n});
                    drop_count <= sat_add16(drop_count, {8'b0, drop_n});
                    if (meta_non_identity)
                        restricted_sticky <= 1'b1;

                    if (dy_overflow) begin
                        error_valid <= 1'b1;
                        error_code  <= 4'd4;
                        error_col   <= {XW{1'b0}};
                        error_row   <= in_row;
                        err_code_l  <= 4'd4;
                        err_col_l   <= {XW{1'b0}};
                        err_row_l   <= in_row;
                        overflow_sticky <= 1'b1;
                    end
                end

                case ({push, pop})
                    2'b10: count <= count + 3'd1;
                    2'b01: count <= count - 3'd1;
                    default: count <= count;
                endcase
            end
        end
    end
endmodule
