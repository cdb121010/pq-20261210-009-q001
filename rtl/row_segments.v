
module row_segments #(
    parameter COLS=32,
    parameter XW=5,
    parameter YW=6
)(
    input wire clk,
    input wire rst,
    input wire cancel,
    input wire [XW:0] width,
    input wire [XW:0] min_ink,
    input wire [XW:0] join_gap,
    input wire row_valid,
    output wire row_ready,
    input wire [COLS-1:0] row_bits,
    input wire [XW-1:0] row_cert_lo,
    input wire [XW-1:0] row_cert_hi,
    input wire signed [5:0] row_dx,
    input wire [YW-1:0] row_number,
    input wire [XW:0] row_low_clip,
    input wire [XW:0] row_high_clip,
    input wire row_last,
    output reg seg_valid,
    input wire seg_ready,
    output reg [XW-1:0] seg_left,
    output reg [XW-1:0] seg_right,
    output reg [YW-1:0] seg_row,
    output reg [XW:0] seg_ink,
    output reg row_done_valid,
    input wire row_done_ready,
    output reg [YW-1:0] done_row,
    output reg [XW:0] done_ink,
    output reg [XW:0] done_pixels,
    output reg [XW:0] done_low_clip,
    output reg [XW:0] done_high_clip,
    output reg [XW:0] done_segments,
    output reg done_last,
    output wire busy
);
    localparam IDLE=0, SCAN=1, FLUSH=2, AFTER=3, DONE=4;
    reg [2:0] state;
    reg [COLS-1:0] bits;
    reg [XW-1:0] cert_lo, cert_hi;
    reg signed [5:0] dx;
    reg [XW:0] cursor;
    reg [YW-1:0] row;
    reg last;
    reg [XW:0] low_clip, high_clip;
    reg [XW:0] count_total;
    reg [XW:0] count_valid;
    reg [XW:0] count_segments;
    reg in_segment;
    reg [XW-1:0] left, right;
    reg [XW:0] count_ink;
    reg [XW:0] gap;
    wire at_end = cursor == width;
    wire col_measured = cursor < width &&
                        cursor[XW-1:0] >= cert_lo &&
                        cursor[XW-1:0] <= cert_hi;
    wire current_bit = col_measured && bits[cursor[XW-1:0]];
    assign row_ready = state == IDLE;
    assign busy = state != IDLE;

    task send_segment;
        reg signed [7:0] corrected_left;
        reg signed [7:0] corrected_right;
        begin
            // Apply the bench-ruler per-row translation so delivered segment
            // coordinates are paper coordinates. With dx == 0 this is the
            // legacy sensor coordinate unchanged.
            corrected_left = $signed({3'b000, left}) +
                             $signed({{2{dx[5]}}, dx});
            corrected_right = $signed({3'b000, right}) +
                              $signed({{2{dx[5]}}, dx});
            if (in_segment && count_ink >= min_ink) begin
                seg_valid <= 1;
                seg_left <= corrected_left[XW-1:0];
                seg_right <= corrected_right[XW-1:0];
                seg_row <= row;
                seg_ink <= count_ink;
                count_segments <= count_segments + 1'b1;
            end
            in_segment <= 0;
            count_ink <= 0;
            gap <= 0;
        end
    endtask

    always @(posedge clk) begin
        if (rst || cancel) begin
            state <= IDLE;
            bits <= 0;
            cert_lo <= 0;
            cert_hi <= {XW{1'b1}};
            dx <= 0;
            cursor <= 0;
            row <= 0;
            last <= 0;
            low_clip <= 0;
            high_clip <= 0;
            count_total <= 0;
            count_valid <= 0;
            count_segments <= 0;
            in_segment <= 0;
            left <= 0;
            right <= 0;
            count_ink <= 0;
            gap <= 0;
            seg_valid <= 0;
            seg_left <= 0;
            seg_right <= 0;
            seg_row <= 0;
            seg_ink <= 0;
            row_done_valid <= 0;
            done_row <= 0;
            done_ink <= 0;
            done_pixels <= 0;
            done_low_clip <= 0;
            done_high_clip <= 0;
            done_segments <= 0;
            done_last <= 0;
        end else begin
            if (seg_valid && seg_ready)
                seg_valid <= 0;
            case (state)
                IDLE: begin
                    if (row_valid) begin
                        bits <= row_bits;
                        cert_lo <= row_cert_lo;
                        cert_hi <= row_cert_hi;
                        dx <= row_dx;
                        row <= row_number;
                        last <= row_last;
                        low_clip <= row_low_clip;
                        high_clip <= row_high_clip;
                        cursor <= 0;
                        count_total <= 0;
                        count_valid <= 0;
                        count_segments <= 0;
                        in_segment <= 0;
                        count_ink <= 0;
                        gap <= 0;
                        state <= SCAN;
                    end
                end
                SCAN: begin
                    if (!seg_valid) begin
                        if (at_end) begin
                            send_segment();
                            state <= FLUSH;
                        end else if (!col_measured) begin
                            // No certified measurement at this sensor column
                            // (outside the ruler window): it is neither blank
                            // nor ink, so gap/segment state is untouched and
                            // only the coordinate cursor advances.
                            cursor <= cursor + 1'b1;
                        end else begin
                            count_valid <= count_valid + 1'b1;
                            if (current_bit) begin
                                count_total <= count_total + 1'b1;
                                if (!in_segment) begin
                                    in_segment <= 1;
                                    left <= cursor[XW-1:0];
                                    count_ink <= 1;
                                end else begin
                                    count_ink <= count_ink + 1'b1;
                                end
                                right <= cursor[XW-1:0];
                                gap <= 0;
                            end else if (in_segment) begin
                                if (gap == join_gap)
                                    send_segment();
                                else
                                    gap <= gap + 1'b1;
                            end
                            cursor <= cursor + 1'b1;
                        end
                    end
                end
                FLUSH: begin
                    if (!seg_valid)
                        state <= AFTER;
                end
                AFTER: begin
                    row_done_valid <= 1;
                    done_row <= row;
                    done_ink <= count_total;
                    done_pixels <= count_valid;
                    done_low_clip <= low_clip;
                    done_high_clip <= high_clip;
                    done_segments <= count_segments;
                    done_last <= last;
                    state <= DONE;
                end
                DONE: begin
                    if (row_done_ready) begin
                        row_done_valid <= 0;
                        state <= IDLE;
                    end
                end
                default: state <= IDLE;
            endcase
        end
    end
endmodule
