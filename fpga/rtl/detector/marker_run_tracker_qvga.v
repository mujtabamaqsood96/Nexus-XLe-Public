// OFFLINE SYMBOL CANDIDATE: not the qualified circle tracker.
// Streaming run/component tracker for one compact dark marker in a cluttered
// 320x240 grayscale image. The design stores eight component summaries, not a
// frame. Long ceiling beams and thin posts are rejected by the final shape
// checks; the largest remaining compact connected component becomes the box.

module marker_run_tracker_qvga #(
    parameter [7:0] DARK_THRESHOLD = 8'd80,
    parameter [8:0] ROI_X_MIN      = 9'd16,
    parameter [8:0] ROI_X_MAX      = 9'd303,
    parameter [8:0] EDGE_MARGIN_X  = 9'd4,
    parameter [7:0] ROI_Y_MIN      = 8'd12,
    parameter [7:0] ROI_Y_MAX      = 8'd227,
    parameter [9:0] MIN_WIDTH      = 10'd20,
    parameter [9:0] MAX_WIDTH      = 10'd180,
    parameter [8:0] MIN_HEIGHT     = 9'd20,
    parameter [8:0] MAX_HEIGHT     = 9'd180,
    // Printed AVOID at the far lab placement is about 22 x 21 QVGA pixels.
    // Size only proposes a candidate. The decoder must verify all code cells,
    // dark border, white margin and measured interior contrast independently.
    parameter [16:0] MIN_PIXELS    = 17'd150,
    parameter [9:0] MIN_RUN        = 10'd3,
    parameter [7:0] MAX_ROW_GAP    = 8'd2,
    parameter [8:0] MAX_JUMP_X     = 9'd80,
    parameter [7:0] MAX_JUMP_Y     = 8'd70,
    parameter integer ACQUIRE_FRAMES = 2,
    parameter integer RELEASE_FRAMES = 2,
    parameter integer NUM_SLOTS      = 8
) (
    input  wire        clk,
    input  wire        resetn,
    input  wire        i_frame_start,
    input  wire        i_pixel_valid,
    input  wire [8:0]  i_x,
    input  wire [7:0]  i_y,
    input  wire [7:0]  i_gray,

    output reg         o_result_strobe,
    output reg         o_box_valid,
    output reg  [33:0] o_box,
    output reg [135:0] o_candidates,
    output reg [2:0] o_candidate_count,
    output reg o_candidate_overflow,
    output reg  [7:0]  o_marker_y
);

    reg in_run;
    reg [8:0] run_start_x;
    reg [9:0] run_length;

    reg        comp_used   [0:NUM_SLOTS-1];
    reg [8:0]  comp_min_x  [0:NUM_SLOTS-1];
    reg [8:0]  comp_max_x  [0:NUM_SLOTS-1];
    reg [7:0]  comp_min_y  [0:NUM_SLOTS-1];
    reg [7:0]  comp_max_y  [0:NUM_SLOTS-1];
    reg [16:0] comp_pixels [0:NUM_SLOTS-1];
    reg [7:0]  comp_last_y [0:NUM_SLOTS-1];
    reg [8:0]  comp_last_x1[0:NUM_SLOTS-1];
    reg [8:0]  comp_last_x2[0:NUM_SLOTS-1];
    reg [9:0]  comp_peak_run[0:NUM_SLOTS-1];
    reg [7:0]  comp_peak_y  [0:NUM_SLOTS-1];
    reg [9:0]  comp_first_run[0:NUM_SLOTS-1];
    reg [9:0]  comp_last_run [0:NUM_SLOTS-1];

    reg        saved_valid;
    reg [8:0]  saved_min_x;
    reg [8:0]  saved_max_x;
    reg [7:0]  saved_min_y;
    reg [7:0]  saved_max_y;
    reg [16:0] saved_pixels;

    reg        seen_frame;
    reg [7:0]  acquire_count;
    reg [7:0]  release_count;

    wire in_roi;
    wire dark_pixel;
    wire run_finishes;
    wire [8:0] finished_x2;
    wire [9:0] finished_length;

    assign in_roi = (i_x >= ROI_X_MIN) && (i_x <= ROI_X_MAX) &&
                    (i_y >= ROI_Y_MIN) && (i_y <= ROI_Y_MAX);
    assign dark_pixel = i_pixel_valid && in_roi &&
                        (i_gray <= DARK_THRESHOLD);
    assign run_finishes = i_pixel_valid && in_run &&
                          (!dark_pixel || (i_x == ROI_X_MAX));
    assign finished_x2 = dark_pixel ? i_x : (i_x - 1'b1);
    assign finished_length = dark_pixel ? (run_length + 1'b1) : run_length;

    function component_ok;
        input        used;
        input [8:0]  min_x;
        input [8:0]  max_x;
        input [7:0]  min_y;
        input [7:0]  max_y;
        input [16:0] pixels;
        input [9:0]  peak_run;
        input [7:0]  peak_y;
        input [9:0]  first_run;
        input [9:0]  last_run;
        reg [9:0] width;
        reg [8:0] height;
        reg [10:0] width_times_three;
        reg [10:0] height_times_three;
        reg [11:0] peak_run_times_four;
        reg [11:0] width_times_three_wide;
        reg [8:0] quarter_height;
        reg [8:0] peak_y_wide;
        reg [8:0] min_peak_y;
        reg [8:0] max_peak_y;
        reg [12:0] peak_times_three;
        reg [12:0] first_times_five;
        reg [12:0] last_times_five;
        reg [18:0] box_area;
        reg [20:0] area_times_three;
        reg [18:0] pixels_times_four;
        begin
            width  = {1'b0, max_x} - {1'b0, min_x} + 10'd1;
            height = {1'b0, max_y} - {1'b0, min_y} + 9'd1;
            width_times_three = ({1'b0, width} << 1) +
                                {1'b0, width};
            height_times_three = ({2'b0, height} << 1) +
                                 {2'b0, height};
            peak_run_times_four = {2'd0, peak_run} << 2;
            width_times_three_wide = {1'd0, width_times_three};
            quarter_height = height >> 2;
            peak_y_wide = {1'b0, peak_y};
            min_peak_y = {1'b0, min_y} + quarter_height;
            max_peak_y = {1'b0, max_y} - quarter_height;
            peak_times_three = ({3'b0, peak_run} << 1) +
                               {3'b0, peak_run};
            first_times_five = ({3'b0, first_run} << 2) +
                               {3'b0, first_run};
            last_times_five = ({3'b0, last_run} << 2) +
                              {3'b0, last_run};
            box_area = width * height;
            area_times_three = ({2'b0, box_area} << 1) +
                               {2'b0, box_area};
            pixels_times_four = {pixels, 2'b0};
            // A square only proposes a box. Identity requires all 3x3
            // interior cells, black perimeter and white quiet zone next frame.
            component_ok = used && width >= MIN_WIDTH && width <= MAX_WIDTH &&
                height >= MIN_HEIGHT && height <= MAX_HEIGHT && pixels >= MIN_PIXELS &&
                width*4 <= height*5 && height*4 <= width*5 &&
                min_x >= ROI_X_MIN + EDGE_MARGIN_X &&
                max_x <= ROI_X_MAX - EDGE_MARGIN_X &&
                min_y > ROI_Y_MIN && max_y < ROI_Y_MAX;
        end
    endfunction

    integer k;
    integer match_idx;
    integer free_idx;
    reg match_found;
    reg [7:0] match_min_y;
    reg free_found;

    always @* begin
        match_found = 1'b0;
        free_found  = 1'b0;
        match_idx   = 0;
        match_min_y = 8'hff;
        free_idx    = 0;
        for (k = 0; k < NUM_SLOTS; k = k + 1) begin
            // A bottom bar can reconnect multiple runs of the same printed
            // border. Keep the oldest/topmost component, rather than letting
            // a newly allocated low-index interior stroke steal that run.
            if (comp_used[k] && (!match_found || comp_min_y[k] < match_min_y) &&
                (i_y >= comp_last_y[k]) &&
                ((i_y - comp_last_y[k]) <= MAX_ROW_GAP) &&
                (finished_x2 + 2 >= comp_last_x1[k]) &&
                (run_start_x <= comp_last_x2[k] + 2)) begin
                match_found = 1'b1;
                match_idx = k;
                match_min_y = comp_min_y[k];
            end
            if (!free_found &&
                (!comp_used[k] ||
                 ((i_y >= comp_last_y[k]) &&
                  ((i_y - comp_last_y[k]) > MAX_ROW_GAP)))) begin
                free_found = 1'b1;
                free_idx = k;
            end
        end
    end

    reg        selected_valid;
    reg [8:0]  selected_min_x;
    reg [8:0]  selected_max_x;
    reg [7:0]  selected_min_y;
    reg [7:0]  selected_max_y;
    reg [16:0] selected_pixels;

    always @* begin
        selected_valid  = saved_valid;
        selected_min_x  = saved_min_x;
        selected_max_x  = saved_max_x;
        selected_min_y  = saved_min_y;
        selected_max_y  = saved_max_y;
        selected_pixels = saved_pixels;
        for (k = 0; k < NUM_SLOTS; k = k + 1) begin
            if (component_ok(comp_used[k], comp_min_x[k], comp_max_x[k],
                             comp_min_y[k], comp_max_y[k], comp_pixels[k],
                             comp_peak_run[k], comp_peak_y[k],
                             comp_first_run[k], comp_last_run[k]) &&
                (!selected_valid || (comp_pixels[k] > selected_pixels))) begin
                selected_valid  = 1'b1;
                selected_min_x  = comp_min_x[k];
                selected_max_x  = comp_max_x[k];
                selected_min_y  = comp_min_y[k];
                selected_max_y  = comp_max_y[k];
                selected_pixels = comp_pixels[k];
            end
        end
    end

    wire [8:0] selected_center_x;
    wire [7:0] selected_center_y;
    wire [8:0] previous_center_x;
    wire [8:0] delta_x;
    wire [7:0] delta_y;
    wire selected_near_previous;

    assign selected_center_x = ({1'b0, selected_min_x} +
                                {1'b0, selected_max_x}) >> 1;
    assign selected_center_y = ({1'b0, selected_min_y} +
                                {1'b0, selected_max_y}) >> 1;
    assign previous_center_x = ({1'b0, o_box[8:0]} +
                                {1'b0, o_box[17:9]}) >> 1;
    assign delta_x = (selected_center_x >= previous_center_x) ?
                     (selected_center_x - previous_center_x) :
                     (previous_center_x - selected_center_x);
    assign delta_y = (selected_center_y >= o_marker_y) ?
                     (selected_center_y - o_marker_y) :
                     (o_marker_y - selected_center_y);
    assign selected_near_previous = !o_box_valid ||
        ((delta_x <= MAX_JUMP_X) && (delta_y <= MAX_JUMP_Y));

    reg [33:0] history [0:3];
    reg [2:0] history_count;
    reg history_overflow;
    reg [33:0] pending_boxes[0:11];
    reg [11:0] pending_valid;
    reg [33:0] gathered[0:3];
    reg [3:0] scan_index;
    reg scanning,scan_overflow;
    reg [2:0] gathered_count;
    integer n,m;
    reg duplicate;
    always @* begin
        duplicate=0;
        for(m=0;m<4;m=m+1)
            if(m<gathered_count && gathered[m]==pending_boxes[scan_index]) duplicate=1;
    end
    always @(posedge clk or negedge resetn) begin
        if(!resetn) begin
            o_candidates<=0;o_candidate_count<=0;o_candidate_overflow<=0;
            o_result_strobe<=0;scanning<=0;scan_index<=0;gathered_count<=0;
            pending_valid<=0;scan_overflow<=0;
            for(n=0;n<4;n=n+1) gathered[n]<=0;
            for(n=0;n<12;n=n+1) pending_boxes[n]<=0;
        end else begin
            o_result_strobe<=0;
            if(i_frame_start) begin
                scanning<=1;scan_index<=0;gathered_count<=0;scan_overflow<=history_overflow;
                for(n=0;n<4;n=n+1) begin
                    gathered[n]<=0;pending_boxes[n]<=history[n];pending_valid[n]<=n<history_count;
                end
                for(n=0;n<8;n=n+1) begin
                    pending_boxes[n+4]<={comp_max_y[n],comp_min_y[n],comp_max_x[n],comp_min_x[n]};
                    pending_valid[n+4]<=component_ok(comp_used[n],comp_min_x[n],comp_max_x[n],
                        comp_min_y[n],comp_max_y[n],comp_pixels[n],comp_peak_run[n],comp_peak_y[n],
                        comp_first_run[n],comp_last_run[n]);
                end
            end else if(scanning) begin
                if(scan_index<12) begin
                    if(pending_valid[scan_index] && !duplicate) begin
                        if(gathered_count<4) begin
                            gathered[gathered_count]<=pending_boxes[scan_index];
                            gathered_count<=gathered_count+1'b1;
                        end else scan_overflow<=1;
                    end
                    scan_index<=scan_index+1'b1;
                end else begin
                    for(n=0;n<4;n=n+1) o_candidates[n*34+:34]<=gathered[n];
                    o_candidate_count<=gathered_count;o_candidate_overflow<=scan_overflow;
                    o_result_strobe<=seen_frame;scanning<=0;
                end
            end
        end
    end
    integer j;
    always @(posedge clk or negedge resetn) begin
        if (!resetn) begin
            history_count <= 0; history_overflow <= 0;
            in_run          <= 1'b0;
            run_start_x     <= 9'd0;
            run_length      <= 10'd0;
            saved_valid     <= 1'b0;
            saved_min_x     <= 9'd0;
            saved_max_x     <= 9'd0;
            saved_min_y     <= 8'd0;
            saved_max_y     <= 8'd0;
            saved_pixels    <= 17'd0;
            seen_frame      <= 1'b0;
            acquire_count   <= 8'd0;
            release_count   <= 8'd0;
            o_box_valid     <= 1'b0;
            o_box           <= 34'd0;
            o_marker_y      <= 8'd120;
            for (j = 0; j < NUM_SLOTS; j = j + 1)
                comp_used[j] <= 1'b0;
        end else begin

            if (i_frame_start) begin
                history_count <= 0; history_overflow <= 0;
                seen_frame <= 1'b1;

                if (seen_frame && selected_valid && selected_near_previous) begin
                    release_count <= 8'd0;
                    if (o_box_valid || (ACQUIRE_FRAMES <= 1) ||
                        (acquire_count >= ACQUIRE_FRAMES - 1)) begin
                        o_box_valid   <= 1'b1;
                        acquire_count <= 8'd0;
                        o_box <= {selected_max_y, selected_min_y,
                                  selected_max_x, selected_min_x};
                        o_marker_y <= selected_center_y;
                    end else begin
                        acquire_count <= acquire_count + 1'b1;
                    end
                end else if (seen_frame) begin
                    acquire_count <= 8'd0;
                    if (o_box_valid) begin
                        if ((RELEASE_FRAMES <= 1) ||
                            (release_count >= RELEASE_FRAMES - 1)) begin
                            o_box_valid   <= 1'b0;
                            release_count <= 8'd0;
                        end else begin
                            release_count <= release_count + 1'b1;
                        end
                    end else begin
                        release_count <= 8'd0;
                    end
                end

                in_run       <= 1'b0;
                run_length   <= 10'd0;
                saved_valid  <= 1'b0;
                saved_pixels <= 17'd0;
                for (j = 0; j < NUM_SLOTS; j = j + 1)
                    comp_used[j] <= 1'b0;
            end else if (i_pixel_valid) begin
                if (dark_pixel) begin
                    if (!in_run) begin
                        in_run      <= 1'b1;
                        run_start_x <= i_x;
                        run_length  <= 10'd1;
                    end else if (i_x != ROI_X_MAX) begin
                        run_length <= run_length + 1'b1;
                    end
                end else begin
                    in_run     <= 1'b0;
                    run_length <= 10'd0;
                end

                if (run_finishes) begin
                    in_run     <= 1'b0;
                    run_length <= 10'd0;
                    if (finished_length >= MIN_RUN) begin
                        if (match_found) begin
                            if (run_start_x < comp_min_x[match_idx])
                                comp_min_x[match_idx] <= run_start_x;
                            if (finished_x2 > comp_max_x[match_idx])
                                comp_max_x[match_idx] <= finished_x2;
                            if (i_y > comp_max_y[match_idx])
                                comp_max_y[match_idx] <= i_y;
                            if (comp_pixels[match_idx] <=
                                (17'h1ffff - finished_length))
                                comp_pixels[match_idx] <=
                                    comp_pixels[match_idx] + finished_length;
                            else
                                comp_pixels[match_idx] <= 17'h1ffff;
                            comp_last_y[match_idx]  <= i_y;
                            comp_last_x1[match_idx] <= run_start_x;
                            comp_last_x2[match_idx] <= finished_x2;
                            comp_last_run[match_idx] <= finished_length;
                            if (finished_length > comp_peak_run[match_idx]) begin
                                comp_peak_run[match_idx] <= finished_length;
                                comp_peak_y[match_idx]   <= i_y;
                            end
                        end else if (free_found) begin
                            if(component_ok(comp_used[free_idx],comp_min_x[free_idx],
                                comp_max_x[free_idx],comp_min_y[free_idx],comp_max_y[free_idx],
                                comp_pixels[free_idx],comp_peak_run[free_idx],comp_peak_y[free_idx],
                                comp_first_run[free_idx],comp_last_run[free_idx])) begin
                                if(history_count<4) begin
                                    history[history_count] <= {comp_max_y[free_idx],comp_min_y[free_idx],
                                        comp_max_x[free_idx],comp_min_x[free_idx]};
                                    history_count <= history_count+1'b1;
                                end else history_overflow <= 1;
                            end
                            if (component_ok(comp_used[free_idx],
                                             comp_min_x[free_idx],
                                             comp_max_x[free_idx],
                                             comp_min_y[free_idx],
                                             comp_max_y[free_idx],
                                             comp_pixels[free_idx],
                                             comp_peak_run[free_idx],
                                             comp_peak_y[free_idx],
                                             comp_first_run[free_idx],
                                             comp_last_run[free_idx]) &&
                                (!saved_valid ||
                                 (comp_pixels[free_idx] > saved_pixels))) begin
                                saved_valid  <= 1'b1;
                                saved_min_x  <= comp_min_x[free_idx];
                                saved_max_x  <= comp_max_x[free_idx];
                                saved_min_y  <= comp_min_y[free_idx];
                                saved_max_y  <= comp_max_y[free_idx];
                                saved_pixels <= comp_pixels[free_idx];
                            end
                            comp_used[free_idx]    <= 1'b1;
                            comp_min_x[free_idx]   <= run_start_x;
                            comp_max_x[free_idx]   <= finished_x2;
                            comp_min_y[free_idx]   <= i_y;
                            comp_max_y[free_idx]   <= i_y;
                            comp_pixels[free_idx]  <= finished_length;
                            comp_last_y[free_idx]  <= i_y;
                            comp_last_x1[free_idx] <= run_start_x;
                            comp_last_x2[free_idx] <= finished_x2;
                            comp_peak_run[free_idx] <= finished_length;
                            comp_peak_y[free_idx]   <= i_y;
                            comp_first_run[free_idx] <= finished_length;
                            comp_last_run[free_idx]  <= finished_length;
                        end
                    end
                end
            end
        end
    end

endmodule
