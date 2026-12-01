// Same-completed-frame decoder, FPGA only. Two packed grayscale banks.
// Three six-bit pixels occupy one18-bit EBR word. Quantization discards only
// the two least-significant brightness bits (0..3 levels); no thresholded image.
// One shared window sampler visits quiet zones, border and code cores directly.
module symbol_stream_qvga (
    input wire clk, resetn, i_frame_start, i_pixel_valid,
    input wire [8:0] i_x,
    input wire [7:0] i_y, i_gray,
    input wire i_candidates_strobe,
    input wire [135:0] i_candidates,
    input wire [2:0] i_count,
    input wire i_overflow,
    output reg o_result_strobe,
    output reg [1:0] o_identity,
    output reg [8:0] o_x,
    output reg [7:0] o_y,
    output reg [33:0] o_box
);
    reg write_bank, completed_bank, started, completed_valid, capture_bad;
    reg [16:0] captured;
    reg [14:0] write_word;
    reg [1:0] pack_phase;
    reg [11:0] pack_bits;
    wire [16:0] capture_offset=({9'd0,i_y}<<8)+({9'd0,i_y}<<6)+{8'd0,i_x};
    wire [15:0] write_address={1'b0,write_word}+(write_bank?16'd25600:16'd0);
    localparam IDLE=0,BOX_START=1,PLAN=2,PRIME=3,WALK=4,DRAIN=5,
               REGION_DONE=6,DIVIDE=7,DIV_DONE=8,REFERENCE=9,BOX_DONE=10,REPORT=11;
    reg [3:0] state;
    reg [135:0] replay_candidates;
    reg [2:0] replay_count;
    reg replay_overflow;
    reg [1:0] box_index,chosen;
    reg [2:0] avoids;
    reg [33:0] active_box,chosen_box;
    reg [8:0] pattern;
    reg box_good;
    // Order17..20: quiet references;9..16: border;0..8: code.
    reg [4:0] region;
    reg segment;
    reg signed [10:0] sx,sy,w,h;
    reg signed [10:0] x0,x1,y0,y1,cursor_x,cursor_y;
    wire [17:0] read_word;
    reg [1:0] read_phase;
    wire [7:0] gray=(read_phase==0)?{read_word[5:0],2'b00}:
                     (read_phase==1)?{read_word[11:6],2'b00}:{read_word[17:12],2'b00};
    wire [16:0] read_offset=cursor_y*17'd320+cursor_x;
    wire [15:0] read_address=(completed_bank?16'd25600:16'd0)+read_offset/17'd3;
    wire [1:0] next_phase=read_offset%17'd3;
    reg [11:0] total,dark,white,quiet_low,quiet_high;
    reg [19:0] region_sum,black_sum;
    reg [15:0] black_count;
    reg [11:0] quiet_total[0:3],quiet_low_count[0:3],quiet_high_count[0:3];
    reg [7:0] quiet_mean[0:3];
    reg [7:0] paper_reference,black_reference,white_cutoff,white_min;
    reg [2:0] quiet_sides;
    // Shared restoring divider, one bit/clock. Only five means per box.
    reg [19:0] div_work;
    reg [15:0] div_denominator;
    reg [16:0] div_remainder;
    reg [4:0] div_bits;
    wire [16:0] div_trial={div_remainder[15:0],div_work[19]};
    reg [7:0] best_paper,second_paper;
    reg [8:0] threshold_work;
    integer j;
    integer paper_index;
    reg avoid_anchor_valid;
    reg [8:0] avoid_anchor_x;
    reg [7:0] avoid_anchor_y;
    reg [33:0] presence_box,presence_candidate;
    integer presence_index;
    always @* begin
        presence_box=0;presence_candidate=0;
        for(presence_index=0;presence_index<4;presence_index=presence_index+1) begin
            presence_candidate=replay_candidates[presence_index*34+:34];
            if(avoid_anchor_valid && presence_index<replay_count &&
               presence_candidate[8:0]<=avoid_anchor_x && presence_candidate[17:9]>=avoid_anchor_x &&
               presence_candidate[25:18]<=avoid_anchor_y && presence_candidate[33:26]>=avoid_anchor_y)
                presence_box=presence_candidate;
        end
        // Second brightest margin rejects one handle and one bright glare side.
        best_paper=0;second_paper=0;
        for(paper_index=0;paper_index<4;paper_index=paper_index+1) begin
            if(quiet_mean[paper_index]>=best_paper) begin second_paper=best_paper;best_paper=quiet_mean[paper_index];end
            else if(quiet_mean[paper_index]>second_paper) second_paper=quiet_mean[paper_index];
        end
        threshold_work=(second_paper*16'd11)>>4;
        if(threshold_work<84)threshold_work=84;
        if(second_paper>=192 && threshold_work<160)threshold_work=160;
        quiet_sides=0;
        for(paper_index=0;paper_index<4;paper_index=paper_index+1)
            if(quiet_total[paper_index]!=0 && (second_paper<128?quiet_low_count[paper_index]:quiet_high_count[paper_index])*16'd10>=quiet_total[paper_index]*16'd8)
                quiet_sides=quiet_sides+1'b1;
    end
    function [8:0] rotate;
        input [8:0] p;integer a,b;
        begin for(a=0;a<3;a=a+1) for(b=0;b<3;b=b+1) rotate[a*3+b]=p[(2-b)*3+a];end
    endfunction
    function [1:0] identify;
        input [8:0] code;reg [8:0] p;integer a;
        begin p=code;identify=0;
            for(a=0;a<4;a=a+1) begin
                if(p==9'b000101101) identify=1;
                if(p==9'b101000101) identify=2;
                p=rotate(p);
            end
        end
    endfunction
    function signed [10:0] boundary;
        input signed [8:0] percent;input signed [10:0] dimension;
        reg signed [20:0] product;
        begin product=percent*dimension;
            boundary=product>=0?(product+99)/100:product/100;
        end
    endfunction
    reg signed [10:0] px0,px1,py0,py1;
    reg signed [8:0] a,b,c,d;
    integer rr,cc;
    always @* begin
        a=0;b=0;c=0;d=0;rr=0;cc=0;
        if(region<9) begin
            rr=region/3;cc=region%3;
            a=(w<25?26:(w<40?28:29))+cc*20;
            b=(w<25?34:(w<40?32:31))+cc*20;
            c=(h<25?26:(h<40?28:29))+rr*20;
            d=(h<25?34:(h<40?32:31))+rr*20;
        end else case(region)
            9:begin a=20;b=80;c=12;d=20;end
            10:begin a=20;b=80;c=80;d=88;end
            11:begin a=12;b=20;c=20;d=80;end
            12:begin a=80;b=88;c=20;d=80;end
            13:begin a=segment?65:20;b=segment?80:35;c=8;d=16;end
            14:begin a=segment?65:20;b=segment?80:35;c=80;d=88;end
            15:begin a=8;b=16;c=segment?65:20;d=segment?80:35;end
            16:begin a=80;b=88;c=segment?65:20;d=segment?80:35;end
            17:begin a=20;b=80;c=-16;d=-8;end
            18:begin a=20;b=80;c=108;d=116;end
            19:begin a=-16;b=-8;c=20;d=80;end
            20:begin a=108;b=116;c=20;d=80;end
        endcase
        px0=sx+boundary(a,w);px1=sx+boundary(b,w);
        py0=sy+boundary(c,h);py1=sy+boundary(d,h);
        // Narrow cores still contain at least one nearest centre pixel.
        if(region<9 && px1<=px0) px1=px0+1;
        if(region<9 && py1<=py0) py1=py0+1;
    end
    // Explicit 1024x18 blocks avoid synthesis padding the entire deep array
    // into 72 one-bit RAMs. 50 blocks exactly cover both 25600-word banks.
    compact_symbol_frame_ram capture_ram(.clk(clk),
        .write_enable(resetn && started && !capture_bad && captured<76800 && captured==capture_offset && write_word<25600 && i_pixel_valid && !i_frame_start && i_x<320 && i_y<240 && pack_phase==2),
        .write_address(write_address),.write_data({i_gray[7:2],pack_bits}),
        .read_enable(state==PRIME || state==WALK),.read_address(read_address),.read_data(read_word));
    always @(posedge clk) if(state==PRIME || state==WALK)read_phase<=next_phase;
    always @(posedge clk or negedge resetn) begin
        if(!resetn) begin
            write_bank<=0;completed_bank<=0;started<=0;completed_valid<=0;capture_bad<=0;
            captured<=0;write_word<=0;pack_phase<=0;pack_bits<=0;
        end else if(i_frame_start) begin
            completed_bank<=write_bank;completed_valid<=started && captured==76800 && !capture_bad && pack_phase==0;
            if(started)write_bank<=!write_bank;
            started<=1;captured<=0;capture_bad<=0;write_word<=0;pack_phase<=0;
        end else if(i_pixel_valid) begin
            if(!started || i_x>=320 || i_y>=240 || captured!=capture_offset || captured>=76800) capture_bad<=1;
            if(captured!=17'h1ffff) captured<=captured+1'b1;
            if(i_x<320 && i_y<240) begin
                if(pack_phase==0)begin pack_bits[5:0]<=i_gray[7:2];pack_phase<=1;end
                else if(pack_phase==1)begin pack_bits[11:6]<=i_gray[7:2];pack_phase<=2;end
                else begin pack_phase<=0;write_word<=write_word+1'b1;end
            end
        end
    end
    reg [1:0] decoded,next_chosen;
    reg [2:0] next_avoids;
    reg [33:0] next_box;
    always @(posedge clk or negedge resetn) begin
        if(!resetn) begin
            state<=IDLE;replay_candidates<=0;replay_count<=0;replay_overflow<=0;
            box_index<=0;active_box<=0;chosen<=0;avoids<=0;chosen_box<=0;
            sx<=0;sy<=0;w<=0;h<=0;region<=17;segment<=0;pattern<=0;box_good<=0;
            x0<=0;x1<=0;y0<=0;y1<=0;cursor_x<=0;cursor_y<=0;
            total<=0;dark<=0;white<=0;quiet_low<=0;quiet_high<=0;region_sum<=0;
            black_sum<=0;black_count<=0;paper_reference<=0;black_reference<=0;white_cutoff<=255;white_min<=255;
            div_work<=0;div_denominator<=0;div_remainder<=0;div_bits<=0;
            for(j=0;j<4;j=j+1) begin quiet_total[j]<=0;quiet_low_count[j]<=0;quiet_high_count[j]<=0;quiet_mean[j]<=0;end
            avoid_anchor_valid<=0;avoid_anchor_x<=0;avoid_anchor_y<=0;
            o_result_strobe<=0;o_identity<=0;o_box<=0;o_x<=160;o_y<=120;
        end else begin
            o_result_strobe<=0;
            // Consume the previous synchronous read while issuing the next.
            if(state==WALK || state==DRAIN) begin
                total<=total+1'b1;
                if(gray<=80)dark<=dark+1'b1;
                if(gray>=white_cutoff)white<=white+1'b1;
                if(gray>=88)quiet_low<=quiet_low+1'b1;
                if(gray>=96)quiet_high<=quiet_high+1'b1;
                region_sum<=region_sum+gray;
                if(region<=8 && gray>=white_cutoff && gray<white_min)white_min<=gray;
                if((region<=8 || (region>=9 && region<=16)) && gray<=80) begin black_sum<=black_sum+gray;black_count<=black_count+1'b1;end
            end
            case(state)
                IDLE:begin end
                BOX_START:begin
                    active_box<=replay_candidates[box_index*34+:34];
                    sx<={2'd0,replay_candidates[box_index*34+:9]};
                    sy<={3'd0,replay_candidates[box_index*34+18+:8]};
                    w<={2'd0,replay_candidates[box_index*34+9+:9]}-{2'd0,replay_candidates[box_index*34+:9]}+1;
                    h<={3'd0,replay_candidates[box_index*34+26+:8]}-{3'd0,replay_candidates[box_index*34+18+:8]}+1;
                    region<=17;segment<=0;pattern<=0;box_good<=1;black_sum<=0;black_count<=0;white_min<=255;
                    total<=0;dark<=0;white<=0;quiet_low<=0;quiet_high<=0;region_sum<=0;
                    for(j=0;j<4;j=j+1)quiet_mean[j]<=0;
                    state<=PLAN;
                end
                PLAN:begin
                    if(w<20 || h<20 || w>180 || h>180 || sx*5<w || sy*5<h ||
                       (320-sx-w)*5<w || (240-sy-h)*5<h || px0<0 || py0<0 || px1>320 || py1>240 || px1<=px0 || py1<=py0) begin box_good<=0;state<=BOX_DONE;end
                    else begin x0<=px0;x1<=px1;y0<=py0;y1<=py1;cursor_x<=px0;cursor_y<=py0;state<=PRIME;end
                end
                PRIME,WALK:begin
                    if(cursor_x+1<x1)cursor_x<=cursor_x+1'b1;
                    else if(cursor_y+1<y1)begin cursor_x<=x0;cursor_y<=cursor_y+1'b1;end
                    else state<=DRAIN;
                    if(state==PRIME && (cursor_x+1<x1 || cursor_y+1<y1))state<=WALK;
                end
                DRAIN:state<=REGION_DONE;
                REGION_DONE:begin
                    if(region>=13 && region<=16 && !segment) begin segment<=1;state<=PLAN;end
                    else if(region>=17) begin
                        quiet_total[region-17]<=total;quiet_low_count[region-17]<=quiet_low;quiet_high_count[region-17]<=quiet_high;
                        div_work<=region_sum;div_denominator<=total;div_remainder<=0;div_bits<=20;state<=DIVIDE;
                    end else if(region>=9) begin
                        if(total==0 || dark*16'd10<total*(region<13?16'd6:16'd8))box_good<=0;
                        total<=0;dark<=0;white<=0;quiet_low<=0;quiet_high<=0;region_sum<=0;segment<=0;
                        if(region==16)begin
                            if(black_count==0)begin box_good<=0;state<=BOX_DONE;end
                            else begin div_work<=black_sum;div_denominator<=black_count;div_remainder<=0;div_bits<=20;state<=DIVIDE;end
                        end else begin region<=region+1'b1;state<=PLAN;end
                    end else begin
                        if(total==0)box_good<=0;
                        else if(white*16'd10>=total*16'd9)pattern[region]<=1;
                        else if(dark*16'd10<total*16'd9)box_good<=0;
                        total<=0;dark<=0;white<=0;quiet_low<=0;quiet_high<=0;region_sum<=0;
                        if(region==8)begin div_work<=black_sum;div_denominator<=black_count;div_remainder<=0;div_bits<=20;state<=DIVIDE;end else begin region<=region+1'b1;state<=PLAN;end
                    end
                end
                DIVIDE:begin
                    if(div_denominator==0)begin box_good<=0;state<=BOX_DONE;end
                    else begin
                        if(div_trial>={1'b0,div_denominator}) begin div_remainder<=div_trial-div_denominator;div_work<={div_work[18:0],1'b1};end
                        else begin div_remainder<=div_trial;div_work<={div_work[18:0],1'b0};end
                        div_bits<=div_bits-1'b1;
                        if(div_bits==1)state<=DIV_DONE;
                    end
                end
                DIV_DONE:begin
                    total<=0;dark<=0;white<=0;quiet_low<=0;quiet_high<=0;region_sum<=0;segment<=0;
                    if(region>=17)begin
                        quiet_mean[region-17]<=div_work[7:0];
                        if(region==20)begin region<=9;state<=PLAN;end
                        else begin region<=region+1'b1;state<=PLAN;end
                    end else if(region==8)begin
                        // Compare white cores to actual black cores, not blurred outer edges.
                        if({1'b0,white_min}<({1'b0,div_work[7:0]}+9'd80))box_good<=0;
                        state<=BOX_DONE;
                    end else begin black_reference<=div_work[7:0];state<=REFERENCE;end
                end
                REFERENCE:begin
                    paper_reference<=second_paper;
                    // Paper-relative classification; final exact-core contrast is >=80.
                    white_cutoff<=threshold_work[7:0];
                    if(quiet_sides<3)box_good<=0;
                    black_sum<=0;black_count<=0;
                    region<=0;segment<=0;state<=PLAN;
                end
                BOX_DONE:begin
                    decoded=box_good?identify(pattern):0;next_chosen=chosen;next_box=chosen_box;next_avoids=avoids;
                    if(decoded==1)begin next_chosen=1;next_box=active_box;end
                    if(decoded==2)begin next_avoids=avoids+1'b1;if(next_chosen!=1)begin next_chosen=2;next_box=active_box;end end
                    chosen<=next_chosen;chosen_box<=next_box;avoids<=next_avoids;
                    if(box_index+1>=replay_count)state<=REPORT;
                    else begin box_index<=box_index+1'b1;state<=BOX_START;end
                end
                REPORT:begin
                    decoded=chosen;
                    if(decoded!=1 && avoids!=1)decoded=0;
                    if(replay_overflow && decoded!=1)decoded=3;
                    o_identity<=decoded;o_box<=decoded==0?presence_box:chosen_box;
                    o_x<=({1'b0,chosen_box[8:0]}+{1'b0,chosen_box[17:9]})>>1;
                    o_y<=({1'b0,chosen_box[25:18]}+{1'b0,chosen_box[33:26]})>>1;
                    if(decoded==2)begin avoid_anchor_valid<=1;avoid_anchor_x<=({1'b0,chosen_box[8:0]}+{1'b0,chosen_box[17:9]})>>1;avoid_anchor_y<=({1'b0,chosen_box[25:18]}+{1'b0,chosen_box[33:26]})>>1;end
                    o_result_strobe<=1;state<=IDLE;
                end
                default:state<=IDLE;
            endcase
            if(i_candidates_strobe)begin
                if(state!=IDLE || i_count>4 || (started && !completed_valid && i_count!=0))begin
                    o_identity<=3;o_box<=0;o_result_strobe<=1;state<=IDLE;
                end else if(i_count==0)begin o_identity<=i_overflow?3:0;o_box<=0;o_result_strobe<=1;end
                else begin replay_candidates<=i_candidates;replay_count<=i_count;replay_overflow<=i_overflow;
                    chosen<=0;chosen_box<=0;avoids<=0;box_index<=0;state<=BOX_START;end
            end
            if(i_frame_start && state!=IDLE)begin o_identity<=3;o_box<=0;o_result_strobe<=1;state<=IDLE;end
        end
    end
endmodule

// Each block has independent write/read ports; capture and completed-frame
// addresses select different banks while classification is in progress.
module compact_symbol_frame_ram(input wire clk,write_enable,read_enable,
    input wire [15:0] write_address,read_address,input wire [17:0] write_data,
    output wire [17:0] read_data);
    wire [17:0] block_data[0:49];
    reg [5:0] read_block;
    always @(posedge clk)if(read_enable)read_block<=read_address[15:10];
    assign read_data=block_data[read_block];
    genvar block_index;
    generate for(block_index=0;block_index<50;block_index=block_index+1)begin: blocks
        reg [17:0] pixels[0:1023] /* synthesis syn_ramstyle="block_ram" */;
        reg [17:0] result;
        always @(posedge clk)begin
            if(write_enable && write_address[15:10]==block_index)pixels[write_address[9:0]]<=write_data;
            if(read_enable && read_address[15:10]==block_index)result<=pixels[read_address[9:0]];
        end
        assign block_data[block_index]=result;
    end endgenerate
endmodule
