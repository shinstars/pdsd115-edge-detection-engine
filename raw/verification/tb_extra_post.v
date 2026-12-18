`timescale 1ns/1ps
////////////////////////////////////////////////////////////////////////////////
// Post-Synthesis MAX-SDF Corner-Case Testbench (tb_extra_post.v)
// Target Design : edge_detection_engine (v6.9_icg6 @ 1.05 ns, TSMC 130nm)
// Features      :
//   - Automated stimulus generation + built-in bit-accurate Verilog golden model
//   - 100% spec-compliant continuous-streaming protocol (matches official tb.v)
//   - 5 Corner Cases:
//       Case 1: All-Zero Frame (0x000000, Mode 0 Mean) - dark floor / zero edges
//       Case 2: All-Max White Frame (0xFFFFFF, Mode 1 Median) - saturation + border
//       Case 3: 1-Pixel Checkerboard (0x00/0xFF, Mode 0 Mean) - max switching & /9
//       Case 4: Impulse Salt-and-Pepper + Step Edge (Mode 1 Median) - corner spikes
//       Case 5: Mid-Frame Async Reset Abort (500 cyc) + Full pat4 Recovery (Mode 1)
//   - Continuous X/Z and binary-output (0/255) protocol invariant checker
//   - MAX-SDF annotation + post_syn.fsdb waveform dump
//
// Command (run inside edge_detection_engine/SIM):
//   ncverilog -clean tb_extra_post.v ../SYN/output/edge_detection_engine_syn.v \
//     -v <PDK_VERILOG_PATH>/stdcell.v +access+r
////////////////////////////////////////////////////////////////////////////////

module tb_extra_post;

    localparam integer W = 128;
    localparam integer H = 128;
    localparam integer N = W * H;
    localparam real    CLK_PERIOD = 1.05;

    reg         clk;
    reg         rst;
    reg  [23:0] rgb_in;
    reg         i_valid;
    reg         mode;
    wire [7:0]  edge_x;
    wire [7:0]  edge_y;
    wire        o_valid;

    integer r_mem    [0:N-1];
    integer g_mem    [0:N-1];
    integer b_mem    [0:N-1];
    integer gray_mem [0:N-1];
    integer filt_mem [0:N-1];
    integer gx_mem   [0:N-1];
    integer gy_mem   [0:N-1];
    integer win      [0:8];

    integer err_cnt;
    integer proto_err;
    integer total_err;
    integer got;
    integer shown;
    integer wait_cycles;
    integer nclk, c0, frame_cycles;
    integer fd, n, i, x, y, code, rr, gg, bb;
    integer exp_x, exp_y;

    edge_detection_engine u_dut (
        .clk     (clk),
        .rst     (rst),
        .rgb_in  (rgb_in),
        .i_valid (i_valid),
        .mode    (mode),
        .edge_x  (edge_x),
        .edge_y  (edge_y),
        .o_valid (o_valid)
    );

    initial begin
        $display("SIM_MODE GLS_CORNER_EXTRA");
        $display("SDF ../SYN/output/edge_detection_engine_syn.sdf (MAXIMUM)");
        $sdf_annotate("../SYN/output/edge_detection_engine_syn.sdf", u_dut, "", "sdf_annotate_extra.log", "MAXIMUM");
        $fsdbDumpfile("post_syn.fsdb");
        $fsdbDumpvars(0, tb_extra_post);
    end

    initial clk = 1'b0;
    always #(CLK_PERIOD / 2.0) clk = ~clk;

    initial nclk = 0;
    always @(posedge clk) nclk = nclk + 1;

    // Continuous protocol invariant monitor (sampled at negedge clk, matching tb.v)
    always @(negedge clk) begin
        if (!rst) begin
            if (o_valid === 1'bx || o_valid === 1'bz) begin
                if (proto_err < 8)
                    $display("PROTO_ERR: o_valid is X/Z at %0t", $time);
                proto_err = proto_err + 1;
            end else if (o_valid === 1'b1) begin
                if ((edge_x !== 8'd0 && edge_x !== 8'd255) ||
                    (edge_y !== 8'd0 && edge_y !== 8'd255)) begin
                    if (proto_err < 8)
                        $display("PROTO_ERR: non-binary output (%0d, %0d) at %0t", edge_x, edge_y, $time);
                    proto_err = proto_err + 1;
                end
            end
        end
    end

    // Bit-accurate golden reference generator (RGB->Gray -> 3x3 Filter -> 3x3 Sobel)
    task compute_golden;
        input mode_i;
        integer yy, xx, dy, dx, ny, nx, idx, a, b, tmp;
        integer wsum, gx, gy, abs_gx, abs_gy;
        begin
            // Stage 1: RGB to Grayscale
            for (idx = 0; idx < N; idx = idx + 1) begin
                gray_mem[idx] = (77 * r_mem[idx] + 150 * g_mem[idx] + 29 * b_mem[idx]) >> 8;
            end

            // Stage 2: 3x3 Mean or Median Filter with zero padding
            for (yy = 0; yy < H; yy = yy + 1) begin
                for (xx = 0; xx < W; xx = xx + 1) begin
                    idx = 0;
                    wsum = 0;
                    for (dy = -1; dy <= 1; dy = dy + 1) begin
                        for (dx = -1; dx <= 1; dx = dx + 1) begin
                            ny = yy + dy;
                            nx = xx + dx;
                            if (ny >= 0 && ny < H && nx >= 0 && nx < W)
                                win[idx] = gray_mem[ny * W + nx];
                            else
                                win[idx] = 0;
                            wsum = wsum + win[idx];
                            idx = idx + 1;
                        end
                    end
                    if (mode_i == 1'b0) begin
                        filt_mem[yy * W + xx] = wsum / 9;
                    end else begin
                        for (a = 0; a < 8; a = a + 1) begin
                            for (b = a + 1; b < 9; b = b + 1) begin
                                if (win[a] > win[b]) begin
                                    tmp    = win[a];
                                    win[a] = win[b];
                                    win[b] = tmp;
                                end
                            end
                        end
                        filt_mem[yy * W + xx] = win[4];
                    end
                end
            end

            // Stage 3: 3x3 Sobel with zero padding and |G| > 128 threshold
            for (yy = 0; yy < H; yy = yy + 1) begin
                for (xx = 0; xx < W; xx = xx + 1) begin
                    idx = 0;
                    for (dy = -1; dy <= 1; dy = dy + 1) begin
                        for (dx = -1; dx <= 1; dx = dx + 1) begin
                            ny = yy + dy;
                            nx = xx + dx;
                            if (ny >= 0 && ny < H && nx >= 0 && nx < W)
                                win[idx] = filt_mem[ny * W + nx];
                            else
                                win[idx] = 0;
                            idx = idx + 1;
                        end
                    end
                    gx = -win[0] + win[2] - 2 * win[3] + 2 * win[5] - win[6] + win[8];
                    gy = -win[0] - 2 * win[1] - win[2] + win[6] + 2 * win[7] + win[8];
                    abs_gx = (gx < 0) ? -gx : gx;
                    abs_gy = (gy < 0) ? -gy : gy;
                    gx_mem[yy * W + xx] = (abs_gx > 128) ? 255 : 0;
                    gy_mem[yy * W + xx] = (abs_gy > 128) ? 255 : 0;
                end
            end
        end
    endtask

    task load_pat_rgb;
        input integer which;
        begin
            if (which == 1)
                fd = $fopen("pattern/pat/pat1.pat", "r");
            else
                fd = $fopen("pattern/pat/pat4.pat", "r");
            if (fd == 0) begin
                $display("FAIL cannot open pattern/pat/pat%0d.pat", which);
                $finish;
            end
            code = $fscanf(fd, "%d", n);
            if (code != 1 || n != N) begin
                $display("FAIL invalid header %0d in pat%0d", n, which);
                $finish;
            end
            for (i = 0; i < N; i = i + 1) begin
                code = $fscanf(fd, "%d %d %d", rr, gg, bb);
                r_mem[i] = rr;
                g_mem[i] = gg;
                b_mem[i] = bb;
            end
            $fclose(fd);
        end
    endtask

    task check_out;
        input integer case_id;
        begin
            if (o_valid === 1'b1) begin
                if (got >= N) begin
                    if (shown < 8) begin
                        $display("FAIL case %0d extra o_valid after %0d pixels", case_id, N);
                        shown = shown + 1;
                    end
                    err_cnt = err_cnt + 1;
                end else begin
                    exp_x = gx_mem[got];
                    exp_y = gy_mem[got];
                    if (edge_x !== exp_x[7:0] || edge_y !== exp_y[7:0]) begin
                        if (shown < 8) begin
                            $display("MISMATCH case %0d pix %0d (x=%0d y=%0d) got (%0d,%0d) exp (%0d,%0d)",
                                     case_id, got, got % W, got / W, edge_x, edge_y, exp_x, exp_y);
                            shown = shown + 1;
                        end
                        err_cnt = err_cnt + 1;
                    end
                end
                got = got + 1;
            end
        end
    endtask

    task run_frame;
        input integer case_id;
        input         mode_i;
        input [255:0] label;
        begin
            compute_golden(mode_i);

            mode    = mode_i;
            rgb_in  = 24'd0;
            i_valid = 1'b0;
            rst     = 1'b1;
            repeat (4) @(posedge clk);
            @(negedge clk);
            rst = 1'b0;
            c0  = nclk;

            got         = 0;
            err_cnt     = 0;
            shown       = 0;
            wait_cycles = 0;

            i_valid = 1'b1;
            for (i = 0; i < N; i = i + 1) begin
                rgb_in = {r_mem[i][7:0], g_mem[i][7:0], b_mem[i][7:0]};
                @(negedge clk);
                check_out(case_id);
            end
            rgb_in  = 24'd0;
            i_valid = 1'b0;

            while (got < N && wait_cycles < 2000) begin
                @(negedge clk);
                wait_cycles = wait_cycles + 1;
                check_out(case_id);
            end

            frame_cycles = nclk - c0;

            // Ensure no spurious trailing o_valid pulses
            repeat (10) begin
                @(negedge clk);
                check_out(case_id);
            end

            if (got == N && err_cnt == 0) begin
                $display("[PASS] GLS Case %0d | %-26s | mode=%0d | %0d px | %0d cyc",
                         case_id, label, mode_i, N, frame_cycles);
            end else begin
                $display("[FAIL] GLS Case %0d | %-26s | got=%0d/%0d err=%0d",
                         case_id, label, got, N, err_cnt);
                total_err = total_err + err_cnt + (got != N ? 1 : 0);
            end
        end
    endtask

    initial begin
        total_err = 0;
        proto_err = 0;
        rst       = 1'b1;
        i_valid   = 1'b0;
        mode      = 1'b0;
        rgb_in    = 24'd0;

        // Case 1: All-Zero Frame (Mode 0 Mean)
        for (i = 0; i < N; i = i + 1) begin
            r_mem[i] = 0;
            g_mem[i] = 0;
            b_mem[i] = 0;
        end
        run_frame(1, 1'b0, "All-Zero (0x000000)");

        // Case 2: All-Max White Frame (Mode 1 Median)
        for (i = 0; i < N; i = i + 1) begin
            r_mem[i] = 255;
            g_mem[i] = 255;
            b_mem[i] = 255;
        end
        run_frame(2, 1'b1, "All-White (0xFFFFFF)");

        // Case 3: 1-Pixel Checkerboard (Mode 0 Mean)
        for (y = 0; y < H; y = y + 1) begin
            for (x = 0; x < W; x = x + 1) begin
                if (((x + y) & 1) == 0) begin
                    r_mem[y * W + x] = 255;
                    g_mem[y * W + x] = 255;
                    b_mem[y * W + x] = 255;
                end else begin
                    r_mem[y * W + x] = 0;
                    g_mem[y * W + x] = 0;
                    b_mem[y * W + x] = 0;
                end
            end
        end
        run_frame(3, 1'b0, "1px Checkerboard");

        // Case 4: Quadrant Step Edge + Corner Salt-and-Pepper Spikes (Mode 1 Median)
        for (y = 0; y < H; y = y + 1) begin
            for (x = 0; x < W; x = x + 1) begin
                if (x >= 64 && y >= 64) begin
                    r_mem[y * W + x] = 240;
                    g_mem[y * W + x] = 240;
                    b_mem[y * W + x] = 240;
                end else begin
                    r_mem[y * W + x] = 16;
                    g_mem[y * W + x] = 16;
                    b_mem[y * W + x] = 16;
                end
            end
        end
        // Inject isolated impulse spikes at corners and interior
        r_mem[0] = 255; g_mem[0] = 255; b_mem[0] = 255;
        r_mem[W-1] = 255; g_mem[W-1] = 255; b_mem[W-1] = 255;
        r_mem[(H-1)*W] = 255; g_mem[(H-1)*W] = 255; b_mem[(H-1)*W] = 255;
        r_mem[N-1] = 0; g_mem[N-1] = 0; b_mem[N-1] = 0;
        r_mem[32*W + 32] = 255; g_mem[32*W + 32] = 255; b_mem[32*W + 32] = 255;
        r_mem[96*W + 96] = 0; g_mem[96*W + 96] = 0; b_mem[96*W + 96] = 0;
        run_frame(4, 1'b1, "Step Edge + S&P Spikes");

        // Case 5: Mid-Frame Async Reset Abort (500 cycles of pat1), then full pat4 recovery
        load_pat_rgb(1);
        @(negedge clk);
        rst     = 1'b1;
        i_valid = 1'b0;
        mode    = 1'b0;
        rgb_in  = 24'd0;
        repeat (4) @(posedge clk);
        @(negedge clk);
        rst     = 1'b0;
        i_valid = 1'b1;
        for (i = 0; i < 500; i = i + 1) begin
            rgb_in = {r_mem[i][7:0], g_mem[i][7:0], b_mem[i][7:0]};
            @(negedge clk);
        end
        #(CLK_PERIOD * 0.25);
        rst     = 1'b1;
        i_valid = 1'b0;
        rgb_in  = 24'd0;
        repeat (3) @(posedge clk);

        load_pat_rgb(4);
        run_frame(5, 1'b1, "Mid-Frame RST -> pat4");

        total_err = total_err + proto_err;
        $display("================================================================");
        if (total_err == 0) begin
            $display(" [PASS] ALL 5 GLS CORNER-CASE TESTS PASSED (CLK_PERIOD=1.05 ns)");
            $display("        Protocol Invariants (X/Z & 0/255): 0 errors");
        end else begin
            $display(" [FAIL] GLS CORNER-CASE TOTAL ERRORS = %0d (proto_err=%0d)", total_err, proto_err);
        end
        $display("================================================================");
        $finish;
    end

endmodule
