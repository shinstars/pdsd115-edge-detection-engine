`timescale 1ns/1ps
////////////////////////////////////////////////////////////////////////////////
// Pre-synthesis corner-case testbench (tb_extra.v)
// Verifies:
//   1) Non-consecutive i_valid bubbles (mode 0, pat1)
//   2) Back-to-back frame without rst (mode 1, pat3)
//   3) Mid-frame asynchronous reset recovery (mode 0, pat2)
// Command:
//   ncverilog tb_extra.v ../RTL/edge_detection_engine.v +access+r
////////////////////////////////////////////////////////////////////////////////

module tb_extra;

    localparam integer N = 16384;
    localparam real    CLK_PERIOD = 2.1;

    reg         clk;
    reg         rst;
    reg  [23:0] rgb_in;
    reg         i_valid;
    reg         mode;
    wire [7:0]  edge_x;
    wire [7:0]  edge_y;
    wire        o_valid;

    integer r_mem  [0:N-1];
    integer g_mem  [0:N-1];
    integer b_mem  [0:N-1];
    integer gx_mem [0:N-1];
    integer gy_mem [0:N-1];

    integer err_cnt;
    integer total_err;
    integer got;
    integer shown;
    integer fd, n, i, code, rr, gg, bb, ex, ey;
    integer exp_x, exp_y;
    integer wait_cycles;
    reg [31:0] lfsr;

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
        $fsdbDumpfile("pre_syn.fsdb");
        $fsdbDumpvars(0, tb_extra);
    end

    initial clk = 1'b0;
    always #(CLK_PERIOD / 2.0) clk = ~clk;

    // Continuous safety/protocol invariant monitor after reset release
    always @(posedge clk) begin
        #1;
        if (!rst) begin
            if (o_valid === 1'bx || o_valid === 1'bz) begin
                $display("ERROR: o_valid is X/Z at %0t", $time);
                total_err = total_err + 1;
            end else if (o_valid === 1'b1) begin
                if ((edge_x !== 8'd0 && edge_x !== 8'd255) ||
                    (edge_y !== 8'd0 && edge_y !== 8'd255)) begin
                    $display("ERROR: non-binary edge output (%0d, %0d) at %0t", edge_x, edge_y, $time);
                    total_err = total_err + 1;
                end
            end
        end
    end

    task load_pattern;
        input integer which;
        begin
            if (which == 1) begin
                fd = $fopen("pattern/pat/pat1.pat", "r");
            end else if (which == 2) begin
                fd = $fopen("pattern/pat/pat2.pat", "r");
            end else begin
                fd = $fopen("pattern/pat/pat3.pat", "r");
            end
            if (fd == 0) begin
                $display("FAIL cannot open input pattern %0d", which);
                $finish;
            end
            code = $fscanf(fd, "%d", n);
            if (code != 1 || n != N) begin
                $display("FAIL input header %0d", n);
                $finish;
            end
            for (i = 0; i < N; i = i + 1) begin
                code = $fscanf(fd, "%d %d %d", rr, gg, bb);
                r_mem[i] = rr;
                g_mem[i] = gg;
                b_mem[i] = bb;
            end
            $fclose(fd);

            if (which == 1) begin
                fd = $fopen("pattern/golden/pat1.pat", "r");
            end else if (which == 2) begin
                fd = $fopen("pattern/golden/pat2.pat", "r");
            end else begin
                fd = $fopen("pattern/golden/pat3.pat", "r");
            end
            if (fd == 0) begin
                $display("FAIL cannot open golden pattern %0d", which);
                $finish;
            end
            code = $fscanf(fd, "%d", n);
            for (i = 0; i < N; i = i + 1) begin
                code = $fscanf(fd, "%d %d", ex, ey);
                gx_mem[i] = ex;
                gy_mem[i] = ey;
            end
            $fclose(fd);
        end
    endtask

    task sample_and_check;
        input integer case_id;
        begin
            #1;
            if (o_valid === 1'b1) begin
                if (got >= N) begin
                    $display("FAIL case %0d extra o_valid after %0d pixels", case_id, N);
                    err_cnt = err_cnt + 1;
                end else begin
                    exp_x = gx_mem[got] ? 255 : 0;
                    exp_y = gy_mem[got] ? 255 : 0;
                    if (edge_x !== exp_x[7:0] || edge_y !== exp_y[7:0]) begin
                        if (shown < 8) begin
                            $display("MISMATCH case %0d pix %0d got (%0d,%0d) exp (%0d,%0d)",
                                     case_id, got, edge_x, edge_y, exp_x, exp_y);
                            shown = shown + 1;
                        end
                        err_cnt = err_cnt + 1;
                    end
                end
                got = got + 1;
            end
        end
    endtask

    task run_case;
        input integer case_id;
        input integer pat_id;
        input         mode_i;
        input         with_bubbles;
        input         do_rst;
        begin
            load_pattern(pat_id);
            mode    = mode_i;
            got     = 0;
            err_cnt = 0;
            shown   = 0;

            if (do_rst) begin
                @(negedge clk);
                rst     = 1'b1;
                i_valid = 1'b0;
                rgb_in  = 24'd0;
                repeat (4) @(posedge clk);
                @(negedge clk);
                rst = 1'b0;
            end

            i = 0;
            while (i < N) begin
                @(negedge clk);
                if (with_bubbles && (lfsr[1:0] == 2'b00)) begin
                    i_valid = 1'b0;
                    rgb_in  = 24'hA5_5A_FF;
                end else begin
                    i_valid = 1'b1;
                    rgb_in  = {r_mem[i][7:0], g_mem[i][7:0], b_mem[i][7:0]};
                    i = i + 1;
                end
                lfsr = {lfsr[30:0], lfsr[31] ^ lfsr[21] ^ lfsr[1] ^ lfsr[0]};
                @(posedge clk);
                sample_and_check(case_id);
            end

            @(negedge clk);
            i_valid = 1'b0;
            rgb_in  = 24'd0;

            wait_cycles = 0;
            while (got < N && wait_cycles < 1000) begin
                @(posedge clk);
                sample_and_check(case_id);
                wait_cycles = wait_cycles + 1;
            end

            // Verify no trailing spurious o_valid pulses
            repeat (10) begin
                @(posedge clk);
                sample_and_check(case_id);
            end

            if (got == N && err_cnt == 0) begin
                $display("[PASS] Case %0d (pat%0d, mode=%0d, bubbles=%0d, rst=%0d)",
                         case_id, pat_id, mode_i, with_bubbles, do_rst);
            end else begin
                $display("[FAIL] Case %0d (got=%0d/%0d, err=%0d)", case_id, got, N, err_cnt);
                total_err = total_err + err_cnt + (got != N ? 1 : 0);
            end
        end
    endtask

    initial begin
        total_err = 0;
        lfsr      = 32'h13572468;
        rst       = 1'b1;
        i_valid   = 1'b0;
        mode      = 1'b0;
        rgb_in    = 24'd0;

        // Case 1: pat1 with random i_valid bubbles
        run_case(1, 1, 1'b0, 1'b1, 1'b1);

        // Case 2: pat3 immediately back-to-back WITHOUT rst
        run_case(2, 3, 1'b1, 1'b0, 1'b0);

        // Case 3: Mid-frame async reset abort, then clean pat2 recovery
        load_pattern(2);
        @(negedge clk);
        mode    = 1'b0;
        i_valid = 1'b1;
        for (i = 0; i < 500; i = i + 1) begin
            rgb_in = {r_mem[i][7:0], g_mem[i][7:0], b_mem[i][7:0]};
            @(negedge clk);
        end
        // Assert asynchronous reset mid-frame
        #3;
        rst     = 1'b1;
        i_valid = 1'b0;
        rgb_in  = 24'd0;
        repeat (3) @(posedge clk);
        @(negedge clk);
        rst = 1'b0;
        run_case(3, 2, 1'b0, 1'b0, 1'b0);

        if (total_err == 0) begin
            $display("========================================");
            $display(" [PASS] ALL CORNER-CASE TESTS PASSED");
            $display("========================================");
        end else begin
            $display("========================================");
            $display(" [FAIL] TOTAL ERRORS = %0d", total_err);
            $display("========================================");
        end
        $finish;
    end

endmodule
