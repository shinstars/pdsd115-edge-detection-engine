`timescale 1ns/1ps
// v6.9_ICG6 (TLATNCAX6) (TA-Compliant 24x12 TLATNCAX6 ICG): Two-Phase Ping-Pong 24x12 Latch Champion (v6.4 datapath + Ping-Pong d1_ev/d1_od 24x12 LB)
//   - Ping-Pong d1_ev/d1_od holds every input pixel STATIC for 2 FULL cycles (immune to +0.53*T MAX-SDF skew!)
//   - 24 lanes x 12 stages (22.5 cyc/stage -> 1.0 FULL cycle hold gap between every adjacent latch pair!)
//   - Entry st[0] = lo-phase (1.0*T setup); BOTH taps st[5] & st[11] = hi-phase (1.0*T setup to M1!)
//   - Only 48 latches/clock-gate + gn_hi/gn_lo -> CLKINV ~0.35ns < T/2 (ZERO pulse swallowing!)
module edge_detection_engine (
    input  wire        clk, rst,
    input  wire [23:0] rgb_in,
    input  wire        i_valid,
    input  wire        mode,           // 0 mean, 1 median
    output wire [7:0]  edge_x, edge_y,
    output wire        o_valid
);
    function cmp3_lt;
        input [2:0] a;
        input [2:0] b;
        reg [2:0] g, k;
        begin
            g = (~a) & b;
            k = (~a) | b;
            cmp3_lt = g[2] | (k[2] & g[1]) | (k[2] & k[1] & g[0]);
        end
    endfunction

    function cmp3_eq;
        input [2:0] a;
        input [2:0] b;
        begin
            cmp3_eq = ~(|(a ^ b));
        end
    endfunction

    function cmp2_le;
        input [1:0] a;
        input [1:0] b;
        reg [1:0] g, k;
        begin
            g = (~a) & b;
            k = (~a) | b;
            cmp2_le = g[1] | (k[1] & k[0]);
        end
    endfunction

    function cmp2_lt;
        input [1:0] a;
        input [1:0] b;
        reg [1:0] g, k;
        begin
            g = (~a) & b;
            k = (~a) | b;
            cmp2_lt = g[1] | (k[1] & g[0]);
        end
    endfunction

    function cmp2_eq;
        input [1:0] a;
        input [1:0] b;
        begin
            cmp2_eq = ~(|(a ^ b));
        end
    endfunction

    // Carry-Only Prefix Group Helpers: return {K_grp, G_grp}
    function [1:0] grp2_gk;
        input g0, k0, g1, k1;
        begin
            grp2_gk = {k1 & k0, g1 | (k1 & g0)};
        end
    endfunction

    function [1:0] grp3_gk;
        input g0, k0, g1, k1, g2, k2;
        reg g10, k10;
        begin
            g10 = g1 | (k1 & g0);
            k10 = k1 & k0;
            grp3_gk = {k2 & k10, g2 | (k2 & g10)};
        end
    endfunction

    // =========================================================================
    // Explicit Zero-MUX Pre-Prefix CLA Helpers (prep <=0.28 ns, eval <=0.25 ns)
    // =========================================================================
    // 4-bit cin=0 CLA (~0.45 ns, used when both operands arrive together with cin=0)
    function [4:0] add4_cla_nocin;
        input [3:0] a;
        input [3:0] b;
        reg [3:0] p, g, k;
        reg g32, k32, c1, c2, c3, c4;
        begin
            p   = a ^ b;
            g   = a & b;
            k   = a | b;
            c1  = g[0];
            c2  = g[1] | (k[1] & g[0]);
            g32 = g[3] | (k[3] & g[2]);
            k32 = k[3] & k[2];
            c3  = g[2] | (k[2] & c2);
            c4  = g32  | (k32  & c2);
            add4_cla_nocin = {c4, p[3] ^ c3, p[2] ^ c2, p[1] ^ c1, p[0]};
        end
    endfunction

    // 4-bit pre-prefix WITH carry-out: pack {k30,g30, k20,g20, k10,g10, k0,g0, p[3:0]} (12 bits)
    function [11:0] pre4_prep;
        input [3:0] a;
        input [3:0] b;
        reg [3:0] p, g, k;
        reg g10, k10, g32, k32, g20, k20, g30, k30;
        begin
            p   = a ^ b;
            g   = a & b;
            k   = a | b;
            g10 = g[1] | (k[1] & g[0]);
            k10 = k[1] & k[0];
            g32 = g[3] | (k[3] & g[2]);
            k32 = k[3] & k[2];
            g20 = g[2] | (k[2] & g10);
            k20 = k[2] & k10;
            g30 = g32  | (k32  & g10);
            k30 = k32  & k10;
            pre4_prep = {k30, g30, k20, g20, k10, g10, k[0], g[0], p};
        end
    endfunction

    // 4-bit pre-prefix eval -> {c4, sum[3:0]} (1 AO21 + 1 XOR2 = ~0.25 ns)
    function [4:0] pre4_eval;
        input [11:0] pre;
        input        cin;
        reg [3:0] p;
        reg c1, c2, c3, c4;
        begin
            p  = pre[3:0];
            c1 = pre[4]  | (pre[5]  & cin);
            c2 = pre[6]  | (pre[7]  & cin);
            c3 = pre[8]  | (pre[9]  & cin);
            c4 = pre[10] | (pre[11] & cin);
            pre4_eval = {c4, p[3] ^ c3, p[2] ^ c2, p[1] ^ c1, p[0] ^ cin};
        end
    endfunction

    // 4-bit pre-prefix WITHOUT carry-out: pack {k20,g20, k10,g10, k0,g0, p[3:0]} (10 bits)
    function [9:0] pre4_nc_prep;
        input [3:0] a;
        input [3:0] b;
        reg [3:0] p, g, k;
        reg g10, k10, g20, k20;
        begin
            p   = a ^ b;
            g   = a & b;
            k   = a | b;
            g10 = g[1] | (k[1] & g[0]);
            k10 = k[1] & k[0];
            g20 = g[2] | (k[2] & g10);
            k20 = k[2] & k10;
            pre4_nc_prep = {k20, g20, k10, g10, k[0], g[0], p};
        end
    endfunction

    function [3:0] pre4_nc_eval;
        input [9:0] pre;
        input       cin;
        reg [3:0] p;
        reg c1, c2, c3;
        begin
            p  = pre[3:0];
            c1 = pre[4] | (pre[5] & cin);
            c2 = pre[6] | (pre[7] & cin);
            c3 = pre[8] | (pre[9] & cin);
            pre4_nc_eval = {p[3] ^ c3, p[2] ^ c2, p[1] ^ c1, p[0] ^ cin};
        end
    endfunction

    // 3-bit pre-prefix WITH carry-out: pack {k20,g20, k10,g10, k0,g0, p[2:0]} (9 bits)
    function [8:0] pre3_prep;
        input [2:0] a;
        input [2:0] b;
        reg [2:0] p, g, k;
        reg g10, k10, g20, k20;
        begin
            p   = a ^ b;
            g   = a & b;
            k   = a | b;
            g10 = g[1] | (k[1] & g[0]);
            k10 = k[1] & k[0];
            g20 = g[2] | (k[2] & g10);
            k20 = k[2] & k10;
            pre3_prep = {k20, g20, k10, g10, k[0], g[0], p};
        end
    endfunction

    function [3:0] pre3_eval;
        input [8:0] pre;
        input       cin;
        reg [2:0] p;
        reg c1, c2, c3;
        begin
            p  = pre[2:0];
            c1 = pre[3] | (pre[4] & cin);
            c2 = pre[5] | (pre[6] & cin);
            c3 = pre[7] | (pre[8] & cin);
            pre3_eval = {c3, p[2] ^ c2, p[1] ^ c1, p[0] ^ cin};
        end
    endfunction

    // 3-bit pre-prefix WITHOUT carry-out: pack {k10,g10, k0,g0, p[2:0]} (7 bits)
    function [6:0] pre3_nc_prep;
        input [2:0] a;
        input [2:0] b;
        reg [2:0] p, g, k;
        reg g10, k10;
        begin
            p   = a ^ b;
            g   = a & b;
            k   = a | b;
            g10 = g[1] | (k[1] & g[0]);
            k10 = k[1] & k[0];
            pre3_nc_prep = {k10, g10, k[0], g[0], p};
        end
    endfunction

    function [2:0] pre3_nc_eval;
        input [6:0] pre;
        input       cin;
        reg [2:0] p;
        reg c1, c2;
        begin
            p  = pre[2:0];
            c1 = pre[3] | (pre[4] & cin);
            c2 = pre[5] | (pre[6] & cin);
            pre3_nc_eval = {p[2] ^ c2, p[1] ^ c1, p[0] ^ cin};
        end
    endfunction

    // 2-bit pre-prefix WITH carry-out: pack {k10,g10, k0,g0, p[1:0]} (6 bits, ~0.16 ns!)
    function [5:0] pre2_prep;
        input [1:0] a;
        input [1:0] b;
        reg [1:0] p, g, k;
        reg g10, k10;
        begin
            p   = a ^ b;
            g   = a & b;
            k   = a | b;
            g10 = g[1] | (k[1] & g[0]);
            k10 = k[1] & k[0];
            pre2_prep = {k10, g10, k[0], g[0], p};
        end
    endfunction

    function [2:0] pre2_eval;
        input [5:0] pre;
        input       cin;
        reg c1, c2;
        begin
            c1 = pre[2] | (pre[3] & cin);
            c2 = pre[4] | (pre[5] & cin);
            pre2_eval = {c2, pre[1] ^ c1, pre[0] ^ cin};
        end
    endfunction

    // 2-bit pre-prefix WITHOUT carry-out: pack {k0,g0, p[1:0]} (4 bits)
    function [3:0] pre2_nc_prep;
        input [1:0] a;
        input [1:0] b;
        begin
            pre2_nc_prep = {a[0] | b[0], a[0] & b[0], a ^ b};
        end
    endfunction

    function [1:0] pre2_nc_eval;
        input [3:0] pre;
        input       cin;
        reg c1;
        begin
            c1 = pre[2] | (pre[3] & cin);
            pre2_nc_eval = {pre[1] ^ c1, pre[0] ^ cin};
        end
    endfunction


    // ---------------------------------------------------------------- control
    // one counter for the whole chip; split run_x / run_y (fanout <= 14 each)
    reg       rst_r, rst_lb1_n, rst_lb2_n, iv_r, run_x, run_y;
    reg [3:0] xl;  reg [2:0] xh;  reg xl15, en_y, en_yh;
    reg [3:0] yl;  reg [3:0] yh;  reg yl15;
    reg       y_is1, y_is2, y_is130, y_ge2;
    reg       ev_f, ev_s, ev_o;
    reg       zt1, zb1, zt2, zb2, ov;
    reg       md1, md3, md5;
    wire [6:0] x = {xh, xl};
    wire       x_126    = (x == 7'd126);
    wire       run_next = (run_x ? ~(ev_o & y_is130) : iv_r) & ~rst_r;
    always @(posedge clk) begin
        rst_r <= rst;  rst_lb1_n <= ~rst_r;  rst_lb2_n <= ~rst_r;  iv_r <= i_valid;
        md1 <= mode;  md3 <= mode;  md5 <= mode;
        run_x <= run_next;
        run_y <= run_next;
        if (!run_x) begin
            xl <= 0; xh <= 0; xl15 <= 0; en_y <= 0; en_yh <= 0;
        end else begin
            xl    <= xl + 4'd1;
            xl15  <= (xl == 4'd14);
            if (xl15) xh <= xh + 3'd1;
            en_y  <= x_126;
            en_yh <= x_126 & yl15;
        end
        if (!run_y) begin
            yl <= 0; yh <= 0;
        end else begin
            if (en_y)  yl <= yl + 4'd1;
            if (en_yh) yh <= yh + 4'd1;
        end
        yl15    <= (yl == 4'd15);
        y_is1   <= (yh == 0) & (yl == 4'd1);
        y_is2   <= (yh == 0) & (yl == 4'd2);
        y_is130 <= yh[3] & yl[1];
        y_ge2   <= (|yh) | (|yl[3:1]);
        ev_f    <= (x == 7'd5);
        ev_s    <= (x == 7'd16);
        ev_o    <= (x == 7'd24);
        zt1     <= run_y & (ev_f ? y_is1 : zt1);
        zb1     <= run_y & (ev_f ? yh[3] : zb1);
        zt2     <= run_y & (ev_s ? y_is2 : zt2);
        zb2     <= run_y & (ev_s ? (yh[3] & (|yl[1:0])) : zb2);
        ov      <= run_y & (ev_o ? (y_ge2 & ~y_is130) : ov);
    end
    // x-border flags: right border of one row is followed by left border of the next
    reg rgt1, rgt1_l, rgt1_h, lz_mn, lz_mn_dl, lz_mn_dh, q1, q2, rgt_lo, rgt_md, rgt_hi, lft_lo, lft_md, lft_hi;
    reg rgt2x, rgt2y, s2a_rgt, s2b_rgt, s2b_lft;
    always @(posedge clk) begin
        rgt1     <= (x == 7'd10);
        rgt1_l   <= (x == 7'd10);
        rgt1_h   <= (x == 7'd10);
        lz_mn    <= (x == 7'd10) & ~mode;
        lz_mn_dl <= lz_mn;
        lz_mn_dh <= lz_mn;
        q1       <= rgt1;               // right flag with F2a regs
        q2     <= q1;                   // left  flag with F2a regs
        rgt_lo <= q1; rgt_md <= q1; rgt_hi <= q1;
        lft_lo <= q2; lft_md <= q2; lft_hi <= q2;
        rgt2x  <= (x == 7'd21);
        rgt2y  <= (x == 7'd21);
        s2a_rgt <= rgt2x;  s2b_rgt <= s2a_rgt;  s2b_lft <= s2b_rgt;
    end

    // ---------------------------------------------------------------- gray: LSB-first carry-save Horner
    // one bit-slice (r,g,b) contributes 77r+150g+29b; acc = slice + floor(acc/2), gray = acc>>1
    function [8:0] fg;                  // direct form, used for the two lowest slices
        input r, g, b;
        begin
            fg[0] = r ^ b;
            fg[1] = g ^ (r & b);
            fg[2] = (r & ~g & ~b) | (~r & g & ~b) | (~r & ~g & b);
            fg[3] = ~g & (r | b);
            fg[4] = ~r & (g | b);
            fg[5] = (r & g & ~b) | (r & ~g & b) | (~r & g & b);
            fg[6] = r & ~(g & b);
            fg[7] = g & ~(r & b);
            fg[8] = r & g & b;
        end
    endfunction
    function [2:0] rec;                 // recode a slice so that every weight below is one gate
        input r, g, b;
        begin
            rec[2] = ~((r & g) | (g & b) | (r & b));
            rec[1] = (~r & (g | b)) | (r & g & ~b);
            rec[0] = (~g & (r | b)) | (r & g & ~b);
        end
    endfunction
    function [8:0] fx;                  // 77r+150g+29b from the recoded slice
        input [2:0] z;
        begin
            fx[0] = z[2] ? z[0] : z[1];
            fx[1] = z[0] ? ~z[2] : z[1];
            fx[2] = z[2] & (z[1] | z[0]);
            fx[3] = z[0] & (z[2] | ~z[1]);
            fx[4] = z[1] & (z[2] | ~z[0]);
            fx[5] = ~z[2] & (z[1] | z[0]);
            fx[6] = z[0] & ~(z[2] & z[1]);
            fx[7] = z[1] & ~(z[2] & z[0]);
            fx[8] = ~(z[2] | z[1] | z[0]);
        end
    endfunction
    function [15:0] step;               // {S[7:0], M[7:0]}: carry-save of slice + floor(previous/2)
        input [7:0] s, m;  input [8:0] f;
        reg [7:0] h, t, c;
        begin
            h = s ^ m;
            t = f[7:0] ^ h;
            c = (s & m) | (f[7:0] & (s | m));
            step = {f[8], t[7:1], c};
        end
    endfunction
    reg [7:0] ir, ig, ib;
    reg [2:0] z2_1, z3_1, z4_1, z5_1, z6_1, z7_1, z3_2, z4_2, z5_2, z6_2, z7_2, z4_3, z5_3, z6_3, z7_3, z5_4, z6_4, z7_4, z6_5, z7_5, z7_6;
    reg [7:0] s1, k1, s2, k2, s3, k3, s4, k4, s5, k5, s6, k6, s7, k7;
    wire [8:0] f0 = fg(ir[0], ig[0], ib[0]);
    wire [8:0] f1 = fg(ir[1], ig[1], ib[1]);
    always @(posedge clk) begin
        ir <= rgb_in[23:16]; ig <= rgb_in[15:8]; ib <= rgb_in[7:0];
        s1 <= {f1[8], f1[7:1] ^ f0[8:2]};                       // floor(f0/2) + f1, then halved
        k1 <= f1[7:0] & f0[8:1];
        z2_1 <= rec(ir[2], ig[2], ib[2]); z3_1 <= rec(ir[3], ig[3], ib[3]); z4_1 <= rec(ir[4], ig[4], ib[4]);
        z5_1 <= rec(ir[5], ig[5], ib[5]); z6_1 <= rec(ir[6], ig[6], ib[6]); z7_1 <= rec(ir[7], ig[7], ib[7]);
        {s2, k2} <= step(s1, k1, fx(z2_1));  z3_2 <= z3_1; z4_2 <= z4_1; z5_2 <= z5_1; z6_2 <= z6_1; z7_2 <= z7_1;
        {s3, k3} <= step(s2, k2, fx(z3_2));  z4_3 <= z4_2; z5_3 <= z5_2; z6_3 <= z6_2; z7_3 <= z7_2;
        {s4, k4} <= step(s3, k3, fx(z4_3));  z5_4 <= z5_3; z6_4 <= z6_3; z7_4 <= z7_3;
        {s5, k5} <= step(s4, k4, fx(z5_4));  z6_5 <= z6_4; z7_5 <= z7_4;
        {s6, k6} <= step(s5, k5, fx(z6_5));  z7_6 <= z7_5;
        {s7, k7} <= step(s6, k6, fx(z7_6));
    end
    reg [4:0] gc_lo; reg [9:0] gc_pre; reg [7:0] gray;
    always @(posedge clk) begin
        gc_lo  <= add4_cla_nocin(s7[3:0], k7[3:0]);
        gc_pre <= pre4_nc_prep(s7[7:4], k7[7:4]);
        gray   <= zb1 ? 8'd0 : {pre4_nc_eval(gc_pre, gc_lo[4]), gc_lo[3:0]};
    end

    // ---------------------------------------------------------------- line buffer 1
    wire [7:0] b0 = gray;
    wire [7:0] m0, t0;
    reg  [7:0] b1, b2, m1, m2, t1, t2;
    always @(posedge clk) begin
        b1 <= b0; b2 <= b1;
        m1 <= m0; m2 <= m1;
        t1 <= t0; t2 <= t1;
    end
    line_buffer u_lb1 (.clk(clk), .rst_n(rst_lb1_n), .din(gray), .zt(zt1), .m0(m0), .t0(t0));

    // ---------------------------------------------------------------- F1: column sort + column sum
    reg a_hl,a_he,a_ml,a_me,a_le, b_hl,b_he,b_ml,b_me,b_le, c_hl,c_he,c_ml,c_me,c_le;
    reg [7:0] cs, cc;
    always @(posedge clk) begin
        a_hl <= cmp3_lt(t0[7:5],m0[7:5]); a_he <= cmp3_eq(t0[7:5],m0[7:5]); a_ml <= cmp3_lt(t0[4:2],m0[4:2]); a_me <= cmp3_eq(t0[4:2],m0[4:2]); a_le <= cmp2_le(t0[1:0],m0[1:0]);
        b_hl <= cmp3_lt(m0[7:5],b0[7:5]); b_he <= cmp3_eq(m0[7:5],b0[7:5]); b_ml <= cmp3_lt(m0[4:2],b0[4:2]); b_me <= cmp3_eq(m0[4:2],b0[4:2]); b_le <= cmp2_le(m0[1:0],b0[1:0]);
        c_hl <= cmp3_lt(t0[7:5],b0[7:5]); c_he <= cmp3_eq(t0[7:5],b0[7:5]); c_ml <= cmp3_lt(t0[4:2],b0[4:2]); c_me <= cmp3_eq(t0[4:2],b0[4:2]); c_le <= cmp2_le(t0[1:0],b0[1:0]);
        cs <= t0 ^ m0 ^ b0;
        cc <= (t0 & m0) | (m0 & b0) | (t0 & b0);
    end
    wire ab = a_hl | (a_he & (a_ml | (a_me & a_le)));
    wire bc = b_hl | (b_he & (b_ml | (b_me & b_le)));
    wire ac = c_hl | (c_he & (c_ml | (c_me & c_le)));
    reg  lo_sT_nl, lo_sM_nl, lo_sT_nh, lo_sM_nh, md_sT, md_sM, hi_sT_n, hi_sM_n;
    reg [4:0] cs_lo; reg cs_c5; reg [8:0] cs_pre; reg cc8;
    wire [4:0] cs_res = add4_cla_nocin(cs[4:1], cc[3:0]);
    always @(posedge clk) begin
        lo_sT_nl <= (~ab) | (~ac); lo_sM_nl <= ab | (~bc);
        lo_sT_nh <= (~ab) | (~ac); lo_sM_nh <= ab | (~bc);
        md_sT    <= ab ^ ac;       md_sM    <= (ab == bc);
        hi_sT_n  <= ab | ac;       hi_sM_n  <= (~ab) | bc;
        cs_lo <= {cs_res[3:0], cs[0]};  cs_c5 <= cs_res[4];
        cs_pre <= pre3_prep(cs[7:5], cc[6:4]);  cc8 <= cc[7];
    end
    wire [3:0] cs_mid = pre3_eval(cs_pre, cs_c5);
    wire [9:0] csum   = {cc8 & cs_mid[3], cc8 ^ cs_mid[3], cs_mid[2:0], cs_lo};
    reg [7:0] R_lo, R_md, R_hi, M_lo, M_md, M_hi, L_lo, L_md, L_hi, P_lo, P_md, P_hi, Q_lo, Q_md, Q_hi;
    always @(posedge clk) begin
        R_lo[3:0] <= md1 ? (lo_sT_nl ? (lo_sM_nl ? b2[3:0] : m2[3:0]) : t2[3:0]) : csum[3:0];
        R_lo[7:4] <= md1 ? (lo_sT_nh ? (lo_sM_nh ? b2[7:4] : m2[7:4]) : t2[7:4]) : csum[7:4];
        R_md <= md_sT ? t2 : (md_sM ? m2 : b2);
        if (!md1) R_md[1:0] <= csum[9:8];
        R_hi <= hi_sT_n ? (hi_sM_n ? b2 : m2) : t2;
        M_lo <= R_lo;  M_md <= R_md;  M_hi <= R_hi;
        L_lo <= M_lo;  L_md <= M_md;  L_hi <= M_hi;
        P_lo <= L_lo;  P_md <= L_md;  P_hi <= L_hi;
        Q_lo <= P_lo;  Q_md <= P_md;  Q_hi <= P_hi;
    end

    // ---------------------------------------------------------------- F2: three-column max / med / min
    reg [4:0] lo_bc, lo_ac, md_bc, md_ac, hi_bc, hi_ac;              // {hl,he,ml,me,le}
    reg       lo_ab, md_ab, hi_ab;                                    // already resolved (1 bit instead of 5)
    function [4:0] cmpf; input [7:0] a, b;
        cmpf = {cmp3_lt(a[7:5],b[7:5]), cmp3_eq(a[7:5],b[7:5]), cmp3_lt(a[4:2],b[4:2]), cmp3_eq(a[4:2],b[4:2]), cmp2_le(a[1:0],b[1:0])};
    endfunction
    function res5; input [4:0] f; res5 = f[4] | (f[3] & (f[2] | (f[1] & f[0]))); endfunction
    wire lo_bcr = res5(lo_bc), md_bcr = res5(md_bc), hi_bcr = res5(hi_bc);
    always @(posedge clk) begin
        lo_bc <= cmpf(M_lo,R_lo);  lo_ac <= cmpf(L_lo,R_lo);  lo_ab <= lo_bcr;
        md_bc <= cmpf(M_md,R_md);  md_ac <= cmpf(L_md,R_md);  md_ab <= md_bcr;
        hi_bc <= cmpf(M_hi,R_hi);  hi_ac <= cmpf(L_hi,R_hi);  hi_ab <= hi_bcr;
    end
    // border: a missing column is 0, so it may be ordered below everything (no ==0 detectors needed)
    wire l_ab = q2 | lo_ab, l_bc = ~q1 & lo_bcr, l_ac = q2 | (~q1 & res5(lo_ac));
    wire m_ab = q2 | md_ab, m_bc = ~q1 & md_bcr, m_ac = q2 | (~q1 & res5(md_ac));
    wire h_ab = q2 | hi_ab, h_bc = ~q1 & hi_bcr, h_ac = q2 | (~q1 & res5(hi_ac));
    reg ca_sL_nl, ca_sM_nl, ca_sL_nh, ca_sM_nh;
    reg cb_sL_l,  cb_sM_l,  cb_sL_h,  cb_sM_h;
    reg cc_sL_nl, cc_sM_nl, cc_sL_nh, cc_sM_nh;
    always @(posedge clk) begin
        ca_sL_nl <= l_ab | l_ac;         ca_sM_nl <= (~l_ab) | l_bc;
        ca_sL_nh <= l_ab | l_ac;         ca_sM_nh <= (~l_ab) | l_bc;
        cb_sL_l  <= m_ab ^ m_ac;         cb_sM_l  <= (m_ab == m_bc);
        cb_sL_h  <= m_ab ^ m_ac;         cb_sM_h  <= (m_ab == m_bc);
        cc_sL_nl <= (~h_ab) | (~h_ac);   cc_sM_nl <= h_ab | (~h_bc);
        cc_sL_nh <= (~h_ab) | (~h_ac);   cc_sM_nh <= h_ab | (~h_bc);
    end
    // Nibble-split 1-hot border-folded 3:1 MUXes (fanout 4 -> kills AO22XL 0.33ns!)
    wire ca_eLl = (~ca_sL_nl) & (~lft_lo), ca_eMl = ca_sL_nl & (~ca_sM_nl), ca_eRl = ca_sL_nl & ca_sM_nl & (~rgt_lo);
    wire ca_eLh = (~ca_sL_nh) & (~lft_lo), ca_eMh = ca_sL_nh & (~ca_sM_nh), ca_eRh = ca_sL_nh & ca_sM_nh & (~rgt_lo);
    wire cb_eLl = cb_sL_l     & (~lft_md), cb_eMl = (~cb_sL_l) & cb_sM_l,   cb_eRl = (~cb_sL_l) & (~cb_sM_l) & (~rgt_md);
    wire cb_eLh = cb_sL_h     & (~lft_md), cb_eMh = (~cb_sL_h) & cb_sM_h,   cb_eRh = (~cb_sL_h) & (~cb_sM_h) & (~rgt_md);
    wire cc_eLl = (~cc_sL_nl) & (~lft_hi), cc_eMl = cc_sL_nl & (~cc_sM_nl), cc_eRl = cc_sL_nl & cc_sM_nl & (~rgt_hi);
    wire cc_eLh = (~cc_sL_nh) & (~lft_hi), cc_eMh = cc_sL_nh & (~cc_sM_nh), cc_eRh = cc_sL_nh & cc_sM_nh & (~rgt_hi);
    reg [7:0] va, vb, vc;
    always @(posedge clk) begin
        va[3:0] <= ({4{ca_eLl}} & Q_lo[3:0]) | ({4{ca_eMl}} & P_lo[3:0]) | ({4{ca_eRl}} & L_lo[3:0]);
        va[7:4] <= ({4{ca_eLh}} & Q_lo[7:4]) | ({4{ca_eMh}} & P_lo[7:4]) | ({4{ca_eRh}} & L_lo[7:4]);
        vb[3:0] <= ({4{cb_eLl}} & Q_md[3:0]) | ({4{cb_eMl}} & P_md[3:0]) | ({4{cb_eRl}} & L_md[3:0]);
        vb[7:4] <= ({4{cb_eLh}} & Q_md[7:4]) | ({4{cb_eMh}} & P_md[7:4]) | ({4{cb_eRh}} & L_md[7:4]);
        vc[3:0] <= ({4{cc_eLl}} & Q_hi[3:0]) | ({4{cc_eMl}} & P_hi[3:0]) | ({4{cc_eRl}} & L_hi[3:0]);
        vc[7:4] <= ({4{cc_eLh}} & Q_hi[7:4]) | ({4{cc_eMh}} & P_hi[7:4]) | ({4{cc_eRh}} & L_hi[7:4]);
    end

    // ---------------------------------------------------------------- mean: /9 by casting out nines (octal digits)
    //   s = 512A + 64B + 8C + D   with 512 = 57*9-1, 64 = 7*9+1, 8 = 9-1, so
    //   floor(s/9) = 57A + 7B + C + e,  e = floor((B+D-A-C)/9)
    //   everything kept non-negative:  R = B+D+18-A-C,  e+2 = floor(R/9)
    //   J = B+18-A-C = 8j+y            q = 8*(7A+B+2-j) + (floor(R/9) - y)
    function [3:0] add3_c;
        input [2:0] a, b;  input ci;
        reg [2:0] p, g, k;  reg c1, c2, c3;
        begin
            p = a ^ b;  g = a & b;  k = a | b;
            c1 = g[0] | (k[0] & ci);
            c2 = g[1] | (k[1] & c1);
            c3 = (g[2] | (k[2] & g[1])) | ((k[2] & k[1]) & c1);
            add3_c = {c3, p[2] ^ c2, p[1] ^ c1, p[0] ^ ci};
        end
    endfunction
    function [5:0] add5;                // 3 low bits select a 2-bit conditional sum
        input [4:0] a, b;
        reg [4:0] p, g, k;  reg c2, c3;
        begin
            p = a ^ b;  g = a & b;  k = a | b;
            c2 = g[1] | (k[1] & g[0]);
            c3 = (g[2] | (k[2] & g[1])) | ((k[2] & k[1]) & g[0]);
            add5 = {c3 ? (g[4] | (k[4] & k[3])) : (g[4] | (k[4] & g[3])),
                    c3 ? (p[4] ^ k[3]) : (p[4] ^ g[3]), p[3] ^ c3, p[2] ^ c2, p[1] ^ g[0], p[0]};
        end
    endfunction
    function [4:0] add4_2;              // 4-bit + 2-bit
        input [3:0] a;  input [1:0] b;
        reg c1, c2;
        begin
            c1 = a[0] & b[0];
            c2 = (a[1] & b[1]) | ((a[1] | b[1]) & c1);
            add4_2 = {(a[3] & a[2]) & c2, a[3] ^ (a[2] & c2), a[2] ^ c2, (a[1] ^ b[1]) ^ c1, a[0] ^ b[0]};
        end
    endfunction
    function [4:0] add5_2;              // 5-bit + 2-bit + c (mod 32)
        input [4:0] a;  input [1:0] b;  input ci;
        reg c1, c2;
        begin
            c1 = (a[0] & b[0]) | ((a[0] | b[0]) & ci);
            c2 = (a[1] & b[1]) | ((a[1] | b[1]) & c1);
            add5_2 = {a[4] ^ ((a[3] & a[2]) & c2), a[3] ^ (a[2] & c2), a[2] ^ c2, (a[1] ^ b[1]) ^ c1, a[0] ^ b[0] ^ ci};
        end
    endfunction
    function [2:0] div9;                // floor(R/9) for R in 0..45
        input [5:0] r;
        begin
            div9[2] = r[5] & (r[4] | r[3] | r[2]);
            div9[1] = (~r[5] & r[4] & (r[3] | r[2] | r[1])) | (r[5] & ~(r[4] | r[3] | r[2]));
            div9[0] = (~r[5] & ~r[4] & r[3] & (r[2] | r[1] | r[0])) | (~r[5] & r[4] & ~(r[3] | r[2] | r[1]))
                    | (~r[5] & r[4] & r[3] & (r[2] | (r[1] & r[0]))) | (r[5] & ~(r[4] | r[3] | r[2])) | (r[5] & r[3] & r[2] & r[0]);
        end
    endfunction
    // Explicit zero-plus 5-bit prefix adder for nK = (dB + ka_r) mod 32 (4 gates max, kills 7-gate ripple)
    function [4:0] add5_db_ka;
        input [3:0] db;
        input [4:0] ka;
        reg p0, g0, p1, g1, k1, c2;
        reg pp0, gg0, kk0, pp1, gg1, kk1, g10, k10, c3, c4;
        begin
            p0  = db[0] ^ ka[0];  g0  = db[0] & ka[0];
            p1  = db[1] ^ ka[1];  g1  = db[1] & ka[1];  k1  = db[1] | ka[1];
            c2  = g1 | (k1 & g0);
            pp0 = db[2] ^ ka[2];  gg0 = db[2] & ka[2];  kk0 = db[2] | ka[2];
            pp1 = db[3] ^ ka[3];  gg1 = db[3] & ka[3];  kk1 = db[3] | ka[3];
            g10 = gg1 | (kk1 & gg0);
            k10 = kk1 & kk0;
            c3  = gg0 | (kk0 & c2);
            c4  = g10 | (k10 & c2);
            add5_db_ka = {ka[4] ^ c4, pp1 ^ c3, pp0 ^ c2, p1 ^ g0, p0};
        end
    endfunction
    wire [9:0] wL = {lz_mn_dh ? 5'd0 : {L_md[1:0], L_lo[7:5]}, lz_mn_dl ? 5'd0 : L_lo[4:0]};
    wire [9:0] wM = {M_md[1:0], M_lo};
    wire [9:0] wR = {rgt1_h   ? 5'd0 : {R_md[1:0], R_lo[7:5]}, rgt1_l   ? 5'd0 : R_lo[4:0]};
    reg  [9:0] ss; reg [10:1] sc;
    reg  [3:0] dB, dC, dD; reg [1:0] dZ; reg [4:0] ka_r;
    reg  [4:0] nU, nW, nK; reg [1:0] nZ;
    reg  [5:0] rR; reg [2:0] ry; reg rc; reg [4:0] rE0, rE1;
    wire       a0_w  = ss[9] ^ sc[9];
    wire       a1x_w = ~(sc[10] ^ (ss[9] | sc[9]));
    wire       a2_w  = ~((ss[9] ^ sc[9]) & sc[10]);
    wire [3:0] yw = add4_2({1'b0, nU[2:0]}, nZ);
    always @(posedge clk) begin
        ss <= wL ^ wM ^ wR;
        sc <= (wL & wM) | (wM & wR) | (wL & wR);
        // digits (C and A are complemented so that only additions are needed)
        dB   <= add3_c(ss[8:6], sc[8:6], 1'b0);
        dC   <= add3_c(~ss[5:3], ~sc[5:3], ~ss[9]);
        dD   <= add3_c(ss[2:0], {sc[2:1], 1'b0}, 1'b0);
        dZ   <= ~sc[10:9];
        ka_r <= {a1x_w, ~a0_w, a2_w, a1x_w, a0_w};
        // pair sums
        nU  <= add4_cla_nocin(dB, dC);
        nW  <= add4_2(dD, dZ);
        nZ  <= dZ;
        nK  <= add5_db_ka(dB, ka_r);
        // R for the remainder look-up, y = J%8, both candidates of the upper part
        rR  <= add5(nU, nW);
        ry  <= yw[2:0];  rc <= yw[3];
        rE0 <= add5_2(nK, ~nU[4:3], 1'b1);
        rE1 <= add5_2(nK, ~nU[4:3], 1'b0);
    end

    // ---------------------------------------------------------------- F3/F4: med3; its registers also carry the mean path
    reg [4:0] fab, fbc, fac;
    reg [7:0] wa, wb, wc, xa, xb, xc, med;
    reg       sA_l, sB_l, sA_h, sB_h;
    reg [2:0] qlo; reg bor;
    wire r_ab = res5(fab), r_bc = res5(fbc), r_ac = res5(fac);
    wire med_eAl = sA_l, med_eBl = (~sA_l) & sB_l, med_eCl = (~sA_l) & (~sB_l);
    wire med_eAh = sA_h, med_eBh = (~sA_h) & sB_h, med_eCh = (~sA_h) & (~sB_h);
    always @(posedge clk) begin
        fab <= cmpf(va,vb);  fbc <= cmpf(vb,vc);  fac <= cmpf(va,vc);
        wa  <= va;  wb <= vb;  wc <= vc;
        sA_l <= md3 ? (r_ab ^ r_ac) : ~rc;
        sB_l <= ~md3 | (r_ab == r_bc);
        sA_h <= md3 ? (r_ab ^ r_ac) : ~rc;
        sB_h <= ~md3 | (r_ab == r_bc);
        xa  <= md3 ? wa : {rE0, div9(rR)};
        xb  <= md3 ? wb : {rE1, ry};
        xc  <= wc;
        med[3:0] <= ({4{med_eAl}} & xa[3:0]) | ({4{med_eBl}} & xb[3:0]) | ({4{med_eCl}} & xc[3:0]);
        med[7:4] <= ({4{med_eAh}} & xa[7:4]) | ({4{med_eBh}} & xb[7:4]) | ({4{med_eCh}} & xc[7:4]);
        qlo <= {xa[2] ^ xb[2] ^ ((~xa[1] & xb[1]) | ((~xa[1] | xb[1]) & (~xa[0] & xb[0]))), xa[1] ^ xb[1] ^ (~xa[0] & xb[0]), xa[0] ^ xb[0]};
        bor <= ~md5 & cmp3_lt(xa[2:0], xb[2:0]);
    end
    reg [7:0] filt;
    wire [4:0] mdec = med[7:3] ^ {bor & ~(med[6] | med[5] | med[4] | med[3]), bor & ~(med[5] | med[4] | med[3]), bor & ~(med[4] | med[3]), bor & ~med[3], bor};
    always @(posedge clk) filt <= zb2 ? 8'd0 : {mdec, md5 ? med[2:0] : qlo};

    // ---------------------------------------------------------------- line buffer 2
    wire [7:0] sb0 = filt;
    wire [7:0] sm0, st0;
    reg  [3:0] sb1_hi;
    always @(posedge clk) sb1_hi <= sb0[7:4];
    line_buffer u_lb2 (.clk(clk), .rst_n(rst_lb2_n), .din(filt), .zt(zt2), .m0(sm0), .t0(st0));

    // ---------------------------------------------------------------- Sobel (same arithmetic as v5.0)
    wire [8:0] t9 = {1'b0, st0}, m9 = {sm0, 1'b0}, b9 = {1'b0, sb0};
    reg [8:0] xcs; reg [8:1] xcc; reg [11:0] ylo_pre; reg [3:0] st_hi;
    always @(posedge clk) begin
        xcs     <= t9 ^ m9 ^ b9;
        xcc     <= (t9[7:0] & m9[7:0]) | (m9[7:0] & b9[7:0]) | (t9[7:0] & b9[7:0]);
        ylo_pre <= pre4_prep(sb0[3:0], ~st0[3:0]);
        st_hi   <= st0[7:4];
    end
    wire [4:0] cx_res = add4_cla_nocin(xcs[4:1], xcc[4:1]);
    wire [4:0] cy_res = pre4_eval(ylo_pre, 1'b1);
    reg [4:0] cx_lo5; reg cx_c5; reg [11:0] cx_hi_pre; reg [3:0] cy_lo4; reg cy_c4; reg [11:0] cy_hi_pre;
    always @(posedge clk) begin
        cx_lo5 <= {cx_res[3:0], xcs[0]};  cx_c5 <= cx_res[4];  cx_hi_pre <= pre4_prep(xcs[8:5], xcc[8:5]);
        cy_lo4 <= cy_res[3:0];            cy_c4 <= cy_res[4];  cy_hi_pre <= pre4_prep(sb1_hi, ~st_hi);
    end
    wire [4:0] cx_hi5 = pre4_eval(cx_hi_pre, cx_c5);
    wire [4:0] cy_hi5 = pre4_eval(cy_hi_pre, cy_c4);
    reg [9:0] cx_R, cx_M, cx_L;  reg [8:0] cy_R, cy_M, cy_L;
    always @(posedge clk) begin
        cx_R <= {cx_hi5, cx_lo5};                   cx_M <= cx_R;  cx_L <= cx_M;
        cy_R <= {~cy_hi5[4], cy_hi5[3:0], cy_lo4};  cy_M <= cy_R;  cy_L <= rgt2y ?  9'd0 : cy_M;
    end
    wire [2:0] hr = cx_R[9:7], hl = cx_L[9:7];
    wire [6:0] lr = cx_R[6:0], ll = cx_L[6:0];
    wire [2:0] hl_p1 = {hl[2] ^ (hl[1] & hl[0]), hl[1] ^ hl[0], ~hl[0]};
    wire [2:0] hr_p1 = {hr[2] ^ (hr[1] & hr[0]), hr[1] ^ hr[0], ~hr[0]};
    wire [8:0] uR9 = rgt2y ? 9'd0 : cy_R;
    wire [11:0] yL12 = {{3{cy_L[8]}}, cy_L}, yM12 = {{2{cy_M[8]}}, cy_M, 1'b0}, yR12 = {{3{uR9[8]}}, uR9};
    wire [11:0] gys_w = yL12 ^ yM12 ^ yR12;
    wire [11:0] gymaj = (yL12 & yM12) | (yM12 & yR12) | (yL12 & yR12);
    reg gx_eq, gx_r1, gx_l1, gx_lg128, gx_rg128, eqh, eqm, rgh, rgm, rgl, lgh, lgm, lgl;
    reg [10:0] gys; reg [11:1] gyc;
    always @(posedge clk) begin
        gx_eq    <= cmp3_eq(hr, hl);
        gx_r1    <= (~(&hl)) & cmp3_eq(hr, hl_p1);
        gx_l1    <= (~(&hr)) & cmp3_eq(hl, hr_p1);
        gx_lg128 <= (|hl[2:1]) | (hl[0] & (|ll));
        gx_rg128 <= (|hr[2:1]) | (hr[0] & (|lr));
        eqh <= cmp3_eq(ll[6:4], lr[6:4]);  eqm <= cmp2_eq(ll[3:2], lr[3:2]);
        rgh <= cmp3_lt(ll[6:4], lr[6:4]);  rgm <= cmp2_lt(ll[3:2], lr[3:2]);  rgl <= cmp2_lt(ll[1:0], lr[1:0]);
        lgh <= cmp3_lt(lr[6:4], ll[6:4]);  lgm <= cmp2_lt(lr[3:2], ll[3:2]);  lgl <= cmp2_lt(lr[1:0], ll[1:0]);
        gys <= gys_w[10:0];  gyc <= gymaj[10:0];
    end
    wire lo_rgt = rgh | (eqh & rgm) | (eqh & eqm & rgl);
    wire lo_lgt = lgh | (eqh & lgm) | (eqh & eqm & lgl);
    wire gx_int_w = ((~gx_eq) & (~gx_r1) & (~gx_l1)) | (gx_r1 & lo_rgt) | (gx_l1 & lo_lgt);
    wire [11:0] ga = {gys[10], gys[10:0]}, gb = {gyc[11:1], 1'b0};
    wire [11:1] gp = ga[11:1] ^ gb[11:1];
    wire [10:1] gg = ga[10:1] & gb[10:1], gk = ga[10:1] | gb[10:1];
    wire [11:1] sp = {~gp[11:8], gp[7], ~gp[6:1]};
    wire [11:1] cp = {gk[10:8], gg[7], gk[6:1], ga[0]};
    wire [10:1] pg = sp[10:1] & cp[10:1], pk = sp[10:1] | cp[10:1];
    wire [1:0] pg0 = grp2_gk(pg[1],pk[1],pg[2],pk[2]), pg1 = grp2_gk(pg[3],pk[3],pg[4],pk[4]), pg2 = grp2_gk(pg[5],pk[5],pg[6],pk[6]),
               pg3 = grp2_gk(pg[7],pk[7],pg[8],pk[8]), pg4 = grp2_gk(pg[9],pk[9],pg[10],pk[10]);
    wire [11:2] sn = {gp[11:8], ~gp[7], gp[6:2]};
    wire [11:2] cn = {gg[10:8], gk[7], gg[6:1]};
    wire [10:2] ng = sn[10:2] & cn[10:2], nk = sn[10:2] | cn[10:2];
    wire [1:0] ng0 = grp2_gk(ng[2],nk[2],ng[3],nk[3]), ng1 = grp2_gk(ng[4],nk[4],ng[5],nk[5]), ng2 = grp2_gk(ng[6],nk[6],ng[7],nk[7]),
               ng3 = grp2_gk(ng[8],nk[8],ng[9],nk[9]);
    reg gx_int, gx_lg2, gx_rg2;
    reg pG0,pG1,pK1,pG2,pK2,pG3,pK3,pG4,pK4, nG0,nG1,nK1,nG2,nK2,nG3,nK3,nG4,nK4, ps11_n, ns11;
    always @(posedge clk) begin
        gx_int <= gx_int_w;  gx_lg2 <= gx_lg128;  gx_rg2 <= gx_rg128;
        pG0 <= pg0[0]; {pK1,pG1} <= pg1; {pK2,pG2} <= pg2; {pK3,pG3} <= pg3; {pK4,pG4} <= pg4; ps11_n <= ~(sp[11] ^ cp[11]);
        nG0 <= ng0[0]; {nK1,nG1} <= ng1; {nK2,nG2} <= ng2; {nK3,nG3} <= ng3; nG4 <= ng[10]; nK4 <= nk[10]; ns11 <= sn[11] ^ cn[11];
    end
    wire gx_gt_w = s2b_lft ? gx_rg2 : (s2b_rgt ? gx_lg2 : gx_int);
    wire p_c9_w  = (pG3 | (pK3 & pG2)) | ((pK3 & pK2) & (pG1 | (pK1 & pG0)));
    wire n_c10_w = (nG3 | (nK3 & nG2)) | ((nK3 & nK2) & (nG1 | (nK1 & nG0)));
    reg gxl, gxh, p_c9_r, pG4_r, pK4_r, n_c10_r, nG4_r, nK4_r, psl, psh, nsl, nsh;
    always @(posedge clk) begin
        gxl <= gx_gt_w;  gxh <= gx_gt_w;
        p_c9_r <= p_c9_w;   pG4_r <= pG4;  pK4_r <= pK4;
        n_c10_r <= n_c10_w; nG4_r <= nG4;  nK4_r <= nK4;
        psl <= ps11_n; psh <= ps11_n; nsl <= ns11; nsh <= ns11;
    end
    wire pc11_w = pG4_r | (pK4_r & p_c9_r);
    wire nc11_w = nG4_r | (nK4_r & n_c10_r);
    reg ovn; reg [7:0] exn, eyn;
    always @(posedge clk) begin
        ovn      <= ~ov;
        exn[3:0] <= {4{~(ov & gxl)}};  exn[7:4] <= {4{~(ov & gxh)}};
        eyn[3:0] <= {4{~(ov & ((psl ^ pc11_w) | (nsl ^ nc11_w)))}};
        eyn[7:4] <= {4{~(ov & ((psh ^ pc11_w) | (nsh ^ nc11_w)))}};
    end
    assign o_valid = ~ovn;  assign edge_x = ~exn;  assign edge_y = ~eyn;
endmodule

// ICGA: TA-Compliant Two-Phase Ping-Pong 24x12 Latch LB using explicit tsmc13 TLATNCAX6 ICG cells
//   - Rule 1: 100% of storage latches (2,304/LB) explicitly scoped inside line_buffer (0 unintentional latches)
//   - Rule 2: 100% of storage latch G pins driven DIRECTLY by TLATNCAX6.ECK (0 combinational gates on G!)
//   - Rule 3: Explicit TLATNCAX6 instantiation (locked DC_syn.tcl compatible; RTL stub under !SYNTHESIS && !GLS)
module line_buffer (
    input  wire       clk,
    input  wire       rst_n,
    input  wire [7:0] din,
    input  wire       zt,
    output reg  [7:0] m0,
    output reg  [7:0] t0
);
    reg       ev_tog, od_tog;
    reg [7:0] d1_ev, d1_od;

    reg        rst_n_lo, rst_n_hi;
    reg [11:0] phi_lo, phi_hi;
    wire [23:0] phi = {phi_hi, phi_lo};

    always @(posedge clk) begin
        rst_n_lo <= rst_n;
        rst_n_hi <= rst_n;
        phi_lo   <= rst_n_lo ? {phi_lo[10:0], phi_hi[11]} : 12'd1;
        phi_hi   <= rst_n_hi ? {phi_hi[10:0], phi_lo[11]} : 12'd0;
        ev_tog   <= rst_n_lo ? (~ev_tog) : 1'b0;
        od_tog   <= rst_n_hi ? (~od_tog) : 1'b1;
    end

    // Dedicated clock-tree inverters for negative-phase ICGs (4x CLKINVX8, fanout = 6 ICGs each)
    wire [3:0] clk_n;
    genvar gc;
    generate
        for (gc = 0; gc < 4; gc = gc + 1) begin : gen_clkn
            CLKINVX8 u_clkn (.A(clk), .Y(clk_n[gc]));
        end
    endgenerate

    // 48 official tsmc13 TLATNCAX6 ICG cells per LB (24 hi-phase on clk, 24 lo-phase on clk_n)
    wire [23:0] g_hi, g_lo;
    genvar gp;
    generate
        for (gp = 0; gp < 24; gp = gp + 1) begin : gen_icg
            TLATNCAX6 u_icg_hi (.CK(clk),         .E(phi[gp]), .ECK(g_hi[gp]));
            TLATNCAX6 u_icg_lo (.CK(clk_n[gp/6]), .E(phi[gp]), .ECK(g_lo[gp]));
        end
    endgenerate

    // 24 lanes x 12 stages = 2,304 storage latches; 100% driven directly by TLATNCAX6.ECK!
    wire [7:0] tap_m [0:23];
    wire [7:0] tap_t [0:23];
    genvar i, k;
    generate
        for (i = 0; i < 24; i = i + 1) begin : lane
            wire [7:0] q [0:12];
            if (i % 2 == 0) begin : ev_in
                assign q[0] = d1_ev;
            end else begin : od_in
                assign q[0] = d1_od;
            end
            for (k = 0; k < 12; k = k + 1) begin : st
                reg  [7:0] l;
                wire [7:0] di = q[k];
                if (k % 2 == 0) begin : lo
                    wire g = g_lo[(i + 240 - (3 * k) / 2) % 24];
                    always @(g or di) if (g) l <= di;
                end else begin : hi
                    wire g = g_hi[(i + 240 - (3 * k + 1) / 2) % 24];
                    always @(g or di) if (g) l <= di;
                end
                assign q[k + 1] = l;
            end
            assign tap_m[i] = q[6];
            assign tap_t[i] = q[12];
        end
    endgenerate

    wire [7:0] m_g0_0 = ({8{phi[5]}} & tap_m[0]) | ({8{phi[6]}} & tap_m[1]) | ({8{phi[7]}} & tap_m[2]);
    wire [7:0] m_g0_1 = ({8{phi[8]}} & tap_m[3]) | ({8{phi[9]}} & tap_m[4]) | ({8{phi[10]}} & tap_m[5]);
    wire [7:0] m1_m0_w = m_g0_0 | m_g0_1;
    wire [7:0] m_g1_0 = ({8{phi[11]}} & tap_m[6]) | ({8{phi[12]}} & tap_m[7]) | ({8{phi[13]}} & tap_m[8]);
    wire [7:0] m_g1_1 = ({8{phi[14]}} & tap_m[9]) | ({8{phi[15]}} & tap_m[10]) | ({8{phi[16]}} & tap_m[11]);
    wire [7:0] m1_m1_w = m_g1_0 | m_g1_1;
    wire [7:0] m_g2_0 = ({8{phi[17]}} & tap_m[12]) | ({8{phi[18]}} & tap_m[13]) | ({8{phi[19]}} & tap_m[14]);
    wire [7:0] m_g2_1 = ({8{phi[20]}} & tap_m[15]) | ({8{phi[21]}} & tap_m[16]) | ({8{phi[22]}} & tap_m[17]);
    wire [7:0] m1_m2_w = m_g2_0 | m_g2_1;
    wire [7:0] m_g3_0 = ({8{phi[23]}} & tap_m[18]) | ({8{phi[0]}} & tap_m[19]) | ({8{phi[1]}} & tap_m[20]);
    wire [7:0] m_g3_1 = ({8{phi[2]}} & tap_m[21]) | ({8{phi[3]}} & tap_m[22]) | ({8{phi[4]}} & tap_m[23]);
    wire [7:0] m1_m3_w = m_g3_0 | m_g3_1;

    wire [7:0] t_g0_0 = ({8{phi[13]}} & tap_t[0]) | ({8{phi[14]}} & tap_t[1]) | ({8{phi[15]}} & tap_t[2]);
    wire [7:0] t_g0_1 = ({8{phi[16]}} & tap_t[3]) | ({8{phi[17]}} & tap_t[4]) | ({8{phi[18]}} & tap_t[5]);
    wire [7:0] m1_t0_w = t_g0_0 | t_g0_1;
    wire [7:0] t_g1_0 = ({8{phi[19]}} & tap_t[6]) | ({8{phi[20]}} & tap_t[7]) | ({8{phi[21]}} & tap_t[8]);
    wire [7:0] t_g1_1 = ({8{phi[22]}} & tap_t[9]) | ({8{phi[23]}} & tap_t[10]) | ({8{phi[0]}} & tap_t[11]);
    wire [7:0] m1_t1_w = t_g1_0 | t_g1_1;
    wire [7:0] t_g2_0 = ({8{phi[1]}} & tap_t[12]) | ({8{phi[2]}} & tap_t[13]) | ({8{phi[3]}} & tap_t[14]);
    wire [7:0] t_g2_1 = ({8{phi[4]}} & tap_t[15]) | ({8{phi[5]}} & tap_t[16]) | ({8{phi[6]}} & tap_t[17]);
    wire [7:0] m1_t2_w = t_g2_0 | t_g2_1;
    wire [7:0] t_g3_0 = ({8{phi[7]}} & tap_t[18]) | ({8{phi[8]}} & tap_t[19]) | ({8{phi[9]}} & tap_t[20]);
    wire [7:0] t_g3_1 = ({8{phi[10]}} & tap_t[21]) | ({8{phi[11]}} & tap_t[22]) | ({8{phi[12]}} & tap_t[23]);
    wire [7:0] m1_t3_w = t_g3_0 | t_g3_1;

    reg [7:0] m1_m0, m1_m1, m1_m2, m1_m3;
    reg [7:0] m1_t0, m1_t1, m1_t2, m1_t3;

    always @(posedge clk) begin
        if (ev_tog) d1_ev <= din;
        if (od_tog) d1_od <= din;
        m1_m0 <= m1_m0_w; m1_m1 <= m1_m1_w; m1_m2 <= m1_m2_w; m1_m3 <= m1_m3_w;
        m1_t0 <= m1_t0_w; m1_t1 <= m1_t1_w; m1_t2 <= m1_t2_w; m1_t3 <= m1_t3_w;
        m0 <= m1_m0 | m1_m1 | m1_m2 | m1_m3;
        t0 <= zt ? 8'd0 : (m1_t0 | m1_t1 | m1_t2 | m1_t3);
    end
endmodule

// synopsys translate_off
`ifndef SYNTHESIS
`ifndef GLS
// Behavioral models of tsmc13 standard cells for standalone RTL simulation
// (Stripped by Synopsys DC where SYNTHESIS is predefined, and by GLS which loads tsmc13.v)
module TLATNCAX6 (output wire ECK, input wire E, input wire CK);
    reg n0;
    always @(CK or E) if (!CK) n0 <= E;
    assign ECK = n0 & CK;
endmodule

module CLKINVX8 (output wire Y, input wire A);
    assign Y = ~A;
endmodule
`endif
`endif
// synopsys translate_on
