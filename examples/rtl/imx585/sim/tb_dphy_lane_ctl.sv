`timescale 1ns/1ps

// Testbench: dphy_lane_ctl against LP/HS lane waveforms (200MHz control clock).

module tb_dphy_lane_ctl;

    logic clk = 1'b0;
    always #2.5 clk = ~clk;

    logic       rst = 1'b1;
    logic       lp_p = 1'b1, lp_n = 1'b1;
    wire        odten, drst_n, active;
    wire  [1:0] lp_state;
    wire [15:0] bursts;
    logic [7:0] settle = 8'd20;
    logic [7:0] drain  = 8'd30;     // 150ns.
    wire        busy;
    logic       force_arm = 1'b0;

    dphy_lane_ctl dut (.clk(clk), .rst(rst), .settle(settle), .drain(drain), .force_arm(force_arm), .lp_p(lp_p), .lp_n(lp_n),
        .hsrx_odten(odten), .rx_drst_n(drst_n), .lp_state(lp_state), .active(active), .busy(busy), .bursts(bursts));

    int errors = 0;
    time t_lp00, t_odten, t_drst, t_fall, t_rel;

    task automatic check(input bit cond, input string msg);
        if (!cond) begin errors++; $display("FAIL: %s (t=%0t)", msg, $time); end
    endtask

    // SoT: LP-11 -> LP-01 (80ns) -> LP-00; HS lasts `hs_ns`; EoT: back to LP-11 (through LP-10 glitch if asked).
    task automatic burst(input int idle_ns, input int hs_ns, input bit glitch);
        lp_p = 1; lp_n = 1;  #(idle_ns);
        lp_p = 0; lp_n = 1;  #(80);
        lp_p = 0; lp_n = 0;  t_lp00 = $time;
        fork
            begin : mon
                t_odten = 0; t_drst = 0;
                fork
                    begin wait (odten); t_odten = $time; end
                    begin wait (drst_n); t_drst = $time; end
                join
            end
        join_none
        #(hs_ns);
        if (glitch) begin lp_p = 1; lp_n = 0; #(10); lp_p = 0; lp_n = 0; #(30); end   // Glitch while in HS.
        t_fall = $time;
        lp_p = 1; lp_n = 1;
    endtask

    initial begin
        repeat (10) @(posedge clk);
        rst = 1'b0;

        // Burst 1: clean.
        burst(300, 600, 0);
        #200;
        $display("burst 1: termination %0t, reset release %0t after LP-00 (now %0t)", t_odten - t_lp00, t_drst - t_lp00, $time);
        check(t_odten != 0 && (t_odten - t_lp00) <= 25, $sformatf("termination latency %0t after LP-00", t_odten - t_lp00));
        check(t_drst != 0 && (t_drst - t_lp00) >= 90 && (t_drst - t_lp00) <= 140,
            $sformatf("reset released %0t after LP-00 (settle 20 cycles)", t_drst - t_lp00));
        check(!odten && !active && !busy && !drst_n, "back to idle after LP-11 and drain");
        check(bursts == 1, "1 burst counted");

        // Drain: the termination goes at once, the reset is released for `drain` cycles more.
        burst(300, 300, 0);
        #50;
        check(!odten && !active && drst_n && busy, "drain: terminated off, reset still released");
        t_rel = $time;
        wait (!drst_n);
        check(($time - t_fall) >= 150 && ($time - t_fall) <= 190, $sformatf("reset asserted %0t after LP-11 (drain 30 cycles)", $time - t_fall));
        drain = 8'd0;
        burst(300, 300, 0);
        #60;
        check(!drst_n && !busy, "drain 0: reset asserted right away");
        drain = 8'd30;

        // Burst 2: LP-10 glitch inside the HS burst must not end it.
        burst(300, 400, 1);
        #10;
        check(odten && drst_n, "glitch (LP-10) during HS ignored");
        #100;
        check(!odten, "burst 2 ends on LP-11");
        #250;
        check(!drst_n, "reset asserted after the drain");

        // Not armed: LP-00 without a preceding LP-11 (sensor already in HS when we start) is ignored.
        rst = 1'b1; repeat (4) @(posedge clk); rst = 1'b0;
        lp_p = 0; lp_n = 0; #300;
        check(!odten, "no termination without LP-11 first");
        lp_p = 1; lp_n = 1; #200;
        check(!odten, "still idle");

        // force_arm: LP-00 without a preceding LP-11 (continuous clock already running) is accepted.
        rst = 1'b1; repeat (4) @(posedge clk); rst = 1'b0;
        lp_p = 0; lp_n = 0; #300;
        check(!odten, "force_arm low: still ignored");
        force_arm = 1'b1; #60;
        check(odten && active, "force_arm: terminated although LP-11 was never seen");
        force_arm = 1'b0;
        lp_p = 1; lp_n = 1; #400;
        check(!odten && !busy, "force_arm: released on LP-11");
        rst = 1'b1; repeat (4) @(posedge clk); rst = 1'b0; lp_p = 1; lp_n = 1; #100;

        // Short LP-00 abort (LP-01 then back to LP-11, never HS).
        lp_p = 0; lp_n = 1; #80; lp_p = 1; lp_n = 1; #200;
        check(!odten && bursts == 0, "LP-01 only: no burst");

        // Abort inside SETTLE: LP-00 for 30ns then LP-11 stable.
        lp_p = 0; lp_n = 0; #30; lp_p = 1; lp_n = 1; #100;
        check(!odten && !drst_n && !busy, "abort in settle");

        // Back-to-back bursts, the second one starting while the first is draining (60ns of LP-11).
        rst = 1'b1; repeat (4) @(posedge clk); rst = 1'b0;
        burst(200, 300, 0); burst(200, 300, 0); #400;
        check(bursts == 2, $sformatf("2 bursts total, got %0d", bursts));
        // A burst starting inside the drain (LP-11 for 60ns only): terminated again, settle restarted.
        burst(200, 300, 0);              // Ends with LP-11.
        #60;
        lp_p = 0; lp_n = 1; #80;
        lp_p = 0; lp_n = 0; #30;
        check(odten && !drst_n && active, "burst inside the drain: terminated again, settle running");
        #150;
        check(odten && drst_n, "burst inside the drain: receiving after settle");
        lp_p = 1; lp_n = 1; #400;
        check(!odten && !drst_n && !busy, "idle after the drain");
        check(bursts == 4, $sformatf("4 bursts total, got %0d", bursts));

        if (errors == 0) $display("PASS: tb_dphy_lane_ctl (t=%0t)", $time);
        else             $display("FAILED: %0d errors", errors);
        $finish;
    end

    initial begin #100_000; $display("FAIL: timeout"); $finish; end

endmodule
