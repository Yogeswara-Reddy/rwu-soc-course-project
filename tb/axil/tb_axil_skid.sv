`timescale 1ns/1ps
// -----------------------------------------------------------------------------
// tb_axil_skid.sv : self-checking testbench for axil_skid
//
// Source and sink are random (valid and ready toggle with changing probability).
// Timing style as in the other benches: inputs change 1 ns after the rising
// edge, everything is sampled on the falling edge (= what the next rising edge
// sees).
//
// Checks
//   * every beat accepted at the input comes out once, unchanged, in order
//   * occupancy never exceeds 2 beats (output register + skid register)
//   * out_valid / out_data are held until out_ready (the destination's rule)
//   * no combinatorial input-to-output path (REG=1): the outputs sampled just
//     after the clock edge (+0.5 ns, before the testbench drives) and again at
//     the falling edge must be identical
//   * full throughput: with source valid and sink ready permanently high, one
//     beat per clock, and in_ready never drops
//   * latency: 1 clock with REG=1, 0 with REG=0
//
// Run:  +SEED=<n> +NUM=<beats>   (defaults 1 and 20000)
//   $ verilator --binary --timing -Wno-fatal -Wno-lint -Wno-style tb_axil_skid.sv axil_skid.sv --top-module tb_axil_skid
//   REG=0 variant: add -GREG=0 (Verilator) or -P tb_axil_skid.REG=0 (Icarus)
// -----------------------------------------------------------------------------
module tb_axil_skid #(
    parameter bit REG = 1'b1
);
    localparam int W = 16;

    logic clk = 1'b0, rstn = 1'b0;
    initial forever #5 clk = ~clk;

    logic         in_valid = 1'b0;
    logic [W-1:0] in_data  = '0;
    logic         out_ready = 1'b0;
    logic         in_ready, out_valid;
    logic [W-1:0] out_data;

    axil_skid #(.W(W), .REG(REG)) dut (.clk, .rstn, .in_valid, .in_ready, .in_data,
                                       .out_valid, .out_ready, .out_data);

    int unsigned rng = 32'h1234567;
    function automatic int unsigned rnd();
        rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
        return rng;
    endfunction
    function automatic bit chance(input int pct);
        return (rnd() % 100) < pct;
    endfunction

    int checks = 0, errors = 0;
    task automatic check_true(input logic cond, input string what);
        checks++;
        if (cond !== 1'b1) begin
            errors++;
            if (errors <= 20) $display("FAIL @%0d ns: %s", $time, what);
        end
    endtask

    // ---- stimulus knobs
    int p_valid = 100, p_ready = 100;
    int sent = 0, got = 0, limit = 0;
    logic [W-1:0] next_data;

    // ---- scoreboard / monitor, sampled at the falling edge
    logic [W-1:0] q [$];
    logic         pv = 0, pr = 0;               // previous cycle out_valid / out_ready
    logic [W-1:0] pd;
    logic         s_iv, s_ov, s_ir;             // outputs sampled just after the edge
    logic [W-1:0] s_od;
    int           max_occ = 0, cycles_full = 0, beats_full = 0, lat_cycles = 0;
    logic         measuring = 0;
    logic         took = 0;                     // the offered beat is accepted at the coming edge

    always @(posedge clk) begin
        #0.5;                                   // after the clock edge, before the drive at +1 ns
        s_ir = in_ready;  s_ov = out_valid;  s_od = out_data;
    end

    always @(negedge clk) begin
        if (rstn) begin
            if (REG) begin
                check_true(in_ready === s_ir && out_valid === s_ov && (!s_ov || out_data === s_od),
                           "an output changed after the inputs changed (combinatorial path)");
            end
            if (pv && !pr) check_true(out_valid && out_data === pd, "out_valid/out_data not held until out_ready");
            // beat entering at the coming edge (push first: with REG=0 it leaves in the same cycle)
            took = in_valid && in_ready;
            if (took) begin
                q.push_back(in_data);
                sent++;
            end
            // beat leaving at the coming edge
            if (out_valid && out_ready) begin
                check_true(q.size() > 0, "beat out without a beat in");
                if (q.size() > 0) begin
                    check_true(out_data === q[0], "wrong data / order");
                    void'(q.pop_front());
                end
                got++;
            end
            if (q.size() > max_occ) max_occ = q.size();
            if (measuring) begin
                cycles_full++;
                if (in_valid && in_ready && out_valid && out_ready) beats_full++;
                check_true(in_ready, "full throughput: in_ready dropped");
            end
        end
        pv = out_valid;  pr = out_ready;  pd = out_data;
    end

    // ---- driver: changes 1 ns after the rising edge
    task automatic tick();
        @(posedge clk);
        #1;
    endtask

    task automatic run(input int n, input int pv_pct, input int pr_pct);
        int target = sent + n;
        p_valid = pv_pct;  p_ready = pr_pct;
        while (sent < target) begin
            tick();
            if (!in_valid || took) begin        // nothing pending: choose the next beat (else hold it)
                in_valid = chance(p_valid);
                in_data  = W'(rnd());
            end
            out_ready = chance(p_ready);
        end
        in_valid = 1'b0;
    endtask

    task automatic drain();
        out_ready = 1'b1;
        repeat (6) tick();
        check_true(q.size() == 0, "beats left in the buffer after drain");
    endtask

    int seed = 1, num = 20000;
    initial begin
        if ($value$plusargs("SEED=%d", seed)) ;
        if ($value$plusargs("NUM=%d",  num))  ;
        rng ^= 32'(seed) * 32'h9E3779B1;
        if (rng == 0) rng = 1;
        $display("axil_skid testbench, REG=%0d SEED=%0d NUM=%0d", REG, seed, num);
        repeat (3) tick();
        rstn = 1'b1;
        repeat (2) tick();
        check_true(out_valid === 1'b0, "out_valid low after reset");
        if (REG) check_true(in_ready === 1'b1, "in_ready high after reset");

        // latency: single beat into an empty buffer, sink ready
        out_ready = 1'b1;
        in_valid  = 1'b1;  in_data = 16'hBEEF;
        @(negedge clk);                                  // the beat is accepted at the coming edge
        if (REG) begin
            check_true(out_valid === 1'b0, "REG=1: beat must not appear in the cycle it is offered");
            tick();  in_valid = 1'b0;
            @(negedge clk);
            check_true(out_valid === 1'b1 && out_data === 16'hBEEF, "REG=1: beat appears one cycle later");
        end else begin
            check_true(out_valid === 1'b1 && out_data === 16'hBEEF, "REG=0: beat visible in the same cycle");
            tick();  in_valid = 1'b0;
        end
        drain();

        // full throughput
        in_valid = 1'b1;  out_ready = 1'b1;
        tick();
        for (int i = 0; i < 50; i++) begin in_data = W'(rnd()); tick(); end
        measuring = 1'b1;
        for (int i = 0; i < 50; i++) begin in_data = W'(rnd()); tick(); end
        measuring = 1'b0;
        in_valid = 1'b0;
        drain();
        check_true(beats_full >= 48, "full throughput: not one beat per clock");
        $display("      full-throughput window: %0d beats in %0d cycles", beats_full, cycles_full);

        // random: different source/sink behaviours
        run(num / 5, 100,  30);                          // slow sink: buffer fills up
        run(num / 5,  30, 100);                          // slow source
        run(num / 5,  60,  60);
        run(num / 5, 100, 100);
        run(num / 5,  90,  10);
        drain();

        check_true(max_occ <= 2 || !REG, "more than 2 beats buffered");
        check_true(sent == got, "beats lost or duplicated");
        $display("      %0d beats through, max occupancy %0d", got, max_occ);
        if (errors == 0) $display("PASS: all %0d checks passed", checks);
        else             $display("FAIL: %0d of %0d checks failed", errors, checks);
        $finish;
    end

    initial begin
        #50_000_000;
        $display("FAIL: global timeout");
        $finish;
    end
endmodule
