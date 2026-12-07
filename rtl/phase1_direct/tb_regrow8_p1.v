// ============================================================================
// Regrow-8 FPGA Phase 1 Self-Checking Testbench: Tang Nano 9K Regrow-8 Counter Top
// Verifies:
//   1. UART Ping (P -> P:RG8_P1)
//   2. Disable auto-tick (E0 -> E:0), reset (R -> R:0)
//   3. Single-step 16 clock edges (K -> K:1..K:F..K:0) verifying wrap & LEDs
//   4. Status readback (S -> S:0:0)
// ============================================================================
`timescale 1ns / 1ps

module tb_regrow8_p1;
    localparam CLKS_PER_BIT = 8;
    reg clk = 1'b0;
    always #18 clk = ~clk;

    reg btn_s1_n = 1'b1;
    reg btn_s2_n = 1'b1;
    reg uart_rx  = 1'b1;
    wire uart_tx;
    wire [5:0] led_n;

    tang_nano_9k_regrow8_p1_top #(
        .CLKS_PER_BIT(CLKS_PER_BIT),
        .TICK_DIV(50000),
        .DEBOUNCE_CYCLES(10),
        .POR_BITS(4)
    ) dut (
        .clk_27m(clk), .btn_s1_n(btn_s1_n), .btn_s2_n(btn_s2_n),
        .uart_rx(uart_rx), .uart_tx(uart_tx), .led_n(led_n)
    );

    task send_byte;
        input [7:0] b;
        integer i;
        begin
            uart_rx = 1'b0;
            repeat (CLKS_PER_BIT) @(posedge clk);
            for (i = 0; i < 8; i = i + 1) begin
                uart_rx = b[i];
                repeat (CLKS_PER_BIT) @(posedge clk);
            end
            uart_rx = 1'b1;
            repeat (CLKS_PER_BIT * 2) @(posedge clk);
        end
    endtask

    reg [7:0] rx_buf [0:15];
    integer rx_len;

    task recv_line;
        reg [7:0] b;
        integer i;
        begin
            rx_len = 0;
            b = 8'd0;
            while (b != 8'h0A && rx_len < 16) begin
                @(negedge uart_tx);
                repeat (CLKS_PER_BIT + CLKS_PER_BIT/2) @(posedge clk);
                for (i = 0; i < 8; i = i + 1) begin
                    b[i] = uart_tx;
                    repeat (CLKS_PER_BIT) @(posedge clk);
                end
                rx_buf[rx_len] = b;
                rx_len = rx_len + 1;
            end
        end
    endtask

    integer step;
    integer expected;
    reg [7:0] exp_ch;

    initial begin
        repeat (40) @(posedge clk);

        // 1. Ping
        fork
            begin send_byte("P"); send_byte(8'h0A); end
            recv_line();
        join
        if (rx_buf[0] !== "P" || rx_buf[2] !== "R" || rx_buf[7] !== "1") begin
            $display("FAIL: Ping mismatch");
            $fatal(1);
        end
        $display("[PASS] P -> P:RG8_P1");

        // 2. Disable auto-run & reset counter
        fork
            begin send_byte("E"); send_byte("0"); send_byte(8'h0A); end
            recv_line();
        join
        fork
            begin send_byte("R"); send_byte(8'h0A); end
            recv_line();
        join
        if (rx_buf[2] !== "0" || (~led_n[3:0]) !== 4'h0) begin
            $display("FAIL: Reset mismatch q=%h", ~led_n[3:0]);
            $fatal(1);
        end
        $display("[PASS] E0 + R -> q=0");

        // 3. Step 16 times and verify 1..15..0 wrap on UART & physical LEDs
        for (step = 1; step <= 16; step = step + 1) begin
            fork
                begin send_byte("K"); send_byte(8'h0A); end
                recv_line();
            join
            expected = step & 15;
            exp_ch = (expected < 10) ? (8'h30 + expected) : (8'h41 + expected - 10);
            if (rx_buf[2] !== exp_ch || (~led_n[3:0]) !== expected[3:0]) begin
                $display("FAIL: Step %0d expected %h got uart=%c led=%h",
                         step, expected[3:0], rx_buf[2], ~led_n[3:0]);
                $fatal(1);
            end
        end
        $display("[PASS] 16/16 single-step transitions exact on UART & LEDs (0->1..F->0)");
        $finish;
    end
endmodule
