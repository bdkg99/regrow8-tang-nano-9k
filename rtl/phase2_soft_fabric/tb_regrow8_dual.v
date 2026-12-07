// ============================================================================
// Regrow-8 FPGA Phase 2 Self-Checking Testbench: Dual-Core Self-Healing Soft-Fabric
// Instantiates tang_nano_9k_regrow8_dual_top (SIDE_LOG2=4 -> Dual 16x16 for
// fast full-RTL simulation) and verifies end-to-end bare-metal UART behavior:
//   1. Ping (P -> P:RG8_2X16)
//   2. Load an inverter path on BOTH Core 0 and Core 1 across interior tiles:
//        tile (0,1)=16 : IN pad 0, track 0 = local(1)
//        tile (1,1)=17 : relay wire, track 0 = West[0] (code 2)
//        tile (2,1)=18 : NOT(sock0=1), track 0 = West[0] (2), track 1 = local(1)
//        tile (3,1)=19 : OUT pad 0 (sock0=2), track 1 = West[1] (code 3)
//      Drive in_pads=0x0000 -> verify BOTH cores output 0x0001; drive 0x0001 -> 0x0000!
//   3. Permanently DAMAGE tile 17 on Core 0 (D0011):
//        - Verify probe B0011 -> B:0:0 (dead) while Core 1 B1011 -> B:1:1 (healthy)
//        - Verify hardware REJECTS writing to dead tile 17 (W0011... -> W:0:DEAD)
//        - Drive in=0x0001 -> Core 0 breaks (reads stuck 0 -> NOT(0)=1 instead of 0!)
//          while Core 1 stays 100% healthy (outputs 0x0000)!
//   4. HEAL Core 0 by rerouting SOUTH around dead tile 17 via (0,2)=32 -> (1,2)=33 -> (2,2)=34 -> (2,1)=18:
//        - Stream delta tile writes ONLY to healthy tiles (no re-flash!)
//        - Drive in=0x0001 -> Core 0 output recovers to 0x0000, in=0x0000 -> 0x0001!
//   5. Verify telemetry S reports Core 0 fault_cnt=0001, Core 1 fault_cnt=0000.
// ============================================================================
`timescale 1ns / 1ps

module tb_regrow8_dual;
    localparam CLKS_PER_BIT = 4;
    reg clk = 1'b0;
    always #18 clk = ~clk;

    reg btn_s1_n = 1'b1;
    reg btn_s2_n = 1'b1;
    reg uart_rx  = 1'b1;
    wire uart_tx;
    wire [5:0] led_n;

    tang_nano_9k_regrow8_dual_top #(
        .SIDE_LOG2(4),
        .CLKS_PER_BIT(CLKS_PER_BIT),
        .DEBOUNCE_CYCLES(10),
        .POR_BITS(3)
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

    reg [7:0] rx_buf [0:31];
    integer rx_len;

    task recv_line;
        reg [7:0] b;
        integer i;
        begin
            rx_len = 0;
            b = 8'd0;
            while (b != 8'h0A && rx_len < 32) begin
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

    task send_cmd_str;
        input [255:0] str;
        input integer len;
        integer idx;
        reg [7:0] ch;
        begin
            fork
                begin
                    for (idx = len - 1; idx >= 0; idx = idx - 1) begin
                        ch = str[idx*8 +: 8];
                        send_byte(ch);
                    end
                    send_byte(8'h0A);
                end
                recv_line();
            join
        end
    endtask

    // Helper: format 72-bit wire vector (track 0 in [5:0], track 1 in [11:6]) into 18 hex chars
    // Wire hex layout in UART command: cmd_buf[10..27] = MSB..LSB of 72-bit vector!
    //   track 0 = bits [5:0], track 1 = bits [11:6]
    //   Example: track0=1 -> 0x000000000000000001 ("000000000000000001")
    //            track0=2 -> 0x000000000000000002 ("000000000000000002")
    //            track0=2, track1=1 -> (1<<6)|2 = 0x42 ("000000000000000042")
    //            track1=3 -> (3<<6) = 0xC0 ("0000000000000000C0")
    //            track0=26 (N[0]) -> 0x1A ("00000000000000001A")
    //            track0=38 (S[0]) -> 0x26; track1=1 -> (1<<6)|0x26 = 0x66 ("000000000000000066")

    initial begin
        // Wait for ST_CLEAR of 256 tiles x 12 tracks (~3200 cycles)
        repeat (3500) @(posedge clk);

        // 1. Ping
        send_cmd_str("P", 1);
        if (rx_buf[0] !== "P" || rx_buf[8] !== "1" || rx_buf[9] !== "6") begin
            $display("FAIL: Ping mismatch len=%0d", rx_len);
            $fatal(1);
        end
        $display("[PASS] 1. Ping -> P:RG8_2X16");

        // 2. Program inverter circuit on BOTH Core 0 and Core 1:
        //    tile 010 (16): IN pad 0 (cfg=00001), track0=local(1)
        //    tile 011 (17): BLANK (cfg=00000), track0=W[0](2)
        //    tile 012 (18): NOT sock0=1 (cfg=00013), track0=W[0](2), track1=local(1) -> 0x42
        //    tile 013 (19): OUT pad 0 sock0=2 (cfg=00022), track1=W[1](3) -> 0xC0
        send_cmd_str("W001000001000000000000000001", 28);
        send_cmd_str("W001100000000000000000000002", 28);
        send_cmd_str("W001200013000000000000000042", 28);
        send_cmd_str("W0013000220000000000000000C0", 28);

        send_cmd_str("W101000001000000000000000001", 28);
        send_cmd_str("W101100000000000000000000002", 28);
        send_cmd_str("W101200013000000000000000042", 28);
        send_cmd_str("W1013000220000000000000000C0", 28);

        // Drive in=0x0000 on both cores, tick 8 hops, expect out=0x0001 on both
        send_cmd_str("I00000", 6);
        send_cmd_str("I10000", 6);
        send_cmd_str("K08", 3);
        send_cmd_str("O0", 2);
        if (rx_buf[7] !== "1") begin $display("FAIL: Core0 in=0 expected 1 got %c", rx_buf[7]); $fatal(1); end
        send_cmd_str("O1", 2);
        if (rx_buf[7] !== "1") begin $display("FAIL: Core1 in=0 expected 1 got %c", rx_buf[7]); $fatal(1); end

        // Drive in=0x0001 on both cores, tick 8 hops, expect out=0x0000 on both
        send_cmd_str("I00001", 6);
        send_cmd_str("I10001", 6);
        send_cmd_str("K08", 3);
        send_cmd_str("O0", 2);
        if (rx_buf[7] !== "0") begin $display("FAIL: Core0 in=1 expected 0 got %c", rx_buf[7]); $fatal(1); end
        send_cmd_str("O1", 2);
        if (rx_buf[7] !== "0") begin $display("FAIL: Core1 in=1 expected 0 got %c", rx_buf[7]); $fatal(1); end
        $display("[PASS] 2. Both Core 0 & Core 1 execute live 12-track NOT circuit");

        // 3. Permanently damage tile 17 (0x011) on Core 0 ONLY
        send_cmd_str("D0011", 5);
        send_cmd_str("B0011", 5);
        if (rx_buf[4] !== "0") begin $display("FAIL: Core0 dead tile probed healthy"); $fatal(1); end
        send_cmd_str("B1011", 5);
        if (rx_buf[4] !== "1") begin $display("FAIL: Core1 tile damaged by Core0 fault!"); $fatal(1); end

        // Verify hardware rejects write to dead tile 0x011 on Core 0
        send_cmd_str("W001100000000000000000000002", 28);
        if (rx_buf[4] !== "D") begin $display("FAIL: Hardware did not reject dead tile write"); $fatal(1); end

        // Tick 8 hops with in=0x0001: Core 0 now sees stuck-at-0 -> NOT(0)=1 (BROKEN!), Core 1 stays 0 (HEALTHY!)
        send_cmd_str("K08", 3);
        send_cmd_str("O0", 2);
        if (rx_buf[7] !== "1") begin $display("FAIL: Core0 did not break after damage"); $fatal(1); end
        send_cmd_str("O1", 2);
        if (rx_buf[7] !== "0") begin $display("FAIL: Core1 affected by Core0 damage"); $fatal(1); end
        if (led_n[4] !== 1'b0) begin $display("FAIL: Fault LED4 did not turn ON"); $fatal(1); end
        $display("[PASS] 3. Core 0 tile 17 permanently dead (W rejected, circuit broken) while Core 1 stays 100%% healthy");

        // 4. Heal Core 0 by rerouting SOUTH around dead tile 17:
        //    (0,2)=0x020: track0 = N[0] (26=0x1A)
        //    (1,2)=0x021: track0 = W[0] (2=0x02)
        //    (2,2)=0x022: track0 = W[0] (2=0x02)
        //    (2,1)=0x012: NOT(sock0=1), track0 = S[0] (38=0x26), track1 = local(1) -> (1<<6)|0x26 = 0x66
        send_cmd_str("W00200000000000000000000001A", 28);
        send_cmd_str("W002100000000000000000000002", 28);
        send_cmd_str("W002200000000000000000000002", 28);
        send_cmd_str("W001200013000000000000000066", 28);

        // Tick 12 hops (detour is longer) with in=0x0001 -> Core 0 recovers to 0x0000!
        send_cmd_str("K0C", 3);
        send_cmd_str("O0", 2);
        if (rx_buf[7] !== "0") begin $display("FAIL: Core0 did not recover after detour (in=1)"); $fatal(1); end
        send_cmd_str("I00000", 6);
        send_cmd_str("K0C", 3);
        send_cmd_str("O0", 2);
        if (rx_buf[7] !== "1") begin $display("FAIL: Core0 did not recover after detour (in=0)"); $fatal(1); end
        $display("[PASS] 4. Core 0 healed via live delta detour around dead tile 17 (0->1 & 1->0 verified!)");

        // 5. Verify telemetry status S
        send_cmd_str("S", 1);
        if (rx_buf[0] !== "S" || rx_buf[15] !== "1" || rx_buf[20] !== "0") begin
            $display("FAIL: Status telemetry mismatch flt0=%c flt1=%c", rx_buf[15], rx_buf[20]);
            $fatal(1);
        end
        $display("[PASS] 5. Telemetry verified: Core0 faults=1, Core1 faults=0, LEDs live");
        $finish;
    end
endmodule
