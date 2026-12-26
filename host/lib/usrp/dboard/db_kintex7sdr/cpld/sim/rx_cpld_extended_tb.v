`timescale 1ns/1ps
`default_nettype none
// RX CPLD pin-level RTL test. +routes_only skips internal register accesses.
// NS delays avoid delta-cycle races, and do not model pad or routing delays.
module rx_cpld_extended_tb;
    reg sclk, sen, mosi, locked;
    reg [3:0] returns;
    reg [15:0] gpio;
    wire miso, led, tps;
    wire [15:0] gpio_out;
    wire [3:0] cs_n, clk_out, tx_out;
    wire [4:0] att;
    integer checks, errors, n, k, stale_edges;
    reg monitor_cs;

    // Bit order 0..3: LTC6948, LTC5594, AD7922, AD7922_2.
    top_module_full dut (
        .SCLK_RX(sclk), .SEN_RX(sen), .MOSI_RX(mosi), .MISO_RX(miso),
        .CS_LTC6948(cs_n[0]), .SCLK_LTC6948(clk_out[0]),
        .MOSI_LTC6948(tx_out[0]), .MISO_LTC6948(returns[0]), .STAT_LTC6948(locked),
        .SEN_LTC5594(cs_n[1]), .SCLK_LTC5594(clk_out[1]),
        .MOSI_LTC5594(tx_out[1]), .MISO_LTC5594(returns[1]),
        .SEN_AD7922(cs_n[2]), .SCLK_AD7922(clk_out[2]),
        .SDI_AD7922(tx_out[2]), .SDO_AD7922(returns[2]),
        .SEN_AD7922_2(cs_n[3]), .SCLK_AD7922_2(clk_out[3]),
        .SDI_AD7922_2(tx_out[3]), .SDO_AD7922_2(returns[3]),
        .ATT1_RX_C2(att[4]), .ATT1_RX_C1(att[3]), .ATT2_RX_LE(att[2]),
        .ATT2_MOSI_RX(att[1]), .ATT2_SCLK_RX(att[0]),
        .CPLD_i(gpio), .CPLD_o(gpio_out), .LED_RX(led), .TPS_EN(tps)
    );

    task verify;
        input ok;
        input [8*56-1:0] what;
        begin
            checks = checks + 1;
            if (ok !== 1'b1) begin
                errors = errors + 1;
                $display("FAIL t=%0t %0s gpio=%h cs_n=%b miso=%b", $time, what, gpio, cs_n, miso);
            end
        end
    endtask

    // A previous CS might fall for a delta cycle when changing targets.
    // Count those separately from settled logic. Physical pulse width requires STA/scope.
    genvar j;
    generate for (j=0; j<4; j=j+1) begin : check_cs_edges
        always @(negedge cs_n[j]) begin
            if (monitor_cs && !sen && (gpio[2:0] != j+1)) begin
                stale_edges = stale_edges + 1;
                $display("WARN t=%0t transient CS fall on target %0d when selecting %0d",
                         $time, j+1, gpio[2:0]);
            end
        end
    end endgenerate

    task idle_check;
        begin
            #5;
            verify(cs_n === 4'hf, "SEN high releases every external CS");
            verify(miso === 1'bz, "SEN high releases MISO to high-Z");
        end
    endtask

    task test_route;
        input [2:0] addr;
        reg [3:0] active;
        reg expected;
        integer i;
        begin
            active = (addr >= 1 && addr <= 4) ? (4'b0001 << (addr-1)) : 4'd0;
            gpio[2:0] = addr;
            idle_check;
            sen = 0;
            #5;
            verify(cs_n === ~active, "selected active-low CS");
            // Move the address away from its sampled value, restore before CS rises.
            gpio[2:0] = ~addr;
            for (i=0; i<8; i=i+1) begin
                returns = 4'b0001 << (i % 4);
                mosi = i[0] ^ i[2];
                expected = (addr == 0) ? mosi : |(active & returns);
                #20;
                verify(clk_out === 0, "SCLK low");
                verify(tx_out === (mosi ? active : 4'h0), "MOSI routing");
                verify(miso === expected, "MISO mux or internal command echo");
                sclk = 1;
                #25;
                verify(clk_out === active, "SCLK high only on selected target");
                verify(cs_n === ~active, "address held through transfer");
                sclk = 0;
                #5;
            end
            gpio[2:0] = addr;
            mosi = 0;
            #5;
            sen = 1;
            idle_check;
        end
    endtask

    // MODE0, MSB first. Expected response is command echo and 24-bit payload.
    task transfer;
        input [7:0] command;
        input [23:0] data;
        input [23:0] response;
        reg [31:0] tx, rx;
        integer i;
        begin
            gpio[2:0] = 0;
            tx = {command, data};
            #10; sen = 0;
            #10;
            for (i=31; i>=0; i=i-1) begin
                mosi = tx[i];
                #25;
                rx[i] = miso;
                sclk = 1;
                #25; sclk = 0;
                #5;
            end
            sen = 1;
            mosi = 0;
            idle_check;
            $display("SPI tx=%h rx=%h expected=%h", tx, rx, {command,response});
            verify(rx === {command,response}, "SPI command + data");
        end
    endtask

    // Drop a CPLD frame with an illegal address change left in place until CS rises.
    task provoke_sel_error;
        begin
            gpio[2:0] = 0;
            #10; sen = 0;
            #20; sclk = 1;
            #25; sclk = 0;
            #10; gpio[2:0] = 3'd2;
            #10; verify(cs_n === 4'hf, "a changed address must not select LTC5594 mid-frame");
            sen = 1;
            idle_check;
        end
    endtask

    // UHD uses 16-bit transfers for LTC5594 and LTC6948.
    task forward_word;
        input [2:0] addr;
        input [15:0] tx;
        input [15:0] reply;
        reg [15:0] rx;
        reg [3:0] mask;
        integer i;
        begin
            mask = 4'b0001 << (addr-1);
            gpio[2:0] = addr;
            idle_check;
            sen = 0;
            #10;
            for (i=15; i>=0; i=i-1) begin
                mosi = tx[i];
                returns = reply[i] ? mask : ~mask;
                #25;
                rx[i] = miso;
                sclk = 1;
                #10;
                verify(cs_n === ~mask && clk_out === mask, "16-bit target and SCLK");
                verify(tx_out === (tx[i] ? mask : 4'd0), "16-bit MOSI");
                #15; sclk = 0;
                #5;
            end
            sen = 1; mosi = 0; returns = 0;
            idle_check;
            verify(rx === reply, "16-bit MISO");
        end
    endtask

    initial begin
        checks = 0; errors = 0; stale_edges = 0; monitor_cs = 0;
        sen = 1; sclk = 0; mosi = 0; gpio = 16'h0008; locked = 0; returns = 0;
        #10; gpio[3] = 0;
        idle_check;
        for (n=0; n<16; n=n+1) begin
            gpio = (16'h0001 << n) | 16'h0008;
            for (k=0; k<2; k=k+1) begin
                locked = k[0];
                #10;
                verify({led,att} === {gpio[5],gpio[11:7]}, "LED and ATT1/ATT2 GPIO");
                verify({tps,gpio_out[4]} === {locked,locked}, "LOCK to TPS_EN and GPIO4");
                verify({gpio_out[15:5],gpio_out[3:0]} === {15{1'bz}}, "other GPIO outputs high-Z");
            end
        end
        gpio = 16'h0009; locked = 0;
        #10; sen = 0;
        #10;
        verify(cs_n === 4'b1110, "pre-reset select LTC6948");
        gpio[3] = 0;
        #10;
        verify(cs_n === 4'hf && miso === 0, "asynchronous reset in frame");
        gpio[3] = 1;
        #10;
        verify(cs_n === 4'hf && miso === 0, "reset release waits for falling SEN");
        sen = 1;
        idle_check;
        monitor_cs = 1;
        for (n=0; n<8; n=n+1) test_route(n[2:0]);
        $display("ROUTES checks=%0d errors=%0d transient_CS_falls=%0d", checks, errors, stale_edges);
        if (!$test$plusargs("routes_only")) begin
            transfer(8'h00,0,"K");
            transfer(8'h01,0,"7");
            transfer(8'h02,0,"S");
            transfer(8'h03,0,1);
            transfer(8'h04,0,0);
            transfer(8'h05,0,0);
            // STATUS0: selected and active, no errors, idle attenuator.
            transfer(8'h06,0,24'h000006);
            locked = 1;
            transfer(8'h06,0,24'h000007);
            transfer(8'h91,24'h0000a5,24'h0000a5); // CTRL1 write echo
            transfer(8'h11,0,24'h0000a5);          // CTRL1 readback
            gpio[3] = 0; #10; gpio[3] = 1;
            transfer(8'h11,0,0);                  // reset clears CTRL1
            // Previous transfer captured GPIO with bit 4 input low but actual LOCK high.
            transfer(8'h30,0,24'h000018);
            locked = 0; gpio[4] = 1;
            transfer(8'h00,0,"K");
            transfer(8'h30,0,24'h000008);
            gpio[4] = 0;
            // Assert, retain, then clear the sticky error with the reset pin.
            provoke_sel_error;
            transfer(8'h06,0,24'h00000e);
            transfer(8'h06,0,24'h00000e);
            gpio[3] = 0; #10; gpio[3] = 1;
            transfer(8'h06,0,24'h000006);
            // Repeat via CTRL0.SOFT_RST, also test STATUS1 clear-on-read.
            provoke_sel_error;
            transfer(8'h06,0,24'h00000e);
            transfer(8'h90,24'h000040,24'h000040);
            transfer(8'h06,0,24'h000006);
            transfer(8'h07,0,24'h000002);
            transfer(8'h07,0,24'h000000);
            forward_word(2,16'h1199,16'h65a3);
            forward_word(1,16'h10c8,16'h8291);
            forward_word(2,16'habcd,16'hc1ff);
            forward_word(3,16'h0055,16'hfea0);
            forward_word(4,16'h00aa,16'h0213);
            transfer(8'h06,0,24'h000006);
        end
        $display("FINAL transient_CS_falls=%0d",stale_edges);
        if ($test$plusargs("strict_edges"))
            verify(stale_edges == 0, "unexpected CS falling edges");
        if (errors != 0) $fatal(1,"RX CPLD failed %0d of %0d checks", errors, checks);
        $display("PASS RX CPLD checks=%0d",checks);
        $finish;
    end
endmodule
`default_nettype wire
