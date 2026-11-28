`timescale 1ns/1ps
module tb_diag;
reg clk=0,lvds=0,reset_b=0,clock_enabled=1;
always #4 clk=!clk;
always #7.8125 if(clock_enabled) lvds=!lvds;
top dut(.i_glob_clock(clk),.i_rst_b(reset_b),.i_iq_rx_clk_p(lvds),
 .i_iq_rx_09_p(1'b0),.i_iq_rx_24_n(1'b0),.i_button(1'b0),.i_config(4'b0),
 .i_ss(1'b1),.i_sck(1'b0),.i_mosi(1'b0),.i_smi_a2(1'b0),.i_smi_a3(1'b0),
 .i_smi_soe_se(1'b1),.i_smi_swe_srw(1'b1),.io_pmod_in(4'b0));
reg [4:0] ioc;
reg [7:0] result,saved;
task read_reg(input [4:0] index);
 begin
  @(negedge dut.w_clock_sys);ioc=index;
  force dut.w_cs=4'b0100;force dut.w_ioc=ioc;force dut.w_fetch=1'b1;force dut.w_load=1'b0;
  @(negedge dut.w_clock_sys);result=dut.w_tx_data_smi;
  release dut.w_cs;release dut.w_ioc;release dut.w_fetch;release dut.w_load;
  repeat(20) @(negedge dut.w_clock_sys);
 end
endtask
integer n;
initial begin
 #1;reset_b=1;#1;reset_b=0;
 repeat(10) @(negedge clk);reset_b=1;
 force dut.smi_ctrl_ins.r_dir=1'b1;
 read_reg(4);if(result!==8'hd8) $fatal(1,"Signature mismatch");
 for(n=0;n<20;n=n+1) begin
  read_reg(5);if(result[1]!==result[0]) $fatal(1,"Running LVDS clock did not acknowledge");
 end
 clock_enabled=0;repeat(20) @(negedge dut.w_clock_sys);
 read_reg(5);saved=result;
 read_reg(5);if(result[0]!==saved[0] || result[1]===saved[1]) $fatal(1,"Stopped clock not detected");
 read_reg(5);if(result!==saved) $fatal(1,"Stopped-clock handshake did not alternate");
 clock_enabled=1;repeat(20) @(negedge dut.w_clock_sys);
 for(n=0;n<20;n=n+1) begin
  read_reg(5);if(result[1]!==result[0]) $fatal(1,"Resumed LVDS clock did not acknowledge");
 end
 read_reg(6);if(result!==8'h21) $fatal(1,"Flag decoding mismatch: %h",result);
 // Writes to these IOC addresses cannot change the request or radio controls.
 saved=dut.diag_req;
 for(n=4;n<=6;n=n+1) begin
  @(negedge dut.w_clock_sys);ioc=n;
  force dut.w_cs=4'b0100;force dut.w_ioc=ioc;force dut.w_fetch=1'b0;force dut.w_load=1'b1;force dut.w_rx_data=8'hff;
  repeat(3) @(negedge dut.w_clock_sys);
 end
 if(dut.diag_req!==saved[0] || dut.smi_ctrl_ins.r_channel!==0) $fatal(1,"Diagnostic write affected state");
 $display("PASS: clock request/ack pause/resume, flags, read-only writes");$finish;
end
initial begin #1000000;$fatal(1,"timeout");end
endmodule
