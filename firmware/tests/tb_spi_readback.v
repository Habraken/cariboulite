`timescale 1ns/1ps
module tb;
reg clock=0,lvds=0,reset_b=0,sck=0,mosi=0,cs=1;
always #4 clock=!clock;
always #7.8125 lvds=!lvds;
wire miso;
top dut(.i_glob_clock(clock),.i_rst_b(reset_b),.i_iq_rx_clk_p(lvds),
 .i_iq_rx_09_p(1'b0),.i_iq_rx_24_n(1'b0),.i_button(1'b0),.i_config(4'b0),
 .i_ss(cs),.i_sck(sck),.i_mosi(mosi),.o_miso(miso),.i_smi_a2(1'b0),.i_smi_a3(1'b0),
 .i_smi_soe_se(1'b1),.i_smi_swe_srw(1'b1),.io_pmod_in(4'b0));
reg [7:0] response,tmp;
integer failures=0;
task byte_transfer(input [7:0] data,output [7:0] result);
 integer n;
 begin
  result=0;
  for(n=7;n>=0;n=n-1) begin
   mosi=data[n];#250;sck=1;result={result[6:0],miso};#250;sck=0;
  end
 end
endtask
task transaction(input [7:0] command,input [7:0] data);
 begin
  cs=0;#500;byte_transfer(command,tmp);byte_transfer(data,response);#500;cs=1;#2000;
 end
endtask
task read_check(input [7:0] command,input [7:0] expected);
 begin
  transaction(command,0);
  if((response & (command==8'h21 ? 8'h1f : 8'hff))!==expected) begin
   failures=failures+1;$display("READ %h got %h expected %h",command,response,expected);
  end
 end
endtask
initial begin
 #100;sck=1;#250;sck=0;#250;reset_b=1;#2000;
 read_check(8'h00,1);read_check(8'h06,0);read_check(8'h02,1);
 transaction(8'h86,3);read_check(8'h06,3);read_check(8'h00,1);
 read_check(8'h40,1);read_check(8'h21,0);
 transaction(8'ha1,8'h10);read_check(8'h21,8'h10);read_check(8'h20,1);
 if(failures) $fatal(1,"Readback mismatches: %0d",failures);
 $display("PASS: fresh reads match addressed registers across modules");

 $finish;
end
initial begin #1000000;$fatal(1,"timeout");end
endmodule
