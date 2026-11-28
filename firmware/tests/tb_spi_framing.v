`timescale 1ns/1ps
module tb;
reg clock=0,reset_b=0,sck=0,mosi=0,cs=1;
always #8 clock=!clock;
wire miso;wire [4:0] ioc;wire [3:0] selected;wire fetch,load;
wire [7:0] received;
spi_if dut(.i_rst_b(reset_b),.i_sys_clk(clock),.o_ioc(ioc),.o_data_in(received),
 .i_data_out(8'ha5),.o_cs(selected),.o_fetch_cmd(fetch),.o_load_cmd(load),
 .i_spi_sck(sck),.o_spi_miso(miso),.i_spi_mosi(mosi),.i_spi_cs_b(cs));
reg [7:0] response,tmp;
integer half_period=250,writes=0;
reg [7:0] last_write;
always @(posedge clock) if(load) begin writes=writes+1;last_write=received;end
task byte_transfer(input [7:0] data,output [7:0] result);
 integer n;
 begin
  result=0;
  for(n=7;n>=0;n=n-1) begin
   mosi=data[n];#(half_period);sck=1;result={result[6:0],miso};#(half_period);sck=0;
  end
 end
endtask
task read_register;
 begin
  cs=0;#500;byte_transfer(8'h01,tmp);byte_transfer(8'h00,response);cs=1;#2000;
 end
endtask
integer n,cut,speed,bit_index;
initial begin
 // Other SPI devices normally provide these CS-high clock edges at startup.
 #100;sck=1;#250;sck=0;#250;reset_b=1;#2000;
 read_register;if(response!==8'ha5) $fatal(1,"Normal read failed: %h",response);
 // Complete command byte, then abort before the dummy/data byte.
 cs=0;#500;byte_transfer(8'h01,tmp);cs=1;#2000;
 for(n=0;n<4;n=n+1) begin
  read_register;
  if(response!==8'ha5) $fatal(1,"Framed read did not recover after abort: %h",response);

 end
 cs=0;#500;byte_transfer(8'h86,tmp);byte_transfer(8'h5a,tmp);cs=1;#2000;
 if(writes!=1 || last_write!==8'h5a) $fatal(1,"Complete write was not delivered exactly once");
 for(speed=0;speed<3;speed=speed+1) begin
  case(speed) 0:half_period=100;1:half_period=250;2:half_period=500;endcase
  for(cut=1;cut<16;cut=cut+1) begin
   cs=0;#500;
   for(bit_index=15;bit_index>=16-cut;bit_index=bit_index-1) begin
    mosi=(16'h86a5>>bit_index)&1;#(half_period);sck=1;#(half_period);sck=0;
   end
   cs=1;#2000;
   read_register;
   if(response!==8'ha5 || writes!=1) $fatal(1,"Abort cut=%0d speed=%0d broke framing or produced a phantom write",cut,speed);
  end
 end
 $display("PASS: transaction boundary restores reads after aborted command");

 $finish;
end
initial begin #10000000;$fatal(1,"timeout");end
endmodule
