`timescale 1ns/1ps
module tb;
reg clk=0,reset_b=1,tx=0;
always #7.8125 clk=!clk;
wire pull;
integer pulls=0;
always @(posedge clk) if(pull===1'b1) pulls=pulls+1;
tx_model dut(.i_rst_b(reset_b),.i_ddr_clk(clk),.i_fifo_empty(1'b0),
 .i_fifo_data(32'h80014000),.i_sample_gap(4'd3),.i_tx_state(tx),.i_debug_lb(1'b0),
 .o_ddr_data(),.o_fifo_read_clk(),.o_fifo_pull(pull));
initial begin
 #1;reset_b=0;repeat(10) @(negedge clk);reset_b=1;
 tx=1;repeat(1000) @(negedge clk);
 if(pulls<5) $fatal(1,"Normal startup did not pull");
 tx=0;repeat(100) @(negedge clk);
 // A single state-bit upset from IDLE: clear its one-hot bit, or flip
 // the low binary bit. This models a state fault, not its physical cause.
`ifdef ONEHOT
 if(dut.\dut.r_state !==4'b0001) $fatal(1,"Unexpected one-hot IDLE encoding");
 force dut.\dut.r_state =4'b0000;
`else
 if(dut.\dut.r_state !==3'b000) $fatal(1,"Unexpected binary IDLE encoding");
 force dut.\dut.r_state =3'b001;
`endif
 @(negedge clk);release dut.\dut.r_state ;
 repeat(100) @(negedge clk);
 pulls=0;tx=1;repeat(2000) @(negedge clk);
`ifdef ONEHOT
 if(pulls!==0 || dut.\dut.r_state !==0) $fatal(1,"Expected one-hot dead state was not reproduced");
 $display("PASS: synthesized one-hot model reproduces permanent zero-state/no-pull stall");
`else
 if(pulls<5) $fatal(1,"Binary model did not recover and resume FIFO pulls");
 $display("PASS: synthesized binary model recovers after state-bit fault; pulls=%0d",pulls);
`endif
 $finish;
end
initial begin #1000000;$fatal(1,"timeout");end
endmodule
