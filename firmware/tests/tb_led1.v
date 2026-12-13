module tb;
  reg clk=0, reset_n=1, fetch=0, load=0;
  reg [7:0] data=0;
  reg [4:0] ioc=2;
  integer value;
  wire default_led, forced_led;
  wire [7:0] default_read, forced_read;
  always #5 clk=~clk;
  io_ctrl normal(
    .i_rst_b(reset_n), .i_sys_clk(clk), .i_ioc(ioc), .i_data_in(data),
    .o_data_out(default_read), .i_cs(1'b1), .i_fetch_cmd(fetch), .i_load_cmd(load),
    .i_button(1'b0), .i_config(4'b0), .o_led1(default_led));
  io_ctrl #(.FORCE_LED1_OFF(1'b1)) forced(
    .i_rst_b(reset_n), .i_sys_clk(clk), .i_ioc(ioc), .i_data_in(data),
    .o_data_out(forced_read), .i_cs(1'b1), .i_fetch_cmd(fetch), .i_load_cmd(load),
    .i_button(1'b0), .i_config(4'b0), .o_led1(forced_led));
  always @(negedge clk)
    if (forced_led !== 1'b0) $fatal(1,"Forced LED1 must stay off in every state");
  task write_register(input [4:0] address, input [7:0] value);
    begin
      ioc=address; data=value; load=1; @(negedge clk); load=0; ioc=2;
    end
  endtask
  task verify(input expected_default);
    begin
      fetch=1; @(negedge clk); fetch=0;
      if ({default_led,default_read[1],forced_led,forced_read[1]} !==
          {expected_default,expected_default,2'b00}) $fatal(1,"LED1 mismatch");
    end
  endtask
  initial begin
    #1 reset_n=0;
    @(negedge clk); reset_n=1;
    verify(1);
    for (value=0; value<256; value=value+1) begin
      write_register(2, value); verify((value >> 1) & 1);
      write_register(1, value); verify((value >> 1) & 1);
      write_register(5, value); verify((value >> 1) & 1);
    end
    reset_n=0; @(negedge clk); reset_n=1; verify(1);
    $display("PASS LED1 reset, all digital/mode/RF writes and readback"); $finish;
  end
endmodule
