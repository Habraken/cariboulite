module tb;
  reg clk=0, reset_n=1, fetch=0, load=0;
  reg [7:0] data=0;
  wire default_led, forced_led;
  wire [7:0] default_read, forced_read;
  always #5 clk=~clk;
  io_ctrl normal(reset_n,clk,5'd2,data,default_read,1'b1,fetch,load,
    1'b0,4'b0,,default_led,,,,,,,,,);
  io_ctrl #(.FORCE_LED1_OFF(1'b1)) forced(reset_n,clk,5'd2,data,forced_read,1'b1,fetch,load,
    1'b0,4'b0,,forced_led,,,,,,,,,);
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
    load=1; data=0; @(negedge clk); load=0; verify(0);
    load=1; data=2; @(negedge clk); load=0; verify(1);
    reset_n=0; @(negedge clk); reset_n=1; verify(1);
    $display("PASS LED1 reset, SPI writes and readback"); $finish;
  end
endmodule
