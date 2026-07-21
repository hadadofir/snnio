// Trivial synchronous counter — proves the RTL toolchain (Verilator + cocotb + Vivado XSIM)
// end to end before any real VIO block is written.
module counter #(
    parameter int WIDTH = 8
) (
    input  logic             clk_i,
    input  logic             rst_i,  // synchronous, active-high
    input  logic             en_i,
    output logic [WIDTH-1:0] count_o
);

  always_ff @(posedge clk_i) begin
    if (rst_i) begin
      count_o <= '0;
    end else if (en_i) begin
      count_o <= count_o + 1'b1;
    end
  end

endmodule
