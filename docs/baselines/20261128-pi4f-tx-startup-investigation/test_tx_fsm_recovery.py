#!/usr/bin/env python3
"""Check TX FSM recovery after synthesis, with the former encoding as control.

Requires Yosys, Icarus Verilog and vvp. This checks a state-upset failure mode;
it does not model the physical mechanism that could produce such an upset.
"""
import argparse
from pathlib import Path
import subprocess
import tempfile

HERE = Path(__file__).resolve().parent
WRAPPER = """
module tx_model(input i_rst_b,i_ddr_clk,i_fifo_empty,
 input [31:0] i_fifo_data,input [3:0] i_sample_gap,input i_tx_state,i_debug_lb,
 output [1:0] o_ddr_data,output o_fifo_read_clk,o_fifo_pull);
lvds_tx dut(.i_rst_b(i_rst_b),.i_ddr_clk(i_ddr_clk),.i_fifo_empty(i_fifo_empty),
 .i_fifo_data(i_fifo_data),.i_sample_gap(i_sample_gap),.i_tx_state(i_tx_state),
 .i_debug_lb(i_debug_lb),.o_ddr_data(o_ddr_data),
 .o_fifo_read_clk(o_fifo_read_clk),.o_fifo_pull(o_fifo_pull),.o_tx_fsm_state());
endmodule
"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--rtl-dir", type=Path, default=HERE.parent)
    args = parser.parse_args()
    source = (args.rtl_dir / "lvds_tx.v").read_text()
    attribute = '(* fsm_encoding = "none" *)'
    if source.count(attribute) != 1:
        raise RuntimeError("Expected the explicit binary TX FSM encoding attribute")
    with tempfile.TemporaryDirectory(prefix="tx-fsm-recovery-") as directory:
        for name in ("onehot", "binary"):
            work = Path(directory) / name
            work.mkdir()
            text = source.replace(attribute, "") if name == "onehot" else source
            (work / "lvds_tx.v").write_text(text)
            (work / "wrapper.v").write_text(WRAPPER)
            # Match production's pre-FSM pass order: do not infer DFFE cells
            # before FSM extraction, which would hide the negative control.
            passes = (
                "read_verilog lvds_tx.v wrapper.v; hierarchy -top tx_model; "
                "proc; flatten; opt_expr; opt_clean; opt -nodffe -nosdff; "
                "fsm; opt_clean; write_verilog -noattr model.v"
            )
            result = subprocess.run(
                ["yosys", "-Q", "-T", "-p", passes], cwd=work,
                text=True, capture_output=True, check=True, timeout=45,
            )
            recoded = any("Recoding FSM" in line and "r_state" in line
                          for line in result.stdout.splitlines())
            if recoded != (name == "onehot"):
                raise RuntimeError(f"Unexpected synthesized encoding for {name}")
            subprocess.run(
                ["iverilog", "-g2012", "-s", "tb",
                 *(["-DONEHOT"] if name == "onehot" else []),
                 "-o", "test.vvp", "model.v", str(HERE / "tb_fsm_recovery.v")],
                cwd=work, check=True, timeout=30,
            )
            subprocess.run(["vvp", "test.vvp"], cwd=work, check=True, timeout=10)


if __name__ == "__main__":
    main()
