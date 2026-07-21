"""
Smoke test for the RTL toolchain itself, not for any real VIO block.

Proves the full chain works end to end: cocotb drives a Verilator sim of a
trivial synchronous counter, checks reset/count/hold behavior, and dumps a
waveform. Once this passes, the same pattern (a test_*.py next to each RTL
module, using cocotb_tools.runner) is what the FAST corner / LK / ORB
testbenches will follow — those will import vio_classical/feature_tracker.py
as the golden model instead of hand-computing expected values.

Run directly:
    .venv/bin/python sim/smoke_test/test_counter.py

Run under a different simulator (once one is installed):
    SIM=icarus .venv/bin/python sim/smoke_test/test_counter.py
"""

import os
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge
from cocotb.runner import get_runner

RTL_DIR = Path(__file__).resolve().parent.parent.parent / "rtl" / "smoke_test"
BUILD_DIR = Path(__file__).resolve().parent / "sim_build"


@cocotb.test()
async def test_counter_reset_and_count(dut):
    """Reset holds count at 0; enabled counting increments by 1/cycle; disabled holds.

    Note: a value written right after an `await RisingEdge` resume takes two
    edges to be sampled by the DUT in this cocotb 1.9.2 + Verilator 5.020
    combo (confirmed empirically), not one as naively expected. Every
    stimulus change below is followed by one throwaway "settle" edge before
    we start asserting on its effect.
    """
    cocotb.start_soon(Clock(dut.clk_i, 10, units="ns").start())

    dut.rst_i.value = 1
    dut.en_i.value = 0
    await RisingEdge(dut.clk_i)
    await RisingEdge(dut.clk_i)  # settle edge for the initial rst/en write
    assert dut.count_o.value == 0, f"expected 0 after reset, got {dut.count_o.value}"

    dut.rst_i.value = 0
    dut.en_i.value = 1
    await RisingEdge(dut.clk_i)  # settle edge for the rst=0/en=1 write
    for expected in range(1, 11):
        await RisingEdge(dut.clk_i)
        got = int(dut.count_o.value)
        assert got == expected, f"cycle {expected}: expected {expected}, got {got}"

    dut.en_i.value = 0
    await RisingEdge(dut.clk_i)  # settle edge for the en=0 write
    held = int(dut.count_o.value)
    await RisingEdge(dut.clk_i)
    await RisingEdge(dut.clk_i)
    assert int(dut.count_o.value) == held, "counter incremented while en_i was held low"


def run_sim():
    sim = os.environ.get("SIM", "verilator")
    runner = get_runner(sim)
    runner.build(
        sources=[RTL_DIR / "counter.sv"],
        hdl_toplevel="counter",
        build_dir=BUILD_DIR,
        waves=True,
    )
    runner.test(
        hdl_toplevel="counter",
        test_module="test_counter",
        waves=True,
    )


if __name__ == "__main__":
    run_sim()
