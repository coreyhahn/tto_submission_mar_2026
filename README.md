# Modular inverse accelerator for secp256k1

A small chip design for [Tiny Tapeout](https://tinytapeout.com) that computes modular inverses over the secp256k1 prime field, the arithmetic behind Bitcoin's signatures.

Given a 256-bit number `a`, it returns `a⁻¹ mod p`, where `p = 2²⁵⁶ − 2³² − 977`. It uses the Bernstein-Yang "divstep" algorithm, which needs only shifts, additions and subtractions, with no multiplier.

**Status:** submitted to Tiny Tapeout for manufacturing. Chips are expected back in early 2027.

| | |
|---|---|
| Size | 8x2 Tiny Tapeout tiles |
| Clock | 50 MHz target |
| Interface | 8-bit data in, 8-bit data out |
| Typical time per inverse | about 200 to 340 clock cycles, plus loading and reading |
| Language | Verilog |

## How it works

- **Core:** one divstep unit runs repeatedly, for at most 742 steps. When the next one or two steps are plain shifts, they are done in the same cycle, and the core stops early once the answer is ready.
- **Loading and reading:** each number moves as 34 bytes, most significant byte first. The next input can be loaded while the current one is being computed.
- **Error check:** a parity bit on the input and output catches single-bit transfer errors.
- **Performance counters:** a readout mode reports the cycles and steps used by the last calculation.
- **Random numbers:** a separate mode returns bytes from three on-chip ring oscillators, with a von Neumann step to reduce bias. Simulation uses a simple stand-in, so the tests do not measure the quality of the randomness.

The run time depends on the input, so this design is not constant-time.

The [datasheet](docs/info.md) has the pinout, byte format and step-by-step instructions.

## Running the tests

You need Python and [Icarus Verilog](https://steveicarus.github.io/iverilog/).

```bash
cd test
pip install -r requirements.txt
make
```

The 33 tests cover known and random inverses, parity errors, back-to-back loading, resets in the middle of an operation, the performance counters and the random number mode.

## Source files

| File | Purpose |
|---|---|
| `src/tt_um_corey.v` | Top level: pins, loading, reading and modes |
| `src/byang_inv.v` | Inverse core |
| `src/byang_divstep.v` | One divstep |
| `src/trng.v`, `src/ring_osc.v` | Random number generator |
| `test/test.py` | Tests (cocotb) |

## License

Apache 2.0. See [LICENSE](LICENSE).
