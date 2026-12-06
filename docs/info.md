# Sparse/Dense Row Matvec

Signed INT8 matrix-vector acceleration with per-product signed INT16 saturation, stable row-grouped sparse packets and dense fallback. Matrices are 1..8 rows/columns; sparse operations accept at most 64 entries including duplicates.

The selected 1x1 GF180MCU-D implementation uses one serial MAC, 3-bit indices and a true eight-entry FIFO. Its 10 MHz clock and I/O assumptions are supplied in src/timing.sdc. Read each completed row as low then high byte before sending the next row. See PROTOCOL.txt for configuration, sampling, handshakes, errors and reset.

The parameterized source also implements two MAC lanes. That mode batches two rows before ordered result readback and does not fit the selected tile in the measured configuration. A separately synthesized dense-only baseline and full parameter, verification, physical and performance evidence are provided in the enclosing finalization package.


## Reference-informed extension

The implementation skips starting the serial MAC when the selected input-vector
value is exactly zero. Coordinate validation and final-entry row completion still
occur, and per-update INT16 saturation is preserved. Host bytes and the byte-cost
mode estimator are unchanged. This is inspired by EIE's use of activation sparsity;
it is not an EIE reproduction. SCNN informs the sparse/dense overhead comparison.
SAURIA's PE, zero detection, controller and FIFO were inspected as related RTL;
no SAURIA RTL is included in this implementation.

- EIE: https://arxiv.org/pdf/1602.01528
- SCNN: https://research.nvidia.com/sites/default/files/publications/ISCA_2017_SCNN.pdf
- SAURIA: https://github.com/bsc-loca/sauria

The accompanying evaluation preserves the previous passing design and records
functional, gate-level, physical and official local precheck evidence. Remote
GitHub Actions and shuttle submission status must be verified separately.
