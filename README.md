# rv54sim

A minimal RV64 emulator in C, aimed at booting xv6-riscv kernels.

## Features

- RV64 integer core with a large subset of RV64I + RV64M and basic RV64A atomics (`lr/sc`, `amoswap`, `amoadd` for 32/64-bit).
- Basic privilege and CSR support for M/S/U mode transitions (`mret`, `sret`, CSR read/write ops).
- SV39 page-table walking (`satp` mode 8).
- ELF64 loader for RV64 kernel images.
- 16550-style UART output at `0x10000000` (stdout) and input from stdin.
- CLINT/PLIC stubs commonly expected by xv6 memory map.

## Build

```bash
make
```

## Run

```bash
./rv64emu /path/to/xv6/kernel
```

Optional max instruction count:

```bash
./rv64emu /path/to/xv6/kernel 50000000
```

## Notes

This is intentionally compact and educational. It does **not** yet implement all instructions/devices used by full xv6 userspace workloads.
To maximize compatibility, build xv6 without compressed instructions and floating point if needed.
