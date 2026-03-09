#include <errno.h>
#include <inttypes.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/select.h>
#include <sys/time.h>
#include <termios.h>
#include <unistd.h>

#define RAM_BASE 0x80000000ULL
#define RAM_SIZE (128ULL * 1024ULL * 1024ULL)

#define UART_BASE 0x10000000ULL
#define UART_SIZE 0x100

#define CLINT_BASE 0x02000000ULL
#define CLINT_SIZE 0x10000

#define PLIC_BASE 0x0c000000ULL
#define PLIC_SIZE 0x4000000ULL

#define CSR_SSTATUS 0x100
#define CSR_SIE 0x104
#define CSR_STVEC 0x105
#define CSR_SSCRATCH 0x140
#define CSR_SEPC 0x141
#define CSR_SCAUSE 0x142
#define CSR_STVAL 0x143
#define CSR_SIP 0x144
#define CSR_SATP 0x180

#define CSR_MSTATUS 0x300
#define CSR_MISA 0x301
#define CSR_MEDELEG 0x302
#define CSR_MIDELEG 0x303
#define CSR_MIE 0x304
#define CSR_MTVEC 0x305
#define CSR_MSCRATCH 0x340
#define CSR_MEPC 0x341
#define CSR_MCAUSE 0x342
#define CSR_MTVAL 0x343
#define CSR_MIP 0x344

#define MSTATUS_MIE (1UL << 3)
#define MSTATUS_MPIE (1UL << 7)
#define MSTATUS_MPP_SHIFT 11
#define MSTATUS_MPP_MASK (3UL << MSTATUS_MPP_SHIFT)
#define MSTATUS_SIE (1UL << 1)
#define MSTATUS_SPIE (1UL << 5)
#define MSTATUS_SPP (1UL << 8)

#define SATP_MODE_SV39 (8UL << 60)
#define SATP_PPN_MASK ((1ULL << 44) - 1)

typedef enum {
    MODE_U = 0,
    MODE_S = 1,
    MODE_M = 3,
} PrivMode;

typedef struct {
    uint64_t x[32];
    uint64_t pc;
    PrivMode mode;

    uint64_t mstatus;
    uint64_t misa;
    uint64_t medeleg;
    uint64_t mideleg;
    uint64_t mie;
    uint64_t mip;
    uint64_t mtvec;
    uint64_t mepc;
    uint64_t mcause;
    uint64_t mtval;
    uint64_t mscratch;

    uint64_t stvec;
    uint64_t sepc;
    uint64_t scause;
    uint64_t stval;
    uint64_t sscratch;
    uint64_t satp;
    uint64_t sie;
    uint64_t sip;

    uint64_t reservation;
    bool has_reservation;
} CPU;

typedef struct {
    uint8_t *ram;
    uint64_t ram_size;
    uint64_t mtime;
    uint64_t mtimecmp;
    CPU cpu;
    bool halted;
} VM;

static struct termios saved_tio;
static bool tio_saved;

static void restore_tty(void) {
    if (tio_saved) {
        tcsetattr(STDIN_FILENO, TCSANOW, &saved_tio);
    }
}

static void setup_tty(void) {
    if (tcgetattr(STDIN_FILENO, &saved_tio) == 0) {
        struct termios raw = saved_tio;
        raw.c_lflag &= (unsigned int) ~(ICANON | ECHO);
        raw.c_cc[VMIN] = 0;
        raw.c_cc[VTIME] = 0;
        tcsetattr(STDIN_FILENO, TCSANOW, &raw);
        tio_saved = true;
        atexit(restore_tty);
    }
}

static uint64_t sign_extend(uint64_t value, int bits) {
    uint64_t shift = 64 - (uint64_t) bits;
    return (uint64_t) (((int64_t) (value << shift)) >> shift);
}

static bool in_range(uint64_t addr, uint64_t base, uint64_t size) {
    return addr >= base && addr < base + size;
}

static void trap(VM *vm, uint64_t cause, uint64_t tval, bool interrupt) {
    CPU *cpu = &vm->cpu;
    uint64_t delegated = interrupt ? cpu->mideleg : cpu->medeleg;
    bool to_s = (cpu->mode != MODE_M) && ((delegated >> cause) & 1ULL);

    if (to_s) {
        cpu->scause = cause | (interrupt ? (1ULL << 63) : 0);
        cpu->stval = tval;
        cpu->sepc = cpu->pc;
        uint64_t sstatus = cpu->mstatus;
        uint64_t sie = (sstatus & MSTATUS_SIE) ? 1 : 0;
        if (sie) {
            sstatus |= MSTATUS_SPIE;
        } else {
            sstatus &= ~MSTATUS_SPIE;
        }
        sstatus &= ~MSTATUS_SIE;
        if (cpu->mode == MODE_S) {
            sstatus |= MSTATUS_SPP;
        } else {
            sstatus &= ~MSTATUS_SPP;
        }
        cpu->mstatus = sstatus;
        cpu->mode = MODE_S;
        cpu->pc = cpu->stvec & ~0x3ULL;
    } else {
        cpu->mcause = cause | (interrupt ? (1ULL << 63) : 0);
        cpu->mtval = tval;
        cpu->mepc = cpu->pc;
        uint64_t mstatus = cpu->mstatus;
        uint64_t mie = (mstatus & MSTATUS_MIE) ? 1 : 0;
        if (mie) {
            mstatus |= MSTATUS_MPIE;
        } else {
            mstatus &= ~MSTATUS_MPIE;
        }
        mstatus &= ~MSTATUS_MIE;
        mstatus = (mstatus & ~MSTATUS_MPP_MASK) | (((uint64_t) cpu->mode) << MSTATUS_MPP_SHIFT);
        cpu->mstatus = mstatus;
        cpu->mode = MODE_M;
        cpu->pc = cpu->mtvec & ~0x3ULL;
    }
}

static uint64_t csr_read(VM *vm, uint32_t csr) {
    CPU *c = &vm->cpu;
    switch (csr) {
        case CSR_SSTATUS:
            return c->mstatus & (MSTATUS_SIE | MSTATUS_SPIE | MSTATUS_SPP);
        case CSR_SIE:
            return c->sie;
        case CSR_STVEC:
            return c->stvec;
        case CSR_SSCRATCH:
            return c->sscratch;
        case CSR_SEPC:
            return c->sepc;
        case CSR_SCAUSE:
            return c->scause;
        case CSR_STVAL:
            return c->stval;
        case CSR_SIP:
            return c->sip;
        case CSR_SATP:
            return c->satp;
        case CSR_MSTATUS:
            return c->mstatus;
        case CSR_MISA:
            return c->misa;
        case CSR_MEDELEG:
            return c->medeleg;
        case CSR_MIDELEG:
            return c->mideleg;
        case CSR_MIE:
            return c->mie;
        case CSR_MTVEC:
            return c->mtvec;
        case CSR_MSCRATCH:
            return c->mscratch;
        case CSR_MEPC:
            return c->mepc;
        case CSR_MCAUSE:
            return c->mcause;
        case CSR_MTVAL:
            return c->mtval;
        case CSR_MIP:
            return c->mip;
        default:
            return 0;
    }
}

static void csr_write(VM *vm, uint32_t csr, uint64_t value) {
    CPU *c = &vm->cpu;
    switch (csr) {
        case CSR_SSTATUS:
            c->mstatus = (c->mstatus & ~(MSTATUS_SIE | MSTATUS_SPIE | MSTATUS_SPP)) |
                         (value & (MSTATUS_SIE | MSTATUS_SPIE | MSTATUS_SPP));
            break;
        case CSR_SIE:
            c->sie = value;
            break;
        case CSR_STVEC:
            c->stvec = value;
            break;
        case CSR_SSCRATCH:
            c->sscratch = value;
            break;
        case CSR_SEPC:
            c->sepc = value;
            break;
        case CSR_SCAUSE:
            c->scause = value;
            break;
        case CSR_STVAL:
            c->stval = value;
            break;
        case CSR_SIP:
            c->sip = value;
            break;
        case CSR_SATP:
            c->satp = value;
            break;
        case CSR_MSTATUS:
            c->mstatus = value;
            break;
        case CSR_MEDELEG:
            c->medeleg = value;
            break;
        case CSR_MIDELEG:
            c->mideleg = value;
            break;
        case CSR_MIE:
            c->mie = value;
            break;
        case CSR_MTVEC:
            c->mtvec = value;
            break;
        case CSR_MSCRATCH:
            c->mscratch = value;
            break;
        case CSR_MEPC:
            c->mepc = value;
            break;
        case CSR_MCAUSE:
            c->mcause = value;
            break;
        case CSR_MTVAL:
            c->mtval = value;
            break;
        case CSR_MIP:
            c->mip = value;
            break;
        default:
            break;
    }
}

static bool translate_sv39(VM *vm, uint64_t vaddr, bool write, bool exec, uint64_t *paddr) {
    CPU *cpu = &vm->cpu;
    if ((cpu->satp >> 60) != 8) {
        *paddr = vaddr;
        return true;
    }

    uint64_t root_ppn = cpu->satp & SATP_PPN_MASK;
    uint64_t table = root_ppn << 12;
    int levels = 3;

    for (int level = levels - 1; level >= 0; --level) {
        uint64_t vpn = (vaddr >> (12 + level * 9)) & 0x1ff;
        uint64_t pte_addr = table + vpn * 8;
        if (!in_range(pte_addr, RAM_BASE, vm->ram_size) || !in_range(pte_addr + 7, RAM_BASE, vm->ram_size)) {
            return false;
        }
        uint64_t off = pte_addr - RAM_BASE;
        uint64_t pte;
        memcpy(&pte, vm->ram + off, sizeof(pte));

        bool v = pte & 1;
        bool r = (pte >> 1) & 1;
        bool w = (pte >> 2) & 1;
        bool x = (pte >> 3) & 1;

        if (!v || (!r && w)) {
            return false;
        }

        if (r || x) {
            if (write && !w) return false;
            if (exec && !x) return false;
            if (!write && !exec && !r) return false;

            uint64_t ppn0 = (pte >> 10) & 0x1ff;
            uint64_t ppn1 = (pte >> 19) & 0x1ff;
            uint64_t ppn2 = (pte >> 28) & 0x3ffffff;

            uint64_t page_off = vaddr & 0xfff;
            uint64_t pa = 0;

            if (level == 2) {
                pa = (ppn2 << 30) | (vaddr & ((1ULL << 30) - 1));
            } else if (level == 1) {
                pa = (ppn2 << 30) | (ppn1 << 21) | (vaddr & ((1ULL << 21) - 1));
            } else {
                pa = (ppn2 << 30) | (ppn1 << 21) | (ppn0 << 12) | page_off;
            }
            *paddr = pa;
            return true;
        }

        table = ((pte >> 10) & SATP_PPN_MASK) << 12;
    }

    return false;
}

static bool vm_read(VM *vm, uint64_t addr, uint8_t *buf, size_t size, bool instr) {
    uint64_t pa = addr;
    if (!translate_sv39(vm, addr, false, instr, &pa)) {
        trap(vm, instr ? 12 : 13, addr, false);
        return false;
    }

    if (in_range(pa, RAM_BASE, vm->ram_size) && in_range(pa + size - 1, RAM_BASE, vm->ram_size)) {
        memcpy(buf, vm->ram + (pa - RAM_BASE), size);
        return true;
    }

    if (in_range(pa, UART_BASE, UART_SIZE)) {
        memset(buf, 0, size);
        uint64_t reg = pa - UART_BASE;
        if (size == 1 && reg == 5) {
            uint8_t lsr = 0x20;
            fd_set rfds;
            struct timeval tv = {0};
            FD_ZERO(&rfds);
            FD_SET(STDIN_FILENO, &rfds);
            if (select(STDIN_FILENO + 1, &rfds, NULL, NULL, &tv) > 0) {
                lsr |= 0x01;
            }
            buf[0] = lsr;
            return true;
        }
        if (size == 1 && reg == 0) {
            uint8_t c = 0;
            if (read(STDIN_FILENO, &c, 1) == 1) {
                buf[0] = c;
            }
            return true;
        }
        return true;
    }

    if (in_range(pa, CLINT_BASE, CLINT_SIZE)) {
        uint64_t reg = pa - CLINT_BASE;
        uint64_t v = 0;
        if (reg == 0x4000) v = vm->mtimecmp;
        if (reg == 0xbff8) v = vm->mtime;
        memcpy(buf, &v, size);
        return true;
    }

    if (in_range(pa, PLIC_BASE, PLIC_SIZE)) {
        memset(buf, 0, size);
        return true;
    }

    trap(vm, instr ? 1 : 5, pa, false);
    return false;
}

static bool vm_write(VM *vm, uint64_t addr, const uint8_t *buf, size_t size) {
    uint64_t pa = addr;
    if (!translate_sv39(vm, addr, true, false, &pa)) {
        trap(vm, 15, addr, false);
        return false;
    }

    if (in_range(pa, RAM_BASE, vm->ram_size) && in_range(pa + size - 1, RAM_BASE, vm->ram_size)) {
        memcpy(vm->ram + (pa - RAM_BASE), buf, size);
        return true;
    }

    if (in_range(pa, UART_BASE, UART_SIZE)) {
        uint64_t reg = pa - UART_BASE;
        if (size == 1 && reg == 0) {
            putchar(buf[0]);
            fflush(stdout);
        }
        return true;
    }

    if (in_range(pa, CLINT_BASE, CLINT_SIZE)) {
        uint64_t reg = pa - CLINT_BASE;
        uint64_t v = 0;
        memcpy(&v, buf, size);
        if (reg == 0x4000) vm->mtimecmp = v;
        if (reg == 0xbff8) vm->mtime = v;
        return true;
    }

    if (in_range(pa, PLIC_BASE, PLIC_SIZE)) {
        return true;
    }

    trap(vm, 7, pa, false);
    return false;
}

static bool load_u32(VM *vm, uint64_t addr, uint32_t *v, bool instr) {
    return vm_read(vm, addr, (uint8_t *) v, 4, instr);
}

static bool load_u64(VM *vm, uint64_t addr, uint64_t *v) {
    return vm_read(vm, addr, (uint8_t *) v, 8, false);
}

static bool store_u64(VM *vm, uint64_t addr, uint64_t v) {
    return vm_write(vm, addr, (uint8_t *) &v, 8);
}

static bool store_u32(VM *vm, uint64_t addr, uint32_t v) {
    return vm_write(vm, addr, (uint8_t *) &v, 4);
}

static void cpu_step(VM *vm) {
    CPU *c = &vm->cpu;

    uint32_t insn;
    if (!load_u32(vm, c->pc, &insn, true)) return;

    uint32_t opcode = insn & 0x7f;
    uint32_t rd = (insn >> 7) & 0x1f;
    uint32_t funct3 = (insn >> 12) & 0x7;
    uint32_t rs1 = (insn >> 15) & 0x1f;
    uint32_t rs2 = (insn >> 20) & 0x1f;
    uint32_t funct7 = (insn >> 25) & 0x7f;

    uint64_t next_pc = c->pc + 4;
    uint64_t a = c->x[rs1];
    uint64_t b = c->x[rs2];

    switch (opcode) {
        case 0x03: {
            int64_t imm = (int64_t) sign_extend(insn >> 20, 12);
            uint64_t addr = a + (uint64_t) imm;
            uint64_t val = 0;
            uint8_t tmp[8] = {0};
            size_t sz = (funct3 == 0 || funct3 == 4) ? 1 : (funct3 == 1 || funct3 == 5) ? 2 : (funct3 == 2 || funct3 == 6) ? 4 : 8;
            if (!vm_read(vm, addr, tmp, sz, false)) return;
            memcpy(&val, tmp, sz);
            if (funct3 == 0) val = sign_extend(val, 8);
            if (funct3 == 1) val = sign_extend(val, 16);
            if (funct3 == 2) val = sign_extend(val, 32);
            if (funct3 == 4) val &= 0xff;
            if (funct3 == 5) val &= 0xffff;
            if (funct3 == 6) val &= 0xffffffff;
            c->x[rd] = val;
            break;
        }
        case 0x23: {
            int64_t imm = (int64_t) sign_extend(((insn >> 7) & 0x1f) | (((insn >> 25) & 0x7f) << 5), 12);
            uint64_t addr = a + (uint64_t) imm;
            size_t sz = (funct3 == 0) ? 1 : (funct3 == 1) ? 2 : (funct3 == 2) ? 4 : 8;
            if (!vm_write(vm, addr, (uint8_t *) &b, sz)) return;
            break;
        }
        case 0x13: {
            int64_t imm = (int64_t) sign_extend(insn >> 20, 12);
            switch (funct3) {
                case 0x0: c->x[rd] = a + (uint64_t) imm; break;
                case 0x2: c->x[rd] = ((int64_t) a < imm) ? 1 : 0; break;
                case 0x3: c->x[rd] = (a < (uint64_t) imm) ? 1 : 0; break;
                case 0x4: c->x[rd] = a ^ (uint64_t) imm; break;
                case 0x6: c->x[rd] = a | (uint64_t) imm; break;
                case 0x7: c->x[rd] = a & (uint64_t) imm; break;
                case 0x1: c->x[rd] = a << ((insn >> 20) & 0x3f); break;
                case 0x5:
                    if ((insn >> 30) & 1) c->x[rd] = (uint64_t) (((int64_t) a) >> ((insn >> 20) & 0x3f));
                    else c->x[rd] = a >> ((insn >> 20) & 0x3f);
                    break;
            }
            break;
        }
        case 0x1b: {
            int64_t imm = (int64_t) sign_extend(insn >> 20, 12);
            switch (funct3) {
                case 0x0: c->x[rd] = sign_extend((uint32_t) (a + imm), 32); break;
                case 0x1: c->x[rd] = sign_extend((uint32_t) a << ((insn >> 20) & 0x1f), 32); break;
                case 0x5:
                    if ((insn >> 30) & 1) c->x[rd] = sign_extend((uint32_t) (((int32_t) a) >> ((insn >> 20) & 0x1f)), 32);
                    else c->x[rd] = sign_extend((uint32_t) a >> ((insn >> 20) & 0x1f), 32);
                    break;
            }
            break;
        }
        case 0x33: {
            if (funct7 == 0x01) {
                switch (funct3) {
                    case 0x0: c->x[rd] = a * b; break;
                    case 0x1: { __int128 prod = (__int128) (int64_t) a * (__int128) (int64_t) b; c->x[rd] = (uint64_t) (prod >> 64); break; }
                    case 0x4: c->x[rd] = (int64_t) b == 0 ? UINT64_MAX : (uint64_t) ((int64_t) a / (int64_t) b); break;
                    case 0x5: c->x[rd] = b == 0 ? UINT64_MAX : a / b; break;
                    case 0x6: c->x[rd] = (int64_t) b == 0 ? a : (uint64_t) ((int64_t) a % (int64_t) b); break;
                    case 0x7: c->x[rd] = b == 0 ? a : a % b; break;
                }
            } else {
                switch (funct3) {
                    case 0x0: c->x[rd] = (funct7 == 0x20) ? (a - b) : (a + b); break;
                    case 0x1: c->x[rd] = a << (b & 0x3f); break;
                    case 0x2: c->x[rd] = ((int64_t) a < (int64_t) b) ? 1 : 0; break;
                    case 0x3: c->x[rd] = (a < b) ? 1 : 0; break;
                    case 0x4: c->x[rd] = a ^ b; break;
                    case 0x5: c->x[rd] = (funct7 == 0x20) ? (uint64_t) (((int64_t) a) >> (b & 0x3f)) : (a >> (b & 0x3f)); break;
                    case 0x6: c->x[rd] = a | b; break;
                    case 0x7: c->x[rd] = a & b; break;
                }
            }
            break;
        }
        case 0x3b: {
            switch (funct3) {
                case 0x0:
                    if (funct7 == 0x20) c->x[rd] = sign_extend((uint32_t) (a - b), 32);
                    else if (funct7 == 0x01) c->x[rd] = sign_extend((uint32_t) (a * b), 32);
                    else c->x[rd] = sign_extend((uint32_t) (a + b), 32);
                    break;
                case 0x1: c->x[rd] = sign_extend((uint32_t) a << (b & 0x1f), 32); break;
                case 0x5:
                    if (funct7 == 0x20) c->x[rd] = sign_extend((uint32_t) (((int32_t) a) >> (b & 0x1f)), 32);
                    else c->x[rd] = sign_extend((uint32_t) a >> (b & 0x1f), 32);
                    break;
                case 0x4: c->x[rd] = (int32_t) b == 0 ? UINT64_MAX : sign_extend((uint32_t) ((int32_t) a / (int32_t) b), 32); break;
                case 0x6: c->x[rd] = (int32_t) b == 0 ? sign_extend((uint32_t) a, 32) : sign_extend((uint32_t) ((int32_t) a % (int32_t) b), 32); break;
            }
            break;
        }
        case 0x37: c->x[rd] = (uint64_t) ((int64_t) (int32_t) (insn & 0xfffff000)); break;
        case 0x17: c->x[rd] = c->pc + (int64_t) (int32_t) (insn & 0xfffff000); break;
        case 0x6f: {
            uint64_t imm = ((insn >> 31) << 20) | (((insn >> 12) & 0xff) << 12) | (((insn >> 20) & 0x1) << 11) | (((insn >> 21) & 0x3ff) << 1);
            c->x[rd] = next_pc;
            next_pc = c->pc + sign_extend(imm, 21);
            break;
        }
        case 0x67: {
            int64_t imm = (int64_t) sign_extend(insn >> 20, 12);
            uint64_t t = next_pc;
            next_pc = (a + imm) & ~1ULL;
            c->x[rd] = t;
            break;
        }
        case 0x63: {
            uint64_t imm = (((insn >> 31) & 1) << 12) | (((insn >> 7) & 1) << 11) | (((insn >> 25) & 0x3f) << 5) | (((insn >> 8) & 0xf) << 1);
            int64_t off = (int64_t) sign_extend(imm, 13);
            bool take = false;
            switch (funct3) {
                case 0x0: take = (a == b); break;
                case 0x1: take = (a != b); break;
                case 0x4: take = ((int64_t) a < (int64_t) b); break;
                case 0x5: take = ((int64_t) a >= (int64_t) b); break;
                case 0x6: take = (a < b); break;
                case 0x7: take = (a >= b); break;
            }
            if (take) next_pc = c->pc + off;
            break;
        }
        case 0x0f:
            break;
        case 0x2f: {
            uint32_t funct5 = (insn >> 27) & 0x1f;
            uint64_t addr = a;
            uint64_t old = 0;
            if (funct3 == 2) {
                uint32_t old32;
                if (!vm_read(vm, addr, (uint8_t *) &old32, 4, false)) return;
                old = sign_extend(old32, 32);
                uint32_t val = (uint32_t) b;
                switch (funct5) {
                    case 0x02: // lr.w
                        c->reservation = addr;
                        c->has_reservation = true;
                        c->x[rd] = old;
                        break;
                    case 0x03: // sc.w
                        if (c->has_reservation && c->reservation == addr) {
                            if (!store_u32(vm, addr, val)) return;
                            c->x[rd] = 0;
                        } else {
                            c->x[rd] = 1;
                        }
                        c->has_reservation = false;
                        break;
                    case 0x01: // amoswap.w
                        if (!store_u32(vm, addr, val)) return;
                        c->x[rd] = old;
                        break;
                    case 0x00: // amoadd.w
                        if (!store_u32(vm, addr, (uint32_t) old + val)) return;
                        c->x[rd] = old;
                        break;
                    default:
                        trap(vm, 2, insn, false);
                        return;
                }
            } else if (funct3 == 3) {
                if (!load_u64(vm, addr, &old)) return;
                switch (funct5) {
                    case 0x02:
                        c->reservation = addr;
                        c->has_reservation = true;
                        c->x[rd] = old;
                        break;
                    case 0x03:
                        if (c->has_reservation && c->reservation == addr) {
                            if (!store_u64(vm, addr, b)) return;
                            c->x[rd] = 0;
                        } else {
                            c->x[rd] = 1;
                        }
                        c->has_reservation = false;
                        break;
                    case 0x01:
                        if (!store_u64(vm, addr, b)) return;
                        c->x[rd] = old;
                        break;
                    case 0x00:
                        if (!store_u64(vm, addr, old + b)) return;
                        c->x[rd] = old;
                        break;
                    default:
                        trap(vm, 2, insn, false);
                        return;
                }
            }
            break;
        }
        case 0x73: {
            if (funct3 == 0) {
                uint32_t imm = insn >> 20;
                if (imm == 0) {
                    trap(vm, 8 + c->mode, 0, false);
                    return;
                } else if (imm == 0x302) {
                    uint64_t mstatus = c->mstatus;
                    PrivMode prev = (PrivMode) ((mstatus & MSTATUS_MPP_MASK) >> MSTATUS_MPP_SHIFT);
                    bool mpie = mstatus & MSTATUS_MPIE;
                    mstatus = (mstatus & ~MSTATUS_MIE) | (mpie ? MSTATUS_MIE : 0);
                    mstatus |= MSTATUS_MPIE;
                    mstatus &= ~MSTATUS_MPP_MASK;
                    c->mstatus = mstatus;
                    c->mode = prev;
                    next_pc = c->mepc;
                } else if (imm == 0x102) {
                    uint64_t mstatus = c->mstatus;
                    PrivMode prev = (mstatus & MSTATUS_SPP) ? MODE_S : MODE_U;
                    bool spie = mstatus & MSTATUS_SPIE;
                    mstatus = (mstatus & ~MSTATUS_SIE) | (spie ? MSTATUS_SIE : 0);
                    mstatus |= MSTATUS_SPIE;
                    mstatus &= ~MSTATUS_SPP;
                    c->mstatus = mstatus;
                    c->mode = prev;
                    next_pc = c->sepc;
                } else if (imm == 0x105) {
                    c->satp = 0;
                } else {
                    trap(vm, 2, insn, false);
                    return;
                }
            } else {
                uint32_t csr = insn >> 20;
                uint64_t old = csr_read(vm, csr);
                uint64_t zimm = rs1;
                uint64_t src = (funct3 >= 5) ? zimm : c->x[rs1];
                switch (funct3 & 0x3) {
                    case 1: csr_write(vm, csr, src); break;
                    case 2: csr_write(vm, csr, old | src); break;
                    case 3: csr_write(vm, csr, old & ~src); break;
                }
                c->x[rd] = old;
            }
            break;
        }
        default:
            trap(vm, 2, insn, false);
            return;
    }

    c->x[0] = 0;
    c->pc = next_pc;
}

typedef struct {
    uint8_t e_ident[16];
    uint16_t e_type;
    uint16_t e_machine;
    uint32_t e_version;
    uint64_t e_entry;
    uint64_t e_phoff;
    uint64_t e_shoff;
    uint32_t e_flags;
    uint16_t e_ehsize;
    uint16_t e_phentsize;
    uint16_t e_phnum;
    uint16_t e_shentsize;
    uint16_t e_shnum;
    uint16_t e_shstrndx;
} Elf64_Ehdr;

typedef struct {
    uint32_t p_type;
    uint32_t p_flags;
    uint64_t p_offset;
    uint64_t p_vaddr;
    uint64_t p_paddr;
    uint64_t p_filesz;
    uint64_t p_memsz;
    uint64_t p_align;
} Elf64_Phdr;

static bool load_elf(VM *vm, const char *path, uint64_t *entry) {
    FILE *fp = fopen(path, "rb");
    if (!fp) {
        perror("fopen");
        return false;
    }

    Elf64_Ehdr eh;
    if (fread(&eh, 1, sizeof(eh), fp) != sizeof(eh)) {
        fclose(fp);
        return false;
    }

    if (memcmp(eh.e_ident, "\x7f" "ELF", 4) != 0 || eh.e_ident[4] != 2 || eh.e_machine != 243) {
        fclose(fp);
        fprintf(stderr, "Not a RV64 ELF\n");
        return false;
    }

    for (uint16_t i = 0; i < eh.e_phnum; ++i) {
        Elf64_Phdr ph;
        if (fseek(fp, (long) (eh.e_phoff + (uint64_t) i * eh.e_phentsize), SEEK_SET) != 0) {
            fclose(fp);
            return false;
        }
        if (fread(&ph, 1, sizeof(ph), fp) != sizeof(ph)) {
            fclose(fp);
            return false;
        }
        if (ph.p_type != 1) continue;

        if (ph.p_paddr < RAM_BASE || ph.p_paddr + ph.p_memsz > RAM_BASE + vm->ram_size) {
            fclose(fp);
            fprintf(stderr, "Segment out of RAM range\n");
            return false;
        }

        uint64_t off = ph.p_paddr - RAM_BASE;
        if (fseek(fp, (long) ph.p_offset, SEEK_SET) != 0) {
            fclose(fp);
            return false;
        }
        if (fread(vm->ram + off, 1, (size_t) ph.p_filesz, fp) != ph.p_filesz) {
            fclose(fp);
            return false;
        }
        if (ph.p_memsz > ph.p_filesz) {
            memset(vm->ram + off + ph.p_filesz, 0, (size_t) (ph.p_memsz - ph.p_filesz));
        }
    }

    *entry = eh.e_entry;
    fclose(fp);
    return true;
}

int main(int argc, char **argv) {
    if (argc < 2) {
        fprintf(stderr, "Usage: %s <xv6-kernel-elf> [max_steps]\n", argv[0]);
        return 1;
    }

    VM vm = {0};
    vm.ram_size = RAM_SIZE;
    vm.ram = calloc(1, vm.ram_size);
    if (!vm.ram) {
        perror("calloc");
        return 1;
    }

    uint64_t entry;
    if (!load_elf(&vm, argv[1], &entry)) {
        free(vm.ram);
        return 1;
    }

    vm.cpu.mode = MODE_M;
    vm.cpu.pc = entry;
    vm.cpu.misa = (2ULL << 62) | (1ULL << ('A' - 'A')) | (1ULL << ('I' - 'A')) | (1ULL << ('M' - 'A')) | (1ULL << ('S' - 'A')) | (1ULL << ('U' - 'A'));
    vm.cpu.mtvec = entry;

    setup_tty();

    uint64_t max_steps = (argc >= 3) ? strtoull(argv[2], NULL, 0) : 200000000ULL;
    for (uint64_t i = 0; i < max_steps && !vm.halted; ++i) {
        cpu_step(&vm);
        vm.mtime++;
        if (vm.mtimecmp && vm.mtime >= vm.mtimecmp) {
            vm.cpu.mip |= (1ULL << 7);
        }
    }

    fprintf(stderr, "\nStopped at pc=0x%016" PRIx64 "\n", vm.cpu.pc);
    free(vm.ram);
    return 0;
}
